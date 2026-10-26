#include "recon/tsdf_volume.h"

#include <algorithm>
#include <cmath>
#include <thread>

namespace recon {
namespace {

constexpr int kKeyBits = 21;
constexpr int kKeyMin = -(1 << (kKeyBits - 1));
constexpr int kKeyMax = (1 << (kKeyBits - 1)) - 1;
constexpr uint64_t kKeyMask = (uint64_t(1) << kKeyBits) - 1;

bool in_key_range(int x, int y, int z) {
    return x >= kKeyMin && x <= kKeyMax && y >= kKeyMin && y <= kKeyMax && z >= kKeyMin &&
           z <= kKeyMax;
}

int sign_extend(uint64_t field) {
    const int value = int(field);
    return value > kKeyMax ? value - (1 << kKeyBits) : value;
}

// Rounds towards negative infinity, for b > 0.
int floor_div(int a, int b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

uint8_t to_byte(float c) { return uint8_t(std::clamp(c, 0.0f, 255.0f) + 0.5f); }

}  // namespace

struct TsdfVolume::Frame {
    const float* depth;
    const uint8_t* rgb;
    Intrinsics k;
    float rt[9];  // world-to-camera rotation (R transposed), row-major
    float t[3];
    float voxel_size;
    float trunc;
    float min_depth;
    float max_depth;
    float max_weight;

    // Written so NaN fails too.
    bool valid(float d) const {
        return std::isfinite(d) && d > 0.0f && d >= min_depth && d <= max_depth;
    }
};

TsdfVolume::TsdfVolume(const FusionParams& p) : params_(p) {
    params_.threads = std::max(params_.threads, 1);
}

IntegrateResult TsdfVolume::integrate(const float* depth, const uint8_t* rgb, const Intrinsics& k,
                                      const Pose& camera_to_world) {
    IntegrateResult result{0, 0, budget_reached_};
    if (depth == nullptr || rgb == nullptr || k.width <= 0 || k.height <= 0) return result;

    const float* r = camera_to_world.r;
    const float* t = camera_to_world.t;
    Frame f{depth,
            rgb,
            k,
            {r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8]},
            {t[0], t[1], t[2]},
            params_.voxel_size,
            params_.truncation_voxels * params_.voxel_size,
            params_.min_depth,
            params_.max_depth,
            params_.max_weight};

    // Allocation pass: the blocks along each ray within the truncation band, sampled at most
    // 4 voxels apart.
    const float max_step = 4.0f * f.voxel_size;
    const int steps = std::max(1, int(std::ceil(2.0f * f.trunc / max_step)));
    const float step = 2.0f * f.trunc / steps;
    std::unordered_set<int64_t> frame_keys;
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const float d = depth[size_t(v) * k.width + u];
            if (!f.valid(d)) continue;
            // The ray through the pixel, scaled to camera z = 1, in world coordinates.
            const float x = (u - k.cx) / k.fx, y = (v - k.cy) / k.fy;
            const float ray[3] = {r[0] * x + r[1] * y + r[2], r[3] * x + r[4] * y + r[5],
                                  r[6] * x + r[7] * y + r[8]};
            const float inv_length = 1.0f / std::sqrt(x * x + y * y + 1.0f);
            for (int i = 0; i <= steps; ++i) {
                // The sample s metres along the ray from the surface point, as a camera depth.
                const float s = -f.trunc + i * step;
                const float along = d + s * inv_length;
                int block[3];
                bool in_range = true;
                for (int a = 0; a < 3; ++a) {
                    const float voxel = std::floor((t[a] + along * ray[a]) / f.voxel_size);
                    // Keeps the block index within the key's 21 bits (and rejects NaN).
                    if (!(std::fabs(voxel) < float(kKeyMax) * kBlockSide)) in_range = false;
                    else block[a] = floor_div(int(voxel), kBlockSide);
                }
                if (in_range) frame_keys.insert(pack_key(block[0], block[1], block[2]));
            }
        }
    }

    std::vector<int64_t> keys;
    std::vector<Block*> frame_blocks;
    keys.reserve(frame_keys.size());
    frame_blocks.reserve(frame_keys.size());
    for (int64_t key : frame_keys) {
        auto it = blocks_.find(key);
        if (it == blocks_.end()) {
            if (memory_bytes() + kBlockBytes > params_.memory_budget_bytes) {
                budget_reached_ = true;
                continue;
            }
            it = blocks_.emplace(key, std::make_unique<Block>()).first;
            ++result.blocks_allocated;
        }
        keys.push_back(key);
        frame_blocks.push_back(it->second.get());
    }

    // Update pass: each block belongs to exactly one thread, so the result doesn't depend on the
    // thread count.
    const size_t n = frame_blocks.size();
    std::vector<char> updated(n, 0);
    const size_t threads = std::min(size_t(params_.threads), n);
    auto work = [&](size_t first, size_t stride) {
        for (size_t i = first; i < n; i += stride) {
            updated[i] = update_block(f, keys[i], *frame_blocks[i]);
        }
    };
    if (threads <= 1) {
        work(0, 1);
    } else {
        std::vector<std::thread> pool;
        pool.reserve(threads);
        for (size_t i = 0; i < threads; ++i) pool.emplace_back(work, i, threads);
        for (auto& thread : pool) thread.join();
    }

    // A block's points also depend on its +x, +y and +z neighbours, so when a block changes, the
    // blocks on its -x, -y and -z sides may change too.
    for (size_t i = 0; i < n; ++i) {
        if (!updated[i]) continue;
        ++result.blocks_updated;
        changed_.insert(keys[i]);
        int bx, by, bz;
        unpack_key(keys[i], bx, by, bz);
        const int neighbours[3][3] = {{bx - 1, by, bz}, {bx, by - 1, bz}, {bx, by, bz - 1}};
        for (const auto& nb : neighbours) {
            if (!in_key_range(nb[0], nb[1], nb[2])) continue;
            const int64_t nk = pack_key(nb[0], nb[1], nb[2]);
            if (blocks_.count(nk) != 0) changed_.insert(nk);
        }
    }
    result.budget_reached = budget_reached_;
    return result;
}

bool TsdfVolume::update_block(const Frame& f, int64_t key, Block& block) {
    int bx, by, bz;
    unpack_key(key, bx, by, bz);
    const float* rt = f.rt;
    const Intrinsics& k = f.k;
    bool any = false;
    for (int lz = 0; lz < kBlockSide; ++lz) {
        for (int ly = 0; ly < kBlockSide; ++ly) {
            for (int lx = 0; lx < kBlockSide; ++lx) {
                // Voxel centre, relative to the camera centre, in world axes.
                const float dx = (bx * kBlockSide + lx + 0.5f) * f.voxel_size - f.t[0];
                const float dy = (by * kBlockSide + ly + 0.5f) * f.voxel_size - f.t[1];
                const float dz = (bz * kBlockSide + lz + 0.5f) * f.voxel_size - f.t[2];
                const float z = rt[6] * dx + rt[7] * dy + rt[8] * dz;
                if (z <= 0.0f) continue;
                const float x = rt[0] * dx + rt[1] * dy + rt[2] * dz;
                const float y = rt[3] * dx + rt[4] * dy + rt[5] * dz;
                const float u = k.fx * x / z + k.cx, v = k.fy * y / z + k.cy;
                // The nearest pixel, (int(u + 0.5), int(v + 0.5)), must be inside the image.
                if (!(u >= -0.5f && u < k.width - 0.5f)) continue;
                if (!(v >= -0.5f && v < k.height - 0.5f)) continue;
                const size_t pixel = size_t(int(v + 0.5f)) * k.width + size_t(int(u + 0.5f));
                const float d = f.depth[pixel];
                if (!f.valid(d)) continue;
                const float sdf = d - z;
                if (sdf < -f.trunc) continue;

                const float obs = std::min(1.0f, sdf / f.trunc);
                const float w = std::min(1.0f, 1.0f / (z * z));
                Voxel& voxel = block.voxels[(lz * kBlockSide + ly) * kBlockSide + lx];
                const float total = voxel.weight + w;
                const uint8_t* c = f.rgb + pixel * 3;
                voxel.tsdf = (voxel.tsdf * voxel.weight + obs * w) / total;
                voxel.r = to_byte((voxel.r * voxel.weight + c[0] * w) / total);
                voxel.g = to_byte((voxel.g * voxel.weight + c[1] * w) / total);
                voxel.b = to_byte((voxel.b * voxel.weight + c[2] * w) / total);
                voxel.weight = std::min(total, f.max_weight);
                any = true;
            }
        }
    }
    return any;
}

std::vector<int64_t> TsdfVolume::take_changed_blocks() {
    std::vector<int64_t> keys(changed_.begin(), changed_.end());
    changed_.clear();
    return keys;
}

const TsdfVolume::Voxel* TsdfVolume::find_voxel(const Block& home, int bx, int by, int bz, int vx,
                                                int vy, int vz) const {
    const int nbx = floor_div(vx, kBlockSide), nby = floor_div(vy, kBlockSide),
              nbz = floor_div(vz, kBlockSide);
    const Block* block = &home;
    if (nbx != bx || nby != by || nbz != bz) {
        if (!in_key_range(nbx, nby, nbz)) return nullptr;
        const auto it = blocks_.find(pack_key(nbx, nby, nbz));
        if (it == blocks_.end()) return nullptr;
        block = it->second.get();
    }
    const int lx = vx - nbx * kBlockSide, ly = vy - nby * kBlockSide, lz = vz - nbz * kBlockSide;
    return &block->voxels[(lz * kBlockSide + ly) * kBlockSide + lx];
}

void TsdfVolume::gradient(const Block& home, int bx, int by, int bz, int vx, int vy, int vz,
                          const Voxel& centre, float g[3]) const {
    for (int a = 0; a < 3; ++a) {
        const int ox = a == 0, oy = a == 1, oz = a == 2;
        const Voxel* plus = find_voxel(home, bx, by, bz, vx + ox, vy + oy, vz + oz);
        const Voxel* minus = find_voxel(home, bx, by, bz, vx - ox, vy - oy, vz - oz);
        const bool has_plus = plus != nullptr && plus->weight > 0.0f;
        const bool has_minus = minus != nullptr && minus->weight > 0.0f;
        if (has_plus && has_minus) g[a] = 0.5f * (plus->tsdf - minus->tsdf);
        else if (has_plus) g[a] = plus->tsdf - centre.tsdf;
        else if (has_minus) g[a] = centre.tsdf - minus->tsdf;
        else g[a] = 0.0f;
    }
}

BlockPoints TsdfVolume::extract_block(int64_t key) const {
    BlockPoints out{key, {}, {}, {}};
    const auto it = blocks_.find(key);
    if (it == blocks_.end()) return out;
    const Block& block = *it->second;
    int bx, by, bz;
    unpack_key(key, bx, by, bz);
    const float vs = params_.voxel_size;
    auto trusted = [&](const Voxel& v) {
        return v.weight > 0.0f && v.weight >= params_.min_extract_weight;
    };

    for (int lz = 0; lz < kBlockSide; ++lz) {
        for (int ly = 0; ly < kBlockSide; ++ly) {
            for (int lx = 0; lx < kBlockSide; ++lx) {
                const Voxel& a = block.voxels[(lz * kBlockSide + ly) * kBlockSide + lx];
                if (!trusted(a)) continue;
                const int vx = bx * kBlockSide + lx;
                const int vy = by * kBlockSide + ly;
                const int vz = bz * kBlockSide + lz;
                for (int axis = 0; axis < 3; ++axis) {
                    const int nx = vx + (axis == 0), ny = vy + (axis == 1), nz = vz + (axis == 2);
                    const Voxel* b = find_voxel(block, bx, by, bz, nx, ny, nz);
                    if (b == nullptr || !trusted(*b)) continue;
                    if ((a.tsdf < 0.0f) == (b->tsdf < 0.0f)) continue;

                    // The signs differ, so the denominator is never 0.
                    const float s = a.tsdf / (a.tsdf - b->tsdf);
                    float p[3] = {(vx + 0.5f) * vs, (vy + 0.5f) * vs, (vz + 0.5f) * vs};
                    p[axis] += s * vs;

                    float ga[3], gb[3], n[3];
                    gradient(block, bx, by, bz, vx, vy, vz, a, ga);
                    gradient(block, bx, by, bz, nx, ny, nz, *b, gb);
                    for (int i = 0; i < 3; ++i) n[i] = ga[i] + s * (gb[i] - ga[i]);
                    const float length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                    if (length > 1e-12f) {
                        for (float& c : n) c /= length;
                    } else {
                        // Degenerate gradient: the tsdf still rises along this axis one way.
                        n[0] = n[1] = n[2] = 0.0f;
                        n[axis] = b->tsdf > a.tsdf ? 1.0f : -1.0f;
                    }

                    out.xyz.insert(out.xyz.end(), p, p + 3);
                    out.normals.insert(out.normals.end(), n, n + 3);
                    out.rgb.push_back(to_byte(a.r + s * (b->r - a.r)));
                    out.rgb.push_back(to_byte(a.g + s * (b->g - a.g)));
                    out.rgb.push_back(to_byte(a.b + s * (b->b - a.b)));
                }
            }
        }
    }
    return out;
}

void TsdfVolume::extract_all(std::vector<BlockPoints>& out) const {
    out.clear();
    for (const auto& entry : blocks_) {
        BlockPoints points = extract_block(entry.first);
        if (!points.xyz.empty()) out.push_back(std::move(points));
    }
}

std::vector<int64_t> TsdfVolume::block_keys() const {
    std::vector<int64_t> keys;
    keys.reserve(blocks_.size());
    for (const auto& entry : blocks_) keys.push_back(entry.first);
    return keys;
}

size_t TsdfVolume::block_count() const { return blocks_.size(); }

size_t TsdfVolume::memory_bytes() const { return blocks_.size() * kBlockBytes; }

bool TsdfVolume::budget_reached() const { return budget_reached_; }

void TsdfVolume::clear() {
    blocks_.clear();
    changed_.clear();
    budget_reached_ = false;
}

int64_t TsdfVolume::pack_key(int x, int y, int z) {
    const uint64_t ux = uint64_t(uint32_t(x)) & kKeyMask;
    const uint64_t uy = uint64_t(uint32_t(y)) & kKeyMask;
    const uint64_t uz = uint64_t(uint32_t(z)) & kKeyMask;
    return int64_t((ux << (2 * kKeyBits)) | (uy << kKeyBits) | uz);
}

void TsdfVolume::unpack_key(int64_t key, int& x, int& y, int& z) {
    const uint64_t k = uint64_t(key);
    x = sign_extend((k >> (2 * kKeyBits)) & kKeyMask);
    y = sign_extend((k >> kKeyBits) & kKeyMask);
    z = sign_extend(k & kKeyMask);
}

}  // namespace recon
