#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "recon/types.h"

namespace recon {

struct FusionParams {
    float voxel_size = 0.02f;  // metres
    // Depths outside [min_depth, max_depth] are ignored, as are non-finite and non-positive ones.
    float min_depth = 0.3f;
    float max_depth = 8.0f;
    float truncation_voxels = 4.0f;
    float max_weight = 100.0f;
    float min_extract_weight = 0.5f;
    size_t memory_budget_bytes = size_t(1) << 30;
    int threads = 4;
};

struct IntegrateResult {
    int blocks_updated;
    int blocks_allocated;
    bool budget_reached;
};

// Surface points of one block, interleaved: xyz in world metres, unit normals, rgb 0-255.
struct BlockPoints {
    int64_t key;
    std::vector<float> xyz;
    std::vector<float> normals;
    std::vector<uint8_t> rgb;
};

// A truncated signed distance field stored in a hash map of 8^3-voxel blocks, allocated along the
// rays of each depth map. Voxel (i, j, k) covers [i, i+1) x [j, j+1) x [k, k+1) voxel sizes, with
// its centre in the middle. Not thread-safe: call it from one thread (integrate uses its own
// worker threads internally).
class TsdfVolume {
public:
    explicit TsdfVolume(const FusionParams& p);

    // Fuses one depth map (metres, row-major, k.width x k.height) and its colour image
    // (interleaved RGB on the same pixel grid) taken from camera_to_world.
    IntegrateResult integrate(const float* depth, const uint8_t* rgb, const Intrinsics& k,
                              const Pose& camera_to_world);

    // The blocks whose extracted points may have changed since the last call, then forgets them.
    std::vector<int64_t> take_changed_blocks();

    // Points at the zero crossings of the voxels in this block (and between them and the
    // neighbouring blocks on +x, +y and +z). Empty if the block doesn't exist.
    BlockPoints extract_block(int64_t key) const;
    // Replaces out with the points of every block that has any.
    void extract_all(std::vector<BlockPoints>& out) const;
    // The key of every block, with points or not, so the model can be read out one block at a time.
    std::vector<int64_t> block_keys() const;

    size_t block_count() const;
    // An estimate: block storage plus hash-map overhead per block.
    size_t memory_bytes() const;
    // True once a block could not be allocated within the memory budget, until clear().
    bool budget_reached() const;
    void clear();

    // Block coordinates <-> hash key: 21 bits per axis, signed, so each must be in
    // [-1048576, 1048575].
    static int64_t pack_key(int x, int y, int z);
    static void unpack_key(int64_t key, int& x, int& y, int& z);

private:
    static constexpr int kBlockSide = 8;
    static constexpr int kBlockVoxels = kBlockSide * kBlockSide * kBlockSide;

    struct Voxel {
        float tsdf = 0.0f;
        float weight = 0.0f;
        uint8_t r = 0, g = 0, b = 0;
    };
    struct Block {
        Voxel voxels[kBlockVoxels];
    };
    // Per-frame constants for the update pass; defined in the .cpp.
    struct Frame;

    // Roughly what one unordered_map node and its bucket cost on top of the block itself.
    static constexpr size_t kBlockBytes = sizeof(Block) + 64;

    // Fuses the frame into one block; true if any of its voxels changed.
    static bool update_block(const Frame& f, int64_t key, Block& block);
    // The voxel at global voxel coordinates (vx, vy, vz), or nullptr if its block doesn't exist.
    // home is the block at block coordinates (bx, by, bz), looked up without hashing.
    const Voxel* find_voxel(const Block& home, int bx, int by, int bz, int vx, int vy,
                            int vz) const;
    // Central-difference tsdf gradient at voxel (vx, vy, vz), whose contents are centre. Falls back
    // to a one-sided difference where a neighbour has never been observed.
    void gradient(const Block& home, int bx, int by, int bz, int vx, int vy, int vz,
                  const Voxel& centre, float g[3]) const;

    FusionParams params_;
    std::unordered_map<int64_t, std::unique_ptr<Block>> blocks_;
    std::unordered_set<int64_t> changed_;
    bool budget_reached_ = false;
};

}  // namespace recon
