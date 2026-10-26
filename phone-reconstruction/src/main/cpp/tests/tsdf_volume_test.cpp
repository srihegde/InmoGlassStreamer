#include "recon/tsdf_volume.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <initializer_list>
#include <set>
#include <vector>

#include "synthetic.h"

namespace recon {
namespace {

using test::Vec;

// 64 x 48 pixels, so at 2 m one pixel covers 4 cm. Each observation at 2 m adds weight 0.25.
const Intrinsics kK{50, 50, 32, 24, 64, 48};
constexpr float kVoxel = 0.02f;  // the default FusionParams voxel size

std::vector<BlockPoints> extract_all(const TsdfVolume& volume) {
    std::vector<BlockPoints> blocks;
    volume.extract_all(blocks);
    return blocks;
}

size_t point_count(const std::vector<BlockPoints>& blocks) {
    size_t n = 0;
    for (const auto& b : blocks) n += b.xyz.size() / 3;
    return n;
}

// Counts the points for which pred(xyz, normal, rgb) is true.
template <typename Pred>
size_t count_where(const std::vector<BlockPoints>& blocks, Pred pred) {
    size_t n = 0;
    for (const auto& b : blocks) {
        for (size_t i = 0; i < b.xyz.size(); i += 3) {
            if (pred(&b.xyz[i], &b.normals[i], &b.rgb[i])) ++n;
        }
    }
    return n;
}

// Counts the points for which ok(xyz, normal, rgb) is false. NaN fails every comparison, so
// non-finite points count as failing.
template <typename Ok>
size_t count_failing(const std::vector<BlockPoints>& blocks, Ok ok) {
    return count_where(blocks, [&](const float* p, const float* n, const uint8_t* c) {
        return !ok(p, n, c);
    });
}

TEST(TsdfVolume, PlaneIsReconstructedWithinHalfVoxel) {
    TsdfVolume volume(FusionParams{});
    const Pose pose = test::identity_pose();
    const auto depth = test::render_plane(kK, pose, {0, 0, 1}, 2.0f);
    const auto rgb = test::solid_rgb(kK, 200, 200, 200);

    // One observation at 2 m weighs 0.25, below the default extraction threshold of 0.5; three
    // reach 0.75.
    volume.integrate(depth.data(), rgb.data(), kK, pose);
    EXPECT_EQ(point_count(extract_all(volume)), 0u);
    for (int i = 0; i < 2; ++i) volume.integrate(depth.data(), rgb.data(), kK, pose);

    const auto blocks = extract_all(volume);
    ASSERT_GT(point_count(blocks), 0u);
    auto on_plane = [](const float* p, const float*, const uint8_t*) {
        return std::fabs(p[2] - 2.0f) < 0.01f;
    };
    EXPECT_EQ(count_failing(blocks, on_plane), 0u);
    // Unit normals within 10 degrees of (0, 0, -1), towards the camera.
    const float cos_10_degrees = std::cos(10.0f * 3.14159265f / 180.0f);
    auto faces_camera = [&](const float*, const float* n, const uint8_t*) {
        const float length = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        return std::fabs(length - 1.0f) < 1e-4f && -n[2] > cos_10_degrees;
    };
    EXPECT_EQ(count_failing(blocks, faces_camera), 0u);
}

TEST(TsdfVolume, BlockKeysReadTheWholeModelOneBlockAtATime) {
    TsdfVolume volume(FusionParams{});
    EXPECT_TRUE(volume.block_keys().empty());
    const Pose pose = test::identity_pose();
    const auto depth = test::render_plane(kK, pose, {0, 0, 1}, 2.0f);
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    for (int i = 0; i < 3; ++i) volume.integrate(depth.data(), rgb.data(), kK, pose);

    // Every block once, so extracting them one by one gives what extract_all gives.
    const std::vector<int64_t> keys = volume.block_keys();
    EXPECT_EQ(keys.size(), volume.block_count());
    EXPECT_EQ(std::set<int64_t>(keys.begin(), keys.end()).size(), keys.size());
    size_t points = 0;
    for (int64_t key : keys) points += volume.extract_block(key).xyz.size() / 3;
    EXPECT_GT(points, 0u);
    EXPECT_EQ(points, point_count(extract_all(volume)));

    volume.clear();
    EXPECT_TRUE(volume.block_keys().empty());
}

// Fuses the plane n . x = d three times from one pose, with the default parameters.
std::vector<BlockPoints> fuse_plane(const Pose& pose, Vec n, float d) {
    TsdfVolume volume(FusionParams{});
    const auto depth = test::render_plane(kK, pose, n, d);
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    for (int i = 0; i < 3; ++i) volume.integrate(depth.data(), rgb.data(), kK, pose);
    return extract_all(volume);
}

TEST(TsdfVolume, SurfacesOnBlockFacesAreReconstructed) {
    const float cos_10_degrees = std::cos(10.0f * 3.14159265f / 180.0f);

    // Blocks are 16 cm. The plane z = 2.08 m lies between voxel 103, the last of block 12, and
    // voxel 104, the first of block 13, so every zero crossing joins two blocks.
    const auto far_face = fuse_plane(test::identity_pose(), {0, 0, 1}, 2.08f);
    ASSERT_GT(point_count(far_face), 0u);
    auto on_far_face = [&](const float* p, const float* n, const uint8_t*) {
        return std::fabs(p[2] - 2.08f) < 0.01f && -n[2] > cos_10_degrees;
    };
    EXPECT_EQ(count_failing(far_face, on_far_face), 0u);

    // The same at negative coordinates: x = -0.64 m lies between voxel -33 (block -5) and voxel
    // -32 (block -4). A camera turned to look along -x sees it face on, 0.64 m away.
    const auto side_face = fuse_plane(test::yawed_pose(-90.0f, {0, 0, 0}), {1, 0, 0}, -0.64f);
    ASSERT_GT(point_count(side_face), 0u);
    auto on_side_face = [&](const float* p, const float* n, const uint8_t*) {
        return std::fabs(p[0] + 0.64f) < 0.01f && n[0] > cos_10_degrees;
    };
    EXPECT_EQ(count_failing(side_face, on_side_face), 0u);
}

// The inside of a box, seen by two cameras 0.3 m apart, one of them turned. Both are inside it.
const Vec kBoxLow{-0.6f, -0.44f, -0.5f};
const Vec kBoxHigh{0.6f, 0.44f, 1.2f};

std::vector<BlockPoints> fuse_box(int threads) {
    FusionParams p;
    p.min_extract_weight = 0.1f;  // each surface is seen only once or twice
    p.threads = threads;
    TsdfVolume volume(p);
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    for (const Pose& pose : {test::identity_pose(), test::yawed_pose(-15.0f, {0.3f, 0.0f, 0.0f})}) {
        const auto depth = test::render_box(kK, pose, kBoxLow, kBoxHigh);
        volume.integrate(depth.data(), rgb.data(), kK, pose);
    }
    auto blocks = extract_all(volume);
    std::sort(blocks.begin(), blocks.end(),
              [](const BlockPoints& a, const BlockPoints& b) { return a.key < b.key; });
    return blocks;
}

TEST(TsdfVolume, TwoViewsOfBoxAgree) {
    const auto blocks = fuse_box(4);

    ASSERT_GT(point_count(blocks), 0u);
    auto near_a_face = [](const float* p, const float*, const uint8_t*) {
        const float to_face = std::min({std::fabs(p[0] - kBoxLow.x), std::fabs(p[0] - kBoxHigh.x),
                                        std::fabs(p[1] - kBoxLow.y), std::fabs(p[1] - kBoxHigh.y),
                                        std::fabs(p[2] - kBoxLow.z), std::fabs(p[2] - kBoxHigh.z)});
        return to_face < kVoxel;
    };
    EXPECT_EQ(count_failing(blocks, near_a_face), 0u);

    // The update pass is split across threads; the result must not depend on how.
    const auto single_threaded = fuse_box(1);
    ASSERT_EQ(single_threaded.size(), blocks.size());
    for (size_t i = 0; i < blocks.size(); ++i) {
        EXPECT_EQ(single_threaded[i].key, blocks[i].key);
        EXPECT_EQ(single_threaded[i].xyz, blocks[i].xyz);
        EXPECT_EQ(single_threaded[i].rgb, blocks[i].rgb);
    }
}

TEST(TsdfVolume, ColoursAreAveraged) {
    FusionParams p;
    p.min_extract_weight = 0.1f;
    TsdfVolume volume(p);
    const Pose pose = test::identity_pose();
    const auto depth = test::render_plane(kK, pose, {0, 0, 1}, 2.0f);
    const auto red = test::solid_rgb(kK, 255, 0, 0);
    const auto blue = test::solid_rgb(kK, 0, 0, 255);

    volume.integrate(depth.data(), red.data(), kK, pose);
    volume.integrate(depth.data(), blue.data(), kK, pose);

    const auto blocks = extract_all(volume);
    ASSERT_GT(point_count(blocks), 0u);
    auto purple = [](const float*, const float*, const uint8_t* c) {
        return std::abs(c[0] - 128) <= 2 && c[1] <= 2 && std::abs(c[2] - 128) <= 2;
    };
    EXPECT_EQ(count_failing(blocks, purple), 0u);
}

TEST(TsdfVolume, OccluderDoesNotEraseWallBehind) {
    TsdfVolume volume(FusionParams{});
    const Pose pose = test::identity_pose();
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    const auto wall = test::render_plane(kK, pose, {0, 0, 1}, 3.0f);
    // Six observations at 3 m weigh 6/9, above the 0.5 extraction threshold.
    for (int i = 0; i < 6; ++i) volume.integrate(wall.data(), rgb.data(), kK, pose);

    // An occluder at 1.5 m covers pixels [24, 40) x [16, 32) in front of the wall.
    auto occluded = wall;
    for (int v = 16; v < 32; ++v) {
        for (int u = 24; u < 40; ++u) occluded[size_t(v) * kK.width + u] = 1.5f;
    }
    // Whether a point projects into the occluder's pixels, at least margin pixels inside.
    auto in_patch = [](const float* p, int margin) {
        const int u = int(std::floor(kK.fx * p[0] / p[2] + kK.cx + 0.5f));
        const int v = int(std::floor(kK.fy * p[1] / p[2] + kK.cy + 0.5f));
        return u >= 24 + margin && u < 40 - margin && v >= 16 + margin && v < 32 - margin;
    };
    auto behind = [&](const float* p, const float*, const uint8_t*) {
        return p[2] > 2.25f && in_patch(p, 0);
    };
    const size_t wall_behind = count_where(extract_all(volume), behind);
    ASSERT_GT(wall_behind, 0u);

    // The wall voxels behind the occluder are far more than the truncation distance behind the
    // surface it shows, so they are left alone rather than carved away. Two observations at 1.5 m
    // weigh 2/2.25, enough for the occluder to be extracted.
    for (int i = 0; i < 2; ++i) volume.integrate(occluded.data(), rgb.data(), kK, pose);

    const auto blocks = extract_all(volume);
    EXPECT_EQ(count_where(blocks, behind), wall_behind);
    EXPECT_EQ(count_where(blocks,
                          [&](const float* p, const float* n, const uint8_t* c) {
                              return behind(p, n, c) && !(std::fabs(p[2] - 3.0f) < 0.01f);
                          }),
              0u);
    // Away from its silhouette, where the depth jumps, the occluder is a plane at 1.5 m.
    auto occluder = [&](const float* p, const float*, const uint8_t*) {
        return p[2] < 2.25f && in_patch(p, 2);
    };
    EXPECT_GT(count_where(blocks, occluder), 0u);
    EXPECT_EQ(count_where(blocks,
                          [&](const float* p, const float* n, const uint8_t* c) {
                              return occluder(p, n, c) && !(std::fabs(p[2] - 1.5f) < 0.01f);
                          }),
              0u);
}

// A depth map that is invalid (0) except at the given pixels.
struct Pixel {
    int u, v;
    float depth;
};
std::vector<float> sparse_depth(std::initializer_list<Pixel> pixels) {
    std::vector<float> depth(size_t(kK.width) * kK.height, 0.0f);
    for (const Pixel& p : pixels) depth[size_t(p.v) * kK.width + p.u] = p.depth;
    return depth;
}

std::vector<int64_t> sorted(std::vector<int64_t> keys) {
    std::sort(keys.begin(), keys.end());
    return keys;
}

TEST(TsdfVolume, ChangedBlocksIncludeNegativeNeighbours) {
    // A block is 16 cm wide. Each pixel below lies near the middle of one block, and its
    // truncation band (8 cm either side, along the ray) stays inside that block, so it allocates
    // only that one.
    const int64_t block = TsdfVolume::pack_key(3, 3, 12);    // pixel (46, 38) at 2.0 m
    const int64_t minus_x = TsdfVolume::pack_key(2, 3, 12);  // pixel (42, 38) at 2.0 m
    const int64_t minus_z = TsdfVolume::pack_key(3, 3, 11);  // pixel (47, 39) at 1.84 m
    const int64_t plus_x = TsdfVolume::pack_key(4, 3, 12);   // pixel (50, 38) at 2.0 m
    // The -y neighbour, (3, 2, 12), is never allocated.
    TsdfVolume volume(FusionParams{});
    const Pose pose = test::identity_pose();
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    const auto setup =
        sparse_depth({{46, 38, 2.0f}, {42, 38, 2.0f}, {47, 39, 1.84f}, {50, 38, 2.0f}});
    volume.integrate(setup.data(), rgb.data(), kK, pose);
    ASSERT_EQ(sorted(volume.take_changed_blocks()), sorted({block, minus_x, minus_z, plus_x}));
    ASSERT_TRUE(volume.take_changed_blocks().empty());

    // Updating only `block` changes the points of the blocks whose +x, +y or +z neighbour it is.
    const auto one_pixel = sparse_depth({{46, 38, 2.0f}});
    const IntegrateResult result = volume.integrate(one_pixel.data(), rgb.data(), kK, pose);

    ASSERT_EQ(result.blocks_updated, 1);
    EXPECT_EQ(sorted(volume.take_changed_blocks()), sorted({block, minus_x, minus_z}));
}

TEST(TsdfVolume, StopsAllocatingAtBudget) {
    const Pose pose = test::identity_pose();
    const auto depth = test::render_plane(kK, pose, {0, 0, 1}, 2.0f);
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);
    // The plane needs far more than 10 blocks. Measure what one block costs.
    TsdfVolume unlimited(FusionParams{});
    unlimited.integrate(depth.data(), rgb.data(), kK, pose);
    ASSERT_GT(unlimited.block_count(), 10u);
    const size_t block_bytes = unlimited.memory_bytes() / unlimited.block_count();

    FusionParams p;
    p.memory_budget_bytes = 10 * block_bytes;
    TsdfVolume volume(p);
    const IntegrateResult first = volume.integrate(depth.data(), rgb.data(), kK, pose);

    EXPECT_LE(volume.block_count(), 10u);
    EXPECT_TRUE(volume.budget_reached());
    EXPECT_TRUE(first.budget_reached);

    // It keeps fusing into the blocks it already has.
    const IntegrateResult second = volume.integrate(depth.data(), rgb.data(), kK, pose);
    EXPECT_EQ(second.blocks_allocated, 0);
    EXPECT_GT(second.blocks_updated, 0);
    EXPECT_LE(volume.block_count(), 10u);
}

TEST(TsdfVolume, PackKeyRoundTripsNegativeCoordinates) {
    const int values[] = {-1048576, -1, 0, 1048575};
    std::set<int64_t> keys;
    for (int x : values) {
        for (int y : values) {
            for (int z : values) {
                const int64_t key = TsdfVolume::pack_key(x, y, z);
                int ux = 0, uy = 0, uz = 0;
                TsdfVolume::unpack_key(key, ux, uy, uz);
                EXPECT_EQ(ux, x);
                EXPECT_EQ(uy, y);
                EXPECT_EQ(uz, z);
                keys.insert(key);
            }
        }
    }
    EXPECT_EQ(keys.size(), 64u);
}

TEST(TsdfVolume, IgnoresInvalidDepth) {
    // Zero, non-finite, negative, and outside the default [0.3, 8] m range.
    const float invalid[] = {0.0f, NAN, INFINITY, -INFINITY, -1.0f, 0.1f, 9.0f};
    constexpr int kInvalidCount = sizeof(invalid) / sizeof(invalid[0]);
    TsdfVolume volume(FusionParams{});
    const Pose pose = test::identity_pose();
    const auto rgb = test::solid_rgb(kK, 128, 128, 128);

    for (float value : invalid) {
        const std::vector<float> depth(size_t(kK.width) * kK.height, value);
        const IntegrateResult result = volume.integrate(depth.data(), rgb.data(), kK, pose);
        EXPECT_EQ(result.blocks_allocated, 0) << "depth " << value;
        EXPECT_EQ(result.blocks_updated, 0) << "depth " << value;
    }
    EXPECT_EQ(volume.block_count(), 0u);

    // Invalid pixels between valid ones are skipped too, so they can't pull the surface away.
    auto depth = test::render_plane(kK, pose, {0, 0, 1}, 2.0f);
    for (int v = 0; v < kK.height; ++v) {
        for (int u = 1; u < kK.width; u += 2) {
            depth[size_t(v) * kK.width + u] = invalid[(u / 2) % kInvalidCount];
        }
    }
    for (int i = 0; i < 3; ++i) volume.integrate(depth.data(), rgb.data(), kK, pose);

    const auto blocks = extract_all(volume);
    ASSERT_GT(point_count(blocks), 0u);
    auto finite_and_on_plane = [](const float* p, const float* n, const uint8_t*) {
        return std::isfinite(p[0]) && std::isfinite(p[1]) && std::fabs(p[2] - 2.0f) < 0.01f &&
               std::isfinite(n[0]) && std::isfinite(n[1]) && std::isfinite(n[2]);
    };
    EXPECT_EQ(count_failing(blocks, finite_and_on_plane), 0u);
}

}  // namespace
}  // namespace recon
