#include "recon/depth_filter.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace recon {
namespace {

constexpr int kWidth = 64;
constexpr int kHeight = 48;

TEST(DepthFilter, KeepsFlatPlane) {
    std::vector<float> depth(kWidth * kHeight, 2.0f);

    filter_depth(depth.data(), kWidth, kHeight, DepthFilterParams{});

    for (float d : depth) ASSERT_EQ(d, 2.0f);
}

TEST(DepthFilter, RemovesPixelsNearStepEdge) {
    std::vector<float> depth(kWidth * kHeight);
    for (int v = 0; v < kHeight; ++v) {
        for (int u = 0; u < kWidth; ++u) depth[v * kWidth + u] = u < kWidth / 2 ? 2.0f : 4.0f;
    }

    filter_depth(depth.data(), kWidth, kHeight, DepthFilterParams{});

    // The step lies between columns 31 and 32; radius 2 reaches it from columns 30 to 33.
    for (int v = 0; v < kHeight; ++v) {
        for (int u = 0; u < kWidth; ++u) {
            const float expected = (u >= 30 && u <= 33) ? 0.0f : (u < kWidth / 2 ? 2.0f : 4.0f);
            ASSERT_EQ(depth[v * kWidth + u], expected) << "column " << u << ", row " << v;
        }
    }
}

TEST(DepthFilter, RejectsOutOfRangeAndNonFinite) {
    const float bad[] = {NAN, INFINITY, -INFINITY, -1.0f, 0.1f, 9.0f};
    std::vector<float> depth(kWidth * kHeight, 2.0f);
    // Isolated bad pixels in a flat plane: they are removed, and being invalid they don't make
    // their neighbours look like an edge.
    std::vector<int> bad_index;
    for (int i = 0; i < 6; ++i) {
        bad_index.push_back((8 + 6 * i) * kWidth + 10 + 8 * i);
        depth[bad_index.back()] = bad[i];
    }

    filter_depth(depth.data(), kWidth, kHeight, DepthFilterParams{});

    for (int i = 0; i < kWidth * kHeight; ++i) {
        const bool is_bad = std::find(bad_index.begin(), bad_index.end(), i) != bad_index.end();
        ASSERT_EQ(depth[i], is_bad ? 0.0f : 2.0f) << "pixel " << i;
    }
}

}  // namespace
}  // namespace recon
