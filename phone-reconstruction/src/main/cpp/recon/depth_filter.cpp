#include "recon/depth_filter.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace recon {

void filter_depth(float* depth, int width, int height, const DepthFilterParams& p) {
    if (depth == nullptr || width <= 0 || height <= 0) return;
    const size_t count = size_t(width) * height;

    for (size_t i = 0; i < count; ++i) {
        const float d = depth[i];
        const bool in_range = std::isfinite(d) && d > 0.0f && d >= p.min_depth && d <= p.max_depth;
        if (!in_range) depth[i] = 0.0f;
    }

    // Edges are decided on a copy, so pixels zeroed here don't change their neighbours' windows.
    const std::vector<float> valid(depth, depth + count);
    const int r = std::max(p.edge_radius, 0);
    for (int v = 0; v < height; ++v) {
        const int v0 = std::max(v - r, 0), v1 = std::min(v + r, height - 1);
        for (int u = 0; u < width; ++u) {
            const float d = valid[size_t(v) * width + u];
            if (d == 0.0f) continue;
            const int u0 = std::max(u - r, 0), u1 = std::min(u + r, width - 1);
            float lo = d, hi = d;
            for (int y = v0; y <= v1; ++y) {
                const float* row = &valid[size_t(y) * width];
                for (int x = u0; x <= u1; ++x) {
                    const float n = row[x];
                    if (n == 0.0f) continue;
                    lo = std::min(lo, n);
                    hi = std::max(hi, n);
                }
            }
            if (hi - lo > p.edge_relative_jump * d) depth[size_t(v) * width + u] = 0.0f;
        }
    }
}

}  // namespace recon
