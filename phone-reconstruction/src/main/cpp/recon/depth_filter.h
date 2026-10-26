#pragma once

namespace recon {

struct DepthFilterParams {
    float min_depth = 0.3f;
    float max_depth = 8.0f;
    // A pixel is a "flying pixel" when the valid depths in its (2r+1)^2 window spread by more than
    // edge_relative_jump times its own depth.
    int edge_radius = 2;
    float edge_relative_jump = 0.08f;
};

// Cleans a row-major depth map in metres, in place. Pixels that are non-finite, <= 0 or outside
// [min_depth, max_depth] become 0, and so do pixels next to depth edges. 0 means invalid.
void filter_depth(float* depth, int width, int height, const DepthFilterParams& p);

}  // namespace recon
