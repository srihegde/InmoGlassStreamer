#pragma once

// Exact synthetic depth maps of simple scenes, for testing fusion against known geometry.

#include <cmath>
#include <cstdint>
#include <vector>

#include "recon/types.h"

namespace recon::test {

struct Vec {
    float x, y, z;
};

inline float dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Pose identity_pose() { return Pose{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}}; }

// A camera at position t, turned by yaw_degrees about the camera's y axis (down), so a positive yaw
// looks towards +x.
inline Pose yawed_pose(float yaw_degrees, Vec t) {
    const float a = yaw_degrees * 3.14159265f / 180.0f;
    const float c = std::cos(a), s = std::sin(a);
    return Pose{{c, 0, s, 0, 1, 0, -s, 0, c}, {t.x, t.y, t.z}};
}

// The world-space direction of the ray through pixel (u, v), scaled so its camera z is 1: the point
// at depth d along the ray is position + d * ray.
inline Vec pixel_ray(const Intrinsics& k, const Pose& pose, int u, int v) {
    const float x = (u - k.cx) / k.fx, y = (v - k.cy) / k.fy;
    const float* r = pose.r;
    return {r[0] * x + r[1] * y + r[2], r[3] * x + r[4] * y + r[5], r[6] * x + r[7] * y + r[8]};
}

// Ray-casts the plane n . x = d. Pixels whose ray misses the plane in front of the camera are 0.
inline std::vector<float> render_plane(const Intrinsics& k, const Pose& pose, Vec n, float d) {
    const Vec origin{pose.t[0], pose.t[1], pose.t[2]};
    std::vector<float> depth(size_t(k.width) * k.height, 0.0f);
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const float denom = dot(n, pixel_ray(k, pose, u, v));
            if (std::fabs(denom) < 1e-6f) continue;
            const float z = (d - dot(n, origin)) / denom;
            if (z > 0.0f) depth[size_t(v) * k.width + u] = z;
        }
    }
    return depth;
}

// Ray-casts the inside of the axis-aligned box [lo, hi] from a camera inside it.
inline std::vector<float> render_box(const Intrinsics& k, const Pose& pose, Vec lo, Vec hi) {
    const float origin[3] = {pose.t[0], pose.t[1], pose.t[2]};
    const float lower[3] = {lo.x, lo.y, lo.z}, upper[3] = {hi.x, hi.y, hi.z};
    std::vector<float> depth(size_t(k.width) * k.height, 0.0f);
    for (int v = 0; v < k.height; ++v) {
        for (int u = 0; u < k.width; ++u) {
            const Vec ray = pixel_ray(k, pose, u, v);
            const float dir[3] = {ray.x, ray.y, ray.z};
            // The ray leaves the box through the nearest face it is heading towards.
            float exit = INFINITY;
            for (int a = 0; a < 3; ++a) {
                if (dir[a] > 1e-6f) exit = std::fmin(exit, (upper[a] - origin[a]) / dir[a]);
                if (dir[a] < -1e-6f) exit = std::fmin(exit, (lower[a] - origin[a]) / dir[a]);
            }
            depth[size_t(v) * k.width + u] = exit;
        }
    }
    return depth;
}

inline std::vector<uint8_t> solid_rgb(const Intrinsics& k, uint8_t r, uint8_t g, uint8_t b) {
    std::vector<uint8_t> rgb(size_t(k.width) * k.height * 3);
    for (size_t i = 0; i < rgb.size(); i += 3) {
        rgb[i] = r;
        rgb[i + 1] = g;
        rgb[i + 2] = b;
    }
    return rgb;
}

}  // namespace recon::test
