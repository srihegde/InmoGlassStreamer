#pragma once

namespace recon {

// A pinhole camera for a width x height image. Pixel (u, v) has its centre at (u, v), so the point
// (x, y, z) in camera coordinates projects to u = fx * x / z + cx, v = fy * y / z + cy.
struct Intrinsics {
    float fx, fy, cx, cy;
    int width, height;
};

// Camera-to-world rigid transform: x_world = R * x_camera + t, with R stored row-major. Metres,
// OpenCV camera axes (x right, y down, z forward).
struct Pose {
    float r[9];
    float t[3];
};

}  // namespace recon
