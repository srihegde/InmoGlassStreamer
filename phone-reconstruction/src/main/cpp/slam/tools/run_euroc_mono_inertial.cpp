// Runs ORB-SLAM3 in monocular-inertial mode on a EuRoC sequence (ASL format) and writes the camera
// trajectory, camera-to-world, in TUM format (t tx ty tz qx qy qz qw; seconds, metres).
//
//   run_euroc_mono_inertial <vocabulary> <settings.yaml> <euroc_sequence_dir> <out_tum.txt>
//
// <out_tum.txt> holds every frame as it was tracked, which is what the phone gets live: frames
// tracked OK once the IMU has initialised (before that the map has no scale or gravity yet). While
// ORB-SLAM3 refines that initialisation (its inertial bundle adjustments leave the world frame free),
// the whole map can shift, so this trajectory can jump; see docs/superpowers/notes/2026-10-30-orbslam3-spike.md.
// <out_tum>_final.txt holds ORB-SLAM3's own end-of-run trajectory: every frame tracked in the largest
// map, re-expressed through its optimised keyframes, the way its published results are scored.
//
// Frames go in at the camera's rate, each when it is due (reading the image counts against its time),
// so local mapping runs alongside tracking as it would live. Feeding IMU samples follows ORB-SLAM3's
// mono_inertial_euroc example: each frame gets the samples up to its timestamp since the previous one.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "ImuTypes.h"
#include "System.h"

namespace {

struct CameraFrame {
    double t;  // seconds
    std::string path;
};

// The rows of a EuRoC data.csv, split at commas. # lines are skipped.
std::vector<std::vector<std::string>> read_csv(const std::string& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Can't read " + path);
    std::vector<std::vector<std::string>> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> fields;
        std::stringstream ss(line);
        std::string field;
        while (std::getline(ss, field, ',')) fields.push_back(field);
        rows.push_back(fields);
    }
    return rows;
}

std::vector<CameraFrame> load_frames(const std::string& mav0) {
    std::vector<CameraFrame> frames;
    for (const auto& row : read_csv(mav0 + "/cam0/data.csv")) {
        frames.push_back({std::stoll(row.at(0)) * 1e-9, mav0 + "/cam0/data/" + row.at(1)});
    }
    return frames;
}

// imu0/data.csv: t (ns), gyro x y z (rad/s), accel x y z (m/s^2).
std::vector<ORB_SLAM3::IMU::Point> load_imu(const std::string& mav0) {
    std::vector<ORB_SLAM3::IMU::Point> samples;
    for (const auto& row : read_csv(mav0 + "/imu0/data.csv")) {
        const double t = std::stoll(row.at(0)) * 1e-9;
        samples.emplace_back(std::stof(row.at(4)), std::stof(row.at(5)), std::stof(row.at(6)),
                             std::stof(row.at(1)), std::stof(row.at(2)), std::stof(row.at(3)), t);
    }
    return samples;
}

void write_tum_line(std::ofstream& out, double t, const Sophus::SE3f& camera_to_world) {
    const Eigen::Vector3f p = camera_to_world.translation();
    const Eigen::Quaternionf q = camera_to_world.unit_quaternion();
    char line[256];
    std::snprintf(line, sizeof(line), "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", t, p.x(), p.y(),
                  p.z(), q.x(), q.y(), q.z(), q.w());
    out << line;
}

// ORB-SLAM3's SaveTrajectoryEuRoC writes body (IMU) poses with ns timestamps for inertial modes;
// this turns that file into camera poses (T_wc = T_wb T_bc) with second timestamps.
int convert_body_to_camera(const std::string& euroc_path, const std::string& tum_path,
                           const Sophus::SE3f& camera_in_body) {
    std::ifstream in(euroc_path);
    std::ofstream out(tum_path);
    int count = 0;
    double t_ns, x, y, z, qx, qy, qz, qw;
    while (in >> t_ns >> x >> y >> z >> qx >> qy >> qz >> qw) {
        const Sophus::SE3f world_from_body(
            Eigen::Quaternionf(float(qw), float(qx), float(qy), float(qz)).normalized(),
            Eigen::Vector3f(float(x), float(y), float(z)));
        write_tum_line(out, t_ns * 1e-9, world_from_body * camera_in_body);
        count++;
    }
    return count;
}

// IMU.T_b_c1 from the settings: the camera's pose in the body (IMU) frame.
Sophus::SE3f read_camera_in_body(const std::string& settings_path) {
    cv::FileStorage fs(settings_path, cv::FileStorage::READ);
    cv::Mat m;
    fs["IMU.T_b_c1"] >> m;
    if (m.rows != 4 || m.cols != 4) throw std::runtime_error("No IMU.T_b_c1 in " + settings_path);
    m.convertTo(m, CV_32F);
    Eigen::Matrix3f r;
    Eigen::Vector3f t;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) r(i, j) = m.at<float>(i, j);
        t(i) = m.at<float>(i, 3);
    }
    return Sophus::SE3f(Eigen::Quaternionf(r).normalized(), t);
}

double percentile(std::vector<double> values, double p) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    return values[std::min(values.size() - 1, size_t(p * (values.size() - 1) + 0.5))];
}

std::string final_path_for(const std::string& out_path) {
    const size_t dot = out_path.rfind('.');
    const size_t slash = out_path.rfind('/');
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) {
        return out_path + "_final";
    }
    return out_path.substr(0, dot) + "_final" + out_path.substr(dot);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 5) {
        std::cerr << "Usage: " << argv[0]
                  << " <vocabulary> <settings.yaml> <euroc_sequence_dir> <out_tum.txt>\n";
        return 1;
    }
    const std::string vocabulary = argv[1], settings = argv[2], out_path = argv[4];
    const std::string mav0 = std::string(argv[3]) + "/mav0";

    std::vector<CameraFrame> frames;
    std::vector<ORB_SLAM3::IMU::Point> imu;
    Sophus::SE3f camera_in_body;
    try {
        frames = load_frames(mav0);
        imu = load_imu(mav0);
        camera_in_body = read_camera_in_body(settings);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
    if (frames.empty() || imu.empty()) {
        std::cerr << "No frames or no IMU samples under " << mav0 << "\n";
        return 1;
    }
    std::ofstream out(out_path);
    if (!out) {
        std::cerr << "Can't write " << out_path << "\n";
        return 1;
    }
    out << "# t tx ty tz qx qy qz qw (camera-to-world, online: frames tracked OK after IMU init)\n";

    const auto load_start = std::chrono::steady_clock::now();
    ORB_SLAM3::System slam(vocabulary, settings, ORB_SLAM3::System::IMU_MONOCULAR, false);
    const double load_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - load_start).count();
    const float image_scale = slam.GetImageScale();

    // The first sample considered is the last one at or before the first frame.
    size_t next_imu = 0;
    while (next_imu < imu.size() && imu[next_imu].t <= frames[0].t) next_imu++;
    if (next_imu > 0) next_imu--;

    std::vector<double> track_ms;
    int tracked_ok = 0, written = 0, lost = 0;
    double first_ok_t = -1.0, first_written_t = -1.0;
    std::vector<ORB_SLAM3::IMU::Point> batch;
    // Frame i is due at run_start + (t_i - t_0); a frame that is late goes in straight away.
    const auto run_start = std::chrono::steady_clock::now();
    for (size_t i = 0; i < frames.size(); i++) {
        std::this_thread::sleep_until(
            run_start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(frames[i].t - frames[0].t)));
        cv::Mat image = cv::imread(frames[i].path, cv::IMREAD_UNCHANGED);
        if (image.empty()) {
            std::cerr << "Can't read " << frames[i].path << "\n";
            return 1;
        }
        if (image_scale != 1.0f) {
            cv::resize(image, image,
                       cv::Size(int(image.cols * image_scale), int(image.rows * image_scale)));
        }
        const double t = frames[i].t;
        batch.clear();
        if (i > 0) {
            while (next_imu < imu.size() && imu[next_imu].t <= t) batch.push_back(imu[next_imu++]);
        }

        const auto track_start = std::chrono::steady_clock::now();
        const Sophus::SE3f world_to_camera = slam.TrackMonocular(image, t, batch);
        const auto track_end = std::chrono::steady_clock::now();
        track_ms.push_back(std::chrono::duration<double, std::milli>(track_end - track_start).count());

        const int state = slam.GetTrackingState();
        if (state == ORB_SLAM3::Tracking::OK) {
            tracked_ok++;
            if (first_ok_t < 0) first_ok_t = t;
            // GetTimeFromIMUInit is 0 until the current map's IMU is initialised.
            if (slam.GetTimeFromIMUInit() > 0.0) {
                if (first_written_t < 0) first_written_t = t;
                write_tum_line(out, t, world_to_camera.inverse());
                written++;
            }
        } else if (state == ORB_SLAM3::Tracking::RECENTLY_LOST ||
                   state == ORB_SLAM3::Tracking::LOST) {
            lost++;
        }
    }
    out.close();

    slam.Shutdown();
    const std::string final_path = final_path_for(out_path);
    const std::string body_path = final_path + ".body_euroc";
    slam.SaveTrajectoryEuRoC(body_path);
    const int final_count = convert_body_to_camera(body_path, final_path, camera_in_body);
    std::remove(body_path.c_str());

    double mean_ms = 0.0;
    for (double ms : track_ms) mean_ms += ms;
    mean_ms /= track_ms.size();
    const double t0 = frames.front().t;
    std::printf("\nFrames                 %zu (%.1f s)\n", frames.size(), frames.back().t - t0);
    std::printf("Vocabulary + setup     %.2f s\n", load_s);
    std::printf("Tracked OK             %d frames; %d lost or recently lost\n", tracked_ok, lost);
    std::printf("First frame tracked    %.2f s after the first frame\n",
                first_ok_t < 0 ? -1.0 : first_ok_t - t0);
    std::printf("IMU initialised by     %.2f s after the first frame\n",
                first_written_t < 0 ? -1.0 : first_written_t - t0);
    std::printf("Tracking time / frame  mean %.1f ms, median %.1f, p95 %.1f, max %.1f\n", mean_ms,
                percentile(track_ms, 0.5), percentile(track_ms, 0.95),
                percentile(track_ms, 1.0));
    std::printf("Wrote %d online poses to %s\n", written, out_path.c_str());
    std::printf("Wrote %d final poses to %s\n", final_count, final_path.c_str());
    return 0;
}
