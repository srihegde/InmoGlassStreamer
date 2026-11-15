// JNI bridge to com.example.reconstruction.tracking.NativeSlam: ORB-SLAM3 (GPL-3.0) in monocular
// (camera only) or monocular-inertial mode. Each frame's result goes back as raw numbers, with the latest
// map merge (patch 0010), and in monocular mode the frame's tracked map points too (patch 0009);
// NativeSlam's SlamResultInterpreter turns them into states and re-anchored poses.
//
// ORB-SLAM3 prints to std::cout and std::cerr, which Android discards; JNI_OnLoad sends both to
// logcat (tag ORB_SLAM3), a line at a time, on the thread that prints. No extra thread is involved.

#include <android/log.h>
#include <jni.h>

#include <exception>
#include <iostream>
#include <memory>
#include <streambuf>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "ImuTypes.h"
#include "System.h"

namespace {

constexpr const char* kLogTag = "ORB_SLAM3";

// Values per IMU reading from NativeSlam: t (s), accel x y z (m/s^2), gyro x y z (rad/s).
constexpr int kImuStride = 7;
// The output layout; SlamFrame.fromNative in SlamResultInterpreter.kt reads it.
constexpr int kOutSize = 46;
constexpr int kOutCameraPose = 9;
constexpr int kOutOriginPose = 16;
constexpr int kOutMerge = 23;
constexpr int kOutMergeIntoOriginPose = 29;
constexpr int kOutMergeFrom = 36;
constexpr int kOutMergeFromOriginPose = 39;

// Each thread builds its own line, since ORB-SLAM3's tracking, local mapping and loop closing
// threads all print. Index 0 is std::cout's, 1 is std::cerr's.
thread_local std::string tPendingLine[2];

// A stream buffer without a buffer of its own: every character comes through here, and each
// complete line (or flush) is written to logcat.
class LogcatStreamBuf : public std::streambuf {
public:
    LogcatStreamBuf(int index, int priority) : index_(index), priority_(priority) {}

protected:
    int_type overflow(int_type ch) override {
        if (traits_type::eq_int_type(ch, traits_type::eof())) return traits_type::not_eof(ch);
        put(traits_type::to_char_type(ch));
        return ch;
    }

    std::streamsize xsputn(const char* s, std::streamsize n) override {
        for (std::streamsize i = 0; i < n; i++) put(s[i]);
        return n;
    }

    int sync() override {
        writeLine();
        return 0;
    }

private:
    void put(char c) {
        if (c == '\n') {
            writeLine();
        } else {
            tPendingLine[index_].push_back(c);
        }
    }

    void writeLine() {
        std::string& line = tPendingLine[index_];
        if (line.empty()) return;
        __android_log_write(priority_, kLogTag, line.c_str());
        line.clear();
    }

    const int index_;
    const int priority_;
};

struct Session {
    std::unique_ptr<ORB_SLAM3::System> system;
    bool inertial = true;
    std::vector<unsigned char> image;
    std::vector<double> imuValues;
    std::vector<ORB_SLAM3::IMU::Point> imu;
};

Session* session(jlong handle) { return reinterpret_cast<Session*>(handle); }

std::string toString(JNIEnv* env, jstring s) {
    const char* chars = env->GetStringUTFChars(s, nullptr);
    std::string out(chars);
    env->ReleaseStringUTFChars(s, chars);
    return out;
}

void throwRuntime(JNIEnv* env, const std::string& message) {
    jclass cls = env->FindClass("java/lang/RuntimeException");
    if (cls != nullptr) env->ThrowNew(cls, message.c_str());
}

// Writes [camera_to_world] as px, py, pz, qw, qx, qy, qz.
void putPose(double* out, const Sophus::SE3f& camera_to_world) {
    const Eigen::Vector3f p = camera_to_world.translation();
    const Eigen::Quaternionf q = camera_to_world.unit_quaternion();
    out[0] = p.x();
    out[1] = p.y();
    out[2] = p.z();
    out[3] = q.w();
    out[4] = q.x();
    out[5] = q.y();
    out[6] = q.z();
}

}  // namespace

extern "C" JNIEXPORT jint JNI_OnLoad(JavaVM*, void*) {
    // Never freed: std::cout and std::cerr may still flush into them while the process exits.
    std::cout.rdbuf(new LogcatStreamBuf(0, ANDROID_LOG_INFO));
    std::cerr.rdbuf(new LogcatStreamBuf(1, ANDROID_LOG_WARN));
    // std::cerr flushes after every insertion (unitbuf), and each flush would end a logcat line, so
    // "a" << x << "b" came out as three lines. Lines now end at a newline or an explicit flush.
    std::cerr.unsetf(std::ios_base::unitbuf);
    return JNI_VERSION_1_6;
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_example_reconstruction_tracking_NativeSlam_nativeCreate(JNIEnv* env, jobject, jstring vocab_path,
                                                                 jstring settings_path, jboolean inertial) {
    try {
        auto s = std::make_unique<Session>();
        s->inertial = inertial;
        const auto sensor = inertial ? ORB_SLAM3::System::IMU_MONOCULAR : ORB_SLAM3::System::MONOCULAR;
        s->system = std::make_unique<ORB_SLAM3::System>(toString(env, vocab_path), toString(env, settings_path),
                                                        sensor, false);
        return reinterpret_cast<jlong>(s.release());
    } catch (const std::exception& e) {
        throwRuntime(env, std::string("ORB-SLAM3 failed to start: ") + e.what());
        return 0;
    }
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_example_reconstruction_tracking_NativeSlam_nativeTrack(JNIEnv* env, jobject, jlong handle, jbyteArray gray,
                                                                jint width, jint height, jdouble t_sec,
                                                                jdoubleArray imu, jint imu_count, jdoubleArray out,
                                                                jboolean want_points) {
    Session* s = session(handle);
    try {
        // TrackMonocular copies the image, so the buffer is reused for the next frame.
        const jsize pixels = width * height;
        s->image.resize(pixels);
        env->GetByteArrayRegion(gray, 0, pixels, reinterpret_cast<jbyte*>(s->image.data()));
        const cv::Mat frame(height, width, CV_8UC1, s->image.data());

        // Monocular mode takes no IMU: TrackMonocular rejects readings for a sensor without one.
        if (!s->inertial) imu_count = 0;
        s->imuValues.resize(size_t(imu_count) * kImuStride);
        if (imu_count > 0) env->GetDoubleArrayRegion(imu, 0, imu_count * kImuStride, s->imuValues.data());
        s->imu.clear();
        for (int i = 0; i < imu_count; i++) {
            const double* m = &s->imuValues[size_t(i) * kImuStride];
            s->imu.emplace_back(float(m[1]), float(m[2]), float(m[3]), float(m[4]), float(m[5]), float(m[6]), m[0]);
        }

        // The returned pose is read after Tracking has let go of the map; the status holds the same
        // frame's pose read under the map's lock together with the first keyframe's, so that one is used.
        s->system->SetRecordTrackedPoints(want_points);
        s->system->TrackMonocular(frame, t_sec, s->imu);
        const int state = s->system->GetTrackingState();
        const ORB_SLAM3::ActiveMapStatus status = s->system->GetActiveMapStatus();

        double o[kOutSize] = {};
        o[0] = state;
        o[1] = status.valid;
        o[2] = status.frameTracked;
        o[3] = double(status.mapId);
        o[4] = status.imuInitialized;
        o[5] = status.inertialBA1Done;
        o[6] = status.inertialBA2Done;
        o[7] = status.hasOriginKF;
        o[8] = double(status.originKFId);
        if (status.valid && status.frameTracked) putPose(o + kOutCameraPose, status.frameTcw.inverse());
        if (status.valid && status.hasOriginKF) putPose(o + kOutOriginPose, status.originKFTcw.inverse());
        o[kOutMerge] = status.mergeCount;
        o[kOutMerge + 1] = status.mergeFinished;
        o[kOutMerge + 2] = double(status.mergeFromId);
        o[kOutMerge + 3] = double(status.mergeIntoId);
        o[kOutMerge + 4] = status.hasMergeIntoOriginKF;
        o[kOutMerge + 5] = double(status.mergeIntoOriginKFId);
        if (status.valid && status.hasMergeIntoOriginKF) {
            putPose(o + kOutMergeIntoOriginPose, status.mergeIntoOriginKFTcw.inverse());
        }
        o[kOutMergeFrom] = status.mergeScale;
        o[kOutMergeFrom + 1] = status.hasMergeFromOriginKF;
        o[kOutMergeFrom + 2] = double(status.mergeFromOriginKFId);
        if (status.valid && status.hasMergeFromOriginKF) {
            putPose(o + kOutMergeFromOriginPose, status.mergeFromOriginKFTcw.inverse());
        }
        env->SetDoubleArrayRegion(out, 0, kOutSize, o);

        if (!want_points || !status.valid || !status.frameTracked) return nullptr;
        // u, v, z for each tracked map point.
        const auto& points = status.trackedPoints;
        std::vector<jfloat> flat(points.size() * 3);
        for (size_t i = 0; i < points.size(); i++) {
            flat[3 * i] = points[i].x();
            flat[3 * i + 1] = points[i].y();
            flat[3 * i + 2] = points[i].z();
        }
        jfloatArray result = env->NewFloatArray(jsize(flat.size()));
        if (result != nullptr) env->SetFloatArrayRegion(result, 0, jsize(flat.size()), flat.data());
        return result;
    } catch (const std::exception& e) {
        throwRuntime(env, std::string("ORB-SLAM3 failed to track: ") + e.what());
        return nullptr;
    }
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_reconstruction_tracking_NativeSlam_nativeReset(JNIEnv*, jobject, jlong handle) {
    // Takes effect at the next frame.
    session(handle)->system->Reset();
}

extern "C" JNIEXPORT void JNICALL
Java_com_example_reconstruction_tracking_NativeSlam_nativeDestroy(JNIEnv*, jobject, jlong handle) {
    // ~System stops and joins ORB-SLAM3's threads and frees its maps and vocabulary.
    delete session(handle);
}
