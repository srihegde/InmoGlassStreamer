// JNI bridge between com.example.reconstruction.fusion.NativeFusion and the portable fusion core.
// The Kotlin side owns the lifetime: nativeCreate returns a TsdfVolume* as a jlong, and every call
// after nativeDestroy is stopped there, so this file only guards against a null handle.

#include <jni.h>

#include <android/log.h>

#include <algorithm>
#include <climits>
#include <cstdint>
#include <exception>
#include <new>
#include <string>
#include <vector>

#include "recon/depth_filter.h"
#include "recon/tsdf_volume.h"
#include "recon/types.h"

namespace {

constexpr const char* kTag = "recon";
constexpr const char* kBlockPointsClass = "com/example/reconstruction/fusion/BlockPoints";
constexpr const char* kIntegrateOutcomeClass = "com/example/reconstruction/fusion/IntegrateOutcome";

static_assert(sizeof(jlong) == sizeof(int64_t), "the key arrays are copied as raw bytes");

void throw_java(JNIEnv* env, const char* class_name, const char* message) {
    jclass cls = env->FindClass(class_name);
    if (cls != nullptr) {
        env->ThrowNew(cls, message);
        env->DeleteLocalRef(cls);
    }
}

// Throws what a native exception means in Java. Never call this while holding a critical array.
void throw_java_from(JNIEnv* env, const std::exception_ptr& error) {
    try {
        std::rethrow_exception(error);
    } catch (const std::bad_alloc&) {
        __android_log_print(ANDROID_LOG_ERROR, kTag, "out of memory");
        throw_java(env, "java/lang/OutOfMemoryError", "native allocation failed");
    } catch (const std::exception& e) {
        __android_log_print(ANDROID_LOG_ERROR, kTag, "native exception: %s", e.what());
        throw_java(env, "java/lang/RuntimeException", e.what());
    } catch (...) {
        __android_log_print(ANDROID_LOG_ERROR, kTag, "unknown native exception");
        throw_java(env, "java/lang/RuntimeException", "unknown native error");
    }
}

recon::TsdfVolume* volume_of(JNIEnv* env, jlong handle) {
    if (handle == 0) {
        throw_java(env, "java/lang/IllegalStateException", "NativeFusion is closed");
        return nullptr;
    }
    return reinterpret_cast<recon::TsdfVolume*>(handle);
}

// True if the array holds at least `needed` elements; otherwise throws IllegalArgumentException.
bool has_length(JNIEnv* env, jarray array, jlong needed, const char* what) {
    if (array != nullptr && env->GetArrayLength(array) >= needed) return true;
    std::string message = std::string(what) + " is shorter than " + std::to_string(needed);
    throw_java(env, "java/lang/IllegalArgumentException", message.c_str());
    return false;
}

jfloatArray new_float_array(JNIEnv* env, const std::vector<float>& values) {
    jfloatArray array = env->NewFloatArray(static_cast<jsize>(values.size()));
    if (array != nullptr && !values.empty()) {
        env->SetFloatArrayRegion(array, 0, static_cast<jsize>(values.size()), values.data());
    }
    return array;
}

// A long[] of the keys, or null with an exception pending.
jlongArray new_long_array(JNIEnv* env, const std::vector<int64_t>& keys) {
    jlongArray array = env->NewLongArray(static_cast<jsize>(keys.size()));
    if (array != nullptr && !keys.empty()) {
        env->SetLongArrayRegion(array, 0, static_cast<jsize>(keys.size()),
                                reinterpret_cast<const jlong*>(keys.data()));
    }
    return array;
}

// A BlockPoints(key, positions, normals, colors) object, or null with an exception pending.
jobject new_block_points(JNIEnv* env, jclass cls, jmethodID constructor, const recon::BlockPoints& block) {
    jfloatArray xyz = new_float_array(env, block.xyz);
    jfloatArray normals = xyz != nullptr ? new_float_array(env, block.normals) : nullptr;
    jbyteArray rgb = normals != nullptr ? env->NewByteArray(static_cast<jsize>(block.rgb.size())) : nullptr;
    jobject result = nullptr;
    if (rgb != nullptr) {
        if (!block.rgb.empty()) {
            env->SetByteArrayRegion(rgb, 0, static_cast<jsize>(block.rgb.size()),
                                    reinterpret_cast<const jbyte*>(block.rgb.data()));
        }
        result = env->NewObject(cls, constructor, static_cast<jlong>(block.key), xyz, normals, rgb);
    }
    if (xyz != nullptr) env->DeleteLocalRef(xyz);
    if (normals != nullptr) env->DeleteLocalRef(normals);
    if (rgb != nullptr) env->DeleteLocalRef(rgb);
    return result;
}

}  // namespace

extern "C" {

JNIEXPORT jlong JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeCreate(
    JNIEnv* env, jobject, jfloat voxel_size, jfloat min_depth, jfloat max_depth,
    jlong memory_budget_bytes, jint threads) {
    recon::FusionParams params;
    params.voxel_size = voxel_size;
    params.min_depth = min_depth;
    params.max_depth = max_depth;
    params.memory_budget_bytes = static_cast<size_t>(memory_budget_bytes);
    params.threads = threads;
    try {
        return reinterpret_cast<jlong>(new recon::TsdfVolume(params));
    } catch (...) {
        throw_java_from(env, std::current_exception());
        return 0;
    }
}

JNIEXPORT void JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeDestroy(
    JNIEnv*, jobject, jlong handle) {
    delete reinterpret_cast<recon::TsdfVolume*>(handle);
}

JNIEXPORT void JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeFilterDepth(
    JNIEnv* env, jobject, jfloatArray depth, jint width, jint height, jfloat min_depth,
    jfloat max_depth) {
    if (width <= 0 || height <= 0) {
        throw_java(env, "java/lang/IllegalArgumentException", "width and height must be positive");
        return;
    }
    if (!has_length(env, depth, jlong(width) * height, "depth")) return;

    recon::DepthFilterParams params;
    params.min_depth = min_depth;
    params.max_depth = max_depth;

    // No JNI calls between the Get and the Release; the filtered values are copied back.
    auto* data = static_cast<float*>(env->GetPrimitiveArrayCritical(depth, nullptr));
    if (data == nullptr) return;  // OutOfMemoryError is pending
    std::exception_ptr error;
    try {
        recon::filter_depth(data, width, height, params);
    } catch (...) {
        error = std::current_exception();
    }
    env->ReleasePrimitiveArrayCritical(depth, data, 0);
    if (error) throw_java_from(env, error);
}

JNIEXPORT jobject JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeIntegrate(
    JNIEnv* env, jobject, jlong handle, jfloatArray depth, jbyteArray rgb, jfloat fx, jfloat fy,
    jfloat cx, jfloat cy, jint width, jint height, jfloatArray rotation, jfloatArray translation) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume == nullptr) return nullptr;
    if (width <= 0 || height <= 0) {
        throw_java(env, "java/lang/IllegalArgumentException", "width and height must be positive");
        return nullptr;
    }
    const jlong pixels = jlong(width) * height;
    if (!has_length(env, depth, pixels, "depth") || !has_length(env, rgb, pixels * 3, "rgb") ||
        !has_length(env, rotation, 9, "rotation") || !has_length(env, translation, 3, "translation")) {
        return nullptr;
    }

    const recon::Intrinsics k{fx, fy, cx, cy, width, height};
    recon::Pose pose;
    env->GetFloatArrayRegion(rotation, 0, 9, pose.r);
    env->GetFloatArrayRegion(translation, 0, 3, pose.t);

    // integrate takes long enough (block allocation, a worker pool) that pinning the arrays for it
    // could stall ART's garbage collector, so it works on copies and holds no pin.
    std::vector<float> depth_copy;
    std::vector<uint8_t> rgb_copy;
    recon::IntegrateResult result{};
    std::exception_ptr error;
    try {
        depth_copy.resize(static_cast<size_t>(pixels));
        rgb_copy.resize(static_cast<size_t>(pixels) * 3);
        env->GetFloatArrayRegion(depth, 0, static_cast<jsize>(pixels), depth_copy.data());
        if (env->ExceptionCheck()) return nullptr;
        env->GetByteArrayRegion(rgb, 0, static_cast<jsize>(pixels * 3),
                                reinterpret_cast<jbyte*>(rgb_copy.data()));
        if (env->ExceptionCheck()) return nullptr;
        result = volume->integrate(depth_copy.data(), rgb_copy.data(), k, pose);
    } catch (...) {
        error = std::current_exception();
    }
    if (error) {
        throw_java_from(env, error);
        return nullptr;
    }

    jclass cls = env->FindClass(kIntegrateOutcomeClass);
    if (cls == nullptr) return nullptr;
    jmethodID constructor = env->GetMethodID(cls, "<init>", "(IZ)V");
    jobject outcome = constructor == nullptr
        ? nullptr
        : env->NewObject(cls, constructor, static_cast<jint>(result.blocks_updated),
                         static_cast<jboolean>(result.budget_reached ? JNI_TRUE : JNI_FALSE));
    env->DeleteLocalRef(cls);
    return outcome;
}

JNIEXPORT jlongArray JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeTakeChangedBlocks(
    JNIEnv* env, jobject, jlong handle) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume == nullptr) return nullptr;
    try {
        return new_long_array(env, volume->take_changed_blocks());
    } catch (...) {
        throw_java_from(env, std::current_exception());
        return nullptr;
    }
}

JNIEXPORT jobject JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeExtractBlock(
    JNIEnv* env, jobject, jlong handle, jlong key) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume == nullptr) return nullptr;
    jclass cls = env->FindClass(kBlockPointsClass);
    if (cls == nullptr) return nullptr;
    jobject result = nullptr;
    jmethodID constructor = env->GetMethodID(cls, "<init>", "(J[F[F[B)V");
    if (constructor != nullptr) {
        try {
            result = new_block_points(env, cls, constructor, volume->extract_block(key));
        } catch (...) {
            throw_java_from(env, std::current_exception());
        }
    }
    env->DeleteLocalRef(cls);
    return result;
}

JNIEXPORT jlongArray JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeBlockKeys(
    JNIEnv* env, jobject, jlong handle) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume == nullptr) return nullptr;
    try {
        return new_long_array(env, volume->block_keys());
    } catch (...) {
        throw_java_from(env, std::current_exception());
        return nullptr;
    }
}

JNIEXPORT jint JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeBlockCount(
    JNIEnv* env, jobject, jlong handle) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume == nullptr) return 0;
    return static_cast<jint>(std::min<size_t>(volume->block_count(), INT_MAX));
}

JNIEXPORT void JNICALL Java_com_example_reconstruction_fusion_NativeFusion_nativeClear(
    JNIEnv* env, jobject, jlong handle) {
    recon::TsdfVolume* volume = volume_of(env, handle);
    if (volume != nullptr) volume->clear();
}

}  // extern "C"
