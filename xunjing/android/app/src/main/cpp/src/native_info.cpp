#include "xunjing/slam/native_info.h"

#include <string>

#ifndef XUNJING_BUILD_TYPE
#define XUNJING_BUILD_TYPE "unknown"
#endif

namespace xunjing::slam {
namespace {

// Compile-time target detection. Never infer the ABI from the CPU at runtime:
// what matters to the APK loader is the ABI this .so was actually built for.
constexpr const char* kBuildAbi =
#if defined(__ANDROID__)
#if defined(__aarch64__)
    "arm64-v8a";
#elif defined(__arm__)
    "armeabi-v7a";
#elif defined(__x86_64__)
    "x86_64";
#elif defined(__i386__)
    "x86";
#else
    "android-unknown";
#endif
#else
#if defined(_M_X64) || defined(__x86_64__)
    "host-x86_64";
#elif defined(_M_ARM64) || defined(__aarch64__)
    "host-arm64";
#elif defined(_M_IX86) || defined(__i386__)
    "host-x86";
#else
    "host-unknown";
#endif
#endif

}  // namespace

std::string buildAbi() {
    return kBuildAbi;
}

std::string buildType() {
    return XUNJING_BUILD_TYPE;
}

int targetApiLevel() noexcept {
#ifdef __ANDROID_API__
    return __ANDROID_API__;
#else
    return 0;
#endif
}

bool slamCoreAvailable() noexcept {
    // v0.2.0: the synthetic stereo-inertial-iekf engine is linked and callable.
    // See slamHardwareReady() for the (still false) real-sensor pipeline status.
    return true;
}

bool slamHardwareReady() noexcept {
    // No Android camera/IMU capture, streaming or hardware driver bridge yet.
    return false;
}

std::string engineVersion() {
    return XUNJING_ENGINE_VERSION;
}

std::string opencvVersion() {
    return XUNJING_OPENCV_VERSION;
}

std::string nativeInfo() {
    // Plain std::string concatenation (no iostream/locale).
    std::string out;
    out.reserve(256);
    out += "xunjing_slam ";
    out += kVersion;
    out += " | abi=";
    out += buildAbi();
    out += " | api=";
    out += std::to_string(targetApiLevel());
    out += " | cxx=";
    out += std::to_string(static_cast<long>(__cplusplus));
    out += " | build=";
    out += buildType();
    out += " | jni=";
    out += std::to_string(kJniVersion);
    out += " | slamCore=";
    out += slamCoreAvailable() ? "integrated(synthetic)" : "not-integrated";
    out += " | engine=stereo-inertial-iekf/";
    out += engineVersion();
    out += " | vo=stereo_vo";
    out += " | opencv=";
    out += opencvVersion();
    out += " | hardware=";
    out += slamHardwareReady() ? "ready" : "not-integrated";
    return out;
}

}  // namespace xunjing::slam
