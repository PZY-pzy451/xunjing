// Public, platform-neutral C++17 API for the xunjing_slam native library.
//
// SCOPE (v0.3.0)
// --------------
// libxunjing_slam.so now links the project's pure-C++17 stereo-inertial
// research engine (third_party/slam, copied from
// xunjing/slam-research/stereo-inertial-iekf): synthetic ray-cast stereo
// depth + 200 Hz IMU -> depth front-end -> point-to-plane IESKF on an ikd-Tree.
// v0.3.0 additionally links the self-developed feature stereo VO (stereo_vo)
// with OpenCV 4.10.0 Android SDK for offline replay of Isaac P0 RGB images.
// JNI can run the engine's built-in closed-loop synthetic self-test and return
// real metrics, or run the feature VO on actual image files. Both are OFFLINE
// research pipelines: there is NO
// Android camera/IMU hardware bridge and it is not a complete real-world SLAM
// product. slamCoreAvailable() reports the linked synthetic engine (true) while
// slamHardwareReady() reports the missing hardware pipeline (false).
#pragma once

#include <string>

#ifndef XUNJING_VERSION
// Fallback only; Gradle -> CMake -> -DXUNJING_VERSION is the source of truth.
#define XUNJING_VERSION "0.3.0"
#endif

#ifndef XUNJING_ENGINE_VERSION
// Version of the linked stereo-inertial-iekf research engine.
#define XUNJING_ENGINE_VERSION "0.1.0"
#endif

#ifndef XUNJING_OPENCV_VERSION
// OpenCV Android SDK version linked for the feature stereo VO.
#define XUNJING_OPENCV_VERSION "4.10.0"
#endif

namespace xunjing::slam {

/// Version of the native library; must equal Android versionName (0.3.0).
inline constexpr const char* kVersion = XUNJING_VERSION;

/// Version of the linked C++ SLAM research engine.
inline constexpr const char* kEngineVersion = XUNJING_ENGINE_VERSION;

/// Bump when the JNI bridge contract changes (v3 adds feature VO replay + native VO evaluation).
inline constexpr int kJniVersion = 3;

/// ABI this translation unit was compiled for ("arm64-v8a" on Android arm64).
std::string buildAbi();

/// Build type baked in at compile time: "release", "debug", "host-test", ...
std::string buildType();

/// Android API level compiled against (26 for the arm64-v8a release build);
/// returns 0 in host builds, where __ANDROID_API__ is not defined.
int targetApiLevel() noexcept;

/// True: the synthetic stereo-inertial-iekf engine is linked and callable via
/// runSyntheticSlamSelfTest(). This does NOT mean a real camera/IMU pipeline is ready.
bool slamCoreAvailable() noexcept;

/// False: no Android camera/IMU sensors, real-time streaming or hardware driver
/// bridge exists yet. The engine only runs on its built-in synthetic replay.
bool slamHardwareReady() noexcept;

/// Version string of the linked research engine (0.1.0).
std::string engineVersion();

/// Version of the OpenCV Android SDK linked for the feature VO (4.10.0).
std::string opencvVersion();

/// One-line metadata returned by JNI nativeInfo(), e.g.
/// xunjing_slam 0.3.0 | abi=arm64-v8a | api=26 | cxx=201703 | build=release | jni=3 | slamCore=integrated(synthetic) | engine=stereo-inertial-iekf/0.1.0 | vo=stereo_vo | opencv=4.10.0 | hardware=not-integrated
std::string nativeInfo();

}  // namespace xunjing::slam
