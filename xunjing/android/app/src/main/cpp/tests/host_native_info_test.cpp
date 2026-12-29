// Host-side unit test for the pure C++17 metadata layer (v0.3.0).
// Compile with any C++17 g++/clang++ (no Android/JNI headers required); the
// wrapper script scripts/host-native-test.sh does this automatically.
// NOTE: this tests metadata/flags only; the real engine run is covered by the
// JNI smoke test (tests/host-jni/HostSlamJniSmoke.java).
#include "xunjing/slam/native_info.h"

#include <iostream>
#include <string>

namespace {

int gPassed = 0;
int gFailed = 0;

void expect(bool condition, const std::string& label) {
    if (condition) {
        ++gPassed;
        std::cout << "PASS  " << label << "\n";
    } else {
        ++gFailed;
        std::cout << "FAIL  " << label << "\n";
    }
}

bool contains(const std::string& haystack, const std::string& needle) {
    return haystack.find(needle) != std::string::npos;
}

}  // namespace

int main() {
    using namespace xunjing::slam;

    const std::string info = nativeInfo();
    std::cout << "nativeInfo() = " << info << "\n";

    expect(!info.empty(), "nativeInfo is non-empty");
    expect(info.rfind("xunjing_slam " + std::string(kVersion) + " |", 0) == 0,
           "nativeInfo starts with 'xunjing_slam <version> |'");
    expect(std::string(kVersion) == "0.3.0", "kVersion is 0.3.0");
    expect(!buildAbi().empty(), "buildAbi is non-empty");
    expect(contains(info, "abi=" + buildAbi()), "nativeInfo reports the compiled ABI");
    expect(contains(info, "api=" + std::to_string(targetApiLevel())),
           "nativeInfo reports the target API level");
    expect(contains(info, "cxx=201703"), "nativeInfo reports C++17 (__cplusplus == 201703)");
    expect(contains(info, "build=" + buildType()), "nativeInfo reports the build type");
    expect(contains(info, "jni=3"), "nativeInfo reports JNI bridge version 3");
    expect(contains(info, "slamCore=integrated(synthetic)"),
           "nativeInfo reports the synthetic SLAM engine is integrated");
    expect(contains(info, "engine=stereo-inertial-iekf/0.1.0"),
           "nativeInfo reports the linked engine name/version");
    expect(contains(info, "vo=stereo_vo"), "nativeInfo reports the linked feature stereo VO");
    expect(contains(info, "opencv=4.10.0"), "nativeInfo reports OpenCV Android SDK 4.10.0");
    expect(opencvVersion() == "4.10.0", "opencvVersion() == 4.10.0");
    expect(contains(info, "hardware=not-integrated"),
           "nativeInfo honestly reports hardware sensor pipeline is not integrated");
    expect(slamCoreAvailable(), "slamCoreAvailable() is true (synthetic engine linked)");
    expect(!slamHardwareReady(), "slamHardwareReady() is false (no camera/IMU bridge)");
    expect(engineVersion() == "0.1.0", "engineVersion() == 0.1.0");
    expect(targetApiLevel() >= 0, "targetApiLevel() is non-negative");

    // Host build (g++ on the workstation): no Android macros, no JNI.
    expect(buildType() == "host-test", "host test builds with XUNJING_BUILD_TYPE=host-test");
    expect(targetApiLevel() == 0, "host build reports target API 0");
    expect(buildAbi().rfind("host-", 0) == 0, "host build reports a host-* ABI marker");

    // If somebody cross-compiles this test for Android arm64, assert the real values.
#if defined(__ANDROID__)
    expect(targetApiLevel() == 26, "Android build targets API 26 (minSdk)");
    expect(buildAbi() == "arm64-v8a", "Android build reports arm64-v8a");
#endif

    std::cout << "HOST_NATIVE_INFO_TESTS_PASSED=" << gPassed
              << " FAILED=" << gFailed << "\n";
    return gFailed == 0 ? 0 : 1;
}
