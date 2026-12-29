package com.xunjing.slam;

/**
 * Real-JVM smoke test of the Java -> JNI -> C++ path on the workstation.
 *
 * <p>It uses the SAME {@link NativeBridge} class and the SAME
 * {@code jni_bridge.cpp} source as the APK, but compiles them for the x86_64
 * Linux host so they can be executed here (the shipped APK only contains the
 * arm64-v8a NDK build and was NOT run on a device/emulator). Expected host
 * values therefore differ from the Android arm64 build: abi=host-x86_64,
 * api=0, build=host-jni.</p>
 */
public final class HostJniSmoke {

    private static int passed = 0;
    private static int failed = 0;

    private static void expect(boolean condition, String label) {
        if (condition) {
            passed++;
            System.out.println("PASS  " + label);
        } else {
            failed++;
            System.out.println("FAIL  " + label);
        }
    }

    public static void main(String[] args) {
        final String info = NativeBridge.nativeInfo();
        final int targetApi = NativeBridge.nativeTargetApi();
        final boolean slamCore = NativeBridge.slamCoreAvailable();

        System.out.println("HOST_JNI_NATIVE_INFO=" + info);
        System.out.println("HOST_JNI_TARGET_API=" + targetApi);
        System.out.println("HOST_JNI_SLAM_CORE=" + slamCore);

        expect(info != null && info.startsWith("xunjing_slam 0.1.0 |"), "nativeInfo() reports version 0.1.0");
        expect(info != null && info.contains("abi=host-"), "nativeInfo() reports a host-* ABI (host test build)");
        expect(info != null && info.contains("api=0"), "nativeInfo() reports target API 0 (host test build)");
        expect(info != null && info.contains("cxx=201703"), "nativeInfo() reports C++17 (201703)");
        expect(info != null && info.contains("build=host-jni"), "nativeInfo() reports build=host-jni");
        expect(info != null && info.contains("jni=1"), "nativeInfo() reports JNI bridge v1");
        expect(info != null && info.contains("slamCore=not-integrated"), "nativeInfo() says slamCore is not integrated");
        expect(targetApi == 0, "nativeTargetApi() returns 0 on host");
        expect(!slamCore, "slamCoreAvailable() returns false");

        System.out.println("HOST_JNI_SMOKE_PASSED=" + passed + " FAILED=" + failed);
        if (failed != 0) {
            System.exit(1);
        }
    }
}
