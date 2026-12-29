package com.xunjing.slam;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Real-JVM smoke test of the v0.2.0 Java -&gt; JNI -&gt; C++ SLAM engine path on the
 * workstation (x86_64 Linux harness build; NOT the arm64 APK and NOT an Android
 * device run).
 *
 * <p>It calls {@link NativeBridge#runSyntheticSlamSelfTest()}, which executes the
 * actual stereo-inertial-iekf engine through JNI and returns JSON metrics. The
 * test checks metadata, that the run succeeds, and that the measured metrics are
 * consistent with the research validation (open-loop drift large, closed-loop
 * RMSE small, 120/120 updates succeed, map grows, tree valid). It writes the raw
 * JSON to an optional output path (args[0]) for artifact evidence.</p>
 */
public final class HostSlamJniSmoke {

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

    /** Extract a flat top-level/nested JSON scalar for a key (values in this JSON are flat strings/numbers/bools). */
    private static String field(String json, String key) {
        final Matcher m = Pattern.compile("\"" + Pattern.quote(key) + "\"\\s*:\\s*(\"[^\"]*\"|[^,\\n}]+)")
                .matcher(json);
        if (!m.find()) {
            return null;
        }
        String value = m.group(1).trim();
        if (value.length() >= 2 && value.startsWith("\"") && value.endsWith("\"")) {
            value = value.substring(1, value.length() - 1);
        }
        return value;
    }

    private static double number(String json, String key) {
        final String v = field(json, key);
        return v == null ? Double.NaN : Double.parseDouble(v);
    }

    public static void main(String[] args) throws Exception {
        final long wallStartNs = System.nanoTime();

        final String info = NativeBridge.nativeInfo();
        final int targetApi = NativeBridge.nativeTargetApi();
        final boolean coreAvailable = NativeBridge.slamCoreAvailable();
        final boolean hardwareReady = NativeBridge.slamHardwareReady();

        final String json = NativeBridge.runSyntheticSlamSelfTest();
        final long wallMs = (System.nanoTime() - wallStartNs) / 1_000_000L;

        System.out.println("HOST_JNI_NATIVE_INFO=" + info);
        System.out.println("HOST_JNI_TARGET_API=" + targetApi);
        System.out.println("HOST_JNI_SLAM_CORE_AVAILABLE=" + coreAvailable);
        System.out.println("HOST_JNI_SLAM_HARDWARE_READY=" + hardwareReady);
        System.out.println("HOST_SLAM_SELFTEST_WALL_MS=" + wallMs);
        System.out.println("HOST_SLAM_SELFTEST_JSON_BEGIN");
        System.out.println(json);
        System.out.println("HOST_SLAM_SELFTEST_JSON_END");
        if (args.length > 0 && !args[0].isEmpty()) {
            Files.write(Paths.get(args[0]), json.getBytes(StandardCharsets.UTF_8));
            System.out.println("HOST_SLAM_SELFTEST_JSON_SAVED=" + args[0]);
        }

        // --- metadata / JNI contract ---
        expect(info != null && info.startsWith("xunjing_slam 0.2.0 |"), "nativeInfo() reports version 0.2.0");
        expect(info != null && info.contains("abi=host-"), "nativeInfo() reports a host-* ABI (host test build)");
        expect(info != null && info.contains("api=0"), "nativeInfo() reports api=0 (host test build)");
        expect(info != null && info.contains("cxx=201703"), "nativeInfo() reports C++17 (201703)");
        expect(info != null && info.contains("build=host-jni"), "nativeInfo() reports build=host-jni");
        expect(info != null && info.contains("jni=2"), "nativeInfo() reports JNI bridge v2");
        expect(info != null && info.contains("slamCore=integrated(synthetic)"), "nativeInfo() reports synthetic slam core integrated");
        expect(info != null && info.contains("engine=stereo-inertial-iekf/0.1.0"), "nativeInfo() reports engine stereo-inertial-iekf/0.1.0");
        expect(info != null && info.contains("hardware=not-integrated"), "nativeInfo() reports hardware pipeline not integrated");
        expect(targetApi == 0, "nativeTargetApi() == 0 on host");
        expect(coreAvailable, "slamCoreAvailable() == true (synthetic engine linked)");
        expect(!hardwareReady, "slamHardwareReady() == false (no Android camera/IMU bridge)");

        // --- engine self-test JSON envelope ---
        expect("OK".equals(field(json, "status")), "self-test status == OK");
        expect("xunjing.android.slam_selftest.v1".equals(field(json, "schema")), "self-test schema v1");
        expect("xunjing_stereo_inertial_iekf".equals(field(json, "engine")), "self-test engine == xunjing_stereo_inertial_iekf");
        expect("0.1.0".equals(field(json, "engineVersion")), "self-test engineVersion == 0.1.0");
        expect("true".equals(field(json, "synthetic")), "self-test honestly marks synthetic=true");
        expect("true".equals(field(json, "realSensors")) == false && "false".equals(field(json, "realSensors")), "self-test realSensors=false");
        expect("false".equals(field(json, "opencvLinked")), "self-test opencvLinked=false (mobile build excludes OpenCV)");
        expect("true".equals(field(json, "gtSeededMap")), "self-test config gtSeededMap=true (documented first-frame GT anchor)");
        expect("20261227".equals(field(json, "seed")), "self-test default seed 20261227");

        // --- actual engine work / counters ---
        expect(number(json, "imuSamples") == 1201.0, "metrics imuSamples == 1201");
        expect(number(json, "depthFrames") == 121.0, "metrics depthFrames == 121");
        expect(number(json, "updateAttempts") == 120.0, "metrics updateAttempts == 120");
        expect(number(json, "updateSuccesses") == 120.0, "metrics updateSuccesses == 120");
        expect(number(json, "updateFailures") == 0.0, "metrics updateFailures == 0");
        expect("true".equals(field(json, "treeValid")), "metrics treeValid == true (ikd-Tree validate passed)");

        // --- measured accuracy: closed-loop must improve dramatically over open-loop IMU drift ---
        final double openRmse = number(json, "openRmsePosM");
        final double closedRmse = number(json, "closedRmsePosM");
        final double openTerminal = number(json, "openTerminalPosErrM");
        final double closedTerminal = number(json, "closedTerminalPosErrM");
        final double closedRotRmse = number(json, "closedRmseRotDeg");
        final double inlierRatio = number(json, "inlierRatioOfCandidates");
        final double successRatio = number(json, "updateSuccessRatio");
        final double mapFirst = number(json, "mapPointsFirstFrame");
        final double mapFinal = number(json, "mapPointsFinal");
        final double runtimeSec = number(json, "runtimeSec");
        final double meanUpdateMs = number(json, "meanUpdateMs");

        System.out.println(String.format(
                "HOST_SLAM_METRICS openRmse=%.6f closedRmse=%.6f openTerminal=%.6f closedTerminal=%.6f "
                        + "closedRotRmseDeg=%.6f inlierRatio=%.6f successRatio=%.6f mapFirst=%.0f mapFinal=%.0f "
                        + "runtimeSec=%.3f meanUpdateMs=%.3f wallMs=%d",
                openRmse, closedRmse, openTerminal, closedTerminal, closedRotRmse, inlierRatio, successRatio,
                mapFirst, mapFinal, runtimeSec, meanUpdateMs, wallMs));

        expect(openRmse > 1.0, "open-loop pure IMU RMSE > 1.0 m (actual drift measured)");
        expect(closedRmse > 0.0 && closedRmse < 0.10, "closed-loop IESKF RMSE in (0, 0.10) m");
        expect(closedRmse < openRmse * 0.1, "closed-loop RMSE < 10% of open-loop RMSE");
        expect(openTerminal > 1.0, "open-loop terminal error > 1.0 m");
        expect(closedTerminal < 0.10, "closed-loop terminal error < 0.10 m");
        expect(closedRotRmse < 3.0, "closed-loop rotation RMSE < 3 deg");
        expect(successRatio >= 0.99, "update success ratio >= 0.99");
        expect(inlierRatio > 0.70, "inlier/candidate ratio > 0.70");
        expect(mapFirst >= 1000.0, "first-frame map points >= 1000");
        expect(mapFinal > 10000.0, "final ikd-Tree map points > 10000");
        expect(runtimeSec > 0.5, "engine measured runtimeSec > 0.5 s (real computation, not metadata)");
        expect(wallMs > 500L, "host wall time > 500 ms (engine actually executed)");

        System.out.println("HOST_SLAM_JNI_SMOKE_PASSED=" + passed + " FAILED=" + failed);
        if (failed != 0) {
            System.exit(1);
        }
    }
}
