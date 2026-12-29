package com.xunjing.slam;

/**
 * The single Java -&gt; JNI entry point for libxunjing_slam.so (v0.3.0).
 *
 * <p>JNI symbols are statically registered with the names
 * {@code Java_com_xunjing_slam_NativeBridge_<method>} in
 * {@code app/src/main/cpp/src/jni_bridge.cpp} and
 * {@code app/src/main/cpp/src/slam_bridge.cpp}.</p>
 *
 * <p><b>Scope (v0.3.0):</b> besides the synthetic stereo-inertial-iekf engine
 * below, the library now links the self-developed feature stereo VO
 * ({@code stereo_vo}: Shi-Tomasi + KLT + SGBM-depth landmarks + PnP-RANSAC/LM)
 * with the OpenCV 4.10.0 Android SDK, and can replay actual Isaac P0 RGB image
 * files offline via {@link #runFeatureVoIsaacReplay(String, String, int)}.
 * That is still offline research replay (images are Isaac Sim RTX renders, no
 * IMU/VIO, no live camera), not a production SLAM system.</p>
 *
 * <p><b>Scope (v0.2.0 synthetic engine):</b> the library also links the project's pure-C++17
 * stereo-inertial-iekf research engine (Eigen, no OpenCV). {@link #runSyntheticSlamSelfTest()}
 * executes the engine's built-in 6 s synthetic closed-loop replay (ray-cast stereo
 * depth + 200 Hz synthetic IMU + point-to-plane IESKF + ikd-Tree) and returns real
 * measured metrics as JSON. This is synthetic, offline research validation — NOT
 * a real camera/IMU pipeline and NOT a hardware SLAM run. {@link #slamCoreAvailable()}
 * is true because the synthetic engine is linked; {@link #slamHardwareReady()} is
 * false because the Android sensor/camera bridge is not implemented.</p>
 */
public final class NativeBridge {

    /** Must match the CMake target / OUTPUT_NAME for libxunjing_slam.so. */
    public static final String LIBRARY_NAME = "xunjing_slam";

    static {
        System.loadLibrary(LIBRARY_NAME);
    }

    private NativeBridge() {
    }

    /**
     * Returns one line of native metadata, e.g.
     * {@code xunjing_slam 0.2.0 | abi=arm64-v8a | api=26 | cxx=201703 | build=release | jni=2 | slamCore=integrated(synthetic) | engine=stereo-inertial-iekf/0.1.0 | hardware=not-integrated}.
     */
    public static native String nativeInfo();

    /** Android API level the native library was compiled against (26 for the arm64-v8a build). */
    public static native int nativeTargetApi();

    /** True: the synthetic stereo-inertial-iekf engine is linked and callable via {@link #runSyntheticSlamSelfTest()}. */
    public static native boolean slamCoreAvailable();

    /** False: no Android camera/IMU capture, streaming or hardware driver bridge exists yet. */
    public static native boolean slamHardwareReady();

    /**
     * Runs the linked C++ SLAM engine's built-in synthetic closed-loop self-test
     * (default 6.0 s config: 1201 IMU samples, 121 depth frames, seed 20261227) and
     * returns a JSON string with status, config and measured metrics, e.g.
     * {@code {"schema":"xunjing.android.slam_selftest.v1","status":"OK",...,"metrics":{...}}}.
     *
     * <p>Blocking: takes seconds on the host/device CPU. Call from a background thread.</p>
     */
    public static native String runSyntheticSlamSelfTest();

    /**
     * Runs the self-developed feature stereo VO ({@code stereo_vo}) on an Isaac P0
     * image pair directory and evaluates the resulting camera trajectory against
     * Isaac {@code gt.csv} (SE3 Umeyama alignment, ATE/RPE).
     *
     * @param dataRoot directory containing {@code cam0/}, {@code cam1/}, {@code sim_meta.csv}, {@code gt.csv}
     *                 (normally the app's external files dir + "/isaac")
     * @param outDir   writable directory for {@code trajectory_tum.txt}, {@code frames.csv}, etc.
     * @param maxFrames number of stereo frames to process (100 for the full Isaac P0 smoke set)
     * @return JSON string (schema {@code xunjing.android.feature_vo_replay.v1}); blocking, call on a background thread.
     */
    public static native String runFeatureVoIsaacReplay(String dataRoot, String outDir, int maxFrames);
}
