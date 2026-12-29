package com.xunjing.slam.calib;

/**
 * JNI facade for xunjing_orb_relrot (task-59: ORB + essential relative-rotation front-end).
 *
 * STATUS (2026-12-29): host-validated ONLY; NOT recommended as v12 primary.  On the 800-frame
 * EuRoC dynamic-capture fixture it chained to ~23 deg rotOA drift and B10 hand-eye failed QC
 * (R_err ~180 deg / split 8-14 deg / CI 44-60 ms).  KLT + relative-rotation averaging
 * (android-build out_klt_124: R_err 0.986 deg / split 0.658 deg) is the recommended v12 primary.
 * This class/source is kept for reference / optional fallback experiments only.
 *
 * Requirements:
 *   - native library "orb_relrot_jni" built from vio_calib/orb_relrot
 *     (orb_relrot.cpp + orb_relrot_jni.cpp; OpenCV core/imgproc/features2d/calib3d/imgcodecs + Eigen3).
 *     No prebuilt .so shipped; compile into libmono_slam JNI or standalone.
 *   - package/class name must stay com.xunjing.slam.calib.OrbRelrotNative unless JNI symbols change.
 *
 * Input : fixtureDir (frames.csv, meta.json, frames/*.jpg; 640x480, meta K/D)
 * Output: writes outDir/trajectory_tum.txt = standard TUM "timestamp_ns 0 0 0 qx qy qz qw"
 *         = rotation-only T_wc (camera->world; t=0; sensor_timestamp_ns; valid frames only),
 *         outDir/orb_relrot_result.json; optional outDir/trajectory_tum_chain.txt with rotavg.
 * Returns the result JSON text (or {"status":"error","error":"..."}); never throws across JNI.
 * Call from a background thread (host 800 frames ~14 s chain / ~37-46 s rotation averaging).
 */
public final class OrbRelrotNative {
    static {
        System.loadLibrary("orb_relrot_jni");
    }

    private OrbRelrotNative() {}

    /** Version string. */
    public static native String nativeVersion();

    /**
     * Run ORB+essential rotation-only trajectory.
     *
     * @param fixtureDir   directory with frames.csv, meta.json, frames/
     * @param outDir       writable output directory (trajectory_tum.txt + orb_relrot_result.json)
     * @param optionsJson  optional JSON, e.g. {"step":1,"nfeatures":800,"ratio":0.75,"use_dist":true,"rotavg":false}
     *                     (or null / "{}" for defaults; rotavg=true uses lags 1,2,4,8 + long_lags 20,40,80,160)
     * @return JSON string (result summary) or {"status":"error","error":"..."}
     */
    public static native String nativeOrbRelativeTrajectory(
            String fixtureDir, String outDir, String optionsJson);
}
