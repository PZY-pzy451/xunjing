package com.xunjing.slam.calib;

/**
 * JNI facade for xunjing_dyn_calib_cpp (on-device camera-IMU hand-eye: R_cam_imu + td + gyro bias + QC).
 *
 * Requirements:
 *   - native library "dyn_calib_jni" built from vio_calib/cpp (C++17 + Eigen header-only; no OpenCV).
 *   - package/class name must stay com.xunjing.slam.calib.DynCalibNative unless JNI symbol names are adapted.
 *
 * Input conventions (see vio_calib/docs/ANDROID_ONDEVICE_CALIB.md):
 *   cameraTumText : standard TUM text  "timestamp tx ty tz qx qy qz qw"  = T_wc (camera->world), timestamps in
 *                   seconds or integer ns, SAME absolute elapsedRealtime/REALTIME epoch as imu.csv.
 *   imuCsvText    : session imu.csv (long format timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,...) or gyro CSV.
 *   metaJson      : session meta.json text (may be "" / null). Used for timestamp_source & data_origin QC.
 *   optionsJson   : e.g. {"lag_s":0.2,"td_max_ms":30,"td_step_ms":1,"tum_layout":"tum","tum_time_origin":"abs"}
 *                   or null / "{}" for defaults. If the TUM timestamps are relative to the first pose:
 *                   {"tum_time_origin":"rel","traj_start_ns":<first camera SENSOR_TIMESTAMP ns>}.
 *
 * All methods return a UTF-8 JSON string (never throw across JNI). Parse with org.json / Gson / kotlinx.serialization.
 * Key result fields: status ("ok" | "qc_failed_no_calibration" | "camera_traj_missing" | "input_error"),
 *   qc.{overall,ready_for_R_td,fails,warns,checks}, handeye.{R_cam_imu[3][3], R_cam_imu_euler_xyz_deg,
 *   td_est_ms, gyro_bias_est_rad_s, residuals_deg, split_half, n_pairs}, fail_reasons[], translation=null.
 * R_cam_imu = R_CI (cam <- imu). td convention: t_imu = t_cam_stamp + td. t_cam_imu is NOT estimated.
 * Call from a background thread; typical runtime for 60-90 s capture is tens of ms (host measured).
 */
public final class DynCalibNative {
    static {
        System.loadLibrary("dyn_calib_jni");
    }

    private DynCalibNative() {}

    public static native String nativeVersion();

    /** Primary API: inline texts. Returns result JSON. traj may be "" for QC-only. */
    public static native String nativeCalibrateFromStrings(
            String cameraTumText, String imuCsvText, String metaJson, String optionsJson);

    /** File-path variant. Empty trajPath => QC-only; empty metaPath => no meta QC. */
    public static native String nativeCalibrateFromFiles(
            String trajPath, String imuPath, String metaPath, String optionsJson);

    /** QC-only from imu.csv + meta.json text (no camera trajectory). */
    public static native String nativeQcOnly(String imuCsvText, String metaJson, String optionsJson);

    /** Built-in synthetic numerical self-test (known R_ci/bias); returns "selftest: ... pass=true|false". */
    public static native String nativeSelfTest();
}
