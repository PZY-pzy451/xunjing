// xunjing_dyn_calib_cpp — on-device camera-IMU hand-eye (R + td + gyro bias + QC) core.
// C++17, Eigen3 (header-only) + standard library only. No OpenCV, no Ceres, no ROS, no Python.
// t_cam_imu is NOT estimated (monocular unknown scale; needs VIO/stereo/metric body).
//
// Conventions (must match docs/ANDROID_ONDEVICE_CALIB.md):
//   Camera trajectory (TUM):  timestamp tx ty tz qx qy qz qw  = T_wc (camera -> world): p_w = R_wc p_c + t_wc.
//                             timestamps in seconds OR integer nanoseconds, absolute elapsedRealtime/REALTIME epoch.
//                             (alternative column layout "tqw": timestamp qx qy qz qw tx ty tz)
//   IMU CSV:                  long format timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy,... (accel m/s^2 incl gravity;
//                             gyro rad/s; raw SensorEvent.values / Android axes) or wide/simple gyro CSV.
//   R_cam_imu = R_CI (cam <- imu):  p_cam = R_CI p_imu ; T_cam_imu = [R_CI | t] (t not estimated).
//   td convention:            t_imu = t_cam_stamp + td   (VINS convention; td_ms positive => camera clock lags IMU).
//   Euler xyz (deg):          R = Rz(z) * Ry(y) * Rx(x) (SciPy "xyz" extrinsic convention).
//   status: "ok" | "qc_failed_no_calibration" | "camera_traj_missing" | "input_error".
#pragma once

#include <string>
#include <vector>
#include <array>
#include <cstdint>

namespace xunjing {
namespace dyncalib {

struct Options {
    double lag_s = 0.2;             // camera rotation pair separation (s)
    double td_max_ms = 30.0;        // td search range [-td_max_ms, +td_max_ms]
    double td_step_ms = 1.0;        // td grid step
    double f_scale_rad = 0.02;      // soft_l1 scale (rad) for robust LM
    double pair_gate_deg = 0.0;     // task-69 B23: pair-level gyro angle gate (deg); 0 = off; keep angle/td signals, only drop bad pairs
    int bootstrap_n = 200;          // pair-bootstrap replicates for td 95% CI (0 disables; warm-started full 7-param refit)
    unsigned long long bootstrap_seed = 20261229ULL; // deterministic seed for reproducible bootstrap CI
    int bootstrap_block_pairs = 1;  // 1 = iid pair bootstrap (default); >1 = circular moving-block bootstrap of consecutive pairs (temporal correlation sensitivity)
    std::string tum_layout = "tum"; // "tum": t tx ty tz qx qy qz qw | "tqw": t qx qy qz qw tx ty tz
    std::string tum_time_origin = "abs"; // "abs" (same epoch as imu.csv) | "rel" (relative to first pose)
    long long traj_start_ns = 0;    // only for tum_time_origin=="rel": absolute elapsedRealtime ns of first pose
};

// Parse a JSON object of options (unknown keys ignored). Returns true if JSON parsed.
bool options_from_json(const std::string& json, Options& opt, std::string* err = nullptr);

struct RunResult {
    bool ok = false;          // pipeline ran (JSON produced; QC may still be fail)
    std::string status;       // "ok" | "qc_failed_no_calibration" | "camera_traj_missing" | "input_error"
    std::string json;         // full result JSON (schema xunjing.dyncallib.result.v1)
    std::string error;        // non-empty on input_error
};

// High-level entry: all inputs as text. traj_tum_text may be empty -> QC-only (status camera_traj_missing).
// imu_csv_text is required. meta_json_text may be empty.
RunResult run_from_strings(const std::string& traj_tum_text,
                           const std::string& imu_csv_text,
                           const std::string& meta_json_text,
                           const Options& opt = Options(),
                           const std::string& traj_source_label = "");

// File wrapper (paths in local filesystem). Empty traj_path -> QC-only. Empty imu_path -> input_error.
RunResult run_from_files(const std::string& traj_path,
                         const std::string& imu_path,
                         const std::string& meta_path,
                         const Options& opt = Options());

// Built-in numerical self-test (synthetic trajectory + gyro with known R_ci/bias/td). Returns true on pass.
bool self_test(std::string* report = nullptr);

std::string version();

} // namespace dyncalib
} // namespace xunjing
