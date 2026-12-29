#pragma once
//
// Xunjing stereo-inertial research pipeline -- synthetic closed-loop replay
// engine and report/metrics helpers.
//
// This is an ALGORITHM SIMULATION validator, not a camera/EuRoC replay:
//   * Scene: an axis-aligned room (6 walls: floor/ceiling/4 side walls) plus
//     six shelf boxes, ray-cast from the true camera poses into an 80x60
//     synthetic stereo disparity image (depth -> disparity + Gaussian disparity
//     noise + invalid pixels + salt noise + coherent 5x5 outlier patches).
//   * Trajectory: smooth analytic ellipse loop with vertical bob, pitch and
//     roll oscillation; body angular velocity and linear acceleration are
//     obtained by high-order central differences of the analytic pose.
//   * IMU: 200 Hz specific force + gyro = true kinematics + constant true bias
//     + white Gaussian noise (densities per types.hpp conventions).
//   * Depth: 20 Hz synthetic disparity -> vision::DepthFrontend (range/border/
//     speckle/voxel) -> camera-frame cloud -> fusion::IESKF update on an
//     ikd-Tree map -> posterior pose used to grow the map (voxel occupancy).
//
// The core replay produces two runs from the same IMU/depth stream and the same
// perturbed initial nominal state:
//   (a) open loop: pure IMU midpoint propagation from the same initial state;
//   (b) closed loop: IESKF prediction + point-to-plane updates.
// build/report tooling additionally runs stress variants of the closed loop:
//   * noise stress: same 6 s sequence but disparity noise 0.05 px (SGBM-like,
//     ~6x the controlled default): documents a NO-GO (updates all "succeed"
//     but the pose drifts because single-view local PCA normals are biased);
//   * long loop: controlled noise, 12 s (one full ellipse loop): documents
//     accumulated drift without loop closure.
//
// Defaults (defaultSyntheticConfig) are the CONTROLLED HIGH-SNR short-sequence
// validation setting: 6 s, disparity noise sigma = 0.01 px (about 1.4 cm depth
// std at 3 m), 5 % coherent outlier patches, 1 % salt noise, 2 % invalid pixels.
// This is optimistic stereo depth, not SGBM/EuRoC accuracy; the 0.05 px stress
// run shows what happens at a more realistic noise level.
//
// Ground truth usage (important!)
// ------------------------------
//   * GT is used to generate the depth measurements (ray casting) and the IMU
//     truth signal, and to evaluate errors.  That is unavoidable in a
//     simulator.
//   * GT is NOT used to decide correspondences, inlier gating, weights,
//     update acceptance, covariance, or map growth.
//   * With cfg.gt_seeded_map == true (the primary run) the first depth frame
//     is inserted into the ikd-Tree at its GT camera pose; this anchors the map
//     frame to the simulator world frame.  This is the ONE place GT enters the
//     estimator-side state/map (documented as "GT-seeded first-frame map", i.e.
//     not a fully GT-free SLAM initialisation).  All later map insertion uses
//     the posterior estimator pose.
//   * With cfg.gt_seeded_map == false (self-seeded ablation) the first frame
//     is inserted at the initial nominal pose instead: no GT is used anywhere
//     in initialisation or updates.  The map is then in the (erroneous) initial
//     nominal frame; raw GT errors keep the initial offset, so gauge-aligned
//     metrics (SE(3) alignment using the initial nominal pose) are also
//     reported.  This mode is the "pure SLAM" ablation.
//
// Trajectory CSV: one row per IMU sample (t = 0..duration), with GT, open-loop
// and closed-loop positions, errors, closed-loop velocity/bias estimates.
// Metrics JSON: both runs, all counters and RMSE/terminal values.
// Report MD: human-readable summary with the honest limitations.
//

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <vector>

#include "xunjing/slam/fusion/ieskf.hpp"
#include "xunjing/slam/map/ikd_tree.hpp"
#include "xunjing/slam/types.hpp"
#include "xunjing/slam/vision/depth_frontend.hpp"

namespace xunjing::slam::pipeline {

struct SceneBox {
  Vec3 min = Vec3::Zero();
  Vec3 max = Vec3::Zero();
};

struct SyntheticConfig {
  std::uint64_t seed = 20261227;
  double duration = 6.0;    // s (default: half ellipse loop)
  double imu_rate = 200.0;  // Hz
  double depth_rate = 20.0; // Hz

  // World is Z-up and gravity is (0, 0, -9.80665); the IMU body frame is
  // FLU-like (x forward, y left, z up) and the camera optical frame is
  // OpenCV-style (x right, y down, z forward).
  Vec3 room_min = Vec3(-4.0, -3.0, 0.0);
  Vec3 room_max = Vec3(4.0, 3.0, 3.0);
  std::vector<SceneBox> shelves;

  // Smooth analytic ellipse trajectory (world frame).
  double ellipse_period = 12.0;  // s for one full loop
  double ellipse_rx = 1.55;
  double ellipse_ry = 1.20;
  double ellipse_radial_mod = 0.08;
  double ellipse_radial_phase = 0.4;
  double height = 1.25;
  double height_amp = 0.11;
  double height_period = 5.0;
  double pitch_bias = -0.06;
  double pitch_amp = 0.09;
  double pitch_period = 6.0;
  double roll_amp = 0.05;
  double roll_period = 4.5;

  // Camera / depth front-end (config.frontend.camera is the one true camera).
  vision::DepthFrontendConfig frontend;

  // Disparity corruption model (per frame).
  double disparity_noise_px = 0.01;   // Gaussian std on disparity [px] (controlled high-SNR default)
  double outlier_patch_fraction = 0.05;  // fraction of pixels covered by coherent wrong-depth patches
  int outlier_patch_size = 5;           // square patch side [px]
  double salt_noise_fraction = 0.01;    // isolated random wrong disparity pixels
  double invalid_fraction = 0.02;       // random invalid pixels
  double outlier_depth_scale_min = 0.55;
  double outlier_depth_scale_max = 1.80;

  // IMU truth: constant biases + white noise (per-sample std = density / sqrt(dt)).
  Vec3 true_bg = Vec3(0.004, -0.003, 0.0025);
  Vec3 true_ba = Vec3(0.025, -0.020, 0.018);
  double true_gyro_noise_density = 0.0020;
  double true_accel_noise_density = 0.025;

  // Initial nominal state = true initial state (+) these deterministic errors.
  // (nominal biases start at init_bg_nominal / init_ba_nominal, default zero.)
  Vec3 init_pos_error = Vec3(0.12, -0.09, 0.06);
  Vec3 init_rot_error = Vec3(0.020, -0.015, 0.035);
  Vec3 init_vel_error = Vec3(0.10, -0.06, 0.05);
  Vec3 init_bg_nominal = Vec3::Zero();
  Vec3 init_ba_nominal = Vec3::Zero();

  // Estimator: IMU noise, extrinsics, initial covariance, association/plane
  // gates and robust parameters.  start from defaultSyntheticConfig().
  fusion::IESKFConfig estimator;

  // Map growth.
  bool gt_seeded_map = true;     // see file header: first frame at GT pose if true
  double map_voxel_size = 0.06;  // occupancy voxel for map insertion (m)
  int map_insert_every = 1;      // insert every N depth frames after the anchor frame
  int min_map_insert_interval = 1;
};

struct TrajectoryRow {
  double t = 0.0;
  Vec3 p_gt = Vec3::Zero();
  Vec3 v_gt = Vec3::Zero();
  Mat3 R_gt = Mat3::Identity();
  Vec3 p_open = Vec3::Zero();
  Vec3 p_closed = Vec3::Zero();
  Vec3 v_closed = Vec3::Zero();
  Vec3 bg_closed = Vec3::Zero();
  Vec3 ba_closed = Vec3::Zero();
  bool depth_frame = false;
  bool update_attempted = false;
  bool update_success = false;
  int update_candidates = 0;
  int update_associated = 0;
  int update_inliers = 0;
  double update_iterations = 0.0;
  double open_pos_err = 0.0;
  double closed_pos_err = 0.0;
  double open_rot_err_deg = 0.0;
  double closed_rot_err_deg = 0.0;
  // Gauge-aligned errors (equal to raw errors when gt_seeded_map == true).
  double aligned_open_pos_err = 0.0;
  double aligned_closed_pos_err = 0.0;
  double aligned_open_rot_err_deg = 0.0;
  double aligned_closed_rot_err_deg = 0.0;
  double map_points_after = 0.0;
};

struct RunMetrics {
  bool gt_seeded_map = true;
  std::uint64_t seed = 0;
  double duration = 0.0;
  double imu_rate = 0.0;
  double depth_rate = 0.0;
  int imu_samples = 0;
  int depth_frames = 0;
  double runtime_sec = 0.0;

  // Initial nominal error (same for open and closed).
  double initial_pos_err_m = 0.0;
  double initial_rot_err_deg = 0.0;
  double initial_vel_err_mps = 0.0;
  double initial_bg_err = 0.0;
  double initial_ba_err = 0.0;

  // Raw errors against simulator GT.
  double open_rmse_pos_m = 0.0;
  double closed_rmse_pos_m = 0.0;
  double open_rmse_pos_after_1s_m = 0.0;
  double closed_rmse_pos_after_1s_m = 0.0;
  double open_terminal_pos_err_m = 0.0;
  double closed_terminal_pos_err_m = 0.0;
  double open_max_pos_err_m = 0.0;
  double closed_max_pos_err_m = 0.0;
  double open_rmse_rot_deg = 0.0;
  double closed_rmse_rot_deg = 0.0;
  double open_terminal_rot_err_deg = 0.0;
  double closed_terminal_rot_err_deg = 0.0;
  double open_terminal_vel_err_mps = 0.0;
  double closed_terminal_vel_err_mps = 0.0;
  double closed_terminal_bg_err = 0.0;
  double closed_terminal_ba_err = 0.0;

  // Gauge-aligned errors (SE(3) alignment T_gt(0) * T_nom(0)^{-1} applied to
  // estimates; equals raw errors when gt_seeded_map == true).
  double aligned_open_rmse_pos_m = 0.0;
  double aligned_closed_rmse_pos_m = 0.0;
  double aligned_open_terminal_pos_err_m = 0.0;
  double aligned_closed_terminal_pos_err_m = 0.0;
  double aligned_closed_max_pos_err_m = 0.0;
  double aligned_open_rmse_rot_deg = 0.0;
  double aligned_closed_rmse_rot_deg = 0.0;
  double aligned_closed_terminal_rot_err_deg = 0.0;
  double aligned_closed_time_to_5cm_s = -1.0;
  double aligned_closed_time_to_10cm_s = -1.0;

  // Closed-loop convergence against raw GT.
  double closed_first_update_pos_err_m = 0.0;
  double closed_time_to_10cm_s = -1.0;
  double closed_time_to_5cm_s = -1.0;

  // Update statistics.
  int update_attempts = 0;
  int update_successes = 0;
  int update_failures = 0;
  double update_success_ratio = 0.0;
  int failed_too_few_associated = 0;
  int failed_too_few_inliers = 0;
  int failed_correction_too_large = 0;
  int failed_non_finite = 0;
  // Task-9 robust gating diagnostics (computed at the prior association of
  // every attempted update; default gating disabled => counters stay 0).
  int failed_bias_z = 0;
  int failed_nis = 0;
  std::uint64_t prior_diag_attempts = 0;
  double mean_abs_prior_bias_z = 0.0;
  double mean_prior_nis = 0.0;
  std::uint64_t total_candidates = 0;
  std::uint64_t total_associated = 0;
  std::uint64_t total_inliers = 0;
  std::uint64_t total_iterations = 0;
  double inlier_ratio_of_candidates = 0.0;
  double inlier_ratio_of_associated = 0.0;
  double association_ratio = 0.0;
  double mean_iterations_per_attempt = 0.0;
  double mean_inliers_per_update = 0.0;
  double mean_associated_per_update = 0.0;
  double mean_abs_residual_inlier_m = 0.0;
  double rmse_residual_inlier_m = 0.0;
  double total_update_time_sec = 0.0;
  double mean_update_ms = 0.0;

  // ikd-Tree / map.
  std::uint64_t map_points_first_frame = 0;
  std::uint64_t map_points_final = 0;
  std::uint64_t map_insertions = 0;
  std::uint64_t map_insertion_frames = 0;
  std::uint64_t map_voxels_occupied = 0;
  std::uint64_t tree_rebuilds = 0;
  std::uint64_t tree_rebuilds_balance = 0;
  std::uint64_t tree_rebuilds_deleted = 0;
  std::uint64_t tree_height = 0;
  std::uint64_t tree_stored_nodes = 0;
  bool tree_valid = false;

  // Front-end aggregate counters.
  std::uint64_t frontend_total_pixels = 0;
  std::uint64_t frontend_invalid_disparity = 0;
  std::uint64_t frontend_disparity_out_of_range = 0;
  std::uint64_t frontend_depth_filtered = 0;
  std::uint64_t frontend_border_removed = 0;
  std::uint64_t frontend_speckle_removed = 0;
  std::uint64_t frontend_valid_pixels = 0;
  std::uint64_t frontend_points_before_voxel = 0;
  std::uint64_t frontend_points_after_voxel = 0;
  std::uint64_t outlier_patches_injected = 0;
  double frontend_mean_points_per_frame = 0.0;

  // Evaluation-only diagnostic (GT geometry is used here for reporting, NOT
  // by the estimator): error of local PCA plane normals on the anchor-frame
  // map relative to the true room/shelf face normal; and planarity value.
  int anchor_normal_samples = 0;
  double anchor_normal_mean_err_deg = 0.0;
  double anchor_normal_median_err_deg = 0.0;
  double anchor_normal_p90_err_deg = 0.0;
  double anchor_normal_planarity_median = 0.0;
};

struct RunResult {
  SyntheticConfig config;
  std::vector<TrajectoryRow> trajectory;
  RunMetrics metrics;
};

// Fills shelves, trajectory, camera, estimator noise/extrinsic/plane config
// and map parameters with the validated defaults.
SyntheticConfig defaultSyntheticConfig();

// Runs one simulated sequence (IMU generation, depth ray casting + corruption
// seeded by cfg.seed, open-loop propagation, closed-loop IESKF + map growth)
// and fills trajectory + metrics.
RunResult runSynthetic(const SyntheticConfig& cfg, bool verbose = false);

// One row per IMU sample; header on the first line.  Deterministic formatting.
void writeTrajectoryCsv(const std::string& path,
                        const std::vector<TrajectoryRow>& rows);

// JSON with the primary GT-seeded run, the optional self-seeded ablation and
// the optional noise-stress / long-loop runs (null when not provided).
void writeMetricsJson(const std::string& path, const RunResult& primary,
                      const RunResult* self_seeded,
                      const RunResult* noise_stress = nullptr,
                      const RunResult* long_loop = nullptr);

// Markdown report (Chinese), generated from actual metrics.  If
// test_log_path is non-empty and readable, the report summarises PASS/FAIL
// counts from it.
void writeReportMarkdown(const std::string& path, const RunResult& primary,
                         const RunResult* self_seeded,
                         const std::string& test_log_path,
                         const RunResult* noise_stress = nullptr,
                         const RunResult* long_loop = nullptr);

}  // namespace xunjing::slam::pipeline
