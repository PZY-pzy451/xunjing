// Native evaluation of a stereo_vo trajectory against Isaac P0 ground truth.
// Port of the core metrics from xunjing/slam-research/vio_eval/stereo_vo/scripts/evaluate_vo.py
// (SE3 Umeyama alignment without scale, ATE, terminal error, orientation-anchored rotation,
//  fixed-time RPE, path lengths, collinearity/diverged flags).
//
// GT is used ONLY here for evaluation; the VO itself never reads GT.
#pragma once

#include <string>

namespace xunjing::vo {

struct EvalMetrics {
    bool ok = false;
    std::string error;

    int n_est_poses = 0;
    int n_matched = 0;
    double match_tolerance_s = 0.004;
    double coverage_fraction = 0.0;
    double est_duration_s = 0.0;

    // SE3 Umeyama (no scale), est camera trajectory -> GT camera trajectory.
    double ate_rmse_m = 0.0;
    double ate_mean_m = 0.0;
    double ate_median_m = 0.0;
    double ate_std_m = 0.0;
    double ate_min_m = 0.0;
    double ate_p95_m = 0.0;
    double ate_max_m = 0.0;
    double terminal_error_m = 0.0;

    // Orientation-anchored secondary alignment.
    double ate_rmse_orientation_anchored_m = 0.0;
    double rot_rmse_deg_orientation_anchored = 0.0;
    double rot_max_deg_orientation_anchored = 0.0;

    // Rotation error after position-Umeyama alignment.
    double rot_rmse_deg = 0.0;
    double rot_mean_deg = 0.0;
    double rot_median_deg = 0.0;
    double rot_max_deg = 0.0;

    // Fixed-time RPE.
    int rpe_05_n_pairs = 0;
    double rpe_05_trans_rmse_m = 0.0;
    double rpe_05_rot_rmse_deg = 0.0;
    int rpe_10_n_pairs = 0;
    double rpe_10_trans_rmse_m = 0.0;
    double rpe_10_rot_rmse_deg = 0.0;

    double late_quarter_ate_rmse_m = 0.0;
    double gt_path_length_m = 0.0;
    double est_path_length_m = 0.0;
    double path_collinearity_diagnostic = 0.0;
    bool diverged_flag = false;
};

// Reads a TUM trajectory (t tx ty tz qx qy qz qw) and Isaac gt.csv, transforms GT body
// poses to the camera optical frame using the Isaac P0 extrinsics (R_BS, t_BS; R1=I),
// performs nearest-timestamp matching (tol 4 ms), SE3 Umeyama alignment and computes metrics.
EvalMetrics evaluateIsaacVo(const std::string& trajectory_tum_path, const std::string& gt_csv_path);

}  // namespace xunjing::vo
