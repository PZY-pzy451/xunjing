// orb_relrot.hpp -- task-59: ORB + essential-matrix relative-rotation frontend (C++17/OpenCV).
//
// Produces a ROTATION-ONLY camera trajectory from a dynamic-capture frames directory:
//   frames.csv (frame order + sensor_timestamp_ns) + meta.json (camera K/D) + frames/*.jpg
//   -> per-frame ORB -> ratio-test matches -> findEssentialMat(RANSAC) + recoverPose
//   -> relative rotation R_rel (camera j <- camera i) -> chained R_wc (t = 0)
//   -> standard TUM: timestamp_ns 0 0 0 qx qy qz qw  (T_wc; only rotation used by B10).
//
// No global map / no BA / no translation: this is a lightweight rotation front-end intended
// for on-device hand-eye R/td (B10 only consumes rotation + timestamps).  OpenCV features2d +
// calib3d only (+ OpenCV core/imgcodecs for image loading).  Host CLI: orb_relrot_cli.
// Android: orb_relrot_jni.cpp + OrbRelrotNative.java (package com.xunjing.slam.calib).
#pragma once

#include <string>
#include <vector>

namespace xunjing {
namespace orb_relrot {

struct Options {
  // files (empty => derived from fixture_dir)
  std::string fixture_dir;
  std::string frames_csv;
  std::string meta_json;
  std::string frames_dir;      // image base dir; default = fixture_dir (filename column is frames/frame_xxx.jpg)
  // ORB
  int nfeatures = 800;
  double scale_factor = 1.2;
  int nlevels = 8;
  int edge_threshold = 31;
  int patch_size = 31;
  int fast_threshold = 20;
  int max_frames = 0;          // 0 = all frames
  // matching / geometry
  double match_ratio = 0.75;
  int max_hamming = 64;
  int min_corr = 20;
  int min_inliers = 25;
  double min_inlier_ratio = 0.30;
  int min_cheirality_inliers = 3;  // recoverPose positive-depth inliers; low for near-pure rotation, R is still valid if E-inliers are high
  int ransac_method = 0;       // 0 = RANSAC, 1 = LMEDS
  double ransac_prob = 0.999;
  double ransac_thresh_px = 1.0;
  bool use_dist = true;        // undistort ORB points with meta D before essential
  double max_rel_angle_deg = 45.0;  // sanity reject implausible relative rotations
  // chaining
  int step = 1;                // direct essential pair spacing in frames (1=adjacent,2=0.1s,4=0.2s)
  bool emit_all = true;        // emit every frame (keyframe rotations filled by SLERP) vs keyframes only
  bool bridge_failed = true;   // if (a,b) fails, try direct (a,next keyframe); else adjacent fallback
  // global rotation averaging over multi-lag essential constraints (reduces chain drift)
  bool rotavg = false;
  std::string lags = "1,2,4,8";   // frame spacings of direct essential constraints (e.g. 0.05/0.1/0.2/0.4 s)
  std::string long_lags = "20,40,80,160"; // long-range essential constraints (1/2/4/8 s); stride = lag/4; "" disables
  double rotavg_huber_deg = 0.5;
  int rotavg_iters = 12;
  double rotavg_damping = 1e-3;
  bool verbose = false;
};

struct Transition {
  int a = -1;
  int b = -1;
  int matches = 0;
  int inliers = 0;            // findEssentialMat inliers (E support) -- primary acceptance gate
  int cheirality_inliers = 0; // recoverPose positive-depth inliers (small for near-pure rotation)
  double ratio = 0.0;
  double angle_deg = 0.0;
  bool ok = false;
  std::string how = "direct";  // direct | bridge | adjacent_fallback | held
};

struct Result {
  bool ok = false;
  std::string error;
  int n_frames = 0;
  int n_poses = 0;
  int n_keyframes = 0;
  int n_ok = 0;
  int n_bridge = 0;
  int n_adjacent_fallback = 0;
  int n_held = 0;
  int n_missing_images = 0;
  int n_slerp_fill = 0;
  double elapsed_ms = 0.0;
  double orb_ms = 0.0;
  double match_ms = 0.0;
  double rotavg_ms = 0.0;
  bool rotavg_used = false;
  int n_rotavg_constraints = 0;
  int n_rotavg_long_constraints = 0;
  double rotavg_cost_before = 0.0;
  double rotavg_cost_after = 0.0;
  int rotavg_iterations = 0;
  std::string output_tum;
  std::string output_tum_chain;
  std::string output_json;
  std::vector<Transition> transitions;
};

/// Run on a fixture directory: <fixture>/frames.csv, <fixture>/meta.json, <fixture>/frames/*.jpg.
/// Writes <out_dir>/trajectory_tum.txt and <out_dir>/orb_relrot_result.json.
bool run(const Options& opt, const std::string& out_dir, Result* res = nullptr, std::string* error = nullptr);

const char* version();

}  // namespace orb_relrot
}  // namespace xunjing
