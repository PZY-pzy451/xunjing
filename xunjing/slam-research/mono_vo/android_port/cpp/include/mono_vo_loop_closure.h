// mono_vo_loop_closure.h -- C++17 port of the task-49 offline loop-closure
// pipeline (candidate filtering -> ORB match + PnP-RANSAC/LM verification ->
// cross-segment Sim3 (Umeyama) -> 6-DoF pose graph GN + line search ->
// trajectory correction).  Reads the "MOEV2LOP" v1 loop DB recorded by
// mono_vo_cli --loop-closure 1, a baseline trajectory_tum.txt / frames.csv /
// calib_used.json, and writes a corrected trajectory + JSON summary.
//
// v2.2.0 module (task-53).  Offline/post-processing only: it is NOT called by
// MonoVoEngine::process() and does NOT perform online loop closure.  GT is
// NOT read or used here (evaluation against GT is external).
//
// Dependencies: OpenCV core/calib3d/features2d + Eigen3 (same as mono_vo 2.0+).
#pragma once

#include <map>
#include <string>
#include <vector>

namespace xunjing {
namespace mono_vo {

struct MonoVoLoopClosureOptions {
  bool optimize = true;              // true: Sim3 alignment + pose graph; false: Sim3-only ablation
  // candidate filtering (deployment rules; no GT)
  int same_seg_min_gap = 70;
  double same_seg_path_median_mult = 3.5;
  double same_seg_min_dist_median_mult = 1.5;
  int cross_seg_min_gap = 8;
  double motion_median_mult = 2.0;
  int min_mapped_kps = 25;
  // ORB matching + PnP verification
  double knn_ratio = 0.75;
  int min_corr_ratio = 20;           // if ratio-test matches < this -> crossCheck fallback
  int min_corr = 18;                 // minimum correspondences for PnP
  int ransac_iterations = 400;
  double ransac_reproj_px = 4.0;
  double ransac_confidence = 0.999;
  int min_inliers = 18;
  double min_inlier_ratio = 0.35;
  double max_inlier_rms_px = 2.5;
  // segment Sim3 alignment
  double sim3_rot_cluster_deg = 8.0;
  double sim3_resid_spread_frac = 0.35;
  double sim3_resid_min = 0.15;
  int sim3_min_pairs = 3;
  // pose graph
  int odom_max_gap_frames = 36;
  double huber_delta = 0.25;
  double loop_weight_cap = 2.0;
  double loop_weight_inliers_div = 30.0;
  double gn_damping = 1e-2;
  int gn_max_iterations = 18;
  double gn_eps = 1e-6;
  bool verbose = false;
};

struct MonoVoLoopClosureLoop {
  int old_frame = -1;
  int new_frame = -1;
  int old_seg = -1;
  int new_seg = -1;
  bool cross_seg = false;
  int matches = 0;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double rms_px = 0.0;
};

struct MonoVoLoopClosureResult {
  bool ok = false;
  std::string error;
  int loop_db_kfs = 0;
  int tracked_kfs = 0;
  int candidate_pairs = 0;
  int verified_pairs = 0;
  int accepted_loops = 0;
  bool optimized = false;
  std::vector<MonoVoLoopClosureLoop> loops;
  std::map<int, double> segment_scale_to_ref0;   // seg -> scale (ref seg 0 = 1)
  int graph_nodes = 0;
  int odom_edges = 0;
  int loop_edges = 0;
  double graph_cost_before = 0.0;
  double graph_cost_after = 0.0;
  double runtime_ms = 0.0;
  std::string output_tum;         // corrected trajectory path
  std::string output_json;        // summary JSON path
};

/// Run the full offline loop-closure pipeline on files.
///   loop_db_path   : "MOEV2LOP" v1 loop_db.bin (from mono_vo_cli --loop-closure 1)
///   frames_csv_path: baseline frames.csv (frame,t,state,pose_valid,segment_id,...)
///   traj_tum_path  : baseline trajectory_tum.txt (TUM; same pose-valid rows/order)
///   calib_json_path: baseline calib_used.json (uses geometry_K)
///   out_dir        : created if missing; writes trajectory_tum.txt, frames.csv,
///                    calib_used.json, loopclosure_cpp.json
/// Returns true on success; on failure sets result->ok=false, result->error and
/// *error (if given).  Does not throw for I/O errors (OpenCV exceptions caught).
bool monoVoRunLoopClosureFiles(const std::string& loop_db_path,
                               const std::string& frames_csv_path,
                               const std::string& traj_tum_path,
                               const std::string& calib_json_path,
                               const std::string& out_dir,
                               const MonoVoLoopClosureOptions& options,
                               MonoVoLoopClosureResult* result = nullptr,
                               std::string* error = nullptr);

const char* monoVoLoopClosureVersion();

}  // namespace mono_vo
}  // namespace xunjing
