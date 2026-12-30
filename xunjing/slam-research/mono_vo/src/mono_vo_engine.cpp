// mono_vo_engine.cpp -- implementation of the self-developed pure monocular,
// IMU-free feature-reprojection VO engine (task-15).
//
// Dependencies: OpenCV core, imgproc, calib3d, video only.  No file I/O, no
// threads, no Eigen, no IMU, no global mutable state.

#include "mono_vo_engine.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "mono_vo_ikd_index.h"

namespace xunjing {
namespace mono_vo {

namespace {

using Clock = std::chrono::steady_clock;

inline double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

template <typename T>
inline void writeBin(std::ofstream& f, const T& v) {
  f.write(reinterpret_cast<const char*>(&v), sizeof(T));
}
template <typename T>
inline bool readBin(std::ifstream& f, T& v) {
  f.read(reinterpret_cast<char*>(&v), sizeof(T));
  return static_cast<bool>(f);
}

constexpr double kPi = 3.14159265358979323846;

inline bool finite3(const cv::Vec3d& v) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

double medianOf(std::vector<double> v) {
  if (v.empty()) return 0.0;
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}

/// Rigid pose T_wc: p_world = R_wc * p_cam + t_wc (row-major rotation).
struct Pose {
  cv::Matx33d R;  // R_wc
  cv::Vec3d t;    // t_wc
  Pose() : R(cv::Matx33d::eye()), t(0.0, 0.0, 0.0) {}
  Pose(const cv::Matx33d& r, const cv::Vec3d& tt) : R(r), t(tt) {}
};

inline Eigen::Matrix3d eigR(const cv::Matx33d& R) {
  Eigen::Matrix3d E;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) E(r, c) = R(r, c);
  return E;
}
inline Eigen::Vector3d eigV(const cv::Vec3d& v) { return Eigen::Vector3d(v[0], v[1], v[2]); }
inline void setPoseFromEig(Pose& p, const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) p.R(r, c) = R(r, c);
  p.t[0] = t[0];
  p.t[1] = t[1];
  p.t[2] = t[2];
}

/// A live 2D feature track.  Once triangulated it points to landmarks_[landmark].
struct Track {
  int id = -1;              // persistent 2D track id (unique within session)
  int landmark = -1;        // index into landmarks_, or -1 (no 3D yet)
  cv::Point2f anchor_uv;    // undistorted pixel of the anchor observation
  Pose anchor_pose;         // T_wc of the anchor frame
  int anchor_frame = -1;    // frame index of anchor observation
  int born_frame = -1;
  int age_frames = 0;       // frames tracked since birth
};

struct Landmark {
  int id = -1;
  cv::Vec3d pw;
  int observations = 0;
  int created_frame = -1;
  int last_used_frame = -1;
};

struct TriResult {
  bool ok = false;
  cv::Vec3d pw;
  double angle_deg = 0.0;
  double reproj_a = 1e9;
  double reproj_b = 1e9;
};

cv::Matx33d matxFromCv(const cv::Mat& m) {
  cv::Matx33d out;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) out(r, c) = m.at<double>(r, c);
  return out;
}

cv::Mat cvFromRodrigues(const cv::Matx33d& R) {
  cv::Mat m(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) m.at<double>(r, c) = R(r, c);
  return m;
}

Pose poseFromRt(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  const cv::Matx33d Rcw = matxFromCv(Rcv);
  const cv::Vec3d tcw(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  // p_c = Rcw p_w + tcw  ->  p_w = Rcw^T p_c - Rcw^T tcw
  return Pose(Rcw.t(), -(Rcw.t() * tcw));
}

void rtFromPose(const Pose& p, cv::Mat& rvec, cv::Mat& tvec) {
  const cv::Matx33d Rcw = p.R.t();
  const cv::Vec3d tcw = -(Rcw * p.t);
  cv::Rodrigues(cvFromRodrigues(Rcw), rvec);
  tvec = (cv::Mat_<double>(3, 1) << tcw[0], tcw[1], tcw[2]);
}

/// 3x4 projection matrix P = K [R_wc^T | -R_wc^T t_wc] for a camera pose T_wc.
cv::Mat projectionMatrix(const Pose& pose, const cv::Mat& K) {
  const cv::Matx33d Rcw = pose.R.t();
  const cv::Vec3d tcw = -(Rcw * pose.t);
  cv::Mat P34(3, 4, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) P34.at<double>(r, c) = Rcw(r, c);
    P34.at<double>(r, 3) = tcw[r];
  }
  return K * P34;  // K is 3x3 CV_64F
}

inline cv::Vec3d camPoint(const Pose& pose, const cv::Vec3d& pw) {
  return pose.R.t() * (pw - pose.t);
}

inline cv::Point2d projectPoint(const cv::Vec3d& pw, const Pose& pose, const cv::Mat& K) {
  const cv::Vec3d pc = camPoint(pose, pw);
  const double z = pc[2];
  return cv::Point2d(K.at<double>(0, 0) * pc[0] / z + K.at<double>(0, 2),
                     K.at<double>(1, 1) * pc[1] / z + K.at<double>(1, 2));
}

/// Quaternion (x,y,z,w) from rotation matrix (for TUM output in the CLI only).
[[maybe_unused]] void quatFromMat(const cv::Matx33d& R, double& qx, double& qy, double& qz, double& qw) {
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
  if (tr > 0.0) {
    const double S = std::sqrt(tr + 1.0) * 2.0;
    qw = 0.25 * S;
    qx = (R(2, 1) - R(1, 2)) / S;
    qy = (R(0, 2) - R(2, 0)) / S;
    qz = (R(1, 0) - R(0, 1)) / S;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double S = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    qw = (R(2, 1) - R(1, 2)) / S;
    qx = 0.25 * S;
    qy = (R(0, 1) + R(1, 0)) / S;
    qz = (R(0, 2) + R(2, 0)) / S;
  } else if (R(1, 1) > R(2, 2)) {
    const double S = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    qw = (R(0, 2) - R(2, 0)) / S;
    qx = (R(0, 1) + R(1, 0)) / S;
    qy = 0.25 * S;
    qz = (R(1, 2) + R(2, 1)) / S;
  } else {
    const double S = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    qw = (R(1, 0) - R(0, 1)) / S;
    qx = (R(0, 2) + R(2, 0)) / S;
    qy = (R(1, 2) + R(2, 1)) / S;
    qz = 0.25 * S;
  }
}

}  // namespace

const char* monoVoVersion() { return "xunjing_mono_vo 2.2.0 (pure monocular, no IMU, OpenCV-only; BA + ORB reloc + map persistence + loop DB)"; }

bool monoVoIsDynamicCocoClass(int class_id) {
  // COCO-80: 0 person; 14..23 bird, cat, dog, horse, sheep, cow, elephant, bear, zebra, giraffe.
  // Vehicles 1..8 are intentionally excluded: COCO detectors mislabel static
  // gates/shelves as train/truck on industrial scenes (see header comment).
  return class_id == 0 || (class_id >= 14 && class_id <= 23);
}

MonoVoConfig monoVoPresetIsaac() {
  MonoVoConfig c;
  c.camera.width = 640;
  c.camera.height = 480;
  c.camera.fx = 480.0;
  c.camera.fy = 480.0;
  c.camera.cx = 320.0;
  c.camera.cy = 240.0;
  c.camera.dist_coeffs.clear();
  // Feature tracking: P0 RTX frames have temporal noise -> FB gate 5 px.
  c.target_features = 320;
  c.quality_level = 0.03;
  c.min_distance = 10;
  c.block_size = 7;
  c.klt_win = 31;
  c.klt_max_levels = 4;
  c.fb_thresh_px = 5.0;
  c.max_new_features_per_frame = 120;
  // PnP-RANSAC / LM
  c.pnp_reproj_px = 2.5;
  c.keep_reproj_px = 3.5;
  c.pnp_min_inliers = 12;
  c.pnp_ransac_iterations = 300;
  c.min_tracked_features = 20;
  // Two-view init: P0 has 0.5 s stationary then slow forward motion; 10 px
  // median flow / 2.0 deg / 40 points initializes at frame 36 (vs 47 with the
  // more conservative base defaults) while keeping 4.2 mm Sim3 ATE.
  c.init_min_frames = 2;
  c.init_ransac_thresh_px = 1.5;
  c.init_min_inlier_ratio = 0.5;
  c.init_min_points = 40;
  c.init_min_tracked = 40;
  c.init_min_median_disparity_px = 10.0;
  c.init_min_tri_angle_deg = 2.0;
  c.init_max_frames = 80;
  // Anchor triangulation
  c.tri_min_anchor_gap_frames = 2;
  c.tri_min_angle_deg = 2.0;
  c.tri_max_reproj_px = 2.5;
  c.tri_max_anchor_age = 60;
  c.tri_min_depth = 0.05;
  c.tri_max_depth = 200.0;
  c.max_lost_frames = 5;
  c.max_features_output = 600;
  c.max_map_points_output = 256;
  return c;
}

MonoVoConfig monoVoPresetEuroc() {
  MonoVoConfig c;
  c.camera.width = 752;
  c.camera.height = 480;
  c.camera.fx = 458.654;
  c.camera.fy = 457.296;
  c.camera.cx = 367.215;
  c.camera.cy = 248.375;
  c.camera.dist_coeffs = {-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05, 0.0};
  // MH01 is fast hand-held motion: wider KLT window (41) and much looser
  // forward-backward gate (25 px) keep far more tracks; PnP-RANSAC rejects
  // the geometrically inconsistent ones.  (Sweep: 92.7% TRACKING, 2 resets,
  // first tracking frame 4, 11.3 ms/frame host.)
  c.target_features = 400;
  c.quality_level = 0.03;
  c.min_distance = 10;
  c.block_size = 7;
  c.klt_win = 41;
  c.klt_max_levels = 4;
  c.fb_thresh_px = 25.0;
  c.max_new_features_per_frame = 150;
  c.pnp_reproj_px = 3.0;
  c.keep_reproj_px = 5.0;
  c.pnp_min_inliers = 12;
  c.pnp_ransac_iterations = 300;
  c.min_tracked_features = 20;
  c.init_min_frames = 2;
  c.init_ransac_thresh_px = 1.5;
  c.init_min_inlier_ratio = 0.5;
  c.init_min_points = 60;
  c.init_min_tracked = 40;
  c.init_min_median_disparity_px = 18.0;
  c.init_min_tri_angle_deg = 2.5;
  c.init_max_frames = 80;
  c.tri_min_anchor_gap_frames = 2;
  c.tri_min_angle_deg = 2.0;
  c.tri_max_reproj_px = 3.0;
  c.tri_max_anchor_age = 80;
  c.tri_min_depth = 0.05;
  c.tri_max_depth = 200.0;
  c.max_lost_frames = 5;
  c.max_features_output = 600;
  c.max_map_points_output = 256;
  return c;
}

MonoVoConfig monoVoPresetEurocSlam() {
  MonoVoConfig c = monoVoPresetEuroc();
  c.enable_local_ba = true;
  c.enable_relocalization = true;
  return c;
}

MonoVoConfig monoVoPresetIsaacSlam() {
  MonoVoConfig c = monoVoPresetIsaac();
  c.enable_local_ba = true;
  c.enable_relocalization = true;
  return c;
}

const char* monoVoStateName(int state) {
  switch (static_cast<MonoVoState>(state)) {
    case MonoVoState::Initializing: return "INITIALIZING";
    case MonoVoState::Tracking: return "TRACKING";
    case MonoVoState::Lost: return "LOST";
    case MonoVoState::Reset: return "RESET";
    case MonoVoState::Error: return "ERROR";
  }
  return "UNKNOWN";
}

// ---------------------------------------------------------------------------
// Impl
// ---------------------------------------------------------------------------
struct MonoVoEngine::Impl {
  MonoVoConfig cfg;
  MonoVoCamera cam;

  // Intrinsics: raw model (input) and geometry model (undistorted pinhole).
  cv::Mat K_raw;
  cv::Mat D_raw;
  cv::Mat K_geom;
  cv::Mat dist_zero;  // 1x5 zeros passed to PnP / projectPoints (geometry frame)
  bool need_undistort = false;
  cv::Mat mapx, mapy;
  std::array<double, 9> geometry_K_arr{};

  // Session state.
  int frame_counter = -1;
  bool session_initialized = false;
  bool phase_init = true;          // true: initialization phase; false: tracking
  bool need_begin_init = true;     // start a new init segment at this frame
  int init_start_frame = -1;
  int init_ref_count = 0;
  int lost_streak = 0;

  // Reset-segment / approximate cross-reset anchor diagnostics (task-30).
  int segment_id = 0;
  int segment_start_frame = 0;
  int last_good_frame = -1;
  std::vector<MonoVoResetAnchor> reset_anchors;
  bool approx_anchor_valid = false;
  Pose approx_old_new_pose;  // T_old_new: new-segment camera coords -> previous segment world

  // Optional per-frame dynamic-object mask (task-30).  Empty = no mask -> old path.
  cv::Mat dyn_mask_undist;  // mask in the internal undistorted pinhole frame
  bool dyn_active = false;
  int dyn_boxes_used = 0;
  int dyn_mask_px = 0;      // union area in RAW input pixels
  int dyn_rejected = 0;     // KLT survivors dropped by the mask this frame
  double dyn_mask_ms = 0.0; // building/applying mask this frame

  // ---- v2.0 local sliding-window BA state ----
  struct BaObs {
    int lm = -1;            // index into landmarks
    cv::Point2f uv;         // undistorted observation
  };
  struct WinFrame {
    int frame_idx = -1;
    Pose pose;              // T_wc
    std::vector<BaObs> obs; // mapped landmark observations in this frame
  };
  std::vector<WinFrame> ba_win;
  std::vector<Pose> frame_pose_hist;  // frame index -> latest T_wc (used by BA anchors/keyframes)

  // ---- v2.0 ORB keyframe database (relocalization) ----
  struct Keyframe {
    int frame_idx = -1;
    std::vector<cv::KeyPoint> kps;  // undistorted frame coords
    cv::Mat desc;                   // CV_8U ORB descriptors (N x 32)
    std::vector<int> lm_idx;        // per keypoint: landmark index, or -1
  };
  // v2.2 persistent loop-closure keyframe DB (survives auto-resets; cleared only by manual reset()).
  struct LoopKF {
    int frame_idx = -1;
    int segment_id = 0;
    Pose pose;                        // T_wc in that segment's world at keyframe time
    std::vector<cv::KeyPoint> kps;
    cv::Mat desc;
    std::vector<cv::Vec3d> pts3d;     // world 3D point per keypoint (zeros if unmapped)
    std::vector<int> lm_idx;          // -1 if unmapped
  };
  std::vector<LoopKF> loop_db;
  std::vector<Keyframe> keyframes;
  cv::Mat init_ref_gray;            // gray of the current init reference frame (for a keyframe at init)
  cv::Ptr<cv::ORB> orb;             // created in setupCamera when relocalization enabled

  // session counters for BA / relocalization (reset in reset())
  int ba_runs_total = 0;
  double ba_ms_total = 0.0;
  int reloc_attempts = 0;
  int reloc_successes = 0;
  double reloc_ms_total = 0.0;
  // per-frame BA / reloc stats (copied by fillCommon)
  bool f_ba_ran = false;
  int f_ba_iters = 0, f_ba_poses = 0, f_ba_lms = 0, f_ba_obs = 0;
  double f_ba_cost_before = 0.0, f_ba_cost_after = 0.0, f_ba_ms = 0.0;
  bool f_reloc_attempted = false, f_relocalized = false;
  int f_reloc_matches = 0, f_reloc_inliers = 0, f_reloc_kfs = 0;
  double f_reloc_ms = 0.0;
  bool f_reloc_ikd_used = false;
  int f_reloc_ikd_prior_kfs = 0;
  int f_reloc_ikd_landmarks = 0;
  double f_reloc_ikd_ms = 0.0;

  // ---- v2.1 prior/loaded map (persistence + cross-session/cross-reset recovery) ----
  std::vector<Landmark> prior_landmarks;
  std::vector<Keyframe> prior_keyframes;
  int prior_next_landmark_id = 0;
  int prior_segment_id = 0;
  int prior_segment_start_frame = 0;
  bool prior_valid = false;
  int prior_init_attempts = 0;  // prior-map relocalization attempts in the current init segment
  bool f_prior_attempted = false, f_prior_relocalized = false;
  int f_prior_matches = 0, f_prior_inliers = 0, f_prior_kfs = 0;
  double f_prior_ms = 0.0;
  int prior_attempts_total = 0, prior_successes_total = 0;
  double prior_ms_total = 0.0;
  int map_recoveries_total = 0;
  int map_loaded_landmarks = 0, map_loaded_keyframes = 0;
  bool map_loaded = false;

  std::vector<Landmark> landmarks;
  std::vector<cv::Point2f> prev_pts;      // undistorted coords, aligned with prev_tracks
  std::vector<Track> prev_tracks;
  cv::Mat prev_gray;                       // undistorted previous frame
  Pose prev_pose;                          // last pose used as PnP initial guess
  Pose last_valid_pose;
  bool have_pose = false;
  int next_track_id = 0;
  int next_landmark_id = 0;

  // Counters (session).
  int resets_total = 0;
  int init_restarts_total = 0;
  int first_tracking_frame = -1;
  int total_init_frames = 0;
  int tracking_frames = 0;
  int init_frames = 0;
  int lost_frames = 0;
  int reset_frames = 0;
  int init_success_count = 0;

  std::string last_error;

  // Working buffers for undistortion.
  cv::Mat gray_buf;

  explicit Impl(const MonoVoConfig& c) : cfg(c), cam(c.camera) { validateConfig(); setupCamera(); }

  void validateConfig() {
    const auto fail = [](const std::string& why) { throw std::invalid_argument("MonoVoConfig: " + why); };
    if (cfg.camera.width <= 0 || cfg.camera.height <= 0) fail("camera.width/height must be > 0");
    if (!(cfg.camera.fx > 0.0) || !(cfg.camera.fy > 0.0)) fail("camera.fx/fy must be > 0");
    if (!std::isfinite(cfg.camera.cx) || !std::isfinite(cfg.camera.cy)) fail("camera.cx/cy must be finite");
    const int nd = static_cast<int>(cfg.camera.dist_coeffs.size());
    if (nd != 0 && nd != 4 && nd != 5 && nd != 8 && nd != 12 && nd != 14)
      fail("camera.dist_coeffs must be empty or one of 4/5/8/12/14 coefficients");
    if (cfg.target_features < 20) fail("target_features must be >= 20");
    if (cfg.min_distance < 1) fail("min_distance must be >= 1");
    if (cfg.klt_max_levels < 0) fail("klt_max_levels must be >= 0");
    if (cfg.fb_thresh_px <= 0.0) fail("fb_thresh_px must be > 0");
    if (cfg.init_min_points < 8) fail("init_min_points must be >= 8");
    if (cfg.init_min_tracked < 8) fail("init_min_tracked must be >= 8");
    if (cfg.pnp_min_inliers < 4) fail("pnp_min_inliers must be >= 4");
    if (cfg.min_tracked_features < 4) fail("min_tracked_features must be >= 4");
    if (cfg.max_lost_frames < 1) fail("max_lost_frames must be >= 1");
    if (cfg.init_max_frames < 2) fail("init_max_frames must be >= 2");
    if (cfg.tri_min_anchor_gap_frames < 1) fail("tri_min_anchor_gap_frames must be >= 1");
    if (cfg.tri_max_anchor_age < 1) fail("tri_max_anchor_age must be >= 1");
    if (!(cfg.tri_min_depth > 0.0) || !(cfg.tri_max_depth > cfg.tri_min_depth))
      fail("tri_min_depth/tri_max_depth invalid");
    if (!(cfg.init_min_median_disparity_px > 0.0)) fail("init_min_median_disparity_px must be > 0");
    if (!(cfg.init_min_tri_angle_deg >= 0.0)) fail("init_min_tri_angle_deg must be >= 0");
    if (cfg.dynamic_box_pad_px < 0 || cfg.dynamic_box_pad_px > 2000) fail("dynamic_box_pad_px must be in [0,2000]");
    if (cfg.ba_window_frames < 3) fail("ba_window_frames must be >= 3");
    if (cfg.ba_every_n_frames < 1) fail("ba_every_n_frames must be >= 1");
    if (cfg.ba_max_iterations < 1) fail("ba_max_iterations must be >= 1");
    if (!(cfg.ba_huber_px > 0.0) || !(cfg.ba_outlier_px > cfg.ba_huber_px)) fail("ba_huber_px/ba_outlier_px invalid");
    if (!(cfg.ba_damping > 0.0)) fail("ba_damping must be > 0");
    if (cfg.reloc_keyframe_every_frames < 1) fail("reloc_keyframe_every_frames must be >= 1");
    if (cfg.reloc_keyframe_max < 2) fail("reloc_keyframe_max must be >= 2");
    if (cfg.reloc_orb_features < 50) fail("reloc_orb_features must be >= 50");
    if (!(cfg.reloc_orb_scale_factor > 1.0f)) fail("reloc_orb_scale_factor must be > 1");
    if (cfg.reloc_orb_levels < 1) fail("reloc_orb_levels must be >= 1");
    if (!(cfg.reloc_ratio > 0.0 && cfg.reloc_ratio < 1.0)) fail("reloc_ratio must be in (0,1)");
    if (cfg.reloc_min_inliers < 6) fail("reloc_min_inliers must be >= 6");
    if (cfg.reloc_min_matches < cfg.reloc_min_inliers) fail("reloc_min_matches must be >= reloc_min_inliers");
    if (!(cfg.reloc_reproj_px > 0.0)) fail("reloc_reproj_px must be > 0");
    if (cfg.reloc_max_keyframes_try < 1) fail("reloc_max_keyframes_try must be >= 1");
  }

  void setupCamera() {
    K_raw = (cv::Mat_<double>(3, 3) << cam.fx, 0.0, cam.cx, 0.0, cam.fy, cam.cy, 0.0, 0.0, 1.0);
    if (!cam.dist_coeffs.empty()) {
      D_raw = cv::Mat(1, static_cast<int>(cam.dist_coeffs.size()), CV_64F);
      for (int i = 0; i < D_raw.cols; ++i) D_raw.at<double>(0, i) = cam.dist_coeffs[i];
      need_undistort = true;
    } else {
      need_undistort = false;
    }
    K_geom = K_raw.clone();
    dist_zero = cv::Mat::zeros(1, 5, CV_64F);
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) geometry_K_arr[r * 3 + c] = K_raw.at<double>(r, c);
    if (need_undistort) {
      // Undistort to a pinhole camera with the same orientation and same K.
      cv::initUndistortRectifyMap(K_raw, D_raw, cv::Mat(), K_raw, cv::Size(cam.width, cam.height),
                                  CV_32FC1, mapx, mapy);
    }
    if (cfg.enable_relocalization || cfg.enable_loop_closure) {
      orb = cv::ORB::create(cfg.reloc_orb_features, cfg.reloc_orb_scale_factor, cfg.reloc_orb_levels,
                            31, 0, 2, cv::ORB::HARRIS_SCORE, 31, cfg.reloc_orb_fast_threshold);
    }
  }

  // ---- feature helpers ----
  std::vector<cv::Point2f> detectFeatures(const cv::Mat& gray, const std::vector<cv::Point2f>& existing,
                                          int want, int border = 8) const {
    std::vector<cv::Point2f> out;
    if (want <= 0 || gray.empty()) return out;
    cv::Mat mask(gray.size(), CV_8UC1, cv::Scalar(255));
    const int b = std::min(border, std::min(gray.cols, gray.rows) / 2);
    mask.rowRange(0, b).setTo(0);
    mask.rowRange(gray.rows - b, gray.rows).setTo(0);
    mask.colRange(0, b).setTo(0);
    mask.colRange(gray.cols - b, gray.cols).setTo(0);
    for (const auto& p : existing) {
      if (p.x >= 0 && p.y >= 0 && p.x < gray.cols && p.y < gray.rows)
        cv::circle(mask, cv::Point(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y))),
                   cfg.min_distance, cv::Scalar(0), -1);
    }
    // task-30: exclude optional dynamic-object regions from new-feature detection.
    if (!dyn_mask_undist.empty() && dyn_mask_undist.size() == mask.size())
      mask.setTo(cv::Scalar(0), dyn_mask_undist);
    std::vector<cv::Point2f> corners;
    try {
      cv::goodFeaturesToTrack(gray, corners, want, cfg.quality_level, cfg.min_distance, mask,
                              cfg.block_size, false, 0.04);
    } catch (const cv::Exception&) {
      return out;
    }
    out = corners;
    return out;
  }

  struct KltResult {
    std::vector<cv::Point2f> pts;  // undistorted current positions
    std::vector<int> prev_idx;     // indices into prev_tracks
    int rejected_dynamic = 0;      // survivors dropped because inside the dynamic mask
  };

  KltResult trackKlt(const cv::Mat& pg, const cv::Mat& cg, const std::vector<cv::Point2f>& ppts,
                     const std::vector<Track>& ptracks) const {
    KltResult out;
    if (ppts.empty() || ppts.size() != ptracks.size()) return out;
    const cv::Size win(cfg.klt_win, cfg.klt_win);
    const cv::TermCriteria tc(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
    std::vector<cv::Point2f> cur, back;
    std::vector<unsigned char> stF, stB;
    std::vector<float> errF, errB;
    try {
      cv::calcOpticalFlowPyrLK(pg, cg, ppts, cur, stF, errF, win, cfg.klt_max_levels, tc, 0, 1e-4);
      if (cur.empty()) return out;
      cv::calcOpticalFlowPyrLK(cg, pg, cur, back, stB, errB, win, cfg.klt_max_levels, tc, 0, 1e-4);
    } catch (const cv::Exception&) {
      return out;
    }
    if (back.size() != cur.size() || stF.size() != ppts.size() || stB.size() != cur.size()) return out;
    out.pts.reserve(ppts.size());
    out.prev_idx.reserve(ppts.size());
    for (size_t k = 0; k < ppts.size(); ++k) {
      if (!stF[k] || !stB[k]) continue;
      if (!std::isfinite(cur[k].x) || !std::isfinite(cur[k].y)) continue;
      if (cur[k].x < 4 || cur[k].y < 4 || cur[k].x >= cam.width - 4 || cur[k].y >= cam.height - 4) continue;
      const float dx = cur[k].x - back[k].x;
      const float dy = cur[k].y - back[k].y;
      if (std::sqrt(dx * dx + dy * dy) > cfg.fb_thresh_px) continue;
      // task-30: exclude tracks whose current observation falls in the dynamic mask.
      if (!dyn_mask_undist.empty()) {
        const int mx = static_cast<int>(std::lround(cur[k].x));
        const int my = static_cast<int>(std::lround(cur[k].y));
        if (mx >= 0 && my >= 0 && mx < dyn_mask_undist.cols && my < dyn_mask_undist.rows &&
            dyn_mask_undist.at<unsigned char>(my, mx) != 0) {
          ++out.rejected_dynamic;
          continue;
        }
      }
      out.pts.push_back(cur[k]);
      out.prev_idx.push_back(static_cast<int>(k));
    }
    return out;
  }

  // ---- triangulation ----
  TriResult triangulate(const cv::Point2f& ua, const Pose& pa, const cv::Point2f& ub, const Pose& pb) const {
    TriResult out;
    const cv::Mat Pa = projectionMatrix(pa, K_geom);
    const cv::Mat Pb = projectionMatrix(pb, K_geom);
    std::vector<cv::Point2f> va{ua}, vb{ub};
    cv::Mat X4;
    try {
      cv::triangulatePoints(Pa, Pb, va, vb, X4);
    } catch (const cv::Exception&) {
      return out;
    }
    if (X4.empty() || X4.rows != 4) return out;
    if (X4.type() != CV_64F) X4.convertTo(X4, CV_64F);  // triangulatePoints returns CV_32F
    const double w = X4.at<double>(3, 0);
    if (!std::isfinite(w) || std::fabs(w) < 1e-12) return out;
    const cv::Vec3d pw(X4.at<double>(0, 0) / w, X4.at<double>(1, 0) / w, X4.at<double>(2, 0) / w);
    if (!finite3(pw)) return out;
    const cv::Vec3d ca = camPoint(pa, pw);
    const cv::Vec3d cb = camPoint(pb, pw);
    static int dbg_n = 0;
#ifdef MONO_VO_DEBUG
    const bool dbg = dbg_n < 24;
#else
    const bool dbg = false;
#endif
    if (dbg) {
      ++dbg_n;
      std::fprintf(stderr, "[tri] ca=(%.3f,%.3f,%.3f) cb=(%.3f,%.3f,%.3f) da=%.3f db=%.3f | Cb=(%.3f,%.3f,%.3f)\n",
                   ca[0], ca[1], ca[2], cb[0], cb[1], cb[2], cv::norm(pw - pa.t), cv::norm(pw - pb.t),
                   pb.t[0], pb.t[1], pb.t[2]);
    }
    if (!(ca[2] > 0.0) || !(cb[2] > 0.0)) return out;
    const double da = cv::norm(pw - pa.t);
    const double db = cv::norm(pw - pb.t);
    if (da < cfg.tri_min_depth || da > cfg.tri_max_depth) return out;
    if (db < cfg.tri_min_depth || db > cfg.tri_max_depth) return out;
    cv::Vec3d ra = pw - pa.t;
    cv::Vec3d rb = pw - pb.t;
    const double na = cv::norm(ra), nb = cv::norm(rb);
    if (!(na > 1e-12) || !(nb > 1e-12)) return out;
    double cosang = ra.dot(rb) / (na * nb);
    cosang = std::max(-1.0, std::min(1.0, cosang));
    const double angle = std::acos(cosang) * 180.0 / kPi;
    // Reprojection in both views (geometry frame).
    const cv::Point2d pa_uv = projectPoint(pw, pa, K_geom);
    const cv::Point2d pb_uv = projectPoint(pw, pb, K_geom);
    const double ea = std::hypot(pa_uv.x - ua.x, pa_uv.y - ua.y);
    const double eb = std::hypot(pb_uv.x - ub.x, pb_uv.y - ub.y);
    if (!(ea <= cfg.tri_max_reproj_px) || !(eb <= cfg.tri_max_reproj_px)) return out;
    if (!(angle >= cfg.tri_min_angle_deg)) return out;
    out.ok = true;
    out.pw = pw;
    out.angle_deg = angle;
    out.reproj_a = ea;
    out.reproj_b = eb;
    return out;
  }

  // ---- PnP-RANSAC + LM ----
  struct PnpResult {
    bool ok = false;
    Pose pose;
    std::vector<unsigned char> keep;  // per input correspondence
    std::vector<double> errs;         // per input correspondence (inf for failed)
    int n_inliers = 0;
    double rmse = 0.0;
    double median = 0.0;
  };

  PnpResult solvePose(const std::vector<cv::Point3d>& obj, const std::vector<cv::Point2d>& img,
                      const Pose& guess) const {
    PnpResult out;
    out.keep.assign(obj.size(), 0);
    out.errs.assign(obj.size(), std::numeric_limits<double>::infinity());
    if (static_cast<int>(obj.size()) < cfg.pnp_min_inliers) return out;
    cv::Mat rvec, tvec;
    rtFromPose(guess, rvec, tvec);
    std::vector<int> inl;
    bool ok = false;
    try {
      ok = cv::solvePnPRansac(obj, img, K_geom, dist_zero, rvec, tvec, true, cfg.pnp_ransac_iterations,
                              cfg.pnp_reproj_px, 0.999, inl, cv::SOLVEPNP_ITERATIVE);
    } catch (const cv::Exception&) {
      return out;
    }
    if (!ok || static_cast<int>(inl.size()) < cfg.pnp_min_inliers) return out;
    std::vector<cv::Point3d> oi;
    std::vector<cv::Point2d> ii;
    oi.reserve(inl.size());
    ii.reserve(inl.size());
    for (int idx : inl) {
      if (idx < 0 || idx >= static_cast<int>(obj.size())) continue;
      oi.push_back(obj[idx]);
      ii.push_back(img[idx]);
    }
    try {
      cv::solvePnPRefineLM(oi, ii, K_geom, dist_zero, rvec, tvec);
    } catch (const cv::Exception&) {
      return out;
    }
    Pose cand;
    try {
      cand = poseFromRt(rvec, tvec);
    } catch (const cv::Exception&) {
      return out;
    }
    bool pose_finite = finite3(cand.t);
    for (int r = 0; r < 3 && pose_finite; ++r)
      for (int c = 0; c < 3 && pose_finite; ++c)
        if (!std::isfinite(cand.R(r, c))) pose_finite = false;
    if (!pose_finite) return out;
    std::vector<cv::Point2d> proj;
    try {
      cv::projectPoints(obj, rvec, tvec, K_geom, dist_zero, proj);
    } catch (const cv::Exception&) {
      return out;
    }
    if (proj.size() != obj.size()) return out;
    std::vector<double> good;
    good.reserve(obj.size());
    for (size_t j = 0; j < obj.size(); ++j) {
      const double e = std::hypot(proj[j].x - img[j].x, proj[j].y - img[j].y);
      out.errs[j] = e;
      if (e <= cfg.keep_reproj_px) {
        out.keep[j] = 1;
        good.push_back(e);
      }
    }
    out.n_inliers = static_cast<int>(good.size());
    if (out.n_inliers < cfg.pnp_min_inliers) return out;
    double s2 = 0.0;
    for (double e : good) s2 += e * e;
    out.rmse = std::sqrt(s2 / good.size());
    out.median = medianOf(good);
    out.pose = cand;
    out.ok = true;
    return out;
  }

  // ---- initialization segment helpers ----
  struct InitTry {
    bool ok = false;
    Pose pose_cur;
    double parallax_px = 0.0;
    double tri_angle_deg = 0.0;
    int essential_inliers = 0;
    int good_points = 0;
    std::vector<TriResult> tri;   // aligned with candidate survivor list
    std::vector<int> surv_idx;    // indices into tracked survivors used for essential/tri
  };

  void clearMap() {
    landmarks.clear();
    prev_pts.clear();
    prev_tracks.clear();
    prev_gray.release();
    next_track_id = 0;
    next_landmark_id = 0;
    ba_win.clear();
    keyframes.clear();
    frame_pose_hist.clear();
    init_ref_gray.release();
  }

  void beginInit(const cv::Mat& gray, int frame) {
    clearMap();
    if (cfg.enable_relocalization || cfg.enable_loop_closure) init_ref_gray = gray.clone();
    prior_init_attempts = 0;
    phase_init = true;
    need_begin_init = false;
    init_start_frame = frame;
    segment_start_frame = frame;  // world origin / init reference frame of this segment
    // If init restarts within a reset segment, the world origin moves; update
    // the approximate anchor's origin/gap accordingly (T_old_new still equals
    // the old segment's last-good pose - an approximation, see header).
    if (!reset_anchors.empty() && reset_anchors.back().to_segment == segment_id) {
      auto& a = reset_anchors.back();
      a.origin_frame = frame;
      a.gap_frames = (a.last_good_frame >= 0) ? (frame - a.last_good_frame) : -1;
    }
    init_ref_count = 0;
    std::vector<cv::Point2f> corners = detectFeatures(gray, {}, cfg.target_features);
    prev_pts.reserve(corners.size());
    prev_tracks.reserve(corners.size());
    for (const auto& p : corners) {
      Track t;
      t.id = next_track_id++;
      t.landmark = -1;
      t.anchor_uv = p;
      t.anchor_pose = Pose();  // world = init reference camera frame
      t.anchor_frame = frame;
      t.born_frame = frame;
      t.age_frames = 0;
      prev_pts.push_back(p);
      prev_tracks.push_back(t);
    }
    init_ref_count = static_cast<int>(prev_tracks.size());
    prev_gray = gray;
    prev_pose = Pose();
  }

  InitTry tryInit(const std::vector<cv::Point2f>& cur_pts, const std::vector<Track>& cur_tracks) const {
    InitTry out;
    const int S = static_cast<int>(cur_pts.size());
    if (S < std::max(cfg.init_min_points, 8)) return out;
    std::vector<int> ids(S);
    for (int i = 0; i < S; ++i) ids[i] = i;
    std::vector<cv::Point2f> p_ref(S), p_cur(S);
    std::vector<double> disp(S);
    for (int i = 0; i < S; ++i) {
      p_ref[i] = cur_tracks[i].anchor_uv;
      p_cur[i] = cur_pts[i];
      disp[i] = std::hypot(p_cur[i].x - p_ref[i].x, p_cur[i].y - p_ref[i].y);
    }
    out.parallax_px = medianOf(disp);
#ifdef MONO_VO_DEBUG
    const bool dbg = true;  // -DMONO_VO_DEBUG: verbose init/triangulation diagnostics
#else
    const bool dbg = false;
#endif
    if (dbg) std::fprintf(stderr, "[tryInit] S=%d parallax=%.2f\n", S, out.parallax_px);
    if (out.parallax_px < cfg.init_min_median_disparity_px) return out;
    cv::Mat E, Rcv, tcv;
    std::vector<unsigned char> maskE;
    try {
      E = cv::findEssentialMat(p_ref, p_cur, K_geom, cv::RANSAC, 0.999, cfg.init_ransac_thresh_px, maskE);
    } catch (const cv::Exception&) {
      return out;
    }
    if (E.empty() || E.rows != 3 || E.cols != 3) return out;
    if (dbg) std::fprintf(stderr, "[tryInit] E ok\n");
    std::vector<unsigned char> maskPose;
    int ninl = 0;
    try {
      ninl = cv::recoverPose(E, p_ref, p_cur, K_geom, Rcv, tcv, maskPose);
    } catch (const cv::Exception&) {
      return out;
    }
    if (ninl < cfg.init_min_points || std::fabs(cv::norm(tcv) - 1.0) > 0.05) return out;
    if (dbg) std::fprintf(stderr, "[tryInit] recoverPose inliers=%d t=(%.3f,%.3f,%.3f) |t|=%.3f\n", ninl, tcv.at<double>(0), tcv.at<double>(1), tcv.at<double>(2), cv::norm(tcv));
    out.essential_inliers = ninl;
    if (ninl < static_cast<int>(cfg.init_min_inlier_ratio * S)) return out;
    if (dbg) std::fprintf(stderr, "[tryInit] ratio ok (%d/%d)\n", ninl, S);
    Pose pose_cur;
    {
      const cv::Matx33d Rcw = matxFromCv(Rcv);
      const cv::Vec3d tcw(tcv.at<double>(0), tcv.at<double>(1), tcv.at<double>(2));
      pose_cur = Pose(Rcw.t(), -(Rcw.t() * tcw));
    }
    const Pose pose_ref;  // identity
    std::vector<double> angles;
    out.tri.resize(S);
    out.surv_idx.clear();
    for (int i = 0; i < S; ++i) {
      if (i < static_cast<int>(maskPose.size()) && !maskPose[i]) continue;
      out.surv_idx.push_back(i);
      out.tri[i] = triangulate(p_ref[i], pose_ref, p_cur[i], pose_cur);
      if (out.tri[i].ok) {
        ++out.good_points;
        angles.push_back(out.tri[i].angle_deg);
      }
    }
    out.tri_angle_deg = medianOf(angles);
    if (dbg) std::fprintf(stderr, "[tryInit] good=%d median_angle=%.2f (need %d / %.2f)\n", out.good_points, out.tri_angle_deg, cfg.init_min_points, cfg.init_min_tri_angle_deg);
    if (out.good_points >= cfg.init_min_points && out.tri_angle_deg >= cfg.init_min_tri_angle_deg) {
      out.ok = true;
      out.pose_cur = pose_cur;
    }
    return out;
  }

  void appendNewFeatures(const cv::Mat& gray, const Pose& pose, int frame, std::vector<cv::Point2f>& pts,
                         std::vector<Track>& tracks, int& new_features) {
    new_features = 0;
    const int have = static_cast<int>(tracks.size());
    int want = cfg.target_features - have;
    if (want <= 0) return;
    want = std::min(want, cfg.max_new_features_per_frame);
    if (want <= 0) return;
    std::vector<cv::Point2f> existing(pts.begin(), pts.end());
    std::vector<cv::Point2f> corners = detectFeatures(gray, existing, want);
    for (const auto& p : corners) {
      Track t;
      t.id = next_track_id++;
      t.landmark = -1;
      t.anchor_uv = p;
      t.anchor_pose = pose;
      t.anchor_frame = frame;
      t.born_frame = frame;
      t.age_frames = 0;
      pts.push_back(p);
      tracks.push_back(t);
      ++new_features;
    }
  }

  // ---- v2.0 sliding-window local BA helpers ----
  void recordFramePose(int frame_idx, const Pose& p) {
    if (frame_idx < 0) return;
    if (static_cast<int>(frame_pose_hist.size()) <= frame_idx) frame_pose_hist.resize(frame_idx + 1);
    frame_pose_hist[frame_idx] = p;
  }

  Pose historyPose(int frame_idx) const {
    if (frame_idx >= 0 && frame_idx < static_cast<int>(frame_pose_hist.size())) return frame_pose_hist[frame_idx];
    return Pose();
  }

  struct BaResult {
    bool ran = false;
    int iterations = 0, poses = 0, landmarks = 0, observations = 0;
    double cost_before = 0.0, cost_after = 0.0;
  };

  void pushBaFrame(int frame_idx, const Pose& pose, const std::vector<BaObs>& obs) {
    for (auto& w : ba_win) {
      if (w.frame_idx == frame_idx) {
        w.pose = pose;
        w.obs = obs;
        return;
      }
    }
    WinFrame w;
    w.frame_idx = frame_idx;
    w.pose = pose;
    w.obs = obs;
    ba_win.push_back(std::move(w));
    while (static_cast<int>(ba_win.size()) > cfg.ba_window_frames) ba_win.erase(ba_win.begin());
  }

  void addBaObservation(int frame_idx, int lm_idx, const cv::Point2f& uv) {
    if (lm_idx < 0) return;
    for (auto& w : ba_win) {
      if (w.frame_idx == frame_idx) {
        w.obs.push_back(BaObs{lm_idx, uv});
        return;
      }
    }
  }

  // Sliding-window local BA over the last ba_window_frames frames.
  // Variables: poses of window frames 1..K-1 (frame 0 fixed = gauge) and the
  // 3D positions of landmarks observed in >=2 window frames.  Residuals are
  // reprojection errors with Huber weights; solved with Gauss-Newton + Schur
  // complement (Eigen).  Pose update: t += R*dt, R = R*exp(dtheta) (local
  // camera-frame perturbation), so d(pc)/d(dt) = -I, d(pc)/d(dtheta) = [pc]_x.
  BaResult runLocalBa() {
    BaResult out;
    const int K = static_cast<int>(ba_win.size());
    // Monocular BA has a 7-DoF gauge (6-DoF pose + scale).  Fix the oldest TWO
    // window poses (not just one) so the window's scale and orientation are
    // anchored to the existing (PnP) estimate; otherwise BA can arbitrarily
    // rescale each window and drift badly on EuRoC.
    if (K < 4) return out;

    // eligible landmarks: observed in >=2 window frames and at least once on a non-gauge frame
    std::map<int, std::array<int, 2>> cnt;
    for (int fi = 0; fi < K; ++fi) {
      for (const auto& ob : ba_win[fi].obs) {
        if (ob.lm < 0 || ob.lm >= static_cast<int>(landmarks.size())) continue;
        auto& c = cnt[ob.lm];
        c[0]++;
        if (fi >= 2) c[1]++;
      }
    }
    std::map<int, int> lm_local;
    std::vector<int> local_to_lm;
    for (const auto& kv : cnt) {
      if (kv.second[0] >= 2 && kv.second[1] >= 1) {
        lm_local[kv.first] = static_cast<int>(local_to_lm.size());
        local_to_lm.push_back(kv.first);
      }
    }
    const int M = static_cast<int>(local_to_lm.size());
    const int P = 6 * (K - 2);
    if (M < 4 || P < 6) return out;

    std::vector<Pose> poses(K);
    for (int i = 0; i < K; ++i) poses[i] = ba_win[i].pose;
    std::vector<cv::Vec3d> X(M);
    for (int j = 0; j < M; ++j) X[j] = landmarks[local_to_lm[j]].pw;

    auto computeCost = [&](const std::vector<Pose>& ps, const std::vector<cv::Vec3d>& pts) -> double {
      double cost = 0.0;
      for (int fi = 0; fi < K; ++fi) {
        const Eigen::Matrix3d Rcw = eigR(ps[fi].R).transpose();
        const Eigen::Vector3d tcw = -(Rcw * eigV(ps[fi].t));
        for (const auto& ob : ba_win[fi].obs) {
          auto it = lm_local.find(ob.lm);
          if (it == lm_local.end()) continue;
          const cv::Vec3d& Pw = pts[it->second];
          const Eigen::Vector3d pc = Rcw * Eigen::Vector3d(Pw[0], Pw[1], Pw[2]) + tcw;
          if (!(pc[2] > 1e-4)) continue;
          const double u = K_geom.at<double>(0, 0) * pc[0] / pc[2] + K_geom.at<double>(0, 2);
          const double v = K_geom.at<double>(1, 1) * pc[1] / pc[2] + K_geom.at<double>(1, 2);
          const double e = std::hypot(u - ob.uv.x, v - ob.uv.y);
          if (!std::isfinite(e) || e > cfg.ba_outlier_px) continue;
          cost += (e <= cfg.ba_huber_px) ? 0.5 * e * e : cfg.ba_huber_px * (e - 0.5 * cfg.ba_huber_px);
        }
      }
      return cost;
    };

    const double cost_before = computeCost(poses, X);
    double cost_prev = cost_before;
    int n_iters = 0;
    int last_obs_used = 0;
    Eigen::MatrixXd S;
    Eigen::VectorXd bp, rhs, dp;
    std::vector<Pose> poses_snap;
    std::vector<cv::Vec3d> X_snap;

    for (int iter = 0; iter < cfg.ba_max_iterations; ++iter) {
      poses_snap = poses;
      X_snap = X;
      S = Eigen::MatrixXd::Zero(P, P);
      bp = Eigen::VectorXd::Zero(P);
      struct LTerm {
        int pose;
        Eigen::Matrix<double, 6, 3> H;
      };
      struct LState {
        Eigen::Matrix3d Hll = Eigen::Matrix3d::Zero();
        Eigen::Vector3d bl = Eigen::Vector3d::Zero();
        std::vector<LTerm> terms;
        int obs = 0;
      };
      std::vector<LState> ls(M);
      int used_obs = 0;
      for (int fi = 0; fi < K; ++fi) {
        const Eigen::Matrix3d Rcw = eigR(poses[fi].R).transpose();
        const Eigen::Vector3d tcw = -(Rcw * eigV(poses[fi].t));
        for (const auto& ob : ba_win[fi].obs) {
          auto it = lm_local.find(ob.lm);
          if (it == lm_local.end()) continue;
          const int j = it->second;
          const cv::Vec3d& Pw = X[j];
          const Eigen::Vector3d pc = Rcw * Eigen::Vector3d(Pw[0], Pw[1], Pw[2]) + tcw;
          const double z = pc[2];
          if (!(z > 1e-4)) continue;
          const double u = K_geom.at<double>(0, 0) * pc[0] / z + K_geom.at<double>(0, 2);
          const double v = K_geom.at<double>(1, 1) * pc[1] / z + K_geom.at<double>(1, 2);
          const double ex = u - ob.uv.x, ey = v - ob.uv.y;
          const double e = std::hypot(ex, ey);
          if (!std::isfinite(e) || e > cfg.ba_outlier_px) continue;
          const double hub = (e <= cfg.ba_huber_px) ? 1.0 : cfg.ba_huber_px / e;
          Eigen::Matrix<double, 2, 3> Jp;
          Jp << K_geom.at<double>(0, 0) / z, 0.0, -K_geom.at<double>(0, 0) * pc[0] / (z * z),
                0.0, K_geom.at<double>(1, 1) / z, -K_geom.at<double>(1, 1) * pc[1] / (z * z);
          Eigen::Matrix<double, 2, 6> Jpose;
          Jpose.leftCols<3>() = -Jp;
          Eigen::Matrix3d px;
          px << 0.0, -pc[2], pc[1], pc[2], 0.0, -pc[0], -pc[1], pc[0], 0.0;
          Jpose.rightCols<3>() = Jp * px;
          const Eigen::Matrix<double, 2, 3> Jlm = Jp * Rcw;
          const Eigen::Vector2d r(ex, ey);
          if (fi >= 2) {
            const int a = fi - 2;
            S.block<6, 6>(6 * a, 6 * a) += hub * (Jpose.transpose() * Jpose);
            bp.segment<6>(6 * a) += hub * (Jpose.transpose() * r);
            ls[j].terms.push_back(LTerm{a, hub * (Jpose.transpose() * Jlm)});
          }
          ls[j].Hll += hub * (Jlm.transpose() * Jlm);
          ls[j].bl += hub * (Jlm.transpose() * r);
          ls[j].obs++;
          ++used_obs;
        }
      }
      last_obs_used = used_obs;
      S.diagonal().array() += cfg.ba_damping;
      for (int j = 0; j < M; ++j) ls[j].Hll.diagonal().array() += cfg.ba_damping;
      rhs = bp;
      for (int j = 0; j < M; ++j) {
        if (ls[j].obs == 0 || ls[j].terms.empty()) continue;
        Eigen::LDLT<Eigen::Matrix3d> ld(ls[j].Hll);
        if (ld.info() != Eigen::Success) continue;
        const Eigen::Matrix3d Hinv = ld.solve(Eigen::Matrix3d::Identity());
        const Eigen::Vector3d t = Hinv * ls[j].bl;
        for (const auto& ta : ls[j].terms) {
          if (ta.pose < 0 || ta.pose >= K - 2) continue;
          rhs.segment<6>(6 * ta.pose) -= ta.H * t;
          for (const auto& tb : ls[j].terms) {
            if (tb.pose < 0 || tb.pose >= K - 2) continue;
            S.block<6, 6>(6 * ta.pose, 6 * tb.pose) -= ta.H * Hinv * tb.H.transpose();
          }
        }
      }
      Eigen::LDLT<Eigen::MatrixXd> ldS(S);
      if (ldS.info() != Eigen::Success) break;
      dp = ldS.solve(-rhs);
      if (!dp.allFinite()) break;
      double max_t = 0.0, max_r = 0.0;
      for (int a = 0; a < K - 2; ++a) {
        max_t = std::max(max_t, dp.segment<3>(6 * a).norm());
        max_r = std::max(max_r, dp.segment<3>(6 * a + 3).norm());
      }
      double step_scale = 1.0;
      if (max_t > 1.0) step_scale = std::min(step_scale, 1.0 / max_t);
      if (max_r > 0.4) step_scale = std::min(step_scale, 0.4 / max_r);
      dp *= step_scale;
      for (int a = 0; a < K - 2; ++a) {
        const Eigen::Vector3d dt = dp.segment<3>(6 * a);
        const Eigen::Vector3d dr = dp.segment<3>(6 * a + 3);
        Eigen::Matrix3d R = eigR(poses[a + 2].R);
        Eigen::Vector3d t = eigV(poses[a + 2].t);
        t += R * dt;
        const double ang = dr.norm();
        if (ang > 1e-12) {
          const Eigen::AngleAxisd aa(ang, dr / ang);
          R = R * aa.toRotationMatrix();
        }
        setPoseFromEig(poses[a + 2], R, t);
      }
      for (int j = 0; j < M; ++j) {
        if (ls[j].obs == 0) continue;
        Eigen::Vector3d acc = ls[j].bl;
        for (const auto& ta : ls[j].terms) {
          if (ta.pose < 0 || ta.pose >= K - 2) continue;
          acc += ta.H.transpose() * dp.segment<6>(6 * ta.pose);
        }
        Eigen::LDLT<Eigen::Matrix3d> ld(ls[j].Hll);
        if (ld.info() != Eigen::Success) continue;
        const Eigen::Vector3d dl = -ld.solve(acc);
        if (!dl.allFinite()) continue;
        X[j][0] += dl[0];
        X[j][1] += dl[1];
        X[j][2] += dl[2];
        if (!std::isfinite(X[j][0]) || !std::isfinite(X[j][1]) || !std::isfinite(X[j][2])) X[j] = X_snap[j];
      }
      const double cost_new = computeCost(poses, X);
      if (!std::isfinite(cost_new) || cost_new >= cost_prev - 1e-9) {
        poses = poses_snap;
        X = X_snap;
        break;
      }
      cost_prev = cost_new;
      ++n_iters;
    }

    out.iterations = n_iters;
    out.poses = K - 2;
    out.landmarks = M;
    out.observations = last_obs_used;
    out.cost_before = cost_before;
    out.cost_after = cost_prev;
    out.ran = n_iters > 0;
    if (out.ran) {
      for (int i = 0; i < K; ++i) {
        ba_win[i].pose = poses[i];
        recordFramePose(ba_win[i].frame_idx, poses[i]);
      }
      for (int j = 0; j < M; ++j) landmarks[local_to_lm[j]].pw = X[j];
    }
    return out;
  }

  // ---- v2.0 ORB keyframe database + relocalization ----
  cv::Mat relocFeatureMask(const cv::Mat& gray) const {
    if (dyn_mask_undist.empty() || dyn_mask_undist.size() != gray.size()) return cv::Mat();
    cv::Mat m(gray.size(), CV_8UC1, cv::Scalar(255));
    m.setTo(cv::Scalar(0), dyn_mask_undist);
    return m;
  }

  // Add a keyframe: ORB features on the (undistorted) gray frame, greedily
  // associated 1-to-1 to mapped tracked landmarks within 4 px.
  void addKeyframe(const cv::Mat& gray, int frame_idx, const Pose& pose,
                   const std::vector<cv::Point2f>& pts, const std::vector<Track>& tracks) {
    if ((!cfg.enable_relocalization && !cfg.enable_loop_closure) || !orb || gray.empty()) return;
    recordFramePose(frame_idx, pose);
    cv::Mat mask = relocFeatureMask(gray);
    std::vector<cv::KeyPoint> kps;
    cv::Mat desc;
    try {
      orb->detectAndCompute(gray, mask, kps, desc);
    } catch (const cv::Exception&) {
      return;
    }
    if (kps.empty() || desc.empty() || desc.rows != static_cast<int>(kps.size())) return;
    Keyframe kf;
    kf.frame_idx = frame_idx;
    kf.kps = std::move(kps);
    kf.desc = desc.clone();
    kf.lm_idx.assign(kf.kps.size(), -1);
    const size_t nt = std::min(pts.size(), tracks.size());
    std::vector<int> mapped_idx;
    for (size_t i = 0; i < nt; ++i) {
      const int lm = tracks[i].landmark;
      if (lm >= 0 && lm < static_cast<int>(landmarks.size())) mapped_idx.push_back(static_cast<int>(i));
    }
    // For each ORB keypoint: nearest mapped tracked feature within 6 px.
    for (size_t k = 0; k < kf.kps.size(); ++k) {
      int best = -1;
      float best_d2 = 36.0f;  // 6 px radius
      for (int ii : mapped_idx) {
        const float dx = kf.kps[k].pt.x - pts[ii].x;
        const float dy = kf.kps[k].pt.y - pts[ii].y;
        const float d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best = ii;
        }
      }
      if (best >= 0) kf.lm_idx[k] = tracks[best].landmark;
    }
    int nassoc = 0;
    for (int x : kf.lm_idx) if (x >= 0) ++nassoc;
    if (nassoc < 8) return;  // not useful for relocalization
    if (cfg.enable_loop_closure) {
      LoopKF lk;
      lk.frame_idx = frame_idx;
      lk.segment_id = segment_id;
      lk.pose = pose;
      lk.kps = kf.kps;
      lk.desc = kf.desc.clone();
      lk.lm_idx = kf.lm_idx;
      lk.pts3d.assign(kf.kps.size(), cv::Vec3d(0.0, 0.0, 0.0));
      for (size_t k = 0; k < kf.lm_idx.size(); ++k) {
        const int lm = kf.lm_idx[k];
        if (lm >= 0 && lm < static_cast<int>(landmarks.size())) lk.pts3d[k] = landmarks[lm].pw;
      }
      loop_db.push_back(std::move(lk));
    }
    keyframes.push_back(std::move(kf));
    while (static_cast<int>(keyframes.size()) > cfg.reloc_keyframe_max) keyframes.erase(keyframes.begin());
  }

  // ORB match the current frame against up to reloc_max_keyframes_try recent
  // keyframes; each candidate gives 2D(current)-3D(map) correspondences solved
  // with PnP-RANSAC + LM.  Returns the best accepted pose and inlier seeds.
  bool attemptRelocalization(const cv::Mat& gray, int /*frame*/, Pose& out_pose, int& out_matches,
                             int& out_inliers, int& out_kfs, std::vector<BaObs>& seeds) {
    return attemptRelocalizationAgainst(gray, landmarks, keyframes, out_pose, out_matches, out_inliers, out_kfs, seeds);
  }

  // Generic ORB relocalization against an explicit map (current map or loaded prior map).
  bool attemptRelocalizationAgainst(const cv::Mat& gray, const std::vector<Landmark>& map_landmarks,
                                    const std::vector<Keyframe>& map_keyframes, Pose& out_pose,
                                    int& out_matches, int& out_inliers, int& out_kfs,
                                    std::vector<BaObs>& seeds) {
    seeds.clear();
    out_matches = 0;
    out_inliers = 0;
    out_kfs = 0;
    f_reloc_ikd_used = false;
    f_reloc_ikd_prior_kfs = 0;
    f_reloc_ikd_landmarks = 0;
    f_reloc_ikd_ms = 0.0;
    if (!cfg.enable_relocalization || !orb || map_keyframes.empty() || map_landmarks.empty()) return false;
    std::vector<cv::KeyPoint> ckps;
    cv::Mat cdesc;
    cv::Mat mask = relocFeatureMask(gray);
    try {
      orb->detectAndCompute(gray, mask, ckps, cdesc);
    } catch (const cv::Exception&) {
      return false;
    }
    if (ckps.empty() || cdesc.empty() || cdesc.rows != static_cast<int>(ckps.size())) return false;
    cv::BFMatcher matcher(cv::NORM_HAMMING, false);
    int best_inl = 0, best_matches = 0, kfs_checked = 0;
    Pose best_pose;
    std::vector<BaObs> best_seeds;
    const int nkf = static_cast<int>(map_keyframes.size());
    const int try_n = std::min(nkf, cfg.reloc_max_keyframes_try);
    // v25.0: rank candidate keyframes by ikd-Tree spatial proximity to the last valid pose.
    std::vector<int> cand_order;
    cand_order.reserve(static_cast<size_t>(try_n));
    for (int t = 0; t < try_n; ++t) cand_order.push_back(nkf - 1 - t);
    if (cfg.enable_ikd_reloc_candidates && have_pose && finite3(last_valid_pose.t)) {
      const auto t_ikd0 = Clock::now();
      try {
        MonoVoIkdIndex tree;
        std::vector<MonoVoIkdIndex::Point> pts;
        std::vector<int> lm_of_pt;
        pts.reserve(map_landmarks.size());
        lm_of_pt.reserve(map_landmarks.size());
        for (int i = 0; i < static_cast<int>(map_landmarks.size()); ++i) {
          const cv::Vec3d& pw = map_landmarks[i].pw;
          if (!std::isfinite(pw[0]) || !std::isfinite(pw[1]) || !std::isfinite(pw[2])) continue;
          pts.emplace_back(pw[0], pw[1], pw[2]);
          lm_of_pt.push_back(i);
        }
        if (!pts.empty()) {
          const std::vector<MonoVoIkdIndex::Id> ids = tree.insertBatch(pts);
          std::unordered_map<MonoVoIkdIndex::Id, int> id_to_lm;
          id_to_lm.reserve(ids.size());
          for (size_t i = 0; i < ids.size() && i < lm_of_pt.size(); ++i) id_to_lm[ids[i]] = lm_of_pt[i];
          const int kq = std::min<int>(static_cast<int>(pts.size()), std::max(64, try_n * 12));
          const MonoVoIkdIndex::Point q(last_valid_pose.t[0], last_valid_pose.t[1], last_valid_pose.t[2]);
          const std::vector<MonoVoIkdIndex::Neighbor> nbrs = tree.kNearest(q, static_cast<size_t>(kq));
          if (std::getenv("XJ_IKD_DEBUG")) {
            std::fprintf(stderr, "[ikdreloc] kfs=%d lms=%zu pts=%zu nbrs=%zu kq=%d q=(%.3f,%.3f,%.3f) firstid=%llu\n",
                         nkf, map_landmarks.size(), pts.size(), nbrs.size(), kq, q[0], q[1], q[2],
                         nbrs.empty() ? 0ULL : static_cast<unsigned long long>(nbrs[0].id));
          }
          std::unordered_set<int> near_lm;
          near_lm.reserve(nbrs.size() * 2 + 1);
          for (const auto& nb : nbrs) {
            const auto it = id_to_lm.find(nb.id);
            if (it != id_to_lm.end()) near_lm.insert(it->second);
          }
          f_reloc_ikd_landmarks = static_cast<int>(near_lm.size());
          std::vector<std::pair<int, int>> scored;
          scored.reserve(static_cast<size_t>(nkf));
          for (int ki = 0; ki < nkf; ++ki) {
            int hits = 0;
            for (int lm : map_keyframes[ki].lm_idx) if (lm >= 0 && near_lm.count(lm)) ++hits;
            if (hits > 0) scored.emplace_back(hits, ki);
          }
          std::sort(scored.begin(), scored.end(), [](const std::pair<int, int>& a, const std::pair<int, int>& b) {
            if (a.first != b.first) return a.first > b.first;
            return a.second > b.second;
          });
          std::vector<int> chosen;
          std::vector<unsigned char> used(static_cast<size_t>(nkf), 0);
          for (const auto& sc : scored) {
            if (static_cast<int>(chosen.size()) >= try_n) break;
            if (used[sc.second]) continue;
            used[sc.second] = 1;
            chosen.push_back(sc.second);
            ++f_reloc_ikd_prior_kfs;
          }
          for (int t = 0; t < nkf && static_cast<int>(chosen.size()) < try_n; ++t) {
            const int ki = nkf - 1 - t;
            if (used[ki]) continue;
            used[ki] = 1;
            chosen.push_back(ki);
          }
          if (!chosen.empty()) {
            cand_order.swap(chosen);
            f_reloc_ikd_used = (f_reloc_ikd_prior_kfs > 0);
          }
        }
      } catch (...) {
        f_reloc_ikd_used = false;
        f_reloc_ikd_prior_kfs = 0;
        f_reloc_ikd_landmarks = 0;
      }
      f_reloc_ikd_ms = msSince(t_ikd0);
      if (!f_reloc_ikd_used) {
        cand_order.clear();
        for (int t = 0; t < try_n; ++t) cand_order.push_back(nkf - 1 - t);
      }
    }
    for (int co = 0; co < static_cast<int>(cand_order.size()); ++co) {
      const Keyframe& kf = map_keyframes[cand_order[co]];
      if (kf.desc.empty() || kf.desc.rows < 8 || kf.lm_idx.size() < 8) continue;
      int nassoc_kf = 0;
      for (int x : kf.lm_idx) if (x >= 0) ++nassoc_kf;
      if (nassoc_kf < cfg.reloc_min_matches) continue;
      ++kfs_checked;
      std::vector<std::vector<cv::DMatch>> knn;
      try {
        matcher.knnMatch(cdesc, kf.desc, knn, 2);
      } catch (const cv::Exception&) {
        continue;
      }
      std::vector<cv::Point3d> obj;
      std::vector<cv::Point2d> img;
      std::vector<int> lms;
      std::vector<cv::Point2f> uvs;
      std::vector<unsigned char> seen(map_landmarks.size(), 0);
      for (const auto& m : knn) {
        if (m.size() < 2) continue;
        const cv::DMatch& m0 = m[0];
        const cv::DMatch& m1 = m[1];
        if (m1.distance <= 0.0f || m0.distance > cfg.reloc_ratio * m1.distance) continue;
        const int kk = m0.trainIdx;
        if (kk < 0 || kk >= static_cast<int>(kf.lm_idx.size())) continue;
        const int lm = kf.lm_idx[kk];
        if (lm < 0 || lm >= static_cast<int>(map_landmarks.size())) continue;
        if (seen[lm]) continue;
        seen[lm] = 1;
        const cv::Vec3d& pw = map_landmarks[lm].pw;
        obj.emplace_back(pw[0], pw[1], pw[2]);
        const cv::Point2f& cp = ckps[m0.queryIdx].pt;
        img.emplace_back(cp.x, cp.y);
        lms.push_back(lm);
        uvs.push_back(cp);
      }
      // Fallback: cross-check matching (especially when keyframes have few
      // associated landmarks, so the kNN ratio test has too few candidates).
      if (static_cast<int>(obj.size()) < cfg.reloc_min_matches) {
        std::vector<cv::DMatch> mm;
        try {
          cv::BFMatcher cm(cv::NORM_HAMMING, true);
          cm.match(cdesc, kf.desc, mm);
        } catch (const cv::Exception&) {
          mm.clear();
        }
        obj.clear();
        img.clear();
        lms.clear();
        uvs.clear();
        std::fill(seen.begin(), seen.end(), 0);
        for (const auto& m : mm) {
          if (m.distance > 64.0f) continue;
          const int kk = m.trainIdx;
          if (kk < 0 || kk >= static_cast<int>(kf.lm_idx.size())) continue;
          const int lm = kf.lm_idx[kk];
          if (lm < 0 || lm >= static_cast<int>(map_landmarks.size())) continue;
          if (seen[lm]) continue;
          seen[lm] = 1;
          const cv::Vec3d& pw = map_landmarks[lm].pw;
          obj.emplace_back(pw[0], pw[1], pw[2]);
          const cv::Point2f& cp = ckps[m.queryIdx].pt;
          img.emplace_back(cp.x, cp.y);
          lms.push_back(lm);
          uvs.push_back(cp);
          if (static_cast<int>(obj.size()) >= cfg.reloc_min_matches * 3) break;
        }
      }
      if (static_cast<int>(obj.size()) < cfg.reloc_min_matches) continue;
      cv::Mat rvec, tvec;
      std::vector<int> inl;
      bool ok = false;
      try {
        ok = cv::solvePnPRansac(obj, img, K_geom, dist_zero, rvec, tvec, false, 300,
                                cfg.reloc_reproj_px, 0.999, inl, cv::SOLVEPNP_ITERATIVE);
      } catch (const cv::Exception&) {
        continue;
      }
      if (!ok || static_cast<int>(inl.size()) < cfg.reloc_min_inliers) continue;
      std::vector<cv::Point3d> oi;
      std::vector<cv::Point2d> ii;
      for (int idx : inl) {
        oi.push_back(obj[idx]);
        ii.push_back(img[idx]);
      }
      try {
        cv::solvePnPRefineLM(oi, ii, K_geom, dist_zero, rvec, tvec);
      } catch (const cv::Exception&) {
        continue;
      }
      Pose cand;
      try {
        cand = poseFromRt(rvec, tvec);
      } catch (const cv::Exception&) {
        continue;
      }
      bool finite_pose = finite3(cand.t);
      for (int r = 0; r < 3 && finite_pose; ++r)
        for (int c = 0; c < 3 && finite_pose; ++c)
          if (!std::isfinite(cand.R(r, c))) finite_pose = false;
      if (!finite_pose) continue;
      std::vector<cv::Point2d> proj;
      try {
        cv::projectPoints(obj, rvec, tvec, K_geom, dist_zero, proj);
      } catch (const cv::Exception&) {
        continue;
      }
      if (proj.size() != obj.size()) continue;
      std::vector<BaObs> cand_seeds;
      for (size_t i = 0; i < obj.size(); ++i) {
        const double e = std::hypot(proj[i].x - img[i].x, proj[i].y - img[i].y);
        if (e <= cfg.reloc_reproj_px + 0.5) cand_seeds.push_back(BaObs{lms[i], uvs[i]});
      }
      const int n2 = static_cast<int>(cand_seeds.size());
      if (n2 > best_inl) {
        best_inl = n2;
        best_matches = static_cast<int>(obj.size());
        best_pose = cand;
        best_seeds = std::move(cand_seeds);
      }
      if (best_inl >= cfg.reloc_min_inliers * 2 + 20) break;
    }
    out_kfs = kfs_checked;
    out_matches = best_matches;
    out_inliers = best_inl;
    if (best_inl < cfg.reloc_min_inliers) return false;
    out_pose = best_pose;
    seeds = std::move(best_seeds);
    return true;
  }

  // ---- v2.1 prior-map relocalization & cross-session recovery ----
  // Attempt ORB relocalization against the loaded prior map.  On success adopt
  // the prior map/world (landmarks + keyframe DB + segment/scale), seed tracks
  // from the PnP inliers and fill `out` as a Tracking frame.  Called at the
  // first INITIALIZING frames of a session/reset and on LOST before auto-reset.
  bool tryPriorMapRelocalization(const cv::Mat& gray, int frame, int klt_survived, double track_ms,
                                 double pnp_ms, MonoVoOutput& out) {
    if (!cfg.enable_relocalization || !prior_valid || prior_keyframes.empty() || prior_landmarks.empty())
      return false;
    const auto t0 = Clock::now();
    Pose rpose;
    int rm = 0, ri = 0, rk = 0;
    std::vector<BaObs> seeds;
    const bool ok = attemptRelocalizationAgainst(gray, prior_landmarks, prior_keyframes, rpose, rm, ri, rk, seeds);
    const double rms = msSince(t0);
    f_prior_attempted = true;
    f_prior_matches = rm;
    f_prior_inliers = ri;
    f_prior_kfs = rk;
    f_prior_ms = rms;
    ++prior_attempts_total;
    prior_ms_total += rms;
    if (!ok) return false;
    f_prior_relocalized = true;
    ++prior_successes_total;
    ++map_recoveries_total;
    // ---- adopt the prior map/world (same segment/scale as the saved map) ----
    landmarks = prior_landmarks;
    keyframes = prior_keyframes;
    next_landmark_id = prior_next_landmark_id;
    segment_id = prior_segment_id;
    segment_start_frame = prior_segment_start_frame;
    approx_anchor_valid = false;  // same world restored; no approximate reset anchor needed
    ba_win.clear();
    std::vector<cv::Point2f> rpts;
    std::vector<Track> rtr;
    rpts.reserve(seeds.size());
    rtr.reserve(seeds.size());
    for (const auto& sd : seeds) {
      Track t;
      t.id = next_track_id++;
      t.landmark = sd.lm;
      t.anchor_uv = sd.uv;
      t.anchor_pose = rpose;
      t.anchor_frame = frame;
      t.born_frame = frame;
      t.age_frames = 0;
      rpts.push_back(sd.uv);
      rtr.push_back(t);
    }
    recordFramePose(frame, rpose);
    int newfeat = 0;
    if (!rpts.empty()) appendNewFeatures(gray, rpose, frame, rpts, rtr, newfeat);
    if (cfg.enable_local_ba) {
      std::vector<BaObs> ob;
      ob.reserve(seeds.size());
      for (const auto& sd : seeds) ob.push_back(sd);
      pushBaFrame(frame, rpose, ob);
    }
    int mapped = 0;
    for (const auto& tr : rtr) if (tr.landmark >= 0) ++mapped;
    prev_pts = rpts;
    prev_tracks = rtr;
    prev_gray = gray;
    prev_pose = rpose;
    last_valid_pose = rpose;
    have_pose = true;
    last_good_frame = frame;
    lost_streak = 0;
    phase_init = false;
    need_begin_init = false;
    session_initialized = true;
    if (first_tracking_frame < 0) first_tracking_frame = frame;
    ++tracking_frames;
    out.frame_index = frame;
    out.state = MonoVoState::Tracking;
    out.pose_valid = true;
    setPoseOutput(out, rpose);
    auto& s = out.stats;
    s.klt_survived = klt_survived;
    s.tracked_features = static_cast<int>(rpts.size());
    s.tracked_with_landmark = mapped;
    s.pnp_correspondences = rm;
    s.pnp_inliers = ri;
    s.new_features = newfeat;
    s.track_ms = track_ms;
    s.pnp_ms = pnp_ms;
    fillFeatureOutputs(out, prev_pts, prev_tracks);
    fillCommon(out, false, false);
    return true;
  }

  // ---- v2.1 map persistence (binary "MOEV2MAP" v1) ----
  bool saveMapFile(const std::string& path, std::string& err) const {
    if (landmarks.empty()) {
      err = "empty map: no landmarks to save";
      return false;
    }
    std::ofstream f(path, std::ios::binary);
    if (!f) {
      err = "cannot open map file for write: " + path;
      return false;
    }
    const char magic[8] = {'M', 'O', 'E', 'V', '2', 'M', 'A', 'P'};
    f.write(magic, 8);
    int32_t ver = 1;
    int32_t seg = segment_id, seg_start = segment_start_frame, nnext = next_landmark_id;
    int32_t nlm = static_cast<int32_t>(landmarks.size());
    int32_t nkf = static_cast<int32_t>(keyframes.size());
    writeBin(f, ver);
    writeBin(f, seg);
    writeBin(f, seg_start);
    writeBin(f, nnext);
    writeBin(f, nlm);
    writeBin(f, nkf);
    for (const auto& lm : landmarks) {
      int32_t id = lm.id, obs = lm.observations, cf = lm.created_frame, luf = lm.last_used_frame;
      writeBin(f, id);
      for (int k = 0; k < 3; ++k) writeBin(f, static_cast<double>(lm.pw[k]));
      writeBin(f, obs);
      writeBin(f, cf);
      writeBin(f, luf);
    }
    for (const auto& kf : keyframes) {
      int32_t fi = kf.frame_idx;
      int32_t nk = static_cast<int32_t>(kf.kps.size());
      writeBin(f, fi);
      writeBin(f, nk);
      for (const auto& kp : kf.kps) {
        float x = kp.pt.x, y = kp.pt.y, sz = kp.size, ang = kp.angle, resp = kp.response;
        int32_t oct = kp.octave, cls = kp.class_id;
        writeBin(f, x);
        writeBin(f, y);
        writeBin(f, sz);
        writeBin(f, ang);
        writeBin(f, resp);
        writeBin(f, oct);
        writeBin(f, cls);
      }
      for (int i = 0; i < nk; ++i) {
        int32_t lid = (i < static_cast<int>(kf.lm_idx.size())) ? kf.lm_idx[i] : -1;
        writeBin(f, lid);
      }
      const bool good_desc = (nk > 0 && kf.desc.type() == CV_8U && kf.desc.rows == nk && kf.desc.cols == 32);
      if (good_desc) {
        f.write(reinterpret_cast<const char*>(kf.desc.data), static_cast<std::streamsize>(nk) * 32);
      } else {
        std::vector<unsigned char> zeros(static_cast<size_t>(nk) * 32, 0);
        f.write(reinterpret_cast<const char*>(zeros.data()), static_cast<std::streamsize>(zeros.size()));
      }
    }
    if (!f.good()) {
      err = "write failed: " + path;
      return false;
    }
    return true;
  }

  bool loadMapFile(const std::string& path, std::string& err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
      err = "cannot open map file: " + path;
      return false;
    }
    char magic[8];
    f.read(magic, 8);
    if (!f || std::memcmp(magic, "MOEV2MAP", 8) != 0) {
      err = "bad map magic (not a mono_vo map file): " + path;
      return false;
    }
    int32_t ver = 0;
    if (!readBin(f, ver) || ver != 1) {
      err = "unsupported map version";
      return false;
    }
    int32_t seg = 0, seg_start = 0, nnext = 0, nlm = 0, nkf = 0;
    if (!readBin(f, seg) || !readBin(f, seg_start) || !readBin(f, nnext) || !readBin(f, nlm) || !readBin(f, nkf)) {
      err = "truncated map header";
      return false;
    }
    if (nlm < 0 || nlm > 2000000 || nkf < 0 || nkf > 20000) {
      err = "invalid map counts";
      return false;
    }
    std::vector<Landmark> lms(static_cast<size_t>(nlm));
    for (int i = 0; i < nlm; ++i) {
      int32_t id = -1, obs = 0, cf = -1, luf = -1;
      double x = 0, y = 0, z = 0;
      if (!readBin(f, id) || !readBin(f, x) || !readBin(f, y) || !readBin(f, z) ||
          !readBin(f, obs) || !readBin(f, cf) || !readBin(f, luf)) {
        err = "truncated landmarks";
        return false;
      }
      Landmark lm;
      lm.id = id;
      lm.pw = cv::Vec3d(x, y, z);
      lm.observations = obs;
      lm.created_frame = cf;
      lm.last_used_frame = luf;
      lms[static_cast<size_t>(i)] = lm;
    }
    std::vector<Keyframe> kfs(static_cast<size_t>(nkf));
    for (int i = 0; i < nkf; ++i) {
      int32_t fi = -1, nk = 0;
      if (!readBin(f, fi) || !readBin(f, nk) || nk < 0 || nk > 50000) {
        err = "truncated/invalid keyframe";
        return false;
      }
      Keyframe kf;
      kf.frame_idx = fi;
      kf.kps.resize(static_cast<size_t>(nk));
      for (int k = 0; k < nk; ++k) {
        float x = 0, y = 0, sz = 0, ang = 0, resp = 0;
        int32_t oct = 0, cls = 0;
        if (!readBin(f, x) || !readBin(f, y) || !readBin(f, sz) || !readBin(f, ang) || !readBin(f, resp) ||
            !readBin(f, oct) || !readBin(f, cls)) {
          err = "truncated keypoints";
          return false;
        }
        kf.kps[static_cast<size_t>(k)] = cv::KeyPoint(x, y, sz, ang, resp, oct, cls);
      }
      kf.lm_idx.resize(static_cast<size_t>(nk));
      for (int k = 0; k < nk; ++k) {
        int32_t lid = -1;
        if (!readBin(f, lid)) {
          err = "truncated keyframe associations";
          return false;
        }
        kf.lm_idx[static_cast<size_t>(k)] = lid;
      }
      if (nk > 0) {
        kf.desc.create(nk, 32, CV_8U);
        f.read(reinterpret_cast<char*>(kf.desc.data), static_cast<std::streamsize>(nk) * 32);
        if (!f) {
          err = "truncated descriptors";
          return false;
        }
      }
      kfs[static_cast<size_t>(i)] = std::move(kf);
    }
    prior_landmarks = std::move(lms);
    prior_keyframes = std::move(kfs);
    prior_next_landmark_id = nnext;
    prior_segment_id = seg;
    prior_segment_start_frame = seg_start;
    prior_valid = true;
    prior_init_attempts = 0;
    map_loaded = true;
    map_loaded_landmarks = nlm;
    map_loaded_keyframes = nkf;
    return true;
  }

  // ---- v2.2 loop-closure keyframe DB dump ("MOEV2LOP" v1) ----
  bool saveLoopDBFile(const std::string& path, std::string& err) const {
    if (loop_db.empty()) {
      err = "empty loop DB (enable_loop_closure + keyframes required)";
      return false;
    }
    std::ofstream f(path, std::ios::binary);
    if (!f) {
      err = "cannot open loop DB for write: " + path;
      return false;
    }
    const char magic[8] = {'M', 'O', 'E', 'V', '2', 'L', 'O', 'P'};
    f.write(magic, 8);
    int32_t ver = 1;
    int32_t n = static_cast<int32_t>(loop_db.size());
    writeBin(f, ver);
    writeBin(f, n);
    for (const auto& lk : loop_db) {
      int32_t fi = lk.frame_idx, seg = lk.segment_id;
      writeBin(f, fi);
      writeBin(f, seg);
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) writeBin(f, static_cast<double>(lk.pose.R(r, c)));
      for (int k = 0; k < 3; ++k) writeBin(f, static_cast<double>(lk.pose.t[k]));
      int32_t nk = static_cast<int32_t>(lk.kps.size());
      writeBin(f, nk);
      for (int32_t k = 0; k < nk; ++k) {
        const cv::KeyPoint& kp = lk.kps[static_cast<size_t>(k)];
        float x = kp.pt.x, y = kp.pt.y, sz = kp.size, ang = kp.angle, resp = kp.response;
        int32_t oct = kp.octave, cls = kp.class_id;
        writeBin(f, x);
        writeBin(f, y);
        writeBin(f, sz);
        writeBin(f, ang);
        writeBin(f, resp);
        writeBin(f, oct);
        writeBin(f, cls);
      }
      for (int32_t k = 0; k < nk; ++k) {
        cv::Vec3d p = (static_cast<size_t>(k) < lk.pts3d.size()) ? lk.pts3d[static_cast<size_t>(k)] : cv::Vec3d(0, 0, 0);
        int32_t lm = (static_cast<size_t>(k) < lk.lm_idx.size()) ? lk.lm_idx[static_cast<size_t>(k)] : -1;
        for (int d = 0; d < 3; ++d) writeBin(f, static_cast<double>(p[d]));
        writeBin(f, lm);
      }
      const bool good_desc = (nk > 0 && lk.desc.type() == CV_8U && lk.desc.rows == nk && lk.desc.cols == 32);
      if (good_desc) {
        f.write(reinterpret_cast<const char*>(lk.desc.data), static_cast<std::streamsize>(nk) * 32);
      } else {
        std::vector<unsigned char> zeros(static_cast<size_t>(nk) * 32, 0);
        f.write(reinterpret_cast<const char*>(zeros.data()), static_cast<std::streamsize>(zeros.size()));
      }
    }
    if (!f.good()) {
      err = "write failed: " + path;
      return false;
    }
    return true;
  }

  // ---- output helpers ----
  void convertToRaw(const std::vector<cv::Point2f>& undist, std::vector<cv::Point2f>& raw) const {
    if (!need_undistort) {
      raw = undist;
      return;
    }
    raw.assign(undist.size(), cv::Point2f(0.f, 0.f));
    if (undist.empty()) return;
    std::vector<cv::Point3f> obj;
    obj.reserve(undist.size());
    for (const auto& p : undist) {
      obj.emplace_back(static_cast<float>((p.x - cam.cx) / cam.fx), static_cast<float>((p.y - cam.cy) / cam.fy), 1.0f);
    }
    std::vector<cv::Point2f> proj;
    try {
      cv::projectPoints(obj, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), K_raw, D_raw, proj);
    } catch (const cv::Exception&) {
      raw = undist;
      return;
    }
    if (proj.size() == undist.size()) raw = proj;
  }

  void fillFeatureOutputs(MonoVoOutput& out, const std::vector<cv::Point2f>& pts,
                          const std::vector<Track>& tracks) const {
    std::vector<cv::Point2f> raw;
    convertToRaw(pts, raw);
    const int n = static_cast<int>(pts.size());
    int limit = n;
    if (cfg.max_features_output > 0) limit = std::min(n, cfg.max_features_output);
    out.features2d.reserve(limit);
    out.features2d_undistorted.reserve(limit);
    out.feature_track_ids.reserve(limit);
    out.feature_landmark_ids.reserve(limit);
    out.feature_age_frames.reserve(limit);
    out.feature_has_landmark.reserve(limit);
    for (int i = 0; i < limit; ++i) {
      out.features2d.push_back(raw[i]);
      out.features2d_undistorted.push_back(pts[i]);
      out.feature_track_ids.push_back(tracks[i].id);
      const int lm = tracks[i].landmark;
      out.feature_landmark_ids.push_back(lm >= 0 && lm < static_cast<int>(landmarks.size()) ? landmarks[lm].id : -1);
      out.feature_age_frames.push_back(tracks[i].age_frames);
      out.feature_has_landmark.push_back(lm >= 0 ? 1 : 0);
    }
    // deterministic stride subset of map points for visualisation
    const int total = static_cast<int>(landmarks.size());
    out.map3d.clear();
    if (total <= 0) return;
    int limit_map = total;
    if (cfg.max_map_points_output > 0) limit_map = std::min(total, cfg.max_map_points_output);
    const double step = static_cast<double>(total) / static_cast<double>(limit_map);
    for (int i = 0; i < limit_map; ++i) {
      const int idx = std::min(total - 1, static_cast<int>(std::floor(i * step)));
      const Landmark& lm = landmarks[idx];
      MonoVoPoint3D p;
      p.id = lm.id;
      p.x = static_cast<float>(lm.pw[0]);
      p.y = static_cast<float>(lm.pw[1]);
      p.z = static_cast<float>(lm.pw[2]);
      p.observations = lm.observations;
      p.created_frame = lm.created_frame;
      p.segment_id = segment_id;
      out.map3d.push_back(p);
    }
  }

  void fillCommon(MonoVoOutput& out, bool reset_this, bool lost_this) {
    auto& s = out.stats;
    s.frame_index = out.frame_index;
    s.timestamp_ns = out.timestamp_ns;
    s.map_points = static_cast<int>(landmarks.size());
    s.resets_total = resets_total;
    s.init_restarts_total = init_restarts_total;
    s.first_tracking_frame = first_tracking_frame;
    s.total_init_frames = total_init_frames;
    s.reset_this_frame = reset_this;
    s.lost_this_frame = lost_this;
    s.segment_id = segment_id;
    s.segment_start_frame = segment_start_frame;
    s.dynamic_mask_applied = dyn_active;
    s.dynamic_boxes_used = dyn_boxes_used;
    s.dynamic_mask_px = dyn_mask_px;
    s.klt_rejected_dynamic = dyn_rejected;
    s.dynamic_mask_ms = dyn_mask_ms;
    s.local_ba_ran = f_ba_ran;
    s.ba_iterations = f_ba_iters;
    s.ba_poses = f_ba_poses;
    s.ba_landmarks = f_ba_lms;
    s.ba_observations = f_ba_obs;
    s.ba_cost_before = f_ba_cost_before;
    s.ba_cost_after = f_ba_cost_after;
    s.ba_ms = f_ba_ms;
    s.local_ba_runs_total = ba_runs_total;
    s.local_ba_ms_total = ba_ms_total;
    s.reloc_attempted = f_reloc_attempted;
    s.relocalized = f_relocalized;
    s.reloc_matches = f_reloc_matches;
    s.reloc_inliers = f_reloc_inliers;
    s.reloc_keyframes_checked = f_reloc_kfs;
    s.reloc_ms = f_reloc_ms;
    s.reloc_attempts_total = reloc_attempts;
    s.reloc_successes_total = reloc_successes;
    s.reloc_ms_total = reloc_ms_total;
    s.keyframes_stored = static_cast<int>(keyframes.size());
    s.reloc_ikd_used = f_reloc_ikd_used;
    s.reloc_ikd_prior_kfs = f_reloc_ikd_prior_kfs;
    s.reloc_ikd_landmarks = f_reloc_ikd_landmarks;
    s.reloc_ikd_ms = f_reloc_ikd_ms;
    s.map_loaded = map_loaded;
    s.map_loaded_landmarks = map_loaded_landmarks;
    s.map_loaded_keyframes = map_loaded_keyframes;
    s.prior_reloc_attempted = f_prior_attempted;
    s.prior_relocalized = f_prior_relocalized;
    s.prior_reloc_matches = f_prior_matches;
    s.prior_reloc_inliers = f_prior_inliers;
    s.prior_reloc_kfs = f_prior_kfs;
    s.prior_reloc_ms = f_prior_ms;
    s.prior_reloc_attempts_total = prior_attempts_total;
    s.prior_reloc_successes_total = prior_successes_total;
    s.prior_reloc_ms_total = prior_ms_total;
    s.map_recoveries_total = map_recoveries_total;
    s.loop_db_keyframes = static_cast<int>(loop_db.size());
    s.init_attempt_frames = (phase_init && init_start_frame >= 0) ? (out.frame_index - init_start_frame + 1) : 0;
    out.initialized = session_initialized;
    out.segment_id = segment_id;
    out.segment_start_frame = segment_start_frame;
    out.approx_anchor_valid = approx_anchor_valid;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.R_old_new[r * 3 + c] = approx_old_new_pose.R(r, c);
    out.t_old_new[0] = approx_old_new_pose.t[0];
    out.t_old_new[1] = approx_old_new_pose.t[1];
    out.t_old_new[2] = approx_old_new_pose.t[2];
  }

  void setPoseOutput(MonoVoOutput& out, const Pose& p) {
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.R_wc[r * 3 + c] = p.R(r, c);
    out.t_wc[0] = p.t[0];
    out.t_wc[1] = p.t[1];
    out.t_wc[2] = p.t[2];
  }

  MonoVoOutput makeError(const cv::Mat& raw, int64_t ts, const std::string& why) {
    MonoVoOutput out;
    out.state = MonoVoState::Error;
    out.pose_valid = false;
    out.frame_index = frame_counter;
    out.timestamp_ns = ts;
    out.camera = cfg.camera;
    out.geometry_K = geometry_K_arr;
    setPoseOutput(out, have_pose ? last_valid_pose : Pose());
    out.stats.frame_index = out.frame_index;
    out.stats.timestamp_ns = ts;
    out.stats.map_points = static_cast<int>(landmarks.size());
    out.stats.resets_total = resets_total;
    out.stats.init_restarts_total = init_restarts_total;
    out.stats.first_tracking_frame = first_tracking_frame;
    out.stats.total_init_frames = total_init_frames;
    out.stats.local_ba_runs_total = ba_runs_total;
    out.stats.local_ba_ms_total = ba_ms_total;
    out.stats.reloc_attempts_total = reloc_attempts;
    out.stats.reloc_successes_total = reloc_successes;
    out.stats.reloc_ms_total = reloc_ms_total;
    out.stats.keyframes_stored = static_cast<int>(keyframes.size());
    out.stats.map_loaded = map_loaded;
    out.stats.map_loaded_landmarks = map_loaded_landmarks;
    out.stats.map_loaded_keyframes = map_loaded_keyframes;
    out.stats.prior_reloc_attempts_total = prior_attempts_total;
    out.stats.prior_reloc_successes_total = prior_successes_total;
    out.stats.prior_reloc_ms_total = prior_ms_total;
    out.stats.map_recoveries_total = map_recoveries_total;
    out.stats.loop_db_keyframes = static_cast<int>(loop_db.size());
    out.stats.segment_id = segment_id;
    out.stats.segment_start_frame = segment_start_frame;
    out.segment_id = segment_id;
    out.segment_start_frame = segment_start_frame;
    out.approx_anchor_valid = approx_anchor_valid;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.R_old_new[r * 3 + c] = approx_old_new_pose.R(r, c);
    out.t_old_new[0] = approx_old_new_pose.t[0];
    out.t_old_new[1] = approx_old_new_pose.t[1];
    out.t_old_new[2] = approx_old_new_pose.t[2];
    out.message = why;
    last_error = why;
    (void)raw;
    return out;
  }
};

// ---------------------------------------------------------------------------
// MonoVoEngine public methods
// ---------------------------------------------------------------------------
MonoVoEngine::MonoVoEngine(const MonoVoConfig& config) : impl_(new Impl(config)) {}
MonoVoEngine::~MonoVoEngine() = default;
MonoVoEngine::MonoVoEngine(MonoVoEngine&&) noexcept = default;
MonoVoEngine& MonoVoEngine::operator=(MonoVoEngine&&) noexcept = default;

void MonoVoEngine::reset() {
  if (!impl_) return;
  Impl& I = *impl_;
  I.frame_counter = -1;
  I.session_initialized = false;
  I.phase_init = true;
  I.need_begin_init = true;
  I.init_start_frame = -1;
  I.init_ref_count = 0;
  I.lost_streak = 0;
  I.clearMap();
  I.prev_pose = Pose();
  I.last_valid_pose = Pose();
  I.have_pose = false;
  I.next_track_id = 0;
  I.next_landmark_id = 0;
  I.resets_total = 0;
  I.init_restarts_total = 0;
  I.first_tracking_frame = -1;
  I.total_init_frames = 0;
  I.tracking_frames = 0;
  I.init_frames = 0;
  I.lost_frames = 0;
  I.reset_frames = 0;
  I.init_success_count = 0;
  I.last_error.clear();
  I.segment_id = 0;
  I.segment_start_frame = 0;
  I.last_good_frame = -1;
  I.reset_anchors.clear();
  I.approx_anchor_valid = false;
  I.approx_old_new_pose = Pose();
  I.dyn_mask_undist.release();
  I.dyn_active = false;
  I.dyn_boxes_used = 0;
  I.dyn_mask_px = 0;
  I.dyn_rejected = 0;
  I.dyn_mask_ms = 0.0;
  I.f_ba_ran = false;
  I.f_ba_iters = 0;
  I.f_ba_poses = 0;
  I.f_ba_lms = 0;
  I.f_ba_obs = 0;
  I.f_ba_cost_before = 0.0;
  I.f_ba_cost_after = 0.0;
  I.f_ba_ms = 0.0;
  I.f_reloc_attempted = false;
  I.f_relocalized = false;
  I.f_reloc_matches = 0;
  I.f_reloc_inliers = 0;
  I.f_reloc_kfs = 0;
  I.f_reloc_ms = 0.0;
  I.f_reloc_ikd_used = false;
  I.f_reloc_ikd_prior_kfs = 0;
  I.f_reloc_ikd_landmarks = 0;
  I.f_reloc_ikd_ms = 0.0;
  I.f_prior_attempted = false;
  I.f_prior_relocalized = false;
  I.f_prior_matches = 0;
  I.f_prior_inliers = 0;
  I.f_prior_kfs = 0;
  I.f_prior_ms = 0.0;
  I.ba_runs_total = 0;
  I.ba_ms_total = 0.0;
  I.reloc_attempts = 0;
  I.reloc_successes = 0;
  I.reloc_ms_total = 0.0;
  I.prior_attempts_total = 0;
  I.prior_successes_total = 0;
  I.prior_ms_total = 0.0;
  I.map_recoveries_total = 0;
  I.prior_init_attempts = 0;
  I.loop_db.clear();
  I.prev_gray.release();
  I.gray_buf.release();
}

const MonoVoConfig& MonoVoEngine::config() const { return impl_->cfg; }
bool MonoVoEngine::initialized() const { return impl_->session_initialized; }
int MonoVoEngine::landmarkCount() const { return static_cast<int>(impl_->landmarks.size()); }
int MonoVoEngine::frameCount() const { return impl_->frame_counter + 1; }
int MonoVoEngine::resetsTotal() const { return impl_->resets_total; }
std::vector<MonoVoResetAnchor> MonoVoEngine::resetAnchors() const { return impl_->reset_anchors; }
std::string MonoVoEngine::lastError() const { return impl_->last_error; }

bool MonoVoEngine::saveMap(const std::string& path, std::string* error) const {
  std::string err;
  if (!impl_) {
    if (error) *error = "engine is null";
    return false;
  }
  const bool ok = impl_->saveMapFile(path, err);
  if (!ok && error) *error = err;
  return ok;
}

bool MonoVoEngine::loadMap(const std::string& path, std::string* error) {
  std::string err;
  if (!impl_) {
    if (error) *error = "engine is null";
    return false;
  }
  const bool ok = impl_->loadMapFile(path, err);
  if (!ok && error) *error = err;
  return ok;
}

bool MonoVoEngine::relocalizeFromMap(const cv::Mat& gray, MonoVoOutput* out) {
  if (!impl_ || gray.empty()) return false;
  Impl& I = *impl_;
  const int f = I.frame_counter + 1;
  MonoVoOutput tmp;
  tmp.frame_index = f;
  tmp.timestamp_ns = 0;
  tmp.camera = I.cfg.camera;
  tmp.geometry_K = I.geometry_K_arr;
  if (!I.tryPriorMapRelocalization(gray, f, 0, 0.0, 0.0, tmp)) return false;
  I.frame_counter = f;
  tmp.stats.process_ms = 0.0;
  if (out) *out = tmp;
  return true;
}

bool MonoVoEngine::saveLoopDB(const std::string& path, std::string* error) const {
  std::string err;
  if (!impl_) {
    if (error) *error = "engine is null";
    return false;
  }
  const bool ok = impl_->saveLoopDBFile(path, err);
  if (!ok && error) *error = err;
  return ok;
}

MonoVoOutput MonoVoEngine::processImpl(const cv::Mat& raw_gray, std::int64_t timestamp_ns,
                                       const std::vector<MonoVoDynamicBox>* dynamic_boxes,
                                       const cv::Mat* dynamic_mask) {
  Impl& I = *impl_;
  const auto t_all0 = Clock::now();
  MonoVoOutput out;
  out.timestamp_ns = timestamp_ns;
  out.camera = I.cfg.camera;
  out.geometry_K = I.geometry_K_arr;

  // ---- per-frame dynamic diagnostics reset ----
  I.dyn_mask_undist.release();
  I.dyn_active = false;
  I.dyn_boxes_used = 0;
  I.dyn_mask_px = 0;
  I.dyn_rejected = 0;
  I.dyn_mask_ms = 0.0;
  // per-frame v2.0 BA/relocalization diagnostics (session totals are kept separately)
  I.f_ba_ran = false;
  I.f_ba_iters = 0;
  I.f_ba_poses = 0;
  I.f_ba_lms = 0;
  I.f_ba_obs = 0;
  I.f_ba_cost_before = 0.0;
  I.f_ba_cost_after = 0.0;
  I.f_ba_ms = 0.0;
  I.f_reloc_attempted = false;
  I.f_relocalized = false;
  I.f_reloc_matches = 0;
  I.f_reloc_inliers = 0;
  I.f_reloc_kfs = 0;
  I.f_reloc_ms = 0.0;
  I.f_reloc_ikd_used = false;
  I.f_reloc_ikd_prior_kfs = 0;
  I.f_reloc_ikd_landmarks = 0;
  I.f_reloc_ikd_ms = 0.0;
  I.f_prior_attempted = false;
  I.f_prior_relocalized = false;
  I.f_prior_matches = 0;
  I.f_prior_inliers = 0;
  I.f_prior_kfs = 0;
  I.f_prior_ms = 0.0;

  // ---- input validation (never throw from process for bad input) ----
  if (raw_gray.empty() || raw_gray.type() != CV_8UC1 || raw_gray.cols != I.cam.width ||
      raw_gray.rows != I.cam.height) {
    std::string why = "invalid frame: expected CV_8UC1 " + std::to_string(I.cam.width) + "x" +
                      std::to_string(I.cam.height);
    if (!raw_gray.empty())
      why += " got type=" + std::to_string(raw_gray.type()) + " " + std::to_string(raw_gray.cols) + "x" +
             std::to_string(raw_gray.rows);
    return I.makeError(raw_gray, timestamp_ns, why);
  }

  // ---- optional dynamic-object mask (task-30), built in RAW input pixel frame ----
  // No boxes/mask -> this whole block is skipped -> old code path bit-for-bit.
  if ((dynamic_boxes != nullptr && !dynamic_boxes->empty()) ||
      (dynamic_mask != nullptr && !dynamic_mask->empty())) {
    const auto t_m0 = Clock::now();
    cv::Mat rawMask(I.cam.height, I.cam.width, CV_8UC1, cv::Scalar(0));
    int used = 0;
    if (dynamic_mask != nullptr && !dynamic_mask->empty()) {
      if (dynamic_mask->type() != CV_8UC1 || dynamic_mask->cols != I.cam.width ||
          dynamic_mask->rows != I.cam.height) {
        return I.makeError(raw_gray, timestamp_ns,
                           "invalid dynamic_mask: expected CV_8UC1 of camera width x height");
      }
      dynamic_mask->copyTo(rawMask);  // already raw input pixel frame
    } else {
      const float pad = static_cast<float>(I.cfg.dynamic_box_pad_px);
      for (const auto& b : *dynamic_boxes) {
        if (!std::isfinite(b.x1) || !std::isfinite(b.y1) || !std::isfinite(b.x2) || !std::isfinite(b.y2))
          continue;
        const float sx = b.normalized ? static_cast<float>(I.cam.width) : 1.0f;
        const float sy = b.normalized ? static_cast<float>(I.cam.height) : 1.0f;
        const float xa = std::min(b.x1, b.x2) * sx - pad;
        const float xb = std::max(b.x1, b.x2) * sx + pad;
        const float ya = std::min(b.y1, b.y2) * sy - pad;
        const float yb = std::max(b.y1, b.y2) * sy + pad;
        const int ix1 = std::max(0, static_cast<int>(std::floor(xa)));
        const int iy1 = std::max(0, static_cast<int>(std::floor(ya)));
        const int ix2 = std::min(I.cam.width - 1, static_cast<int>(std::ceil(xb)));
        const int iy2 = std::min(I.cam.height - 1, static_cast<int>(std::ceil(yb)));
        if (ix2 < ix1 || iy2 < iy1) continue;
        cv::rectangle(rawMask, cv::Point(ix1, iy1), cv::Point(ix2, iy2), cv::Scalar(255), cv::FILLED);
        ++used;
      }
    }
    const int area = cv::countNonZero(rawMask);
    if (area > 0) {
      if (I.need_undistort) {
        // mapx/mapy map undistorted pixel -> raw pixel, so raw mask -> undistorted mask.
        cv::Mat dynU;
        cv::remap(rawMask, dynU, I.mapx, I.mapy, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
        I.dyn_mask_undist = dynU;
      } else {
        I.dyn_mask_undist = rawMask;
      }
      I.dyn_active = true;
      I.dyn_mask_px = area;
      I.dyn_boxes_used = used;
    }
    I.dyn_mask_ms = msSince(t_m0);
  }

  const int frame = ++I.frame_counter;
  out.frame_index = frame;

  // ---- undistortion to geometry pinhole frame ----
  cv::Mat gray = raw_gray;
  if (I.need_undistort) {
    try {
      // IMPORTANT: remap into a fresh buffer every frame.  prev_gray keeps
      // the previous frame alive through cv::Mat ref-counting; reusing one
      // shared gray_buf would overwrite prev_gray with the current frame and
      // make KLT see identical images (zero flow -> monocular init never gets
      // parallax).  This was the EuRoC "parallax=0, never initializes" bug.
      cv::Mat undist;
      cv::remap(raw_gray, undist, I.mapx, I.mapy, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
      gray = undist;
    } catch (const cv::Exception& e) {
      return I.makeError(raw_gray, timestamp_ns, std::string("undistort failed: ") + e.what());
    }
  }
  if (gray.cols != I.cam.width || gray.rows != I.cam.height || gray.type() != CV_8UC1)
    return I.makeError(raw_gray, timestamp_ns, "internal: geometry image is invalid");

  try {
    // =====================================================================
    // State machine
    // =====================================================================
    // Start a fresh init segment (first frame of the session, or after reset()).
    if (I.need_begin_init) {
      I.beginInit(gray, frame);
      // fall through to the initialization reporting below (do not try init on the reference frame)
    }

    // v2.1: at the start of a session / reset segment, try the loaded prior map
    // (cross-session relocalization) before starting a fresh two-view init.
    if (I.phase_init && I.cfg.enable_relocalization && I.prior_valid && I.prior_init_attempts < 3) {
      ++I.prior_init_attempts;
      if (I.tryPriorMapRelocalization(gray, frame, 0, 0.0, 0.0, out)) {
        out.stats.process_ms = msSince(t_all0);
        return out;
      }
    }

    if (I.phase_init && frame == I.init_start_frame) {
      // First frame of an initialization segment: only reference features.
      out.state = MonoVoState::Initializing;
      out.pose_valid = false;
      I.setPoseOutput(out, Pose());
      auto& s = out.stats;
      s.klt_survived = 0;
      s.tracked_features = static_cast<int>(I.prev_pts.size());
      s.tracked_with_landmark = 0;
      s.new_features = static_cast<int>(I.prev_pts.size());
      s.new_landmarks = 0;
      s.init_attempt_frames = 1;
      s.init_parallax_px = 0.0;
      s.init_tri_angle_deg = 0.0;
      I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
      I.fillCommon(out, false, false);
      ++I.init_frames;
      ++I.total_init_frames;
      s.process_ms = msSince(t_all0);
      return out;
    }

    if (I.phase_init) {
      // ---- INITIALIZING: sequential KLT from reference; try two-view init ----
      const auto t_k0 = Clock::now();
      Impl::KltResult kr = I.trackKlt(I.prev_gray, gray, I.prev_pts, I.prev_tracks);
      const double track_ms = msSince(t_k0);
      I.dyn_rejected = kr.rejected_dynamic;
      const int S = static_cast<int>(kr.pts.size());
      std::vector<Track> cur_tracks;
      cur_tracks.reserve(S);
      for (int idx : kr.prev_idx) {
        Track tr = I.prev_tracks[idx];
        tr.age_frames += 1;
        cur_tracks.push_back(tr);
      }

      const int min_keep = std::max(I.cfg.init_min_tracked, I.init_ref_count / 3);
      if (S < min_keep) {
        // Too few tracks from the reference: restart the init reference here.
        ++I.init_restarts_total;
        I.beginInit(gray, frame);
        out.state = MonoVoState::Initializing;
        out.pose_valid = false;
        I.setPoseOutput(out, Pose());
        auto& s = out.stats;
        s.klt_survived = S;
        s.tracked_features = static_cast<int>(I.prev_pts.size());
        s.new_features = static_cast<int>(I.prev_pts.size());
        s.init_attempt_frames = 1;
        s.track_ms = track_ms;
        s.process_ms = msSince(t_all0);
        I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
        I.fillCommon(out, false, false);
        ++I.init_frames;
        ++I.total_init_frames;
        return out;
      }

      Impl::InitTry it;
      const bool enough_gap = (frame - I.init_start_frame) >= I.cfg.init_min_frames;
      double tri_ms = 0.0;
      if (enough_gap) {
        const auto t_i0 = Clock::now();
        it = I.tryInit(kr.pts, cur_tracks);
        tri_ms = msSince(t_i0);
      } else {
        std::vector<double> disp(S);
        for (int i = 0; i < S; ++i)
          disp[i] = std::hypot(kr.pts[i].x - cur_tracks[i].anchor_uv.x, kr.pts[i].y - cur_tracks[i].anchor_uv.y);
        it.parallax_px = medianOf(disp);
      }

      if (it.ok) {
        // ---- two-view initialization succeeded: build the initial map ----
        I.landmarks.clear();
        I.next_landmark_id = 0;
        const Pose pose_cur = it.pose_cur;
        std::vector<int> lm_of_surv(S, -1);
        std::vector<double> reproj_errs;
        for (int s : it.surv_idx) {
          const TriResult& tr = it.tri[s];
          if (!tr.ok) continue;
          Landmark lm;
          lm.id = I.next_landmark_id++;
          lm.pw = tr.pw;
          lm.observations = 2;
          lm.created_frame = frame;
          lm.last_used_frame = frame;
          I.landmarks.push_back(lm);
          lm_of_surv[s] = static_cast<int>(I.landmarks.size()) - 1;
          reproj_errs.push_back(tr.reproj_b);
        }
        std::vector<cv::Point2f> kept_pts;
        std::vector<Track> kept_tracks;
        kept_pts.reserve(it.surv_idx.size());
        kept_tracks.reserve(it.surv_idx.size());
        for (int s : it.surv_idx) {
          Track tr = cur_tracks[s];
          tr.landmark = lm_of_surv[s];
          tr.anchor_uv = tr.anchor_uv;  // reference observation
          tr.anchor_pose = Pose();      // world == reference camera frame
          tr.anchor_frame = I.init_start_frame;
          kept_pts.push_back(kr.pts[s]);
          kept_tracks.push_back(tr);
        }
        // ---- v2.0 local BA: initial window (init reference frame + current frame) ----
        if (I.cfg.enable_local_ba) {
          std::vector<Impl::BaObs> ref_obs, cur_obs;
          for (int s : it.surv_idx) {
            const int lm = lm_of_surv[s];
            if (lm < 0) continue;
            ref_obs.push_back(Impl::BaObs{lm, cur_tracks[s].anchor_uv});
            cur_obs.push_back(Impl::BaObs{lm, kr.pts[s]});
          }
          I.ba_win.clear();
          I.recordFramePose(I.init_start_frame, Pose());
          I.recordFramePose(frame, pose_cur);
          if (I.init_start_frame != frame) I.pushBaFrame(I.init_start_frame, Pose(), ref_obs);
          I.pushBaFrame(frame, pose_cur, cur_obs);
        }
        // ---- v2.0 ORB keyframe database: init reference + current frame ----
        if (I.cfg.enable_relocalization || I.cfg.enable_loop_closure) {
          std::vector<cv::Point2f> ref_pts_kf;
          std::vector<Track> ref_tr_kf;
          for (int s : it.surv_idx) {
            const int lm = lm_of_surv[s];
            if (lm < 0) continue;
            Track tt;
            tt.landmark = lm;
            ref_tr_kf.push_back(tt);
            ref_pts_kf.push_back(cur_tracks[s].anchor_uv);
          }
          I.addKeyframe(I.init_ref_gray, I.init_start_frame, Pose(), ref_pts_kf, ref_tr_kf);
          std::vector<cv::Point2f> cur_pts_kf;
          std::vector<Track> cur_tr_kf;
          for (size_t i = 0; i < kept_pts.size() && i < kept_tracks.size(); ++i) {
            if (kept_tracks[i].landmark >= 0) {
              cur_pts_kf.push_back(kept_pts[i]);
              cur_tr_kf.push_back(kept_tracks[i]);
            }
          }
          I.addKeyframe(gray, frame, pose_cur, cur_pts_kf, cur_tr_kf);
        }
        int new_feat = 0;
        I.appendNewFeatures(gray, pose_cur, frame, kept_pts, kept_tracks, new_feat);

        I.prev_pts = kept_pts;
        I.prev_tracks = kept_tracks;
        I.prev_gray = gray;
        I.prev_pose = pose_cur;
        I.last_valid_pose = pose_cur;
        I.have_pose = true;
        I.last_good_frame = frame;
        I.phase_init = false;
        I.need_begin_init = false;
        I.lost_streak = 0;
        I.session_initialized = true;
        if (I.first_tracking_frame < 0) I.first_tracking_frame = frame;
        ++I.init_success_count;
        ++I.tracking_frames;

        out.state = MonoVoState::Tracking;
        out.pose_valid = true;
        I.setPoseOutput(out, pose_cur);

        auto& s = out.stats;
        s.klt_survived = S;
        s.tracked_features = static_cast<int>(kept_tracks.size());
        int mapped = 0;
        for (const auto& tr : kept_tracks) if (tr.landmark >= 0) ++mapped;
        s.tracked_with_landmark = mapped;
        s.new_features = new_feat;
        s.new_landmarks = static_cast<int>(I.landmarks.size());
        s.init_attempt_frames = frame - I.init_start_frame;
        s.init_parallax_px = it.parallax_px;
        s.init_tri_angle_deg = it.tri_angle_deg;
        s.reproj_rmse_px = 0.0;
        s.reproj_median_px = 0.0;
        if (!reproj_errs.empty()) {
          double s2 = 0.0;
          for (double e : reproj_errs) s2 += e * e;
          s.reproj_rmse_px = std::sqrt(s2 / reproj_errs.size());
          s.reproj_median_px = medianOf(reproj_errs);
        }
        s.track_ms = track_ms;
        s.triangulation_ms = tri_ms;
        s.process_ms = msSince(t_all0);
        I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
        I.fillCommon(out, false, false);
        return out;
      }

      // ---- init attempt failed: continue / maybe restart reference ----
      if (frame - I.init_start_frame + 1 >= I.cfg.init_max_frames) {
        ++I.init_restarts_total;
        I.beginInit(gray, frame);
        out.state = MonoVoState::Initializing;
        out.pose_valid = false;
        I.setPoseOutput(out, Pose());
        auto& s = out.stats;
        s.klt_survived = S;
        s.tracked_features = static_cast<int>(I.prev_pts.size());
        s.new_features = static_cast<int>(I.prev_pts.size());
        s.init_attempt_frames = 1;
        s.track_ms = track_ms;
        s.triangulation_ms = tri_ms;
        s.process_ms = msSince(t_all0);
        I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
        I.fillCommon(out, false, false);
        ++I.init_frames;
        ++I.total_init_frames;
        return out;
      }

      I.prev_pts = kr.pts;
      I.prev_tracks = cur_tracks;
      I.prev_gray = gray;
      out.state = MonoVoState::Initializing;
      out.pose_valid = false;
      I.setPoseOutput(out, Pose());
      auto& s = out.stats;
      s.klt_survived = S;
      s.tracked_features = S;
      s.tracked_with_landmark = 0;
      s.new_features = 0;
      s.new_landmarks = 0;
      s.init_attempt_frames = frame - I.init_start_frame + 1;
      s.init_parallax_px = it.parallax_px;
      s.init_tri_angle_deg = it.tri_angle_deg;
      s.track_ms = track_ms;
      s.triangulation_ms = tri_ms;
      s.process_ms = msSince(t_all0);
      I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
      I.fillCommon(out, false, false);
      ++I.init_frames;
      ++I.total_init_frames;
      return out;
    }

    // ---- TRACKING ----
    const auto t_k0 = Clock::now();
    Impl::KltResult kr = I.trackKlt(I.prev_gray, gray, I.prev_pts, I.prev_tracks);
    const double track_ms = msSince(t_k0);
    I.dyn_rejected = kr.rejected_dynamic;
    const int S = static_cast<int>(kr.pts.size());

    // Build PnP correspondences from survivors that already have a landmark.
    std::vector<cv::Point3d> obj;
    std::vector<cv::Point2d> img;
    std::vector<int> corr_of_surv(S, -1);
    std::vector<int> surv_of_corr;
    std::vector<Track> surv_tracks;
    surv_tracks.reserve(S);
    for (int s = 0; s < S; ++s) {
      Track tr = I.prev_tracks[kr.prev_idx[s]];
      tr.age_frames += 1;
      surv_tracks.push_back(tr);
      const int lm = tr.landmark;
      if (lm >= 0 && lm < static_cast<int>(I.landmarks.size())) {
        corr_of_surv[s] = static_cast<int>(obj.size());
        surv_of_corr.push_back(s);
        const cv::Vec3d& pw = I.landmarks[lm].pw;
        obj.emplace_back(pw[0], pw[1], pw[2]);
        img.emplace_back(kr.pts[s].x, kr.pts[s].y);
      }
    }

    const auto t_p0 = Clock::now();
    Impl::PnpResult pr;
    if (S >= I.cfg.min_tracked_features && static_cast<int>(obj.size()) >= I.cfg.pnp_min_inliers)
      pr = I.solvePose(obj, img, I.prev_pose);
    const double pnp_ms = msSince(t_p0);

    if (!pr.ok) {
      // ---- tracking failed this frame ----
      // ---- v2.0: try ORB keyframe relocalization BEFORE declaring LOST / reset ----
      if (I.cfg.enable_relocalization && !I.keyframes.empty()) {
        const auto t_r0 = Clock::now();
        Pose rpose;
        int rmatches = 0, rinl = 0, rkfs = 0;
        std::vector<Impl::BaObs> rseeds;
        const bool rok = I.attemptRelocalization(gray, frame, rpose, rmatches, rinl, rkfs, rseeds);
        const double rms = msSince(t_r0);
        I.f_reloc_attempted = true;
        I.f_reloc_kfs = rkfs;
        I.f_reloc_matches = rmatches;
        I.f_reloc_inliers = rinl;
        I.f_reloc_ms = rms;
        ++I.reloc_attempts;
        I.reloc_ms_total += rms;
        if (rok) {
          I.f_relocalized = true;
          ++I.reloc_successes;
          std::vector<cv::Point2f> rpts;
          std::vector<Track> rtr;
          rpts.reserve(rseeds.size());
          rtr.reserve(rseeds.size());
          for (const auto& sd : rseeds) {
            Track t;
            t.id = I.next_track_id++;
            t.landmark = sd.lm;
            t.anchor_uv = sd.uv;
            t.anchor_pose = rpose;
            t.anchor_frame = frame;
            t.born_frame = frame;
            t.age_frames = 0;
            rpts.push_back(sd.uv);
            rtr.push_back(t);
          }
          I.recordFramePose(frame, rpose);
          int newfeat = 0;
          if (!rpts.empty()) I.appendNewFeatures(gray, rpose, frame, rpts, rtr, newfeat);
          if (I.cfg.enable_local_ba) {
            std::vector<Impl::BaObs> ob;
            ob.reserve(rseeds.size());
            for (const auto& sd : rseeds) ob.push_back(sd);
            I.pushBaFrame(frame, rpose, ob);
          }
          int mapped = 0;
          for (const auto& tr : rtr) if (tr.landmark >= 0) ++mapped;
          I.prev_pts = rpts;
          I.prev_tracks = rtr;
          I.prev_gray = gray;
          I.prev_pose = rpose;
          I.last_valid_pose = rpose;
          I.have_pose = true;
          I.last_good_frame = frame;
          I.lost_streak = 0;
          I.phase_init = false;
          I.need_begin_init = false;
          I.session_initialized = true;
          if (I.first_tracking_frame < 0) I.first_tracking_frame = frame;
          ++I.tracking_frames;
          out.state = MonoVoState::Tracking;
          out.pose_valid = true;
          I.setPoseOutput(out, rpose);
          auto& s = out.stats;
          s.klt_survived = S;
          s.tracked_features = static_cast<int>(rpts.size());
          s.tracked_with_landmark = mapped;
          s.pnp_correspondences = rmatches;
          s.pnp_inliers = rinl;
          s.new_features = newfeat;
          s.track_ms = track_ms;
          s.pnp_ms = pnp_ms;
          s.process_ms = msSince(t_all0);
          I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
          I.fillCommon(out, false, false);
          return out;
        }
      }
      // v2.1: before declaring LOST/auto-reset, try the loaded prior map (old map/world).
      // On success the prior map is adopted and the old world/scale is restored without a reset.
      if (I.cfg.enable_relocalization && I.prior_valid) {
        if (I.tryPriorMapRelocalization(gray, frame, S, track_ms, pnp_ms, out)) {
          out.stats.process_ms = msSince(t_all0);
          return out;
        }
      }
      ++I.lost_streak;
      if (I.lost_streak >= I.cfg.max_lost_frames) {
        // auto reset: clear map, start a new initialization segment at this frame
        // v2.1: retain the outgoing map as a prior map so the following INITIALIZING frames can
        // try to recover the old world/scale instead of starting from scratch (diagnostic; only
        // used when enable_relocalization && no prior map was loaded/retained yet).
        if (I.cfg.enable_relocalization && !I.prior_valid && !I.keyframes.empty() && !I.landmarks.empty()) {
          I.prior_landmarks = I.landmarks;
          I.prior_keyframes = I.keyframes;
          I.prior_next_landmark_id = I.next_landmark_id;
          I.prior_segment_id = I.segment_id;
          I.prior_segment_start_frame = I.segment_start_frame;
          I.prior_valid = true;
        }
        // task-30: record approximate cross-reset anchor (diagnostic only; NOT a loop closure).
        I.approx_old_new_pose = I.have_pose ? I.last_valid_pose : Pose();
        {
          MonoVoResetAnchor ra;
          ra.from_segment = I.segment_id;
          ra.to_segment = I.segment_id + 1;
          ra.reset_frame = frame;
          ra.origin_frame = frame;
          ra.last_good_frame = I.last_good_frame;
          ra.gap_frames = (I.last_good_frame >= 0) ? (frame - I.last_good_frame) : -1;
          for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) ra.R_old_new[r * 3 + c] = I.approx_old_new_pose.R(r, c);
          ra.t_old_new[0] = I.approx_old_new_pose.t[0];
          ra.t_old_new[1] = I.approx_old_new_pose.t[1];
          ra.t_old_new[2] = I.approx_old_new_pose.t[2];
          ra.approximate = true;
          I.reset_anchors.push_back(ra);
        }
        I.approx_anchor_valid = true;
        ++I.segment_id;
        I.last_good_frame = -1;
        ++I.resets_total;
        ++I.reset_frames;
        I.beginInit(gray, frame);
        I.lost_streak = 0;
        out.state = MonoVoState::Reset;
        out.pose_valid = false;
        I.setPoseOutput(out, I.have_pose ? I.last_valid_pose : Pose());
        out.message = "auto reset after consecutive tracking failures";
        auto& s = out.stats;
        s.klt_survived = S;
        s.tracked_features = static_cast<int>(I.prev_pts.size());
        s.new_features = static_cast<int>(I.prev_pts.size());
        s.pnp_correspondences = static_cast<int>(obj.size());
        s.pnp_inliers = 0;
        s.init_attempt_frames = 1;
        s.track_ms = track_ms;
        s.pnp_ms = pnp_ms;
        s.process_ms = msSince(t_all0);
        I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
        I.fillCommon(out, true, false);
        return out;
      }
      // keep all KLT survivors (mapped or not) for another attempt next frame
      I.prev_pts = kr.pts;
      I.prev_tracks = surv_tracks;
      I.prev_gray = gray;
      out.state = MonoVoState::Lost;
      out.pose_valid = false;
      I.setPoseOutput(out, I.have_pose ? I.last_valid_pose : Pose());
      auto& s = out.stats;
      s.klt_survived = S;
      s.tracked_features = S;
      int mapped = 0;
      for (const auto& tr : surv_tracks) if (tr.landmark >= 0) ++mapped;
      s.tracked_with_landmark = mapped;
      s.pnp_correspondences = static_cast<int>(obj.size());
      s.pnp_inliers = 0;
      s.reproj_rmse_px = 0.0;
      s.reproj_median_px = 0.0;
      s.track_ms = track_ms;
      s.pnp_ms = pnp_ms;
      s.process_ms = msSince(t_all0);
      I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
      I.fillCommon(out, false, true);
      ++I.lost_frames;
      return out;
    }

    // ---- PnP succeeded ----
    Pose new_pose = pr.pose;
    std::vector<cv::Point2f> kept_pts;
    std::vector<Track> kept_tracks;
    kept_pts.reserve(S);
    kept_tracks.reserve(S);
    std::vector<double> inlier_errs;
    for (int s = 0; s < S; ++s) {
      Track tr = surv_tracks[s];
      const int ci = corr_of_surv[s];
      if (ci >= 0) {
        if (!pr.keep[ci]) continue;  // mapped but geometric outlier -> drop
        const int lm = tr.landmark;
        if (lm >= 0 && lm < static_cast<int>(I.landmarks.size())) {
          ++I.landmarks[lm].observations;
          I.landmarks[lm].last_used_frame = frame;
        }
        inlier_errs.push_back(pr.errs[ci]);
        kept_pts.push_back(kr.pts[s]);
        kept_tracks.push_back(tr);
      } else {
        // unmapped track: keep while anchor is not too old; can be triangulated below
        if (frame - tr.anchor_frame <= I.cfg.tri_max_anchor_age) {
          kept_pts.push_back(kr.pts[s]);
          kept_tracks.push_back(tr);
        }
      }
    }

    // ---- anchor-based triangulation of unmapped tracks ----
    const auto t_t0 = Clock::now();
    int new_landmarks = 0;
    for (size_t i = 0; i < kept_tracks.size(); ++i) {
      Track& tr = kept_tracks[i];
      if (tr.landmark >= 0) continue;
      if (frame - tr.anchor_frame < I.cfg.tri_min_anchor_gap_frames) continue;
      const TriResult tri = I.triangulate(tr.anchor_uv, tr.anchor_pose, kept_pts[i], new_pose);
      if (!tri.ok || tri.angle_deg < I.cfg.tri_min_angle_deg) continue;
      Landmark lm;
      lm.id = I.next_landmark_id++;
      lm.pw = tri.pw;
      lm.observations = 2;
      lm.created_frame = frame;
      lm.last_used_frame = frame;
      I.landmarks.push_back(lm);
      tr.landmark = static_cast<int>(I.landmarks.size()) - 1;
      ++new_landmarks;
    }
    const double tri_ms = msSince(t_t0);

    // ---- v2.0 sliding-window local BA (optional; default OFF = 1.2 behaviour) ----
    if (I.cfg.enable_local_ba) {
      std::vector<Impl::BaObs> cur_obs;
      cur_obs.reserve(kept_tracks.size());
      for (size_t i = 0; i < kept_tracks.size(); ++i) {
        const Track& tr = kept_tracks[i];
        if (tr.landmark >= 0) cur_obs.push_back(Impl::BaObs{tr.landmark, kept_pts[i]});
      }
      // For landmarks newly triangulated in this frame, also record their anchor-frame observation if still in window.
      for (size_t i = 0; i < kept_tracks.size(); ++i) {
        const Track& tr = kept_tracks[i];
        if (tr.landmark < 0) continue;
        if (tr.landmark < static_cast<int>(I.landmarks.size()) &&
            I.landmarks[tr.landmark].created_frame == frame && tr.anchor_frame != frame) {
          I.addBaObservation(tr.anchor_frame, tr.landmark, tr.anchor_uv);
        }
      }
      I.recordFramePose(frame, new_pose);
      I.pushBaFrame(frame, new_pose, cur_obs);
      if (static_cast<int>(I.ba_win.size()) >= 3 && (frame % I.cfg.ba_every_n_frames == 0)) {
        const auto t_b0 = Clock::now();
        Impl::BaResult br = I.runLocalBa();
        const double ba_ms = msSince(t_b0);
        I.f_ba_ran = br.ran;
        I.f_ba_iters = br.iterations;
        I.f_ba_poses = br.poses;
        I.f_ba_lms = br.landmarks;
        I.f_ba_obs = br.observations;
        I.f_ba_cost_before = br.cost_before;
        I.f_ba_cost_after = br.cost_after;
        I.f_ba_ms = ba_ms;
        if (br.ran) {
          ++I.ba_runs_total;
          I.ba_ms_total += ba_ms;
          new_pose = I.ba_win.back().pose;  // optimized current pose
          for (auto& tr : kept_tracks) {
            if (tr.anchor_frame >= 0 && tr.anchor_frame < static_cast<int>(I.frame_pose_hist.size()))
              tr.anchor_pose = I.frame_pose_hist[tr.anchor_frame];
          }
        }
      }
    }

    // ---- detect new features (anchor = current pose) to top up ----
    const auto t_n0 = Clock::now();
    int new_features = 0;
    I.appendNewFeatures(gray, new_pose, frame, kept_pts, kept_tracks, new_features);
    const double new_ms = msSince(t_n0);
    // ---- v2.0 ORB keyframe database (tracking) ----
    if ((I.cfg.enable_relocalization || I.cfg.enable_loop_closure) &&
        (frame % I.cfg.reloc_keyframe_every_frames == 0)) {
      I.addKeyframe(gray, frame, new_pose, kept_pts, kept_tracks);
    }

    I.prev_pts = kept_pts;
    I.prev_tracks = kept_tracks;
    I.prev_gray = gray;
    I.prev_pose = new_pose;
    I.last_valid_pose = new_pose;
    I.have_pose = true;
    I.last_good_frame = frame;
    I.lost_streak = 0;
    ++I.tracking_frames;

    out.state = MonoVoState::Tracking;
    out.pose_valid = true;
    I.setPoseOutput(out, new_pose);

    auto& s = out.stats;
    s.klt_survived = S;
    s.tracked_features = static_cast<int>(kept_tracks.size());
    int mapped = 0;
    for (const auto& tr : kept_tracks) if (tr.landmark >= 0) ++mapped;
    s.tracked_with_landmark = mapped;
    s.pnp_correspondences = static_cast<int>(obj.size());
    s.pnp_inliers = pr.n_inliers;
    s.new_features = new_features;
    s.new_landmarks = new_landmarks;
    s.reproj_rmse_px = pr.rmse;
    s.reproj_median_px = pr.median;
    s.track_ms = track_ms;
    s.pnp_ms = pnp_ms;
    s.triangulation_ms = tri_ms + new_ms;
    s.process_ms = msSince(t_all0);
    I.fillFeatureOutputs(out, I.prev_pts, I.prev_tracks);
    I.fillCommon(out, false, false);
    return out;
  } catch (const cv::Exception& e) {
    return I.makeError(raw_gray, timestamp_ns, std::string("OpenCV exception: ") + e.what());
  } catch (const std::exception& e) {
    return I.makeError(raw_gray, timestamp_ns, std::string("exception: ") + e.what());
  }
}

// ---------------------------------------------------------------------------
// Public process() overloads.  Empty boxes / empty mask take the exact same
// code path as process(gray, ts) (no mask -> old behaviour unchanged).
// ---------------------------------------------------------------------------
MonoVoOutput MonoVoEngine::process(const cv::Mat& gray, std::int64_t timestamp_ns) {
  return processImpl(gray, timestamp_ns, nullptr, nullptr);
}

MonoVoOutput MonoVoEngine::process(const cv::Mat& gray, std::int64_t timestamp_ns,
                                   const std::vector<MonoVoDynamicBox>& dynamic_boxes) {
  return processImpl(gray, timestamp_ns, dynamic_boxes.empty() ? nullptr : &dynamic_boxes, nullptr);
}

MonoVoOutput MonoVoEngine::process(const cv::Mat& gray, std::int64_t timestamp_ns,
                                   const cv::Mat& dynamic_mask) {
  return processImpl(gray, timestamp_ns, nullptr, dynamic_mask.empty() ? nullptr : &dynamic_mask);
}

}  // namespace mono_vo
}  // namespace xunjing
