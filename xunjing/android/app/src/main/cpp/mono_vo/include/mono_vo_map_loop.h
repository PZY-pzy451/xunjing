// mono_vo_map_loop.h -- v24-C: post-processing loop closure + Sim3 + 6-DoF pose graph
// for a SAVED map (map.json + dense_keyframes.json + keyframes/*.jpg [+ trajectory]).
//
// ============================ HONEST SCOPE / 诚实边界 ============================
// * This is POST-PROCESSING ONLY.  It does NOT run inside MonoVoEngine::process(),
//   does NOT feed corrections into live tracking / Stream VIO, and does NOT change
//   any live map.  It reads one saved map directory and writes corrected files.
// * It is NOT the v17 host600 offline DEMO loop DB pipeline.  It works directly on
//   a current saved map: ORB features -> local 3-D points triangulated from a
//   keyframe's temporal neighbour using the known VO poses -> ORB match to a
//   non-adjacent keyframe -> PnP-RANSAC + LM -> cross-segment Sim3 (Umeyama) ->
//   6-DoF pose-graph Gauss-Newton (numeric Jacobians + Huber + line search) ->
//   corrected keyframes/trajectory.
// * No GT is read or used.  Monocular scale is arbitrary; a cross-segment Sim3 is
//   an estimated relative scale, not a metric calibration.
// * Candidate rule: only frame gap >= min_frame_gap (default 70) and keyframe index
//   gap >= min_kf_gap (default 8) are considered; verified pairs are further NMS'd
//   to best per (new keyframe, old segment).  A purely forward map with no revisit
//   can legitimately yield ZERO accepted loops (then corrected == original and
//   optimized=false; nothing is faked).
// * Works with one segment (all segment_id=0) or with explicit segment_id fields in
//   dense_keyframes.json frames (or trajectory rows).  For cross-segment maps the
//   2-D-2-D / local-3D PnP measurement is expressed in the old segment's world;
//   Umeyama fits new-segment -> old-segment Sim3; the pose graph then optimises all
//   keyframes (segment 0 = gauge/reference).
// * Synthetic revisit fixtures used for tests are labelled synthetic by the test
//   harness; numbers from them are NOT real-world loop/ATE claims.
// ==================================================================================

#pragma once

#include "mini_json.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>

namespace xunjing {
namespace mono_vo {

struct MonoVoMapLoopOptions {
  bool optimize = true;
  bool verbose = false;
  bool allow_same_segment = true;  // spatial-revisit-gated same-segment loops
  bool allow_cross_segment = true; // cross-segment loops (Sim3 alignment)
  int min_frame_gap = 70;          // frames (not keyframe indices) between a loop pair
  int min_kf_gap = 8;              // keyframe index gap (same segment)
  // Spatial-revisit gate for SAME-SEGMENT pairs.  A forward-only walk can have
  // overlapping views at >70 frames apart, but those are NOT revisits and adding
  // them as loop edges can worsen the trajectory (v24 host GT check: 16 such
  // forward-only "loops" made EuRoC Sim3 RMSE 16.13 -> 18.24 mm).  Therefore a
  // same-segment pair must come back near the old place after a long path:
  //   path_len >= same_seg_path_min_mult * median_step
  //   direct_dist <= revisit_max_direct_steps * median_step
  //   path_len >= revisit_min_path_ratio * direct_dist
  double same_seg_path_min_mult = 3.5;
  double revisit_max_direct_steps = 3.0;
  double revisit_min_path_ratio = 1.8;
  int revisit_gate_rejected = 0;
  int odom_max_gap_frames = 36;    // consecutive KFs farther than this are not odom edges
  int orb_features = 1200;
  int max_local_points = 360;      // local 3-D seed points per old keyframe
  // Temporal neighbour used to triangulate the local 3-D seeds.  A small gap
  // (adjacent KF) gives a tiny baseline (~0.46 VO units in the 40KF record)
  // and poorly constrained depths; using ~6 KFs (~18 frames) gives ~8-12 deg
  // parallax and much better PnP translation observability (v24 host tested).
  int local_neighbor_kf_gap = 6;
  float knn_ratio = 0.78f;
  int min_matches = 18;
  int ransac_iterations = 500;
  float ransac_reproj_px = 4.0f;
  double ransac_confidence = 0.999;
  int min_inliers = 18;
  double min_inlier_ratio = 0.30;
  double max_inlier_rms_px = 2.5;
  double min_parallax_deg = 0.8;
  double min_depth = 0.05;
  double max_depth = 200.0;
  double loop_weight_cap = 2.0;
  double loop_weight_inliers_div = 30.0;
  double huber_delta = 0.25;
  double gn_damping = 1e-2;
  int gn_max_iterations = 18;
  double gn_eps = 1e-6;
  int max_candidate_pairs = 900;
};

struct MonoVoMapLoopEdge {
  int old_frame = -1;
  int new_frame = -1;
  int old_kf_index = -1;
  int new_kf_index = -1;
  int old_seg = 0;
  int new_seg = 0;
  int matches = 0;
  int inliers = 0;
  double inlier_ratio = 0.0;
  double rms_px = 0.0;
};

struct MonoVoMapLoopResult {
  bool ok = false;
  std::string error;
  std::string map_id;
  std::string map_dir;
  std::string out_dir;
  std::string note;
  int keyframes = 0;
  int segments = 0;
  int candidate_pairs = 0;
  int revisit_gate_rejected = 0;
  int verified_pairs = 0;
  int accepted_loops = 0;
  bool optimized = false;
  int graph_nodes = 0;
  int odom_edges = 0;
  int loop_edges = 0;
  int gn_iterations = 0;
  double graph_cost_before = 0.0;
  double graph_cost_after = 0.0;
  int corrected_rows = 0;
  int corrected_keyframes = 0;
  double runtime_ms = 0.0;
  std::vector<MonoVoMapLoopEdge> loops;
  std::map<int, double> segment_scale_to_ref0;
  std::string out_json;
  std::string out_trajectory_tum;
  std::string out_keyframes_json;
};

namespace map_loop_detail {

using Mat4 = Eigen::Matrix4d;
constexpr double kPi = 3.14159265358979323846;

inline Mat4 invT(const Mat4& T) {
  Mat4 O = Mat4::Identity();
  O.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  O.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return O;
}
inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0;
  return m;
}
inline Eigen::Matrix3d so3Exp(const Eigen::Vector3d& w) {
  const double th = w.norm();
  if (th < 1e-12) return Eigen::Matrix3d::Identity() + skew(w);
  return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
inline Eigen::Vector3d so3Log(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  const double th = std::acos(c);
  if (th < 1e-8) {
    return 0.5 * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  }
  if (th > 3.13) {
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
  }
  const double k = th / (2.0 * std::sin(th));
  return k * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}
inline Mat4 poseExp(const Eigen::Matrix<double, 6, 1>& d) {
  Mat4 T = Mat4::Identity();
  T.block<3, 3>(0, 0) = so3Exp(d.head<3>());
  T.block<3, 1>(0, 3) = d.tail<3>();
  return T;
}
inline double rotAngleDeg(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c) * 180.0 / kPi;
}
// residual = [so3_log(E.R), E.t] with E = inv(meas) * node
inline Eigen::Matrix<double, 6, 1> resUnary(const Mat4& T_meas, const Mat4& T_node) {
  const Mat4 E = invT(T_meas) * T_node;
  Eigen::Matrix<double, 6, 1> r;
  r.head<3>() = so3Log(E.block<3, 3>(0, 0));
  r.tail<3>() = E.block<3, 1>(0, 3);
  return r;
}
inline Eigen::Matrix<double, 6, 1> resOdom(const Mat4& T_meas, const Mat4& Ti, const Mat4& Tj) {
  const Mat4 E = invT(T_meas) * invT(Ti) * Tj;
  Eigen::Matrix<double, 6, 1> r;
  r.head<3>() = so3Log(E.block<3, 3>(0, 0));
  r.tail<3>() = E.block<3, 1>(0, 3);
  return r;
}
struct Sim3 {
  double s = 1.0;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};
inline Mat4 sim3Apply(const Sim3& S, const Mat4& T) {
  Mat4 O = Mat4::Identity();
  O.block<3, 3>(0, 0) = S.R * T.block<3, 3>(0, 0);
  O.block<3, 1>(0, 3) = S.s * (S.R * T.block<3, 1>(0, 3)) + S.t;
  return O;
}
inline bool umeyama(const std::vector<Eigen::Vector3d>& src, const std::vector<Eigen::Vector3d>& dst,
                    Eigen::Matrix3d& R, Eigen::Vector3d& t, double& s) {
  const int n = static_cast<int>(src.size());
  if (n < 3 || static_cast<int>(dst.size()) != n) return false;
  Eigen::Vector3d mu_e = Eigen::Vector3d::Zero(), mu_g = Eigen::Vector3d::Zero();
  for (int i = 0; i < n; ++i) { mu_e += src[i]; mu_g += dst[i]; }
  mu_e /= n; mu_g /= n;
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  double denom = 0.0;
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d xe = src[i] - mu_e;
    const Eigen::Vector3d xg = dst[i] - mu_g;
    H += xe * xg.transpose();
    denom += xe.squaredNorm();
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix3d U = svd.matrixU();
  const Eigen::Matrix3d V = svd.matrixV();
  const Eigen::Vector3d S = svd.singularValues();
  Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
  D(2, 2) = ((V * U.transpose()).determinant() < 0.0) ? -1.0 : 1.0;
  R = V * D * U.transpose();
  s = 1.0;
  if (denom > 1e-15) s = (S[0] + S[1] + S[2] * D(2, 2)) / denom;
  t = mu_g - s * (R * mu_e);
  return std::isfinite(s) && s > 1e-9;
}
inline double medianOf(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return (n & 1) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
inline std::string jsonEscape(const std::string& s) {
  std::ostringstream o;
  for (unsigned char c : s) {
    switch (c) {
      case '"': o << "\\\""; break;
      case '\\': o << "\\\\"; break;
      case '\n': o << "\\n"; break;
      case '\r': o << "\\r"; break;
      case '\t': o << "\\t"; break;
      default:
        if (c < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o << b; }
        else o << static_cast<char>(c);
    }
  }
  return o.str();
}
inline std::string fnum(double v) {
  if (!std::isfinite(v)) return "0";
  std::ostringstream o; o << std::setprecision(10) << v; return o.str();
}
inline bool fileExists(const std::string& p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}
inline bool dirExists(const std::string& p) {
  struct stat st;
  return stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}
inline bool ensureDir(const std::string& p) {
  if (p.empty() || dirExists(p)) return true;
  std::string cur;
  for (size_t i = 0; i < p.size(); ++i) {
    cur.push_back(p[i]);
    if (p[i] == '/' && cur.size() > 1) { mkdir(cur.c_str(), 0777); }
  }
  mkdir(p.c_str(), 0777);
  return dirExists(p);
}
inline bool readText(const std::string& p, std::string& out) {
  std::ifstream in(p, std::ios::binary);
  if (!in) return false;
  in.seekg(0, std::ios::end);
  const std::streamoff n = in.tellg();
  in.seekg(0, std::ios::beg);
  if (n < 0) return false;
  out.resize(static_cast<size_t>(n));
  if (n > 0) in.read(&out[0], n);
  return true;
}
inline std::string baseName(const std::string& p) {
  const size_t k = p.find_last_of("/\\");
  return k == std::string::npos ? p : p.substr(k + 1);
}
inline std::string dirName(const std::string& p) {
  const size_t k = p.find_last_of("/\\");
  return k == std::string::npos ? std::string(".") : p.substr(0, k);
}
inline bool parseVec3(const mini_json::Value& v, Eigen::Vector3d& out) {
  if (!v.isArray() || v.size() < 3) return false;
  out = Eigen::Vector3d(v[0].asNumber(), v[1].asNumber(), v[2].asNumber());
  return out.allFinite();
}
inline bool parseMat4(const mini_json::Value& obj, Mat4& T) {
  const auto& r = obj["Rwc"];
  if (!r.isArray() || r.size() < 9) return false;
  Eigen::Vector3d t;
  if (!parseVec3(obj["twc"], t)) return false;
  T = Mat4::Identity();
  for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) T(a, b) = r[static_cast<size_t>(a * 3 + b)].asNumber();
  T.block<3, 1>(0, 3) = t;
  return T.allFinite();
}

struct KF {
  int idx = -1;
  int frame = -1;
  int seg = 0;
  double ts = 0.0;
  Mat4 T = Mat4::Identity();
  cv::Mat K;   // 3x3 CV_64F
  cv::Mat D;   // 1x5 CV_64F
  std::string image;
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
};
struct TrajRow {
  int frame = -1;
  int seg = 0;
  double ts = 0.0;
  Mat4 T = Mat4::Identity();
};
struct LocalSeed {
  int old_kp = -1;
  Eigen::Vector3d Xw = Eigen::Vector3d::Zero();
};
struct VerifiedLoop {
  int old_i = -1, new_i = -1;
  int matches = 0, inliers = 0;
  double ratio = 0.0, rms = 0.0;
  Mat4 T_pnp = Mat4::Identity();
};
struct OdomEdge { int i = -1, j = -1; Mat4 meas = Mat4::Identity(); };
struct LoopEdge { int node = -1; Mat4 meas = Mat4::Identity(); double weight = 1.0; };

inline int segmentOf(const mini_json::Value& v, int fallback) {
  if (v.find("segment_id") != nullptr) return static_cast<int>(v["segment_id"].asNumber(fallback));
  if (v.find("seg") != nullptr) return static_cast<int>(v["seg"].asNumber(fallback));
  return fallback;
}

inline bool loadInputs(const std::string& mapDir, std::vector<KF>& kfs,
                       std::vector<TrajRow>& traj, std::string& mapId, std::string& err) {
  std::string mt, dt;
  const std::string mapPath = mapDir + "/map.json";
  const std::string dkPath = mapDir + "/dense_keyframes.json";
  if (!readText(mapPath, mt)) { err = "cannot read " + mapPath; return false; }
  if (!readText(dkPath, dt)) { err = "cannot read " + dkPath; return false; }
  mini_json::Value mv, dv;
  try {
    mv = mini_json::Parser(mt).parse();
    dv = mini_json::Parser(dt).parse();
  } catch (const std::exception& e) { err = std::string("JSON parse error: ") + e.what(); return false; }
  mapId = mv["id"].asString();
  if (mapId.empty()) mapId = dv["map_id"].asString();
  if (mapId.empty()) mapId = "saved_map";
  const auto& tv = mv["trajectory"];
  if (tv.isArray()) {
    for (size_t i = 0; i < tv.size(); ++i) {
      const auto& r = tv[i];
      TrajRow tr;
      tr.frame = static_cast<int>(r["frame"].asNumber(-1));
      if (tr.frame < 0) continue;
      tr.seg = segmentOf(r, 0);
      tr.ts = r["ts_ns"].asNumber(0.0) * 1e-9;
      if (!parseMat4(r, tr.T)) continue;
      traj.push_back(tr);
    }
  }
  const auto& frames = dv["frames"];
  if (!frames.isArray() || frames.size() < 2) { err = "dense_keyframes.json has <2 frames"; return false; }
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto& f = frames[i];
    KF k;
    k.idx = static_cast<int>(i);
    k.frame = static_cast<int>(f["frame"].asNumber(-1));
    k.ts = f["ts_ns"].asNumber(0.0) * 1e-9;
    if (k.frame < 0 || !parseMat4(f, k.T)) { err = "dense keyframe " + std::to_string(i) + " has invalid frame/pose"; return false; }
    int seg = -1;
    if (f.find("segment_id") != nullptr || f.find("seg") != nullptr) seg = segmentOf(f, 0);
    if (seg < 0) {
      for (const auto& tr : traj) if (tr.frame == k.frame) { seg = tr.seg; break; }
    }
    k.seg = seg < 0 ? 0 : seg;
    // K: accept K (3x3 array) or K_row_major (9 array)
    cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
    const auto& ka = f["K_row_major"];
    const auto& kk = f["K"];
    if (ka.isArray() && ka.size() >= 9) {
      for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) K.at<double>(r, c) = ka[static_cast<size_t>(r * 3 + c)].asNumber();
    } else if (kk.isArray() && kk.size() >= 3) {
      for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) K.at<double>(r, c) = kk[static_cast<size_t>(r)][static_cast<size_t>(c)].asNumber();
    } else { err = "dense keyframe " + std::to_string(i) + " missing K"; return false; }
    k.K = K;
    cv::Mat D = cv::Mat::zeros(1, 5, CV_64F);
    const auto& da = f["D"];
    if (da.isArray()) for (size_t d = 0; d < da.size() && d < 5; ++d) D.at<double>(0, static_cast<int>(d)) = da[d].asNumber();
    k.D = D;
    std::string rel = f["image_rel"].asString();
    if (rel.empty()) rel = f["image"].asString();
    if (rel.empty()) rel = "keyframes/frame_" + std::to_string(k.frame) + ".jpg";
    std::string p = mapDir + "/" + rel;
    if (!fileExists(p)) p = mapDir + "/keyframes/" + baseName(rel);
    if (!fileExists(p)) p = mapDir + "/" + baseName(rel);
    if (!fileExists(p)) {
      // tolerate record layout where dense json lives separately from captured keyframes
      err = "keyframe image missing for frame " + std::to_string(k.frame) + ": " + mapDir + "/" + rel;
      return false;
    }
    k.image = p;
    kfs.push_back(std::move(k));
  }
  std::sort(kfs.begin(), kfs.end(), [](const KF& a, const KF& b) { return a.frame < b.frame; });
  for (int i = 0; i < static_cast<int>(kfs.size()); ++i) kfs[i].idx = i;
  if (kfs.size() < 3) { err = "need >=3 keyframes"; return false; }
  return true;
}

inline bool extractFeatures(std::vector<KF>& kfs, int orbFeatures, std::string& err) {
  try {
    cv::Ptr<cv::ORB> orb = cv::ORB::create(orbFeatures, 1.2f, 8, 31, 0, 2, cv::ORB::HARRIS_SCORE, 31, 18);
    for (auto& k : kfs) {
      cv::Mat im = cv::imread(k.image, cv::IMREAD_GRAYSCALE);
      if (im.empty()) { err = "cannot read image " + k.image; return false; }
      k.kps.clear(); k.desc.release();
      orb->detectAndCompute(im, cv::noArray(), k.kps, k.desc);
      if (k.desc.empty() || k.kps.size() < 40) { err = "too few ORB features in " + k.image; return false; }
    }
  } catch (const cv::Exception& e) { err = std::string("ORB exception: ") + e.what(); return false; }
  return true;
}

inline bool twoRay(const Eigen::Vector3d& r1, const Eigen::Vector3d& ray2,
                   const Eigen::Matrix3d& Rrel, const Eigen::Vector3d& trel, double& l1, double& l2) {
  // p2 = Rrel*p1 + trel ; p1=l1*r1, p2=l2*ray2
  // [Rrel*r1, -ray2] [l1,l2]^T = -trel
  const Eigen::Vector3d a = Rrel * r1;
  const Eigen::Vector3d rhs = -trel;
  const double a11 = a.dot(a), a12 = -a.dot(ray2), a22 = ray2.dot(ray2);
  const double b1 = a.dot(rhs), b2 = -ray2.dot(rhs);
  const double det = a11 * a22 - a12 * a12;
  if (std::abs(det) < 1e-12) return false;
  l1 = (b1 * a22 - a12 * b2) / det;
  l2 = (a11 * b2 - a12 * b1) / det;
  return std::isfinite(l1) && std::isfinite(l2);
}

inline bool buildLocalSeeds(const KF& a, const KF& nb, const MonoVoMapLoopOptions& opt,
                            std::vector<LocalSeed>& out) {
  out.clear();
  if (a.desc.empty() || nb.desc.empty()) return false;
  const Eigen::Matrix3d Ra = a.T.block<3, 3>(0, 0), Rb = nb.T.block<3, 3>(0, 0);
  const Eigen::Vector3d ta = a.T.block<3, 1>(0, 3), tb = nb.T.block<3, 1>(0, 3);
  const Eigen::Matrix3d Rrel = Rb.transpose() * Ra;            // camera a -> camera b
  const Eigen::Vector3d trel = Rb.transpose() * (ta - tb);
  if (trel.norm() < 1e-5) return false;
  cv::BFMatcher bf(cv::NORM_HAMMING, false);
  std::vector<std::vector<cv::DMatch>> knn;
  bf.knnMatch(a.desc, nb.desc, knn, 2);
  std::vector<std::pair<int, int>> corr;
  corr.reserve(knn.size());
  std::set<int> usedB;
  for (const auto& m : knn) {
    if (m.size() != 2) continue;
    if (!(m[0].distance < opt.knn_ratio * m[1].distance)) continue;
    if (usedB.count(m[0].trainIdx)) continue;
    usedB.insert(m[0].trainIdx);
    corr.emplace_back(m[0].queryIdx, m[0].trainIdx);
  }
  if (corr.size() < 12) return false;
  // Cap before triangulation (cheap disparity pre-sort to prefer real parallax).
  std::sort(corr.begin(), corr.end(), [&](const std::pair<int, int>& x, const std::pair<int, int>& y) {
    const double dx = cv::norm(a.kps[x.first].pt - nb.kps[x.second].pt);
    const double dy = cv::norm(a.kps[y.first].pt - nb.kps[y.second].pt);
    return dx > dy;
  });
  if (static_cast<int>(corr.size()) > opt.max_local_points * 2) corr.resize(opt.max_local_points * 2);
  std::vector<cv::Point2f> pa, pb;
  for (const auto& c : corr) { pa.push_back(a.kps[c.first].pt); pb.push_back(nb.kps[c.second].pt); }
  std::vector<cv::Point2f> ua, ub;
  try {
    cv::undistortPoints(pa, ua, a.K, a.D);
    cv::undistortPoints(pb, ub, nb.K, nb.D);
  } catch (const cv::Exception&) { return false; }
  for (size_t j = 0; j < corr.size() && static_cast<int>(out.size()) < opt.max_local_points; ++j) {
    const Eigen::Vector3d r1(ua[j].x, ua[j].y, 1.0);
    const Eigen::Vector3d ray2(ub[j].x, ub[j].y, 1.0);
    double l1 = 0, l2 = 0;
    if (!twoRay(r1, ray2, Rrel, trel, l1, l2)) continue;
    if (!(l1 > opt.min_depth && l2 > opt.min_depth && l1 < opt.max_depth && l2 < opt.max_depth)) continue;
    const Eigen::Vector3d d1 = r1.normalized();
    const Eigen::Vector3d d2 = (Rrel.transpose() * ray2).normalized(); // same point direction expressed in camera a
    double c = std::max(-1.0, std::min(1.0, d1.dot(d2)));
    const double par = std::acos(c) * 180.0 / kPi;
    if (par < opt.min_parallax_deg || par > 60.0) continue;
    const Eigen::Vector3d Xc = r1 * l1;
    LocalSeed s;
    s.old_kp = corr[j].first;
    s.Xw = Ra * Xc + ta;
    if (!s.Xw.allFinite()) continue;
    out.push_back(s);
  }
  return out.size() >= 8;
}

inline int nextLocalNeighbour(const std::vector<KF>& kfs, int i, int gap) {
  const KF& a = kfs[i];
  gap = std::max(1, gap);
  const int cands[4] = {i + gap, i - gap, i + 2 * gap, i - 2 * gap};
  for (int c : cands) {
    if (c < 0 || c >= static_cast<int>(kfs.size())) continue;
    if (kfs[c].seg != a.seg) continue;
    const int fg = std::abs(kfs[c].frame - a.frame);
    if (fg > 72 || fg < 6) continue;
    return c;
  }
  return -1;
}

inline bool estimateLoop(const KF& oldk, const KF& nw, const std::vector<LocalSeed>& seeds,
                         const MonoVoMapLoopOptions& opt, VerifiedLoop& out) {
  if (seeds.empty() || oldk.desc.empty() || nw.desc.empty()) return false;
  cv::BFMatcher bf(cv::NORM_HAMMING, false);
  std::vector<std::vector<cv::DMatch>> knn;
  bf.knnMatch(oldk.desc, nw.desc, knn, 2);
  std::set<int> usedNew;
  std::vector<std::pair<int, int>> matches; // (old idx, new idx)
  for (const auto& m : knn) {
    if (m.size() != 2) continue;
    if (!(m[0].distance < opt.knn_ratio * m[1].distance)) continue;
    if (usedNew.count(m[0].trainIdx)) continue;
    usedNew.insert(m[0].trainIdx);
    matches.emplace_back(m[0].queryIdx, m[0].trainIdx);
  }
  if (static_cast<int>(matches.size()) < opt.min_matches) return false;
  std::vector<int> seedByKp(oldk.kps.size(), -1);
  for (int i = 0; i < static_cast<int>(seeds.size()); ++i) {
    if (seeds[i].old_kp >= 0 && seeds[i].old_kp < static_cast<int>(seedByKp.size())) seedByKp[seeds[i].old_kp] = i;
  }
  std::vector<cv::Point3d> obj;
  std::vector<cv::Point2d> img;
  for (const auto& m : matches) {
    if (m.first < 0 || m.first >= static_cast<int>(seedByKp.size())) continue;
    const int si = seedByKp[m.first];
    if (si < 0) continue;
    const Eigen::Vector3d& X = seeds[si].Xw;
    obj.emplace_back(X.x(), X.y(), X.z());
    img.emplace_back(nw.kps[m.second].pt.x, nw.kps[m.second].pt.y);
  }
  if (static_cast<int>(obj.size()) < opt.min_matches) return false;
  cv::Mat rvec, tvec, inl;
  try {
    const bool ok = cv::solvePnPRansac(obj, img, nw.K, nw.D, rvec, tvec, false, opt.ransac_iterations,
                                       opt.ransac_reproj_px, opt.ransac_confidence, inl,
                                       cv::SOLVEPNP_ITERATIVE);
    if (!ok || inl.empty()) return false;
  } catch (const cv::Exception&) { return false; }
  cv::Mat inl1 = inl.reshape(1, 1);
  if (inl1.cols < opt.min_inliers) return false;
  std::vector<cv::Point3d> objI;
  std::vector<cv::Point2d> imgI;
  for (int k = 0; k < inl1.cols; ++k) {
    const int q = inl1.at<int>(0, k);
    if (q < 0 || q >= static_cast<int>(obj.size())) continue;
    objI.push_back(obj[q]); imgI.push_back(img[q]);
  }
  if (static_cast<int>(objI.size()) < opt.min_inliers) return false;
  try { cv::solvePnPRefineLM(objI, imgI, nw.K, nw.D, rvec, tvec); } catch (const cv::Exception&) { return false; }
  std::vector<cv::Point2d> proj;
  try { cv::projectPoints(objI, rvec, tvec, nw.K, nw.D, proj); } catch (const cv::Exception&) { return false; }
  if (proj.size() != objI.size()) return false;
  double s2 = 0.0;
  for (size_t k = 0; k < objI.size(); ++k) {
    const double dx = proj[k].x - imgI[k].x, dy = proj[k].y - imgI[k].y;
    s2 += dx * dx + dy * dy;
  }
  const double rms = std::sqrt(s2 / std::max<size_t>(1, objI.size()));
  const double ratio = static_cast<double>(objI.size()) / static_cast<double>(matches.size());
  if (rms > opt.max_inlier_rms_px || ratio < opt.min_inlier_ratio || static_cast<int>(objI.size()) < opt.min_inliers) return false;
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  Eigen::Matrix3d Rwc;
  for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) Rwc(a, b) = Rcv.at<double>(a, b);
  Rwc.transposeInPlace();
  const Eigen::Vector3d tcv(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  const Eigen::Vector3d twc = -Rwc * tcv;
  out.old_i = oldk.idx;
  out.new_i = nw.idx;
  out.matches = static_cast<int>(matches.size());
  out.inliers = static_cast<int>(objI.size());
  out.ratio = ratio;
  out.rms = rms;
  out.T_pnp = Mat4::Identity();
  out.T_pnp.block<3, 3>(0, 0) = Rwc;
  out.T_pnp.block<3, 1>(0, 3) = twc;
  return out.T_pnp.allFinite();
}

inline double huberWeight(double nrm, double delta) {
  return nrm <= delta ? 1.0 : delta / std::max(nrm, 1e-12);
}

inline bool writeOutputs(const std::string& outDir, const MonoVoMapLoopOptions& opt,
                         const std::vector<KF>& kfs, const std::vector<TrajRow>& traj,
                         const std::vector<LoopEdge>& loopEdges,
                         const std::map<int, Sim3>& align,
                         const std::vector<Mat4>& Topt, int gnIters,
                         double costBefore, double costAfter, bool optimized,
                         MonoVoMapLoopResult& res) {
  const std::string outTum = outDir + "/corrected_trajectory_tum.txt";
  std::ofstream fo(outTum);
  if (!fo) { res.error = "cannot write " + outTum; return false; }
  fo << std::fixed << std::setprecision(9);
  std::map<int, std::vector<int>> bySeg;
  for (int i = 0; i < static_cast<int>(kfs.size()); ++i) bySeg[kfs[i].seg].push_back(i);
  for (auto& kv : bySeg) std::sort(kv.second.begin(), kv.second.end(), [&](int a, int b) { return kfs[a].frame < kfs[b].frame; });
  int rows = 0;
  for (const auto& tr : traj) {
    int best = -1, bestd = std::numeric_limits<int>::max();
    auto it = bySeg.find(tr.seg);
    if (it != bySeg.end()) {
      for (int k : it->second) { const int d = std::abs(kfs[k].frame - tr.frame); if (d < bestd) { bestd = d; best = k; } }
    }
    Mat4 Tc = tr.T;
    if (best >= 0) Tc = Topt[best] * invT(kfs[best].T) * tr.T;
    Eigen::Quaterniond q(Tc.block<3, 3>(0, 0));
    q.normalize();
    fo << tr.ts << ' ' << Tc(0, 3) << ' ' << Tc(1, 3) << ' ' << Tc(2, 3) << ' '
       << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    ++rows;
  }
  fo.close();
  res.corrected_rows = rows;
  res.out_trajectory_tum = outTum;
  // corrected keyframes JSON (all keyframes, incl. synthetic/cross-segment)
  const std::string outKf = outDir + "/corrected_keyframes.json";
  {
    std::ofstream kf(outKf);
    if (!kf) { res.error = "cannot write " + outKf; return false; }
    kf << std::setprecision(10);
    kf << "{\n  \"schema\": \"xunjing.maploop.keyframes.v1\",\n  \"map_id\": \"" << jsonEscape(res.map_id) << "\",\n  \"note\": \"post-processed keyframes; not fed back to live tracking\",\n  \"keyframes\": [\n";
    for (int i = 0; i < static_cast<int>(kfs.size()); ++i) {
      Eigen::Quaterniond qo(kfs[i].T.block<3, 3>(0, 0)); qo.normalize();
      Eigen::Quaterniond qn(Topt[i].block<3, 3>(0, 0)); qn.normalize();
      const Eigen::Vector3d po = kfs[i].T.block<3, 1>(0, 3), pn = Topt[i].block<3, 1>(0, 3);
      kf << "    {\"index\": " << i << ", \"frame\": " << kfs[i].frame << ", \"segment_id\": " << kfs[i].seg
         << ", \"ts_ns\": " << static_cast<long long>(std::llround(kfs[i].ts * 1e9))
         << ", \"orig_Rwc\": [";
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) kf << (a || b ? "," : "") << kfs[i].T(a, b);
      kf << "], \"orig_twc\": [" << po.x() << "," << po.y() << "," << po.z() << "]"
         << ", \"corrected_Rwc\": [";
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) kf << (a || b ? "," : "") << Topt[i](a, b);
      kf << "], \"corrected_twc\": [" << pn.x() << "," << pn.y() << "," << pn.z() << "]"
         << ", \"delta_twc\": " << (pn - po).norm() << "}";
      if (i + 1 < static_cast<int>(kfs.size())) kf << ",";
      kf << "\n";
    }
    kf << "  ]\n}\n";
  }
  res.corrected_keyframes = static_cast<int>(kfs.size());
  res.out_keyframes_json = outKf;
  // JSON summary
  const std::string outJson = outDir + "/maploop_result.json";
  std::ofstream j(outJson);
  if (!j) { res.error = "cannot write " + outJson; return false; }
  j << std::setprecision(10);
  j << "{\n  \"schema\": \"xunjing.maploop.v1\",\n  \"ok\": true,\n";
  j << "  \"engine\": \"mono_vo_map_loop 0.1.0-v24\",\n";
  j << "  \"mode\": \"posthoc_saved_map_only\",\n";
  j << "  \"map_id\": \"" << jsonEscape(res.map_id) << "\",\n";
  j << "  \"map_dir\": \"" << jsonEscape(res.map_dir) << "\",\n";
  j << "  \"out_dir\": \"" << jsonEscape(res.out_dir) << "\",\n";
  j << "  \"online_loop_closure\": false,\n  \"auto_applied_to_live\": false,\n  \"gt_used\": false,\n";
  j << "  \"keyframes\": " << res.keyframes << ",\n  \"segments\": " << res.segments << ",\n";
  j << "  \"candidate_pairs\": " << res.candidate_pairs << ",\n  \"verified_pairs\": " << res.verified_pairs << ",\n";
  j << "  \"revisit_gate_rejected\": " << res.revisit_gate_rejected << ",\n";
  j << "  \"accepted_loops\": " << res.accepted_loops << ",\n  \"optimized\": " << (optimized ? "true" : "false") << ",\n";
  j << "  \"graph_nodes\": " << res.graph_nodes << ",\n  \"odom_edges\": " << res.odom_edges << ",\n  \"loop_edges\": " << res.loop_edges << ",\n";
  j << "  \"gn_iterations\": " << gnIters << ",\n  \"cost_before\": " << fnum(costBefore) << ",\n  \"cost_after\": " << fnum(costAfter) << ",\n";
  j << "  \"graph_cost_before\": " << fnum(costBefore) << ",\n  \"graph_cost_after\": " << fnum(costAfter) << ",\n";
  j << "  \"corrected_rows\": " << res.corrected_rows << ",\n  \"corrected_keyframes\": " << res.corrected_keyframes << ",\n";
  j << "  \"runtime_ms\": " << fnum(res.runtime_ms) << ",\n";
  j << "  \"segment_scale_to_ref0\": {";
  { bool first = true; for (const auto& kv : res.segment_scale_to_ref0) { if (!first) j << ","; first = false; j << "\"" << kv.first << "\": " << fnum(kv.second); } }
  j << "},\n  \"loops\": [";
  for (size_t i = 0; i < res.loops.size(); ++i) {
    const auto& l = res.loops[i];
    if (i) j << ",";
    j << "{\"old_frame\": " << l.old_frame << ", \"new_frame\": " << l.new_frame
      << ", \"old_kf\": " << l.old_kf_index << ", \"new_kf\": " << l.new_kf_index
      << ", \"old_seg\": " << l.old_seg << ", \"new_seg\": " << l.new_seg
      << ", \"cross_seg\": " << (l.old_seg != l.new_seg ? "true" : "false")
      << ", \"matches\": " << l.matches << ", \"inliers\": " << l.inliers
      << ", \"inlier_ratio\": " << fnum(l.inlier_ratio) << ", \"rms_px\": " << fnum(l.rms_px) << "}";
  }
  j << "],\n  \"files\": {\"result_json\": \"maploop_result.json\", \"corrected_trajectory_tum\": \"corrected_trajectory_tum.txt\", \"corrected_keyframes\": \"corrected_keyframes.json\"},\n";
  j << "  \"note\": \"" << jsonEscape("Offline post-processing of a SAVED map only: ORB + local-neighbour triangulation + PnP-RANSAC/LM + (cross-segment) Sim3 + 6-DoF pose graph GN. Not online; does not modify live tracking/map; no GT; monocular arbitrary scale. A forward-only map may legitimately have 0 accepted loops (corrected = original). Cross-segment Sim3 is an estimated relative scale, not metric calibration.") << "\"\n";
  j << "}\n";
  res.out_json = outJson;
  return true;
}

inline bool runMapLoop(const std::string& mapDir, const std::string& outDir,
                       const MonoVoMapLoopOptions& optIn, MonoVoMapLoopResult& res) {
  MonoVoMapLoopOptions opt = optIn;
  const auto t0 = std::chrono::steady_clock::now();
  auto elapsed = [&]() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); };
  res.map_dir = mapDir; res.out_dir = outDir;
  res.note = "posthoc_saved_map_only; not online; no GT";
  auto fail = [&](const std::string& msg) -> bool {
    res.ok = false; res.error = msg; res.runtime_ms = elapsed();
    ensureDir(outDir);
    return false;
  };
  try {
    if (!dirExists(mapDir)) return fail("map directory not found: " + mapDir);
    ensureDir(outDir);
    std::vector<KF> kfs;
    std::vector<TrajRow> traj;
    std::string mapId, err;
    if (!loadInputs(mapDir, kfs, traj, mapId, err)) return fail(err);
    res.map_id = mapId;
    res.keyframes = static_cast<int>(kfs.size());
    res.graph_nodes = res.keyframes;
    std::set<int> segSet;
    for (const auto& k : kfs) segSet.insert(k.seg);
    res.segments = static_cast<int>(segSet.size());
    if (!extractFeatures(kfs, opt.orb_features, err)) return fail(err);
    if (opt.verbose) std::printf("[maploop] kfs=%zu segments=%zu map=%s\n", kfs.size(), segSet.size(), mapId.c_str());
    // Candidate pairs.  Same-segment pairs must pass a spatial-revisit gate
    // (return near an older place after a long path); forward-only overlapping
    // views are rejected (otherwise they can worsen the trajectory; see header).
    std::vector<std::pair<int, int>> pairs;
    const int N = static_cast<int>(kfs.size());
    int gateRejected = 0;
    std::map<int, std::vector<int>> segMembers;
    for (int i = 0; i < N; ++i) segMembers[kfs[i].seg].push_back(i);
    std::map<int, double> segMedianStep;
    std::map<int, std::vector<double>> segPrefix;  // cumulative path length over sorted members
    for (auto& kv : segMembers) {
      auto& v = kv.second;
      std::sort(v.begin(), v.end(), [&](int a, int b) { return kfs[a].frame < kfs[b].frame; });
      std::vector<double> steps;
      std::vector<double> pref(v.size(), 0.0);
      for (size_t k = 0; k + 1 < v.size(); ++k) {
        const double d = (kfs[v[k]].T.block<3,1>(0,3) - kfs[v[k+1]].T.block<3,1>(0,3)).norm();
        steps.push_back(d);
        pref[k + 1] = pref[k] + d;
      }
      segMedianStep[kv.first] = medianOf(steps);
      segPrefix[kv.first] = pref;
    }
    std::map<int, int> segPos;  // kf index -> position in segMembers
    for (auto& kv : segMembers) for (size_t k = 0; k < kv.second.size(); ++k) segPos[kv.second[k]] = static_cast<int>(k);
    auto pathLenSameSeg = [&](int ia, int ib) -> double {
      if (kfs[ia].seg != kfs[ib].seg) return 0.0;
      const auto& pref = segPrefix[kfs[ia].seg];
      int pa = segPos[ia], pb = segPos[ib];
      if (pa > pb) std::swap(pa, pb);
      if (pa < 0 || pb < 0 || pb >= static_cast<int>(pref.size())) return 0.0;
      return pref[pb] - pref[pa];
    };
    for (int ia = 0; ia < N; ++ia) {
      for (int ib = ia + 1; ib < N; ++ib) {
        const KF& a = kfs[ia]; const KF& b = kfs[ib];
        const int fgap = b.frame - a.frame;
        if (fgap < opt.min_frame_gap) continue;
        if (a.seg == b.seg && !opt.allow_same_segment) continue;
        if (a.seg != b.seg && !opt.allow_cross_segment) continue;
        if (a.seg == b.seg && (ib - ia) < opt.min_kf_gap) continue;
        if (a.seg == b.seg) {
          const double direct = (a.T.block<3,1>(0,3) - b.T.block<3,1>(0,3)).norm();
          const double path = pathLenSameSeg(ia, ib);
          const double med = std::max(segMedianStep[a.seg], 1e-6);
          const bool revisit = path >= opt.same_seg_path_min_mult * med &&
                               direct <= opt.revisit_max_direct_steps * med &&
                               path >= opt.revisit_min_path_ratio * std::max(direct, 1e-9);
          if (!revisit) { ++gateRejected; continue; }
        }
        pairs.emplace_back(ia, ib);
        if (static_cast<int>(pairs.size()) >= opt.max_candidate_pairs) break;
      }
      if (static_cast<int>(pairs.size()) >= opt.max_candidate_pairs) break;
    }
    res.candidate_pairs = static_cast<int>(pairs.size());
    res.revisit_gate_rejected = gateRejected;
    if (opt.verbose) std::printf("[maploop] candidate pairs=%d (min frame gap %d)\n", res.candidate_pairs, opt.min_frame_gap);
    // local seeds per old kf (lazy)
    std::map<int, std::vector<LocalSeed>> seedCache;
    std::map<int, bool> seedTried;
    auto getSeeds = [&](int oldi) -> const std::vector<LocalSeed>& {
      auto it = seedCache.find(oldi);
      if (it != seedCache.end()) return it->second;
      std::vector<LocalSeed> empty;
      if (seedTried.count(oldi)) return seedCache[oldi];
      seedTried[oldi] = true;
      const int nb = nextLocalNeighbour(kfs, oldi, opt.local_neighbor_kf_gap);
      if (nb >= 0) {
        std::vector<LocalSeed> s;
        if (buildLocalSeeds(kfs[oldi], kfs[nb], opt, s) && s.size() >= 8) seedCache[oldi] = std::move(s);
      }
      if (!seedCache.count(oldi)) seedCache[oldi] = empty;
      return seedCache[oldi];
    };
    std::vector<VerifiedLoop> verified;
    std::vector<int> tried;
    for (const auto& pr : pairs) {
      const int ia = pr.first, ib = pr.second;
      const auto& seeds = getSeeds(ia);
      if (seeds.size() < 8) continue;
      VerifiedLoop v;
      if (estimateLoop(kfs[ia], kfs[ib], seeds, opt, v)) {
        verified.push_back(v);
        if (opt.verbose) std::printf("[maploop] verified old=%d seg%d -> new=%d seg%d match=%d inl=%d rms=%.2f ratio=%.2f\n",
                                      kfs[ia].frame, kfs[ia].seg, kfs[ib].frame, kfs[ib].seg, v.matches, v.inliers, v.rms, v.ratio);
      }
    }
    res.verified_pairs = static_cast<int>(verified.size());
    // NMS best per (new keyframe, old segment) — same idea as v17 pipeline
    std::map<std::pair<int, int>, int> best;
    for (int i = 0; i < static_cast<int>(verified.size()); ++i) {
      const VerifiedLoop& v = verified[i];
      const auto key = std::make_pair(kfs[v.new_i].frame, kfs[v.old_i].seg);
      auto it = best.find(key);
      if (it == best.end()) { best[key] = i; continue; }
      const VerifiedLoop& b = verified[it->second];
      if (v.inliers > b.inliers || (v.inliers == b.inliers && v.rms < b.rms)) it->second = i;
    }
    std::vector<int> loopIds;
    for (const auto& kv : best) loopIds.push_back(kv.second);
    std::sort(loopIds.begin(), loopIds.end(), [&](int a, int b) {
      if (kfs[verified[a].new_i].frame != kfs[verified[b].new_i].frame) return kfs[verified[a].new_i].frame < kfs[verified[b].new_i].frame;
      return kfs[verified[a].old_i].seg < kfs[verified[b].old_i].seg;
    });
    struct Loop { int old_i = -1, new_i = -1; Mat4 T_pnp = Mat4::Identity(); int matches = 0, inliers = 0; double ratio = 0.0, rms = 0.0; };
    std::vector<Loop> loops;
    for (int vi : loopIds) {
      const VerifiedLoop& v = verified[vi];
      Loop l; l.old_i = v.old_i; l.new_i = v.new_i; l.T_pnp = v.T_pnp; l.matches = v.matches; l.inliers = v.inliers; l.ratio = v.ratio; l.rms = v.rms;
      loops.push_back(l);
    }
    res.accepted_loops = static_cast<int>(loops.size());
    for (const auto& l : loops) {
      MonoVoMapLoopEdge e;
      e.old_kf_index = l.old_i; e.new_kf_index = l.new_i;
      e.old_frame = kfs[l.old_i].frame; e.new_frame = kfs[l.new_i].frame;
      e.old_seg = kfs[l.old_i].seg; e.new_seg = kfs[l.new_i].seg;
      e.matches = l.matches; e.inliers = l.inliers; e.inlier_ratio = l.ratio; e.rms_px = l.rms;
      res.loops.push_back(e);
    }
    // ---- segment-pair Sim3 fits (cross-segment loops only) ----
    std::map<std::pair<int, int>, std::vector<int>> segPairs;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
      if (kfs[loops[i].old_i].seg != kfs[loops[i].new_i].seg) segPairs[std::make_pair(kfs[loops[i].old_i].seg, kfs[loops[i].new_i].seg)].push_back(i);
    }
    std::map<int, Sim3> align;
    int refSeg = kfs[0].seg;
    align[refSeg] = Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()};
    auto fitGroup = [&](const std::vector<int>& idxs, Sim3& outS, double& outRms, int& outN) -> bool {
      std::vector<Eigen::Vector3d> src, dst;
      for (int idx : idxs) {
        const Loop& l = loops[idx];
        src.push_back(kfs[l.new_i].T.block<3, 1>(0, 3));   // new segment camera centre
        dst.push_back(l.T_pnp.block<3, 1>(0, 3));          // PnP camera centre in old segment world
      }
      Eigen::Matrix3d R; Eigen::Vector3d t; double s = 1.0;
      if (!umeyama(src, dst, R, t, s)) return false;
      // one residual rejection pass (keep points under max(0.35*spread, 0.15))
      std::vector<Eigen::Vector3d> mdst; for (const auto& d : dst) mdst.push_back(d);
      Eigen::Vector3d mean = Eigen::Vector3d::Zero(); for (const auto& d : mdst) mean += d; mean /= static_cast<double>(mdst.size());
      std::vector<double> dists; for (const auto& d : mdst) dists.push_back((d - mean).norm());
      const double thr = std::max(0.35 * medianOf(dists), 0.15);
      std::vector<Eigen::Vector3d> src2, dst2;
      for (size_t i = 0; i < src.size(); ++i) if ((s * (R * src[i]) + t - dst[i]).norm() <= thr) { src2.push_back(src[i]); dst2.push_back(dst[i]); }
      if (src2.size() >= 3) { if (!umeyama(src2, dst2, R, t, s)) return false; src = src2; dst = dst2; }
      if (src.size() < 3) return false;
      double r2 = 0.0; for (size_t i = 0; i < src.size(); ++i) r2 += (s * (R * src[i]) + t - dst[i]).squaredNorm();
      outS = Sim3{s, R, t}; outRms = std::sqrt(r2 / static_cast<double>(src.size())); outN = static_cast<int>(src.size());
      return std::isfinite(s) && s > 1e-6 && s < 1e6 && R.determinant() > 0.5;
    };
    bool changed = true;
    while (changed) {
      changed = false;
      for (const auto& kv : segPairs) {
        const int so = kv.first.first, sn = kv.first.second;
        const bool soIn = align.count(so) > 0, snIn = align.count(sn) > 0;
        if (soIn == snIn) continue;
        Sim3 S; double rms = 0; int n = 0;
        if (!fitGroup(kv.second, S, rms, n)) continue;
        if (soIn && !snIn) {
          const Sim3& Sp = align[so];
          Sim3 Sn; Sn.s = Sp.s * S.s; Sn.R = Sp.R * S.R; Sn.t = Sp.s * (Sp.R * S.t) + Sp.t;
          align[sn] = Sn;
        } else {
          const Sim3& Sp = align[sn];
          Sim3 So; So.s = Sp.s / S.s; So.R = Sp.R * S.R.transpose(); So.t = Sp.t - So.s * (So.R * S.t);
          align[so] = So;
        }
        changed = true;
        if (opt.verbose) std::printf("[maploop] sim3 %d->%d n=%d s=%.6f rms=%.4f\n", so, sn, n, S.s, rms);
      }
    }
    for (const auto& kv : align) res.segment_scale_to_ref0[kv.first] = kv.second.s;
    // initial aligned poses
    std::vector<Mat4> T0(N), Topt(N);
    for (int i = 0; i < N; ++i) {
      auto it = align.find(kfs[i].seg);
      const Sim3 S = (it == align.end()) ? Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()} : it->second;
      T0[i] = sim3Apply(S, kfs[i].T);
    }
    Topt = T0;
    // odom edges: consecutive keyframes within a segment
    std::vector<OdomEdge> odomEdges;
    std::map<int, std::vector<int>> bySeg;
    for (int i = 0; i < N; ++i) bySeg[kfs[i].seg].push_back(i);
    for (auto& kv : bySeg) {
      std::sort(kv.second.begin(), kv.second.end(), [&](int a, int b) { return kfs[a].frame < kfs[b].frame; });
      for (size_t k = 0; k + 1 < kv.second.size(); ++k) {
        const int a = kv.second[k], b = kv.second[k + 1];
        if (kfs[b].frame - kfs[a].frame > opt.odom_max_gap_frames) continue;
        OdomEdge e; e.i = a; e.j = b; e.meas = invT(T0[a]) * T0[b];
        odomEdges.push_back(e);
      }
    }
    // loop edges: T_pnp is in old-seg world; map to reference via align[old_seg]
    std::vector<LoopEdge> loopEdges;
    for (const auto& l : loops) {
      auto ito = align.find(kfs[l.old_i].seg);
      const Sim3 So = (ito == align.end()) ? Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()} : ito->second;
      LoopEdge e; e.node = l.new_i; e.meas = sim3Apply(So, l.T_pnp);
      e.weight = std::min(opt.loop_weight_cap, static_cast<double>(l.inliers) / opt.loop_weight_inliers_div);
      loopEdges.push_back(e);
    }
    res.odom_edges = static_cast<int>(odomEdges.size());
    res.loop_edges = static_cast<int>(loopEdges.size());
    auto huber = [&](double nrm) { return huberWeight(nrm, opt.huber_delta); };
    auto totalCost = [&](const std::vector<Mat4>& Ts) -> double {
      double c = 0.0;
      for (const auto& e : odomEdges) {
        const double n = resOdom(e.meas, Ts[e.i], Ts[e.j]).norm();
        c += (n <= opt.huber_delta) ? 0.5 * n * n : opt.huber_delta * (n - 0.5 * opt.huber_delta);
      }
      for (const auto& e : loopEdges) {
        const double n = resUnary(e.meas, Ts[e.node]).norm();
        c += e.weight * ((n <= opt.huber_delta) ? 0.5 * n * n : opt.huber_delta * (n - 0.5 * opt.huber_delta));
      }
      return c;
    };
    const double cost0 = totalCost(T0);
    int gnIters = 0;
    const bool optimized = opt.optimize && !loopEdges.empty() && N > 1;
    if (optimized) {
      const int P = 6 * (N - 1);
      double cost = cost0;
      const double eps = opt.gn_eps;
      for (int it = 0; it < opt.gn_max_iterations; ++it) {
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(P, P);
        Eigen::VectorXd b = Eigen::VectorXd::Zero(P);
        for (const auto& e : odomEdges) {
          const Eigen::Matrix<double, 6, 1> r = resOdom(e.meas, Topt[e.i], Topt[e.j]);
          const double w = huber(r.norm());
          std::vector<int> cols;
          if (e.i != 0) cols.push_back(e.i);
          if (e.j != 0) cols.push_back(e.j);
          if (cols.empty()) continue;
          Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, 6 * static_cast<int>(cols.size()));
          for (size_t ci = 0; ci < cols.size(); ++ci) {
            const int nd = cols[ci];
            for (int k = 0; k < 6; ++k) {
              Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
              d[k] = eps;
              std::vector<Mat4> Tp = Topt;
              Tp[nd] = Tp[nd] * poseExp(d);
              J.block<6, 1>(0, static_cast<int>(ci) * 6 + k) = (resOdom(e.meas, Tp[e.i], Tp[e.j]) - r) / eps;
            }
          }
          std::vector<int> allc;
          for (int nd : cols) for (int k = 0; k < 6; ++k) allc.push_back(6 * (nd - 1) + k);
          for (size_t a = 0; a < allc.size(); ++a) {
            b[allc[a]] += w * J.col(static_cast<int>(a)).dot(r);
            for (size_t c = 0; c < allc.size(); ++c) H(allc[a], allc[c]) += w * J.col(static_cast<int>(a)).dot(J.col(static_cast<int>(c)));
          }
        }
        for (const auto& e : loopEdges) {
          if (e.node == 0) continue;
          const Eigen::Matrix<double, 6, 1> r = resUnary(e.meas, Topt[e.node]);
          const double w = e.weight * huber(r.norm());
          Eigen::Matrix<double, 6, 6> J;
          for (int k = 0; k < 6; ++k) {
            Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
            d[k] = eps;
            const Mat4 Tp = Topt[e.node] * poseExp(d);
            J.col(k) = (resUnary(e.meas, Tp) - r) / eps;
          }
          const int c0 = 6 * (e.node - 1);
          b.segment<6>(c0) += w * (J.transpose() * r);
          H.block<6, 6>(c0, c0) += w * (J.transpose() * J);
        }
        Eigen::MatrixXd A = H + opt.gn_damping * Eigen::MatrixXd::Identity(P, P);
        Eigen::VectorXd dx = A.ldlt().solve(-b);
        if (!dx.allFinite()) break;
        double step = 1.0;
        bool accepted = false;
        double newc = cost;
        for (int ls = 0; ls < 10; ++ls) {
          std::vector<Mat4> TsTry = Topt;
          for (int nd = 1; nd < N; ++nd) TsTry[nd] = TsTry[nd] * poseExp(step * dx.segment<6>(6 * (nd - 1)));
          const double ctry = totalCost(TsTry);
          if (std::isfinite(ctry) && ctry < cost - 1e-9) { Topt = std::move(TsTry); newc = ctry; accepted = true; break; }
          step *= 0.5;
        }
        if (opt.verbose) std::printf("[maploop] GN iter %2d cost %.4f -> %.4f (step %.3g)\n", it, cost, newc, step);
        if (!accepted) break;
        gnIters = it + 1;
        if (std::fabs(cost - newc) < 1e-7) { cost = newc; break; }
        cost = newc;
      }
    }
    const double costAfter = optimized ? totalCost(Topt) : cost0;
    res.optimized = optimized;
    res.gn_iterations = gnIters;
    res.graph_cost_before = cost0;
    res.graph_cost_after = costAfter;
    if (opt.verbose) std::printf("[maploop] accepted=%d optimized=%d nodes=%d odom=%zu loop=%zu cost=%.5f->%.5f iters=%d\n",
                                  res.accepted_loops, optimized ? 1 : 0, N, odomEdges.size(), loopEdges.size(), cost0, costAfter, gnIters);
    if (!writeOutputs(outDir, opt, kfs, traj, loopEdges, align, Topt, gnIters, cost0, costAfter, optimized, res)) return fail(res.error);
    res.runtime_ms = elapsed();
    // rewrite JSON with final runtime
    {
      std::string js; readText(res.out_json, js);
      // only runtime_ms appears once before loops; rewrite by simple replace of line
      const std::string tag = "  \"runtime_ms\": ";
      const size_t p = js.find(tag);
      if (p != std::string::npos) {
        const size_t e = js.find(',', p);
        if (e != std::string::npos) js.replace(p, e - p, tag + fnum(res.runtime_ms));
      }
      std::ofstream f(res.out_json); f << js;
    }
    res.ok = true;
    return true;
  } catch (const std::exception& e) { return fail(std::string("exception: ") + e.what()); }
  catch (...) { return fail("unknown exception"); }
}

}  // namespace map_loop_detail

inline const char* monoVoMapLoopVersion() { return "mono_vo_map_loop 0.1.0-v24 (posthoc saved-map ORB+PnP+Sim3+pose-graph; not online)"; }

inline bool monoVoRunMapLoopPostprocess(const std::string& map_dir, const std::string& out_dir,
                                        const MonoVoMapLoopOptions& options,
                                        MonoVoMapLoopResult* result = nullptr,
                                        std::string* error = nullptr) {
  MonoVoMapLoopResult r;
  bool ok = false;
  try { ok = map_loop_detail::runMapLoop(map_dir, out_dir, options, r); }
  catch (const std::exception& e) { r.ok = false; r.error = std::string("exception: ") + e.what(); ok = false; }
  catch (...) { r.ok = false; r.error = "unknown exception"; ok = false; }
  if (result) *result = r;
  if (error) *error = r.error;
  return ok && r.ok;
}

}  // namespace mono_vo
}  // namespace xunjing
