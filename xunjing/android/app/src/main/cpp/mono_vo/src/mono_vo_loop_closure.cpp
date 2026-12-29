// mono_vo_loop_closure.cpp -- C++17 port of scripts/loop_closure_euroc.py (task-53).
// Offline loop-closure post-processing: loop DB read -> candidate filtering ->
// ORB match + PnP-RANSAC/LM -> NMS -> cross-segment Sim3 -> 6-DoF pose graph
// (GN + numeric Jacobians + backtracking line search) -> corrected trajectory.
// GT is never read here; evaluation against GT is done externally.
#include "mono_vo_loop_closure.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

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

namespace xunjing {
namespace mono_vo {

namespace {

using Clock = std::chrono::steady_clock;
inline double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
constexpr double kPi = 3.14159265358979323846;

struct KF {
  int frame = -1;
  int seg = 0;
  double t = 0.0;
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  std::vector<cv::Point2f> kps;
  cv::Mat desc;
  std::vector<cv::Point3d> pts;
  std::vector<int> lm;
  double local_motion = 0.0;
  bool moving = false;
  int nmapped = 0;
};

struct Verified {
  int old_i = -1, new_i = -1;
  int matches = 0, inliers = 0;
  double ratio = 0.0, rms = 0.0;
  Eigen::Matrix4d T_pnp = Eigen::Matrix4d::Identity();
};

struct Loop {
  int old_i = -1, new_i = -1;
  int old_frame = -1, new_frame = -1;
  int old_seg = -1, new_seg = -1;
  bool cross = false;
  int matches = 0, inliers = 0;
  double ratio = 0.0, rms = 0.0;
  Eigen::Matrix4d T_pnp = Eigen::Matrix4d::Identity();
  int node = -1;  // index into kfs of query keyframe
};

struct Sim3 {
  double s = 1.0;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();
};

struct Sim3Info {
  double scale = 1.0;
  int n_pairs = 0;
  int parent = -1;
  double resid_rms = 0.0;
  double spread = 0.0;
  double thr = 0.0;
  bool inverted = false;
};

// ----------------------------- small math -----------------------------
Eigen::Matrix4d invT(const Eigen::Matrix4d& T) {
  Eigen::Matrix4d O = Eigen::Matrix4d::Identity();
  O.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  O.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return O;
}
Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0;
  return m;
}
Eigen::Matrix3d so3Exp(const Eigen::Vector3d& w) {
  const double th = w.norm();
  if (th < 1e-12) return Eigen::Matrix3d::Identity() + skew(w);
  return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
Eigen::Vector3d so3Log(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  const double th = std::acos(c);
  if (th < 1e-8) {
    Eigen::Vector3d v(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
    return 0.5 * v;
  }
  if (th > 3.13) {
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
  }
  const double k = th / (2.0 * std::sin(th));
  return k * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}
Eigen::Matrix4d poseExp(const Eigen::Matrix<double, 6, 1>& d) {
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  T.block<3, 3>(0, 0) = so3Exp(d.head<3>());
  T.block<3, 1>(0, 3) = d.tail<3>();
  return T;
}
double rotAngleDeg(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c) * 180.0 / kPi;
}
// residual = [so3_log(E.R), E.t] with E = inv(meas) * node  (same as Python port)
Eigen::Matrix<double, 6, 1> resUnary(const Eigen::Matrix4d& T_meas, const Eigen::Matrix4d& T_node) {
  const Eigen::Matrix4d E = invT(T_meas) * T_node;
  Eigen::Matrix<double, 6, 1> r;
  r.head<3>() = so3Log(E.block<3, 3>(0, 0));
  r.tail<3>() = E.block<3, 1>(0, 3);
  return r;
}
Eigen::Matrix<double, 6, 1> resOdom(const Eigen::Matrix4d& T_meas, const Eigen::Matrix4d& Ti, const Eigen::Matrix4d& Tj) {
  const Eigen::Matrix4d E = invT(T_meas) * invT(Ti) * Tj;
  Eigen::Matrix<double, 6, 1> r;
  r.head<3>() = so3Log(E.block<3, 3>(0, 0));
  r.tail<3>() = E.block<3, 1>(0, 3);
  return r;
}
Eigen::Matrix4d sim3Apply(const Sim3& S, const Eigen::Matrix4d& T) {
  Eigen::Matrix4d O = Eigen::Matrix4d::Identity();
  O.block<3, 3>(0, 0) = S.R * T.block<3, 3>(0, 0);
  O.block<3, 1>(0, 3) = S.s * (S.R * T.block<3, 1>(0, 3)) + S.t;
  return O;
}
// Umeyama (same convention as evaluate_mono_vo.py: dst ~= s * R * src + t)
bool umeyama(const std::vector<Eigen::Vector3d>& src, const std::vector<Eigen::Vector3d>& dst,
             Eigen::Matrix3d& R, Eigen::Vector3d& t, double& s) {
  const int n = static_cast<int>(src.size());
  if (n < 1 || static_cast<int>(dst.size()) != n) return false;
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
  const double det = (V * U.transpose()).determinant();
  D(2, 2) = (det < 0.0) ? -1.0 : 1.0;
  R = V * D * U.transpose();
  s = 1.0;
  if (denom > 1e-15) s = (S[0] * 1.0 + S[1] * 1.0 + S[2] * D(2, 2)) / denom;
  t = mu_g - s * (R * mu_e);
  return true;
}
std::string jsonEscape(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '\\') o += "\\\\";
    else if (c == '"') o += "\\\"";
    else if (c == '\n') o += "\\n";
    else o += c;
  }
  return o;
}

// ----------------------------- file helpers -----------------------------
bool readWholeFile(const std::string& path, std::string& out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}
std::string trimCR(std::string s) {
  while (!s.empty() && (s.back() == '\r' || s.back() == '\n' || s.back() == ' ' || s.back() == '\t')) s.pop_back();
  return s;
}
std::vector<std::string> splitCSV(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == ',') { out.push_back(cur); cur.clear(); }
    else cur.push_back(c);
  }
  out.push_back(cur);
  return out;
}

struct BinReader {
  const std::vector<unsigned char>& d;
  size_t off = 0;
  bool ok = true;
  explicit BinReader(const std::vector<unsigned char>& data) : d(data) {}
  template <typename T>
  T get() {
    T v{};
    if (off + sizeof(T) > d.size()) { ok = false; return v; }
    std::memcpy(&v, d.data() + off, sizeof(T));
    off += sizeof(T);
    return v;
  }
  void getBytes(void* dst, size_t n) {
    if (off + n > d.size()) { ok = false; return; }
    std::memcpy(dst, d.data() + off, n);
    off += n;
  }
};

bool readLoopDB(const std::string& path, std::vector<KF>& kfs, std::string& err) {
  std::string raw;
  if (!readWholeFile(path, raw)) { err = "cannot open loop DB: " + path; return false; }
  std::vector<unsigned char> buf(raw.begin(), raw.end());
  BinReader r(buf);
  char magic[8];
  r.getBytes(magic, 8);
  if (!r.ok || std::memcmp(magic, "MOEV2LOP", 8) != 0) { err = "bad loop DB magic (expected MOEV2LOP v1)"; return false; }
  const int32_t ver = r.get<int32_t>();
  const int32_t n = r.get<int32_t>();
  if (!r.ok || ver != 1 || n < 0 || n > 100000) { err = "unsupported/corrupt loop DB header"; return false; }
  kfs.clear();
  kfs.reserve(static_cast<size_t>(n));
  for (int i = 0; i < n && r.ok; ++i) {
    KF k;
    k.frame = r.get<int32_t>();
    k.seg = r.get<int32_t>();
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) k.T(a, b) = r.get<double>();
    for (int a = 0; a < 3; ++a) k.T(a, 3) = r.get<double>();
    k.T(3, 0) = k.T(3, 1) = k.T(3, 2) = 0.0;
    k.T(3, 3) = 1.0;
    const int32_t nk = r.get<int32_t>();
    if (nk < 0 || nk > 20000) { r.ok = false; break; }
    k.kps.resize(static_cast<size_t>(nk));
    for (int j = 0; j < nk; ++j) {
      const float x = r.get<float>(), y = r.get<float>();
      (void)r.get<float>(); (void)r.get<float>(); (void)r.get<float>();
      (void)r.get<int32_t>(); (void)r.get<int32_t>();
      k.kps[static_cast<size_t>(j)] = cv::Point2f(x, y);
    }
    k.pts.resize(static_cast<size_t>(nk));
    k.lm.resize(static_cast<size_t>(nk));
    for (int j = 0; j < nk; ++j) {
      const double x = r.get<double>(), y = r.get<double>(), z = r.get<double>();
      k.pts[static_cast<size_t>(j)] = cv::Point3d(x, y, z);
      k.lm[static_cast<size_t>(j)] = r.get<int32_t>();
    }
    if (nk > 0) {
      k.desc.create(nk, 32, CV_8U);
      r.getBytes(k.desc.data, static_cast<size_t>(nk) * 32);
    }
    kfs.push_back(std::move(k));
  }
  if (!r.ok) { err = "truncated loop DB"; return false; }
  return true;
}

struct FramesCSV {
  std::vector<double> t;
  std::vector<int> pose_valid, seg;
  std::vector<std::string> state;
};
bool readFramesCSV(const std::string& path, FramesCSV& F, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open frames.csv: " + path; return false; }
  std::string line;
  if (!std::getline(f, line)) { err = "empty frames.csv"; return false; }
  line = trimCR(line);
  const auto hdr = splitCSV(line);
  std::map<std::string, int> col;
  for (size_t i = 0; i < hdr.size(); ++i) col[hdr[i]] = static_cast<int>(i);
  for (const char* need : {"frame", "t", "state", "pose_valid", "segment_id"}) {
    if (!col.count(need)) { err = std::string("frames.csv missing column ") + need; return false; }
  }
  while (std::getline(f, line)) {
    line = trimCR(line);
    if (line.empty()) continue;
    const auto v = splitCSV(line);
    auto get = [&](const char* name) -> std::string {
      const int c = col[name];
      return c < static_cast<int>(v.size()) ? v[c] : std::string();
    };
    F.t.push_back(std::atof(get("t").c_str()));
    F.pose_valid.push_back(std::atoi(get("pose_valid").c_str()));
    F.seg.push_back(std::atoi(get("segment_id").c_str()));
    F.state.push_back(get("state"));
  }
  return true;
}

struct TumPose {
  double t = 0.0;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
};
bool readTUM(const std::string& path, std::vector<TumPose>& T, std::string& err) {
  std::ifstream f(path);
  if (!f) { err = "cannot open trajectory: " + path; return false; }
  std::string line;
  T.clear();
  while (std::getline(f, line)) {
    line = trimCR(line);
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    TumPose p;
    double tx, ty, tz, qx, qy, qz, qw;
    if (!(ss >> p.t >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
    p.p = Eigen::Vector3d(tx, ty, tz);
    Eigen::Quaterniond q(qw, qx, qy, qz);
    q.normalize();
    p.R = q.toRotationMatrix();
    T.push_back(p);
  }
  return !T.empty();
}

bool readCalibK(const std::string& path, cv::Mat& K, std::string& err) {
  std::string s;
  if (!readWholeFile(path, s)) { err = "cannot open calib json: " + path; return false; }
  const size_t pos = s.find("\"geometry_K\"");
  if (pos == std::string::npos) { err = "calib json missing geometry_K"; return false; }
  const size_t lb = s.find('[', pos);
  const size_t rb = s.find(']', lb == std::string::npos ? pos : lb);
  if (lb == std::string::npos || rb == std::string::npos) { err = "bad geometry_K array"; return false; }
  std::string inner = s.substr(lb + 1, rb - lb - 1);
  std::vector<double> vals;
  std::string cur;
  for (char c : inner) {
    if (c == ',' || c == ' ' || c == '\n' || c == '\t' || c == '\r') {
      if (!cur.empty()) { vals.push_back(std::atof(cur.c_str())); cur.clear(); }
    } else cur.push_back(c);
  }
  if (!cur.empty()) vals.push_back(std::atof(cur.c_str()));
  if (vals.size() < 9) { err = "geometry_K does not have 9 values"; return false; }
  K = cv::Mat::zeros(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i) K.at<double>(i / 3, i % 3) = vals[static_cast<size_t>(i)];
  return true;
}

bool copyFile(const std::string& src, const std::string& dst) {
  std::ifstream in(src, std::ios::binary);
  if (!in) return false;
  std::ofstream out(dst, std::ios::binary);
  if (!out) return false;
  out << in.rdbuf();
  return out.good();
}

double medianOf(std::vector<double> v) {
  if (v.empty()) return 0.0;
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}

}  // namespace

const char* monoVoLoopClosureVersion() { return "mono_vo_loop_closure 2.2.0-cpp (offline C++17 port of task-49 pipeline)"; }

bool monoVoRunLoopClosureFiles(const std::string& loop_db_path,
                               const std::string& frames_csv_path,
                               const std::string& traj_tum_path,
                               const std::string& calib_json_path,
                               const std::string& out_dir,
                               const MonoVoLoopClosureOptions& opt,
                               MonoVoLoopClosureResult* result,
                               std::string* error) {
  const auto t_start = Clock::now();
  MonoVoLoopClosureResult res;
  std::string err;
  try {
    cv::setRNGSeed(12345);
    // ---- read inputs ----
    std::vector<KF> kfs_all;
    if (!readLoopDB(loop_db_path, kfs_all, err)) { res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    FramesCSV F;
    if (!readFramesCSV(frames_csv_path, F, err)) { res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    std::vector<TumPose> tum;
    if (!readTUM(traj_tum_path, tum, err)) { res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    cv::Mat K;
    if (!readCalibK(calib_json_path, K, err)) { res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    // ---- map TUM poses to frames.csv valid rows ----
    std::vector<int> valid_rows;
    for (int i = 0; i < static_cast<int>(F.pose_valid.size()); ++i) if (F.pose_valid[i] == 1) valid_rows.push_back(i);
    if (valid_rows.size() != tum.size()) {
      err = "trajectory rows (" + std::to_string(tum.size()) + ") != frames.csv pose_valid rows (" + std::to_string(valid_rows.size()) + ")";
      res.error = err; if (result) *result = res; if (error) *error = err; return false;
    }
    std::vector<int> row_to_tum(F.t.size(), -1);
    for (size_t k = 0; k < valid_rows.size(); ++k) {
      const int i = valid_rows[k];
      if (std::fabs(F.t[i] - tum[k].t) > 2e-3) {
        err = "timestamp mismatch between frames.csv and trajectory at valid row " + std::to_string(k);
        res.error = err; if (result) *result = res; if (error) *error = err; return false;
      }
      row_to_tum[i] = static_cast<int>(k);
    }
    // segment frame lists & median step
    std::map<int, std::vector<int>> seg_frames;
    for (size_t k = 0; k < valid_rows.size(); ++k) {
      const int i = valid_rows[k];
      seg_frames[F.seg[i]].push_back(i);
    }
    for (auto& kv : seg_frames) std::sort(kv.second.begin(), kv.second.end());
    std::map<int, double> median_step;
    for (const auto& kv : seg_frames) {
      std::vector<double> ds;
      for (size_t k = 0; k + 1 < kv.second.size(); ++k) {
        const int a = kv.second[k], b = kv.second[k + 1];
        ds.push_back((tum[row_to_tum[a]].p - tum[row_to_tum[b]].p).norm());
      }
      median_step[kv.first] = medianOf(ds);
    }
    if (opt.verbose) {
      std::printf("segments:");
      for (const auto& kv : seg_frames) std::printf(" %d:%zu", kv.first, kv.second.size());
      std::printf(" median_step:");
      for (const auto& kv : median_step) std::printf(" %d:%.3f", kv.first, kv.second);
      std::printf("\n");
    }
    // ---- keyframes: tracked only, sorted by frame ----
    std::vector<KF> kfs;
    for (auto& k : kfs_all) {
      if (k.frame < 0 || k.frame >= static_cast<int>(F.t.size())) continue;
      if (row_to_tum[k.frame] < 0) continue;  // init-ref keyframes have no tracked pose
      const int r = row_to_tum[k.frame];
      k.t = F.t[k.frame];
      k.seg = F.seg[k.frame];
      kfs.push_back(std::move(k));
    }
    std::sort(kfs.begin(), kfs.end(), [](const KF& a, const KF& b) { return a.frame < b.frame; });
    const int N = static_cast<int>(kfs.size());
    for (auto& k : kfs) {
      const int r = row_to_tum[k.frame];
      const Eigen::Vector3d pk = tum[r].p;
      double local = 0.0;
      for (int f : seg_frames[k.seg]) {
        if (std::abs(f - k.frame) <= 6) {
          const Eigen::Vector3d pf = tum[row_to_tum[f]].p;
          local = std::max(local, (pf - pk).norm());
        }
      }
      k.local_motion = local;
      k.moving = local > opt.motion_median_mult * median_step[k.seg];
      int nm = 0;
      for (int x : k.lm) if (x >= 0) ++nm;
      k.nmapped = nm;
    }
    res.loop_db_kfs = static_cast<int>(kfs_all.size());
    res.tracked_kfs = N;
    auto path_len = [&](int seg, int f0, int f1) -> double {
      std::vector<int> fl;
      for (int f : seg_frames[seg]) if (f >= f0 && f <= f1) fl.push_back(f);
      double s = 0.0;
      for (size_t i = 0; i + 1 < fl.size(); ++i)
        s += (tum[row_to_tum[fl[i]]].p - tum[row_to_tum[fl[i + 1]]].p).norm();
      return s;
    };
    // ---- candidate pairs ----
    std::vector<std::pair<int, int>> pairs;
    for (int ia = 0; ia < N; ++ia) {
      for (int ib = ia + 1; ib < N; ++ib) {
        const KF& a = kfs[ia];
        const KF& b = kfs[ib];
        const int gap = b.frame - a.frame;
        if (a.seg == b.seg) {
          if (gap < opt.same_seg_min_gap) continue;
          if (!(a.moving || b.moving)) continue;
          if (path_len(a.seg, a.frame, b.frame) < opt.same_seg_path_median_mult * median_step[a.seg]) continue;
          if ((tum[row_to_tum[a.frame]].p - tum[row_to_tum[b.frame]].p).norm() <
              opt.same_seg_min_dist_median_mult * median_step[a.seg]) continue;
        } else {
          if (gap < opt.cross_seg_min_gap) continue;
          if (!(a.moving && b.moving)) continue;
        }
        if (a.nmapped < opt.min_mapped_kps) continue;
        pairs.emplace_back(ia, ib);
      }
    }
    res.candidate_pairs = static_cast<int>(pairs.size());
    if (opt.verbose) std::printf("loop_db kfs total: %d tracked: %d | candidate pairs: %zu\n", res.loop_db_kfs, N, pairs.size());
    // ---- ORB matching + PnP-RANSAC/LM ----
    cv::BFMatcher bf(cv::NORM_HAMMING, false);
    cv::BFMatcher bfc(cv::NORM_HAMMING, true);
    std::vector<Verified> verified;
    for (const auto& pr : pairs) {
      const int ia = pr.first, ib = pr.second;
      const KF& oldk = kfs[ia];
      const KF& q = kfs[ib];
      int nmapped = 0;
      for (int x : oldk.lm) if (x >= 0) ++nmapped;
      if (nmapped < opt.min_mapped_kps || q.desc.rows < 40) continue;
      std::vector<int> seen(oldk.desc.rows, 0);
      int seen_stamp = 1;
      std::vector<std::vector<cv::DMatch>> knn;
      bf.knnMatch(q.desc, oldk.desc, knn, 2);
      std::vector<std::pair<int, int>> corr;  // (oldIdx, queryIdx)
      for (const auto& m : knn) {
        if (m.size() != 2) continue;
        if (!(m[0].distance < static_cast<float>(opt.knn_ratio) * m[1].distance)) continue;
        const int oi = m[0].trainIdx;
        if (oi < 0 || oi >= oldk.desc.rows || oldk.lm[oi] < 0) continue;
        if (seen[oi] == seen_stamp) continue;
        seen[oi] = seen_stamp;
        corr.emplace_back(oi, m[0].queryIdx);
      }
      if (static_cast<int>(corr.size()) < opt.min_corr_ratio) {
        std::vector<cv::DMatch> mm;
        bfc.match(q.desc, oldk.desc, mm);
        corr.clear();
        seen.assign(oldk.desc.rows, 0);
        seen_stamp = 2;
        for (const auto& m : mm) {
          if (m.distance > 64) continue;
          const int oi = m.trainIdx;
          if (oi < 0 || oi >= oldk.desc.rows || oldk.lm[oi] < 0) continue;
          if (seen[oi] == seen_stamp) continue;
          seen[oi] = seen_stamp;
          corr.emplace_back(oi, m.queryIdx);
        }
      }
      if (static_cast<int>(corr.size()) < opt.min_corr) continue;
      std::vector<cv::Point3d> obj;
      std::vector<cv::Point2d> img;
      obj.reserve(corr.size());
      img.reserve(corr.size());
      for (const auto& c : corr) {
        obj.push_back(oldk.pts[c.first]);
        img.emplace_back(q.kps[c.second].x, q.kps[c.second].y);
      }
      cv::Mat rvec, tvec, inl;
      bool ok = false;
      try {
        ok = cv::solvePnPRansac(obj, img, K, cv::noArray(), rvec, tvec, false, opt.ransac_iterations,
                                static_cast<float>(opt.ransac_reproj_px), opt.ransac_confidence, inl,
                                cv::SOLVEPNP_ITERATIVE);
      } catch (const cv::Exception&) {
        continue;
      }
      if (!ok || inl.empty()) continue;
      cv::Mat inl1 = inl.reshape(1, 1);
      const int ninl = inl1.cols;
      if (ninl < opt.min_inliers) continue;
      std::vector<cv::Point3d> objI;
      std::vector<cv::Point2d> imgI;
      objI.reserve(ninl);
      imgI.reserve(ninl);
      for (int k = 0; k < ninl; ++k) {
        const int idx = inl1.at<int>(0, k);
        if (idx < 0 || idx >= static_cast<int>(obj.size())) continue;
        objI.push_back(obj[idx]);
        imgI.push_back(img[idx]);
      }
      if (static_cast<int>(objI.size()) < opt.min_inliers) continue;
      try {
        cv::solvePnPRefineLM(objI, imgI, K, cv::noArray(), rvec, tvec);
      } catch (const cv::Exception&) {
        continue;
      }
      std::vector<cv::Point2d> proj;
      try {
        cv::projectPoints(objI, rvec, tvec, K, cv::noArray(), proj);
      } catch (const cv::Exception&) {
        continue;
      }
      if (proj.size() != objI.size()) continue;
      double s2 = 0.0;
      for (size_t k = 0; k < objI.size(); ++k) {
        const double dx = proj[k].x - imgI[k].x, dy = proj[k].y - imgI[k].y;
        s2 += dx * dx + dy * dy;
      }
      const double rms = std::sqrt(s2 / objI.size());
      const double ratio = static_cast<double>(objI.size()) / static_cast<double>(corr.size());
      // NOTE: Python used len(inl) (RANSAC inliers) for ratio & min_inliers; after LM it
      // re-projects the same inlier set, so len(objI)==len(inl) unless skipped invalid.
      if (rms > opt.max_inlier_rms_px || ratio < opt.min_inlier_ratio || static_cast<int>(objI.size()) < opt.min_inliers) continue;
      cv::Mat Rcv;
      cv::Rodrigues(rvec, Rcv);
      Eigen::Matrix3d Rwc;
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) Rwc(a, b) = Rcv.at<double>(a, b);
      Rwc.transposeInPlace();
      Eigen::Vector3d tcv(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
      Eigen::Vector3d twc = -Rwc * tcv;
      Verified v;
      v.old_i = ia; v.new_i = ib; v.matches = static_cast<int>(corr.size());
      v.inliers = static_cast<int>(objI.size()); v.ratio = ratio; v.rms = rms;
      v.T_pnp = Eigen::Matrix4d::Identity();
      v.T_pnp.block<3, 3>(0, 0) = Rwc;
      v.T_pnp.block<3, 1>(0, 3) = twc;
      verified.push_back(v);
    }
    res.verified_pairs = static_cast<int>(verified.size());
    if (opt.verbose) std::printf("verified pairs (all): %d\n", res.verified_pairs);
    // ---- NMS: best per (query keyframe, old segment) ----
    std::map<std::pair<int, int>, int> best;
    for (int i = 0; i < static_cast<int>(verified.size()); ++i) {
      const Verified& v = verified[i];
      const auto key = std::make_pair(kfs[v.new_i].frame, kfs[v.old_i].seg);
      auto it = best.find(key);
      if (it == best.end()) { best[key] = i; continue; }
      const Verified& b = verified[it->second];
      if (v.inliers > b.inliers || (v.inliers == b.inliers && v.rms < b.rms)) it->second = i;
    }
    std::vector<int> loopIds;
    for (const auto& kv : best) loopIds.push_back(kv.second);
    std::sort(loopIds.begin(), loopIds.end(), [&](int a, int b) {
      const Verified& A = verified[a];
      const Verified& B = verified[b];
      if (kfs[A.new_i].frame != kfs[B.new_i].frame) return kfs[A.new_i].frame < kfs[B.new_i].frame;
      return kfs[A.old_i].seg < kfs[B.old_i].seg;
    });
    std::vector<Loop> loops;
    for (int vi : loopIds) {
      const Verified& v = verified[vi];
      Loop l;
      l.old_i = v.old_i; l.new_i = v.new_i;
      l.old_frame = kfs[v.old_i].frame; l.new_frame = kfs[v.new_i].frame;
      l.old_seg = kfs[v.old_i].seg; l.new_seg = kfs[v.new_i].seg;
      l.cross = (l.old_seg != l.new_seg);
      l.matches = v.matches; l.inliers = v.inliers; l.ratio = v.ratio; l.rms = v.rms;
      l.T_pnp = v.T_pnp; l.node = v.new_i;
      loops.push_back(l);
    }
    res.accepted_loops = static_cast<int>(loops.size());
    if (opt.verbose) {
      for (const auto& l : loops)
        std::printf("  loop %3d(seg%d) -> %3d(seg%d) %-8s match=%3d inl=%3d ratio=%.2f rms=%.2fpx\n",
                    l.old_frame, l.old_seg, l.new_frame, l.new_seg, l.cross ? "cross_seg" : "same_seg",
                    l.matches, l.inliers, l.ratio, l.rms);
    }
    // ---- segment-pair groups & Sim3 fits ----
    std::map<std::pair<int, int>, std::vector<int>> seg_pairs;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i)
      seg_pairs[std::make_pair(loops[i].old_seg, loops[i].new_seg)].push_back(i);
    auto fit_sim3 = [&](const std::vector<int>& vs, const std::string& tag, Sim3& outS, int& outN,
                        double& outRMS, double& outSpread, double& outThr) -> bool {
      std::vector<int> keep(vs.size());
      for (size_t i = 0; i < vs.size(); ++i) keep[i] = static_cast<int>(i);
      if (vs.size() >= 3) {
        std::vector<Eigen::Matrix3d> Rs(vs.size());
        for (size_t i = 0; i < vs.size(); ++i) {
          const Loop& l = loops[static_cast<size_t>(vs[i])];
          Rs[i] = l.T_pnp.block<3, 3>(0, 0) * kfs[l.new_i].T.block<3, 3>(0, 0).transpose();
        }
        std::vector<int> bestK;
        for (size_t i = 0; i < vs.size(); ++i) {
          std::vector<int> cand;
          for (size_t j = 0; j < vs.size(); ++j)
            if (rotAngleDeg(Rs[i].transpose() * Rs[j]) < opt.sim3_rot_cluster_deg) cand.push_back(static_cast<int>(j));
          if (cand.size() > bestK.size()) bestK = cand;
        }
        keep = bestK;
      }
      std::vector<Eigen::Vector3d> src, dst;
      for (int idx : keep) {
        const Loop& l = loops[static_cast<size_t>(vs[static_cast<size_t>(idx)])];
        src.push_back(kfs[l.new_i].T.block<3, 1>(0, 3));      // query cam centre in its own world
        dst.push_back(l.T_pnp.block<3, 1>(0, 3));            // PnP cam centre in old world
      }
      if (static_cast<int>(src.size()) < opt.sim3_min_pairs) {
        if (opt.verbose) std::printf("  fit %s n=%zu rotkeep=%zu -> <3 after rotation cluster\n", tag.c_str(), vs.size(), keep.size());
        return false;
      }
      Eigen::Matrix3d R;
      Eigen::Vector3d t;
      double s = 1.0;
      if (!umeyama(src, dst, R, t, s)) return false;
      std::vector<double> errs;
      Eigen::Vector3d mdst = Eigen::Vector3d::Zero();
      for (const auto& d : dst) mdst += d;
      mdst /= static_cast<double>(dst.size());
      for (size_t i = 0; i < src.size(); ++i) {
        const Eigen::Vector3d e = s * (R * src[i]) + t - dst[i];
        errs.push_back(e.norm());
      }
      // spread = median distance of dst to mean (matches Python)
      std::vector<double> dsp;
      for (const auto& d : dst) dsp.push_back((d - mdst).norm());
      const double spread2 = medianOf(dsp);
      const double thr = std::max(opt.sim3_resid_spread_frac * spread2, opt.sim3_resid_min);
      std::vector<int> keep2;
      for (size_t i = 0; i < src.size(); ++i) if (errs[i] <= thr) keep2.push_back(static_cast<int>(i));
      if (opt.verbose) {
        std::printf("  fit %s n=%zu rotkeep=%zu spread=%.3f thr=%.3f errs=[", tag.c_str(), vs.size(), keep.size(), spread2, thr);
        for (size_t i = 0; i < errs.size(); ++i) std::printf("%s%.3f", i ? "," : "", errs[i]);
        std::printf("] keep2=%zu\n", keep2.size());
      }
      if (static_cast<int>(keep2.size()) < opt.sim3_min_pairs) return false;
      std::vector<Eigen::Vector3d> src2, dst2;
      for (int idx : keep2) { src2.push_back(src[static_cast<size_t>(idx)]); dst2.push_back(dst[static_cast<size_t>(idx)]); }
      if (!umeyama(src2, dst2, R, t, s)) return false;
      double r2 = 0.0;
      for (size_t i = 0; i < src2.size(); ++i) r2 += (s * (R * src2[i]) + t - dst2[i]).squaredNorm();
      outS = Sim3{s, R, t};
      outN = static_cast<int>(keep2.size());
      outRMS = std::sqrt(r2 / static_cast<double>(src2.size()));
      outSpread = spread2;
      outThr = thr;
      return true;
    };
    // align segments to ref 0 (forward + inverse composition, BFS)
    std::map<int, Sim3> align;
    align[0] = Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()};
    std::map<std::string, Sim3Info> sim3_info;
    bool changed = true;
    while (changed) {
      changed = false;
      for (const auto& kv : seg_pairs) {
        const int so = kv.first.first, sn = kv.first.second;
        const std::vector<int>& vs = kv.second;
        if (so == sn) continue;
        const bool soIn = align.count(so) > 0, snIn = align.count(sn) > 0;
        if (soIn && !snIn) {
          Sim3 S; int n = 0; double rms = 0, spread = 0, thr = 0;
          const std::string tag = std::to_string(so) + "->" + std::to_string(sn);
          if (!fit_sim3(vs, tag, S, n, rms, spread, thr)) continue;
          if (S.R.determinant() < 0.5 || !std::isfinite(S.s) || S.s <= 0) continue;
          const Sim3& Sp = align[so];
          Sim3 Sn;
          Sn.s = Sp.s * S.s;
          Sn.R = Sp.R * S.R;
          Sn.t = Sp.s * (Sp.R * S.t) + Sp.t;
          align[sn] = Sn;
          Sim3Info inf; inf.scale = S.s; inf.n_pairs = n; inf.parent = so; inf.resid_rms = rms; inf.spread = spread; inf.thr = thr;
          sim3_info[std::to_string(sn) + "->" + std::to_string(so)] = inf;
          changed = true;
        } else if (!soIn && snIn) {
          Sim3 S; int n = 0; double rms = 0, spread = 0, thr = 0;
          const std::string tag = std::to_string(so) + "->" + std::to_string(sn);
          if (!fit_sim3(vs, tag, S, n, rms, spread, thr)) continue;
          if (S.R.determinant() < 0.5 || !std::isfinite(S.s) || S.s <= 0) continue;
          const Sim3& Sp = align[sn];
          Sim3 So;
          So.s = Sp.s / S.s;
          So.R = Sp.R * S.R.transpose();
          So.t = Sp.t - So.s * (So.R * S.t);
          align[so] = So;
          Sim3Info inf; inf.scale = S.s; inf.n_pairs = n; inf.parent = sn; inf.resid_rms = rms; inf.spread = spread; inf.thr = thr; inf.inverted = true;
          sim3_info[std::to_string(so) + "->" + std::to_string(sn) + "_inverted"] = inf;
          changed = true;
        }
      }
    }
    if (opt.verbose) {
      std::printf("segment alignments to ref 0:");
      for (const auto& kv : align) std::printf(" %d:%.4f", kv.first, kv.second.s);
      std::printf("\n");
    }
    for (const auto& kv : align) res.segment_scale_to_ref0[kv.first] = kv.second.s;
    // ---- pose graph ----
    std::vector<Eigen::Matrix4d> T0(N);
    for (int i = 0; i < N; ++i) {
      auto it = align.find(kfs[i].seg);
      const Sim3 S = (it == align.end()) ? Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()} : it->second;
      T0[i] = sim3Apply(S, kfs[i].T);
    }
    struct OdomEdge { int i, j, gap; Eigen::Matrix4d meas; };
    std::vector<OdomEdge> odom_edges;
    for (const auto& kv : seg_frames) {
      std::vector<int> seq;
      for (int i = 0; i < N; ++i) if (kfs[i].seg == kv.first) seq.push_back(i);
      for (size_t k = 0; k + 1 < seq.size(); ++k) {
        const int a = seq[k], b = seq[k + 1];
        const int gap = kfs[b].frame - kfs[a].frame;
        if (gap > opt.odom_max_gap_frames) continue;
        odom_edges.push_back(OdomEdge{a, b, gap, invT(T0[a]) * T0[b]});
      }
    }
    struct LoopEdge { int node; Eigen::Matrix4d meas; double weight; };
    std::vector<LoopEdge> loop_edges;
    for (const auto& l : loops) {
      auto itn = align.find(l.new_seg);
      if (itn == align.end()) continue;
      auto ito = align.find(l.old_seg);
      const Sim3 So = (ito == align.end()) ? Sim3{1.0, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()} : ito->second;
      // T_pnp is in old segment world; map old world -> ref via align[old_seg] (same segment: same transform)
      const Eigen::Matrix4d T_meas_ref = sim3Apply(So, l.T_pnp);
      LoopEdge e;
      e.node = l.node;
      e.meas = T_meas_ref;
      e.weight = std::min(opt.loop_weight_cap, static_cast<double>(l.inliers) / opt.loop_weight_inliers_div);
      loop_edges.push_back(e);
    }
    res.graph_nodes = N;
    res.odom_edges = static_cast<int>(odom_edges.size());
    res.loop_edges = static_cast<int>(loop_edges.size());
    res.optimized = opt.optimize && !loop_edges.empty();
    auto huberWeight = [&](double nrm) -> double {
      if (nrm <= opt.huber_delta) return 1.0;
      return opt.huber_delta / std::max(nrm, 1e-12);
    };
    auto totalCost = [&](const std::vector<Eigen::Matrix4d>& Ts) -> double {
      double c = 0.0;
      for (const auto& e : odom_edges) {
        const double n = resOdom(e.meas, Ts[e.i], Ts[e.j]).norm();
        c += (n <= opt.huber_delta) ? 0.5 * n * n : opt.huber_delta * (n - 0.5 * opt.huber_delta);
      }
      for (const auto& e : loop_edges) {
        const double n = resUnary(e.meas, Ts[e.node]).norm();
        c += e.weight * ((n <= opt.huber_delta) ? 0.5 * n * n : opt.huber_delta * (n - 0.5 * opt.huber_delta));
      }
      return c;
    };
    std::vector<Eigen::Matrix4d> Topt = T0;
    int gnIters = 0;
    if (res.optimized && N > 1) {
      const int P = 6 * (N - 1);
      double cost0 = totalCost(T0);
      res.graph_cost_before = cost0;
      const double eps = opt.gn_eps;
      for (int it = 0; it < opt.gn_max_iterations; ++it) {
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(P, P);
        Eigen::VectorXd b = Eigen::VectorXd::Zero(P);
        // odometry terms
        for (const auto& e : odom_edges) {
          const Eigen::Matrix<double, 6, 1> r = resOdom(e.meas, Topt[e.i], Topt[e.j]);
          const double w = huberWeight(r.norm());
          int nodes[2] = {e.i, e.j};
          std::vector<int> cols;
          for (int nd : nodes) if (nd != 0) cols.push_back(nd);
          if (cols.empty()) continue;
          Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, 6 * static_cast<int>(cols.size()));
          for (size_t ci = 0; ci < cols.size(); ++ci) {
            const int nd = cols[ci];
            for (int k = 0; k < 6; ++k) {
              Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
              d[k] = eps;
              std::vector<Eigen::Matrix4d> Tp = Topt;
              Tp[nd] = Tp[nd] * poseExp(d);
              const Eigen::Matrix<double, 6, 1> rp = resOdom(e.meas, Tp[e.i], Tp[e.j]);
              J.block<6, 1>(0, static_cast<int>(ci) * 6 + k) = (rp - r) / eps;
            }
          }
          std::vector<int> allc;
          for (int nd : cols) for (int k = 0; k < 6; ++k) allc.push_back(6 * (nd - 1) + k);
          for (size_t a = 0; a < allc.size(); ++a) {
            b[allc[a]] += w * J.col(static_cast<int>(a)).dot(r);
            for (size_t c = 0; c < allc.size(); ++c)
              H(allc[a], allc[c]) += w * J.col(static_cast<int>(a)).dot(J.col(static_cast<int>(c)));
          }
        }
        // loop unary terms
        for (const auto& e : loop_edges) {
          if (e.node == 0) continue;
          const Eigen::Matrix<double, 6, 1> r = resUnary(e.meas, Topt[e.node]);
          const double nrm = r.norm();
          const double w = e.weight * huberWeight(nrm);
          Eigen::Matrix<double, 6, 6> J;
          for (int k = 0; k < 6; ++k) {
            Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
            d[k] = eps;
            const Eigen::Matrix4d Tp = Topt[e.node] * poseExp(d);
            const Eigen::Matrix<double, 6, 1> rp = resUnary(e.meas, Tp);
            J.col(k) = (rp - r) / eps;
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
        double newc = cost0;
        for (int ls = 0; ls < 10; ++ls) {
          std::vector<Eigen::Matrix4d> TsTry = Topt;
          for (int nd = 1; nd < N; ++nd) TsTry[nd] = TsTry[nd] * poseExp(step * dx.segment<6>(6 * (nd - 1)));
          const double ctry = totalCost(TsTry);
          if (std::isfinite(ctry) && ctry < cost0 - 1e-9) {
            Topt = std::move(TsTry);
            newc = ctry;
            accepted = true;
            break;
          }
          step *= 0.5;
        }
        if (opt.verbose) std::printf("  GN iter %2d cost %.4f -> %.4f (ls step %.3g) |dx|max=%.3g\n", it, cost0, newc, step, dx.cwiseAbs().maxCoeff());
        if (!accepted) break;
        gnIters = it + 1;
        if (std::fabs(cost0 - newc) < 1e-7) { cost0 = newc; break; }
        cost0 = newc;
      }
      res.graph_cost_after = totalCost(Topt);
    } else {
      res.graph_cost_before = totalCost(T0);
      res.graph_cost_after = res.graph_cost_before;
    }
    if (opt.verbose) std::printf("pose graph: nodes=%d odom_edges=%zu loop_edges=%zu optimized=%d iters=%d cost=%.4f->%.4f\n",
                                 N, odom_edges.size(), loop_edges.size(), res.optimized ? 1 : 0, gnIters,
                                 res.graph_cost_before, res.graph_cost_after);
    // ---- propagate keyframe corrections to all frames (faithful to Python port) ----
    std::map<int, std::vector<int>> by_seg;
    for (int i = 0; i < N; ++i) by_seg[kfs[i].seg].push_back(i);
    for (auto& kv : by_seg) std::sort(kv.second.begin(), kv.second.end(), [&](int a, int b) { return kfs[a].frame < kfs[b].frame; });
    // make output directory
    {
      std::string cmd = "mkdir -p \"" + out_dir + "\"";
      if (std::system(cmd.c_str()) != 0) { /* fall through to file-open error if it fails */ }
    }
    const std::string out_tum = out_dir + "/trajectory_tum.txt";
    std::ofstream fo(out_tum);
    if (!fo) { err = "cannot write " + out_tum; res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    fo << std::fixed << std::setprecision(9);
    for (size_t k = 0; k < valid_rows.size(); ++k) {
      const int f = valid_rows[k];
      const int s = F.seg[f];
      const int r = row_to_tum[f];
      Eigen::Matrix4d Tf = Eigen::Matrix4d::Identity();
      Tf.block<3, 3>(0, 0) = tum[r].R;
      Tf.block<3, 1>(0, 3) = tum[r].p;
      Eigen::Matrix4d Tc = Tf;
      auto its = by_seg.find(s);
      if (its != by_seg.end() && !its->second.empty()) {
        int ki = its->second[0];
        int bestd = std::abs(kfs[ki].frame - f);
        for (int cand : its->second) {
          const int d = std::abs(kfs[cand].frame - f);
          if (d < bestd) { bestd = d; ki = cand; }
        }
        Tc = Topt[ki] * invT(kfs[ki].T) * Tf;
      }
      Eigen::Quaterniond q(Tc.block<3, 3>(0, 0));
      q.normalize();
      fo << F.t[f] << ' ' << Tc(0, 3) << ' ' << Tc(1, 3) << ' ' << Tc(2, 3) << ' '
         << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
    fo.close();
    copyFile(frames_csv_path, out_dir + "/frames.csv");
    copyFile(calib_json_path, out_dir + "/calib_used.json");
    res.output_tum = out_tum;
    // ---- JSON summary ----
    const std::string out_json = out_dir + "/loopclosure_cpp.json";
    std::ofstream jf(out_json);
    if (!jf) { err = "cannot write " + out_json; res.error = err; if (result) *result = res; if (error) *error = err; return false; }
    jf << std::setprecision(10);
    jf << "{\n";
    jf << "  \"module\": \"" << jsonEscape(monoVoLoopClosureVersion()) << "\",\n";
    jf << "  \"mode\": \"" << (res.optimized ? "sim3+posegraph" : "sim3_only") << "\",\n";
    jf << "  \"loop_db_kfs\": " << res.loop_db_kfs << ", \"tracked_kfs\": " << res.tracked_kfs
       << ", \"candidate_pairs\": " << res.candidate_pairs << ", \"verified_pairs\": " << res.verified_pairs
       << ", \"accepted_loops\": " << res.accepted_loops << ",\n";
    jf << "  \"loops\": [\n";
    for (size_t i = 0; i < loops.size(); ++i) {
      const Loop& l = loops[i];
      jf << "    {\"old_frame\": " << l.old_frame << ", \"new_frame\": " << l.new_frame
         << ", \"old_seg\": " << l.old_seg << ", \"new_seg\": " << l.new_seg
         << ", \"cross_seg\": " << (l.cross ? "true" : "false")
         << ", \"matches\": " << l.matches << ", \"inliers\": " << l.inliers
         << ", \"inlier_ratio\": " << l.ratio << ", \"rms_px\": " << l.rms << "}"
         << (i + 1 < loops.size() ? "," : "") << "\n";
    }
    jf << "  ],\n";
    jf << "  \"segment_sim3\": {\n";
    {
      size_t c = 0;
      for (const auto& kv : sim3_info) {
        const Sim3Info& si = kv.second;
        jf << "    \"" << jsonEscape(kv.first) << "\": {\"scale\": " << si.scale << ", \"n_pairs\": " << si.n_pairs
           << ", \"parent\": " << si.parent << ", \"resid_rms\": " << si.resid_rms << ", \"spread\": " << si.spread
           << ", \"thr\": " << si.thr << ", \"inverted\": " << (si.inverted ? "true" : "false") << "}"
           << (++c < sim3_info.size() ? "," : "") << "\n";
      }
    }
    jf << "  },\n";
    jf << "  \"segment_alignment_to_ref0_scale\": {";
    {
      size_t c = 0;
      for (const auto& kv : res.segment_scale_to_ref0)
        jf << (c++ ? ", " : "") << "\"" << kv.first << "\": " << kv.second;
    }
    jf << "},\n";
    jf << "  \"pose_graph\": {\"nodes\": " << res.graph_nodes << ", \"odom_edges\": " << res.odom_edges
       << ", \"loop_edges\": " << res.loop_edges << ", \"optimized\": " << (res.optimized ? "true" : "false")
       << ", \"gn_iterations\": " << gnIters << ", \"cost_before\": " << res.graph_cost_before
       << ", \"cost_after\": " << res.graph_cost_after << "},\n";
    res.runtime_ms = msSince(t_start);
    jf << "  \"runtime_ms\": " << res.runtime_ms << ",\n";
    jf << "  \"output_trajectory\": \"" << jsonEscape(out_tum) << "\"\n";
    jf << "}\n";
    jf.close();
    res.output_json = out_json;
    res.ok = true;
    if (opt.verbose) {
      std::printf("accepted loops: %d -> corrected trajectory: %s\n", res.accepted_loops, out_tum.c_str());
      std::printf("runtime %.1f ms\n", res.runtime_ms);
    }
    if (result) *result = res;
    return true;
  } catch (const cv::Exception& e) {
    err = std::string("OpenCV exception: ") + e.what();
  } catch (const std::exception& e) {
    err = std::string("exception: ") + e.what();
  }
  res.ok = false;
  res.error = err;
  if (result) *result = res;
  if (error) *error = err;
  return false;
}

}  // namespace mono_vo
}  // namespace xunjing
