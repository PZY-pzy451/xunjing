// orb_relrot.cpp -- ORB + essential-matrix relative-rotation frontend (task-59).
// Rotation-only trajectory for B10 hand-eye: R_wc(t0)=I; R_wc(j)=R_wc(i)*R_rel(i->j); t=0.
// recoverPose returns R such that X_j = R * X_i + t  =>  R_rel = R_{j<-i} = R_wc_i^T R_wc_j.
// Standard TUM output: timestamp_ns tx ty tz qx qy qz qw  (T_wc; t=0; q=xyzw; TRACKING/valid frames only).
#include "orb_relrot.hpp"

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
#include <filesystem>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace xunjing {
namespace orb_relrot {

namespace {
using Clock = std::chrono::steady_clock;
constexpr double kPi = 3.14159265358979323846;
inline double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

struct Frame {
  int index = 0;
  long long ts_ns = 0;
  std::string path;
  std::vector<cv::KeyPoint> kps;
  cv::Mat desc;
  bool has_image = false;
};

std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
  return s.substr(a, b - a);
}
std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == ',') { out.push_back(trim(cur)); cur.clear(); }
    else if (c != '\r') cur.push_back(c);
  }
  out.push_back(trim(cur));
  return out;
}
bool readFile(const std::string& path, std::string& out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}
bool jsonFindNumberAfter(const std::string& s, size_t start, const std::string& key, double& out) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat, start);
  if (p == std::string::npos) return false;
  p = s.find(':', p + pat.size());
  if (p == std::string::npos) return false;
  const char* b = s.c_str() + p + 1;
  char* e = nullptr;
  const double v = std::strtod(b, &e);
  if (e == b) return false;
  out = v;
  return true;
}
bool jsonFindNumbersAfter(const std::string& s, size_t start, const std::string& key, std::vector<double>& out) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat, start);
  if (p == std::string::npos) return false;
  const size_t lb = s.find('[', p);
  const size_t rb = s.find(']', lb == std::string::npos ? p : lb);
  if (lb == std::string::npos || rb == std::string::npos) return false;
  const char* cur = s.c_str() + lb + 1;
  const char* endAll = s.c_str() + rb;
  while (cur < endAll) {
    while (cur < endAll && (*cur == ' ' || *cur == '\t' || *cur == '\n' || *cur == '\r' || *cur == ',')) ++cur;
    if (cur >= endAll) break;
    char* e = nullptr;
    const double v = std::strtod(cur, &e);
    if (e == cur) break;
    out.push_back(v);
    cur = e;
  }
  return !out.empty();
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
double rotAngleDeg(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  return std::acos(c) * 180.0 / kPi;
}
Eigen::Matrix3d so3ExpV(const Eigen::Vector3d& w) {
  const double th = w.norm();
  if (th < 1e-12) {
    Eigen::Matrix3d S;
    S << 0, -w[2], w[1], w[2], 0, -w[0], -w[1], w[0], 0;
    return Eigen::Matrix3d::Identity() + S;
  }
  return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
Eigen::Vector3d so3LogM(const Eigen::Matrix3d& R) {
  double c = (R.trace() - 1.0) * 0.5;
  c = std::max(-1.0, std::min(1.0, c));
  const double th = std::acos(c);
  if (th < 1e-10) {
    return 0.5 * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  }
  if (th > 3.13) {
    Eigen::AngleAxisd aa(R);
    return aa.angle() * aa.axis();
  }
  const double k = th / (2.0 * std::sin(th));
  return k * Eigen::Vector3d(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
}
Eigen::Matrix3d fromCv(const cv::Mat& m) {
  Eigen::Matrix3d R;
  for (int a = 0; a < 3; ++a)
    for (int b = 0; b < 3; ++b) R(a, b) = m.at<double>(a, b);
  return R;
}

struct MetaK {
  double fx = 390.34382978723403, fy = 457.296, cx = 312.5234042553191, cy = 248.375;
  double width = 640, height = 480;
  std::vector<double> dist;
  bool from_meta = false;
};

bool loadMeta(const std::string& path, MetaK& K, std::string& err) {
  std::string s;
  if (!readFile(path, s)) { err = "cannot read meta.json: " + path; return false; }
  const size_t camPos = s.find("\"camera\"");
  const size_t intPos = (camPos == std::string::npos) ? 0 : s.find("\"intrinsics\"", camPos);
  const size_t base = (intPos == std::string::npos) ? 0 : intPos;
  double v = 0.0;
  bool any = false;
  if (jsonFindNumberAfter(s, base, "fx", v)) { K.fx = v; any = true; }
  if (jsonFindNumberAfter(s, base, "fy", v)) { K.fy = v; any = true; }
  if (jsonFindNumberAfter(s, base, "cx", v)) { K.cx = v; any = true; }
  if (jsonFindNumberAfter(s, base, "cy", v)) { K.cy = v; any = true; }
  std::vector<double> D;
  if (jsonFindNumbersAfter(s, base, "distortion_coeffs", D)) K.dist = D;
  if (camPos != std::string::npos) {
    if (jsonFindNumberAfter(s, camPos, "width", v) && v >= 100) K.width = v;
    if (jsonFindNumberAfter(s, camPos, "height", v) && v >= 100) K.height = v;
  }
  K.from_meta = any;
  if (!any) { err = "meta.json has no camera.intrinsics fx/fy/cx/cy"; return false; }
  return true;
}

bool loadFrames(const std::string& csvPath, const std::string& baseDir, int maxFrames,
                std::vector<Frame>& frames, std::string& err) {
  std::ifstream in(csvPath);
  if (!in) { err = "cannot open frames.csv: " + csvPath; return false; }
  std::string line;
  if (!std::getline(in, line)) { err = "empty frames.csv"; return false; }
  auto hdr = splitCsv(line);
  auto col = [&](const std::string& name) -> int {
    for (size_t i = 0; i < hdr.size(); ++i)
      if (hdr[i] == name) return static_cast<int>(i);
    return -1;
  };
  int c_file = col("filename");
  int c_idx = col("frame_index");
  int c_ts = col("sensor_timestamp_ns");
  if (c_ts < 0) c_ts = col("image_timestamp_ns");
  if (c_ts < 0) c_ts = col("timestamp_ns");
  if (c_file < 0 || c_ts < 0) { err = "frames.csv missing filename/sensor_timestamp_ns"; return false; }
  frames.clear();
  int rowSeq = 0;
  while (std::getline(in, line)) {
    if (trim(line).empty()) continue;
    auto v = splitCsv(line);
    if (static_cast<int>(v.size()) <= std::max({c_file, c_ts, c_idx})) { ++rowSeq; continue; }
    try {
      Frame f;
      f.index = (c_idx >= 0) ? std::stoi(v[c_idx]) : rowSeq;
      f.ts_ns = std::stoll(v[c_ts]);
      f.path = baseDir + "/" + v[c_file];
      frames.push_back(std::move(f));
      ++rowSeq;
    } catch (const std::exception&) { ++rowSeq; continue; }
    if (maxFrames > 0 && static_cast<int>(frames.size()) >= maxFrames) break;
  }
  if (frames.empty()) { err = "no frames in frames.csv"; return false; }
  return true;
}
}  // namespace

const char* version() {
  return "xunjing_orb_relrot 1.0.0 (C++17/OpenCV ORB + essential relative-rotation frontend; rotation-only TUM; task-59)";
}

bool run(const Options& opt, const std::string& out_dir, Result* resOut, std::string* error) {
  const auto tStart = Clock::now();
  Result res;
  std::string err;
  try {
    const std::string fixture = opt.fixture_dir;
    if (fixture.empty()) { err = "fixture_dir is required"; res.error = err; if (resOut) *resOut = res; if (error) *error = err; return false; }
    const std::string framesCsv = opt.frames_csv.empty() ? (fixture + "/frames.csv") : opt.frames_csv;
    const std::string metaJson = opt.meta_json.empty() ? (fixture + "/meta.json") : opt.meta_json;
    const std::string framesDir = opt.frames_dir.empty() ? fixture : opt.frames_dir;
    MetaK meta;
    if (!loadMeta(metaJson, meta, err)) { res.error = err; if (resOut) *resOut = res; if (error) *error = err; return false; }
    std::vector<Frame> frames;
    if (!loadFrames(framesCsv, framesDir, opt.max_frames, frames, err)) {
      res.error = err; if (resOut) *resOut = res; if (error) *error = err; return false;
    }
    const int N = static_cast<int>(frames.size());
    res.n_frames = N;
    if (opt.verbose) {
      std::printf("[orb_relrot] %s\n", version());
      std::printf("  fixture=%s frames=%d K=%.4f/%.4f/%.4f/%.4f D=%zu nfeatures=%d step=%d emit_all=%d\n",
                  fixture.c_str(), N, meta.fx, meta.fy, meta.cx, meta.cy, meta.dist.size(), opt.nfeatures,
                  opt.step, opt.emit_all ? 1 : 0);
    }
    cv::Mat K = cv::Mat::zeros(3, 3, CV_64F);
    K.at<double>(0, 0) = meta.fx; K.at<double>(1, 1) = meta.fy;
    K.at<double>(0, 2) = meta.cx; K.at<double>(1, 2) = meta.cy; K.at<double>(2, 2) = 1.0;
    cv::Mat D;
    if (!meta.dist.empty()) {
      D = cv::Mat(1, static_cast<int>(meta.dist.size()), CV_64F);
      for (size_t i = 0; i < meta.dist.size(); ++i) D.at<double>(0, static_cast<int>(i)) = meta.dist[i];
    }
    // ---- ORB features per frame ----
    const auto tOrb0 = Clock::now();
    cv::Ptr<cv::ORB> orb = cv::ORB::create(opt.nfeatures, static_cast<float>(opt.scale_factor), opt.nlevels,
                                           opt.edge_threshold, 0, 2, cv::ORB::HARRIS_SCORE,
                                           opt.patch_size, opt.fast_threshold);
    for (auto& f : frames) {
      cv::Mat gray = cv::imread(f.path, cv::IMREAD_GRAYSCALE);
      if (gray.empty()) { ++res.n_missing_images; f.has_image = false; continue; }
      f.has_image = true;
      orb->detectAndCompute(gray, cv::noArray(), f.kps, f.desc);
      if (f.desc.empty() || f.desc.rows == 0) f.desc = cv::Mat();
    }
    res.orb_ms = msSince(tOrb0);
    // ---- pair estimator ----
    cv::BFMatcher bf(cv::NORM_HAMMING, false);
    cv::BFMatcher bfc(cv::NORM_HAMMING, true);
    const int method = (opt.ransac_method == 1) ? cv::LMEDS : cv::RANSAC;
    auto estimateRel = [&](int i, int j, Transition& tr, Eigen::Matrix3d& Rrel) -> bool {
      tr = Transition();
      tr.a = i; tr.b = j; tr.how = "direct";
      const Frame& A = frames[static_cast<size_t>(i)];
      const Frame& B = frames[static_cast<size_t>(j)];
      if (A.desc.empty() || B.desc.empty()) return false;
      if (A.desc.rows < opt.min_corr || B.desc.rows < opt.min_corr) return false;
      std::vector<cv::Point2f> p1, p2;
      // kNN ratio-test matches
      {
        std::vector<std::vector<cv::DMatch>> knn;
        bf.knnMatch(A.desc, B.desc, knn, 2);
        std::vector<char> used(static_cast<size_t>(B.desc.rows), 0);
        for (const auto& m : knn) {
          if (m.size() != 2) continue;
          if (!(m[0].distance < static_cast<float>(opt.match_ratio) * m[1].distance)) continue;
          if (m[0].distance > static_cast<float>(opt.max_hamming)) continue;
          const int oi = m[0].trainIdx;
          if (oi < 0 || oi >= B.desc.rows || used[static_cast<size_t>(oi)]) continue;
          used[static_cast<size_t>(oi)] = 1;
          p1.push_back(A.kps[static_cast<size_t>(m[0].queryIdx)].pt);
          p2.push_back(B.kps[static_cast<size_t>(oi)].pt);
        }
      }
      // crossCheck fallback if too few ratio matches
      if (static_cast<int>(p1.size()) < opt.min_corr) {
        std::vector<cv::DMatch> mm;
        bfc.match(A.desc, B.desc, mm);
        std::vector<cv::Point2f> q1, q2;
        std::vector<char> used(static_cast<size_t>(B.desc.rows), 0);
        for (const auto& m : mm) {
          if (m.distance > static_cast<float>(opt.max_hamming)) continue;
          if (used[static_cast<size_t>(m.trainIdx)]) continue;
          used[static_cast<size_t>(m.trainIdx)] = 1;
          q1.push_back(A.kps[static_cast<size_t>(m.queryIdx)].pt);
          q2.push_back(B.kps[static_cast<size_t>(m.trainIdx)].pt);
        }
        if (q1.size() > p1.size()) { p1.swap(q1); p2.swap(q2); }
      }
      tr.matches = static_cast<int>(p1.size());
      if (static_cast<int>(p1.size()) < opt.min_corr || static_cast<int>(p1.size()) < opt.min_inliers) return false;
      cv::Mat Rcv, tcv, mask;
      try {
        std::vector<cv::Point2f> u1, u2;
        if (opt.use_dist && !meta.dist.empty() && D.rows > 0) {
          cv::undistortPoints(p1, u1, K, D, cv::noArray(), K);
          cv::undistortPoints(p2, u2, K, D, cv::noArray(), K);
        }
        cv::Mat E;
        if (opt.use_dist && !meta.dist.empty() && D.rows > 0) {
          E = cv::findEssentialMat(u1, u2, K, method, opt.ransac_prob, opt.ransac_thresh_px, mask);
        } else {
          E = cv::findEssentialMat(p1, p2, K, method, opt.ransac_prob, opt.ransac_thresh_px, mask);
        }
        if (E.empty() || E.rows != 3 || E.cols != 3) return false;
        double Enorm = 0.0;
        for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) Enorm += E.at<double>(a, b) * E.at<double>(a, b);
        if (!(Enorm > 1e-18)) return false;
        // Acceptance uses the essential-matrix support (findEssentialMat inliers), NOT the
        // recoverPose cheirality count: for near-pure rotation / small baseline the translation
        // direction is ill-conditioned, so cheirality rejects many valid matches although R is
        // still accurate (diagnostic: E-inliers 170-490, E ratio 0.6-0.9, cheirality 3-60,
        // R error ~0.0-0.2 deg after undistortion).
        const int e_inl = (mask.empty() ? 0 : cv::countNonZero(mask));
        int ninl = 0;
        if (opt.use_dist && !meta.dist.empty() && D.rows > 0) {
          ninl = cv::recoverPose(E, u1, u2, K, Rcv, tcv, mask);
        } else {
          ninl = cv::recoverPose(E, p1, p2, K, Rcv, tcv, mask);
        }
        tr.inliers = e_inl;
        tr.cheirality_inliers = ninl;
        tr.ratio = static_cast<double>(e_inl) / std::max(1, tr.matches);
        if (e_inl < opt.min_inliers || tr.ratio < opt.min_inlier_ratio) return false;
        // recoverPose is accurate when its cheirality support is decent.  For near-pure
        // rotation / small baseline cheirality is ill-conditioned (can be 0-2 even though the
        // rotation is accurate); then decompose E and take the small-angle candidate
        // (the true relative rotation is < max_rel_angle_deg; the other candidate is ~180 deg
        // away).  This recovers R for the common low-parallax pairs without relying on t.
        bool haveR = false;
        if (!Rcv.empty() && ninl >= opt.min_cheirality_inliers) {
          Rrel = fromCv(Rcv);
          if (Rrel.allFinite()) haveR = true;
        }
        if (!haveR) {
          cv::Mat R1, R2, tdec;
          cv::decomposeEssentialMat(E, R1, R2, tdec);
          if (R1.empty() || R2.empty()) return false;
          const Eigen::Matrix3d Ra = fromCv(R1);
          const Eigen::Matrix3d Rb = fromCv(R2);
          const double aa = rotAngleDeg(Ra);
          const double ab = rotAngleDeg(Rb);
          Rrel = (aa <= ab) ? Ra : Rb;
          if (!Rrel.allFinite()) return false;
        }
        const double det = Rrel.determinant();
        if (std::fabs(det - 1.0) > 1e-2) return false;
        // re-orthonormalize (SVD) just in case
        Eigen::JacobiSVD<Eigen::Matrix3d> svd(Rrel, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Rrel = svd.matrixU() * svd.matrixV().transpose();
        if (Rrel.determinant() < 0) return false;
        tr.angle_deg = rotAngleDeg(Rrel);
        if (!(tr.angle_deg <= opt.max_rel_angle_deg)) return false;
        tr.ok = true;
        return true;
      } catch (const cv::Exception&) {
        return false;
      }
    };
    // ---- chain keyframes ----
    const auto tMatch0 = Clock::now();
    const int step = std::max(1, opt.step);
    std::vector<int> kf;
    for (int i = 0; i < N; i += step) kf.push_back(i);
    if (kf.empty() || kf.back() != N - 1) kf.push_back(N - 1);
    std::vector<Eigen::Matrix3d> R(static_cast<size_t>(N), Eigen::Matrix3d::Identity());
    std::vector<char> have(static_cast<size_t>(N), 0);
    have[0] = 1;
    R[0] = Eigen::Matrix3d::Identity();
    std::vector<Eigen::Matrix3d> adjRel(static_cast<size_t>(N), Eigen::Matrix3d::Identity());
    std::vector<char> adjOk(static_cast<size_t>(N), 0);
    res.n_keyframes = static_cast<int>(kf.size());
    int ki = 0;
    while (ki + 1 < static_cast<int>(kf.size())) {
      const int a = kf[static_cast<size_t>(ki)];
      const int b = kf[static_cast<size_t>(ki + 1)];
      Transition tr;
      Eigen::Matrix3d Rrel;
      if (estimateRel(a, b, tr, Rrel)) {
        R[b] = R[a] * Rrel;
        have[b] = 1;
        if (step == 1) { adjRel[static_cast<size_t>(a)] = Rrel; adjOk[static_cast<size_t>(a)] = 1; }
        ++res.n_ok;
        res.transitions.push_back(tr);
        ++ki;
        continue;
      }
      // failed direct pair
      tr.how = "held";
      res.transitions.push_back(tr);
      bool done = false;
      // bridge: try direct a -> next keyframe c (skip b); slerp fills b
      if (opt.bridge_failed && ki + 2 < static_cast<int>(kf.size())) {
        const int c = kf[static_cast<size_t>(ki + 2)];
        Transition tb;
        Eigen::Matrix3d Rrel2;
        if (estimateRel(a, c, tb, Rrel2)) {
          tb.how = "bridge";
          R[c] = R[a] * Rrel2;
          have[c] = 1;
          ++res.n_bridge;
          res.transitions.push_back(tb);
          ki += 2;
          done = true;
        }
      }
      if (done) continue;
      // adjacent fallback within [a,b]: a -> a+1 -> ... -> b
      {
        bool allok = true;
        Eigen::Matrix3d Rc = R[a];
        std::vector<std::pair<int, Eigen::Matrix3d>> rels;
        for (int p = a; p < b; ++p) {
          Transition ta;
          Eigen::Matrix3d rr;
          if (!estimateRel(p, p + 1, ta, rr)) { allok = false; break; }
          rels.emplace_back(p, rr);
        }
        if (allok && !rels.empty()) {
          for (const auto& pr : rels) Rc = Rc * pr.second;
          R[b] = Rc;
          have[b] = 1;
          ++res.n_adjacent_fallback;
          Transition tf;
          tf.a = a; tf.b = b; tf.how = "adjacent_fallback"; tf.ok = true; tf.matches = 0; tf.inliers = 0;
          res.transitions.push_back(tf);
        } else {
          // hold: no rotation increment across this span
          R[b] = R[a];
          have[b] = 1;
          ++res.n_held;
        }
      }
      ++ki;
    }
    res.match_ms = msSince(tMatch0);
    // ---- SLERP fill missing frames (emit all) ----
    const auto tWrite0 = Clock::now();
    std::vector<int> anchors;
    for (int i = 0; i < N; ++i) if (have[static_cast<size_t>(i)]) anchors.push_back(i);
    for (int i = 0; i < N; ++i) {
      if (have[static_cast<size_t>(i)]) continue;
      // previous / next anchor
      auto it = std::lower_bound(anchors.begin(), anchors.end(), i);
      const int next = (it == anchors.end()) ? -1 : *it;
      const int prev = (it == anchors.begin()) ? -1 : *(it - 1);
      if (prev >= 0 && next >= 0) {
        const double dt = static_cast<double>(frames[static_cast<size_t>(next)].ts_ns - frames[static_cast<size_t>(prev)].ts_ns);
        double f = (dt > 0) ? static_cast<double>(frames[static_cast<size_t>(i)].ts_ns - frames[static_cast<size_t>(prev)].ts_ns) / dt : 0.5;
        f = std::max(0.0, std::min(1.0, f));
        Eigen::Quaterniond qa(R[static_cast<size_t>(prev)]);
        Eigen::Quaterniond qb(R[static_cast<size_t>(next)]);
        if (qa.dot(qb) < 0.0) qb.coeffs() = -qb.coeffs();
        Eigen::Quaterniond q = qa.slerp(f, qb).normalized();
        R[static_cast<size_t>(i)] = q.toRotationMatrix();
        ++res.n_slerp_fill;
      } else if (prev >= 0) {
        R[static_cast<size_t>(i)] = R[static_cast<size_t>(prev)];
        ++res.n_slerp_fill;
      } else if (next >= 0) {
        R[static_cast<size_t>(i)] = R[static_cast<size_t>(next)];
        ++res.n_slerp_fill;
      }
    }
    // ---- optional global rotation averaging over multi-lag essential constraints ----
    // Chain drift is the main weakness of pure relative-rotation integration (host: ~22 deg
    // over 40 s).  We build relative-rotation constraints at several lags (default 0.05/0.1/
    // 0.2/0.4 s), initialise from the chain, and run a robust (Huber) SO(3) GN: fix node 0,
    // right perturbation R_i <- R_i exp(dx_i), numeric 3x3 Jacobians, LDLT, backtracking.
    const std::vector<Eigen::Matrix3d> Rchain = R;
    if (opt.rotavg) {
      const auto tRa0 = Clock::now();
      std::vector<int> lags;
      {
        std::stringstream ss(opt.lags);
        std::string tok;
        while (std::getline(ss, tok, ',')) {
          const int d = std::atoi(tok.c_str());
          if (d >= 1 && d < N) lags.push_back(d);
        }
      }
      std::sort(lags.begin(), lags.end());
      lags.erase(std::unique(lags.begin(), lags.end()), lags.end());
      struct RC { int i; int j; Eigen::Matrix3d Rm; };
      std::vector<RC> cons;
      for (int d : lags) {
        for (int i = 0; i + d < N; ++i) {
          const int j = i + d;
          Eigen::Matrix3d Rm;
          if (d == 1 && adjOk[static_cast<size_t>(i)]) {
            Rm = adjRel[static_cast<size_t>(i)];
          } else {
            Transition tt;
            if (!estimateRel(i, j, tt, Rm)) continue;
          }
          cons.push_back(RC{i, j, Rm});
        }
      }
      // long-range constraints (1-8 s): anchor absolute orientation and suppress cumulative drift
      {
        std::vector<int> ll;
        std::stringstream ss(opt.long_lags);
        std::string tok;
        while (std::getline(ss, tok, ',')) {
          const int d = std::atoi(tok.c_str());
          if (d >= 1 && d < N) ll.push_back(d);
        }
        std::sort(ll.begin(), ll.end());
        ll.erase(std::unique(ll.begin(), ll.end()), ll.end());
        for (int d : ll) {
          const int stride = std::max(1, d / 4);
          for (int i = 0; i + d < N; i += stride) {
            Transition tt;
            Eigen::Matrix3d Rm;
            if (!estimateRel(i, i + d, tt, Rm)) continue;
            cons.push_back(RC{i, i + d, Rm});
            ++res.n_rotavg_long_constraints;
          }
        }
      }
      res.n_rotavg_constraints = static_cast<int>(cons.size());
      res.rotavg_used = true;
      const double delta = opt.rotavg_huber_deg * kPi / 180.0;
      auto huber = [&](double n) { return (n <= delta) ? 1.0 : delta / std::max(n, 1e-15); };
      auto loss = [&](double n) { return (n <= delta) ? 0.5 * n * n : delta * (n - 0.5 * delta); };
      auto totalCost = [&](const std::vector<Eigen::Matrix3d>& Rs) -> double {
        double c = 0.0;
        for (const auto& e : cons) {
          const Eigen::Matrix3d E = (Rs[static_cast<size_t>(e.i)] * e.Rm).transpose() * Rs[static_cast<size_t>(e.j)];
          c += loss(so3LogM(E).norm());
        }
        return c;
      };
      double cost0 = totalCost(R);
      res.rotavg_cost_before = cost0;
      const int P = 3 * (N - 1);
      const double eps = 1e-5;
      for (int it = 0; it < opt.rotavg_iters; ++it) {
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(P, P);
        Eigen::VectorXd b = Eigen::VectorXd::Zero(P);
        for (const auto& e : cons) {
          const Eigen::Matrix3d E = (R[static_cast<size_t>(e.i)] * e.Rm).transpose() * R[static_cast<size_t>(e.j)];
          const Eigen::Vector3d r = so3LogM(E);
          const double w = huber(r.norm());
          Eigen::Matrix<double, 3, 6> J = Eigen::Matrix<double, 3, 6>::Zero();
          for (int k = 0; k < 3; ++k) {
            Eigen::Vector3d d = Eigen::Vector3d::Zero();
            d[k] = eps;
            if (e.i != 0) {
              const Eigen::Matrix3d Rp = R[static_cast<size_t>(e.i)] * so3ExpV(d);
              const Eigen::Vector3d rp = so3LogM((Rp * e.Rm).transpose() * R[static_cast<size_t>(e.j)]);
              J.block<3, 1>(0, k) = (rp - r) / eps;
            }
            {
              const Eigen::Matrix3d Rp = R[static_cast<size_t>(e.j)] * so3ExpV(d);
              const Eigen::Vector3d rp = so3LogM((R[static_cast<size_t>(e.i)] * e.Rm).transpose() * Rp);
              J.block<3, 1>(0, 3 + k) = (rp - r) / eps;
            }
          }
          int cols[6]; int nc = 0;
          if (e.i != 0) for (int k = 0; k < 3; ++k) cols[nc++] = 3 * (e.i - 1) + k;
          if (e.j != 0) for (int k = 0; k < 3; ++k) cols[nc++] = 3 * (e.j - 1) + k;
          if (nc == 0) continue;
          Eigen::MatrixXd Js(3, nc);
          int cidx = 0;
          if (e.i != 0) { Js.block<3, 3>(0, cidx) = J.block<3, 3>(0, 0); cidx += 3; }
          if (e.j != 0) { Js.block<3, 3>(0, cidx) = J.block<3, 3>(0, 3); cidx += 3; }
          for (int a = 0; a < nc; ++a) {
            b[cols[a]] += w * Js.col(a).dot(r);
            for (int cc = 0; cc < nc; ++cc) H(cols[a], cols[cc]) += w * Js.col(a).dot(Js.col(cc));
          }
        }
        Eigen::MatrixXd A = H + opt.rotavg_damping * Eigen::MatrixXd::Identity(P, P);
        Eigen::VectorXd dx = A.ldlt().solve(-b);
        if (!dx.allFinite()) break;
        double stepLs = 1.0; bool acc = false; double newc = cost0;
        for (int ls = 0; ls < 12; ++ls) {
          std::vector<Eigen::Matrix3d> Rtry = R;
          for (int nd = 1; nd < N; ++nd)
            Rtry[static_cast<size_t>(nd)] = R[static_cast<size_t>(nd)] * so3ExpV(stepLs * dx.segment<3>(3 * (nd - 1)));
          const double ctry = totalCost(Rtry);
          if (std::isfinite(ctry) && ctry < cost0 - 1e-12) { R.swap(Rtry); newc = ctry; acc = true; break; }
          stepLs *= 0.5;
        }
        if (opt.verbose) std::printf("  rotavg iter %2d cost %.5f -> %.5f (ls %.3g) |dx|max=%.3g\n", it, cost0, newc, stepLs, dx.cwiseAbs().maxCoeff());
        if (!acc) break;
        res.rotavg_iterations = it + 1;
        if (std::fabs(cost0 - newc) < 1e-10) { cost0 = newc; break; }
        cost0 = newc;
      }
      res.rotavg_cost_after = totalCost(R);
      res.rotavg_ms = msSince(tRa0);
      if (opt.verbose) std::printf("  rotavg: constraints=%d lags=%s cost %.5f -> %.5f iters=%d (%.1f ms)\n",
                                   res.n_rotavg_constraints, opt.lags.c_str(), res.rotavg_cost_before, res.rotavg_cost_after, res.rotavg_iterations, res.rotavg_ms);
    }
    // ---- write outputs ----
    std::error_code ec;
    std::filesystem::create_directories(out_dir, ec);
    const std::string outTum = out_dir + "/trajectory_tum.txt";
    std::ofstream fo(outTum);
    if (!fo) { err = "cannot write " + outTum; res.error = err; if (resOut) *resOut = res; if (error) *error = err; return false; }
    fo << std::fixed << std::setprecision(9);
    int nPoses = 0;
    for (int i = 0; i < N; ++i) {
      if (!opt.emit_all && !have[static_cast<size_t>(i)]) continue;
      Eigen::Quaterniond q(R[static_cast<size_t>(i)]);
      q.normalize();
      if (q.w() < 0.0) q.coeffs() = -q.coeffs();
      fo << static_cast<double>(frames[static_cast<size_t>(i)].ts_ns) << " 0 0 0 "
         << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
      ++nPoses;
    }
    fo.close();
    res.n_poses = nPoses;
    if (opt.rotavg) {
      const std::string outChain = out_dir + "/trajectory_tum_chain.txt";
      std::ofstream fc(outChain);
      if (fc) {
        fc << std::fixed << std::setprecision(9);
        for (int i = 0; i < N; ++i) {
          if (!opt.emit_all && !have[static_cast<size_t>(i)]) continue;
          Eigen::Quaterniond q(Rchain[static_cast<size_t>(i)]);
          q.normalize();
          if (q.w() < 0.0) q.coeffs() = -q.coeffs();
          fc << static_cast<double>(frames[static_cast<size_t>(i)].ts_ns) << " 0 0 0 "
             << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
        }
        res.output_tum_chain = outChain;
      }
    }
    // JSON summary
    const std::string outJson = out_dir + "/orb_relrot_result.json";
    std::ofstream jf(outJson);
    if (!jf) { err = "cannot write " + outJson; res.error = err; if (resOut) *resOut = res; if (error) *error = err; return false; }
    jf << std::setprecision(10);
    jf << "{\n";
    jf << "  \"schema\": \"xunjing.orb_relrot.result.v1\",\n";
    jf << "  \"version\": \"" << jsonEscape(version()) << "\",\n";
    jf << "  \"status\": \"ok\",\n";
    jf << "  \"fixture_dir\": \"" << jsonEscape(fixture) << "\",\n";
    jf << "  \"frames_csv\": \"" << jsonEscape(framesCsv) << "\",\n";
    jf << "  \"meta_json\": \"" << jsonEscape(metaJson) << "\",\n";
    jf << "  \"camera\": {\"width\": " << meta.width << ", \"height\": " << meta.height
       << ", \"fx\": " << meta.fx << ", \"fy\": " << meta.fy << ", \"cx\": " << meta.cx << ", \"cy\": " << meta.cy
       << ", \"dist_coeffs\": [";
    for (size_t i = 0; i < meta.dist.size(); ++i) jf << (i ? ", " : "") << meta.dist[i];
    jf << "]},\n";
    jf << "  \"options\": {\"nfeatures\": " << opt.nfeatures << ", \"scale_factor\": " << opt.scale_factor
       << ", \"nlevels\": " << opt.nlevels << ", \"edge_threshold\": " << opt.edge_threshold
       << ", \"fast_threshold\": " << opt.fast_threshold << ", \"match_ratio\": " << opt.match_ratio
       << ", \"max_hamming\": " << opt.max_hamming << ", \"min_corr\": " << opt.min_corr
       << ", \"min_inliers\": " << opt.min_inliers << ", \"min_inlier_ratio\": " << opt.min_inlier_ratio
       << ", \"min_cheirality_inliers\": " << opt.min_cheirality_inliers
       << ", \"ransac_method\": \"" << (opt.ransac_method == 1 ? "LMEDS" : "RANSAC")
       << "\", \"ransac_prob\": " << opt.ransac_prob << ", \"ransac_thresh_px\": " << opt.ransac_thresh_px
       << ", \"use_dist\": " << (opt.use_dist ? "true" : "false") << ", \"max_rel_angle_deg\": " << opt.max_rel_angle_deg
       << ", \"step\": " << step << ", \"emit_all\": " << (opt.emit_all ? "true" : "false")
       << ", \"bridge_failed\": " << (opt.bridge_failed ? "true" : "false")
       << ", \"rotavg\": " << (opt.rotavg ? "true" : "false") << ", \"lags\": \"" << jsonEscape(opt.lags)
       << "\", \"long_lags\": \"" << jsonEscape(opt.long_lags)
       << "\", \"rotavg_huber_deg\": " << opt.rotavg_huber_deg << ", \"rotavg_iters\": " << opt.rotavg_iters
       << ", \"rotavg_damping\": " << opt.rotavg_damping << "},\n";
    jf << "  \"counts\": {\"n_frames\": " << N << ", \"n_poses\": " << nPoses << ", \"n_keyframes\": " << res.n_keyframes
       << ", \"n_ok\": " << res.n_ok << ", \"n_bridge\": " << res.n_bridge
       << ", \"n_adjacent_fallback\": " << res.n_adjacent_fallback << ", \"n_held\": " << res.n_held
       << ", \"n_missing_images\": " << res.n_missing_images << ", \"n_slerp_fill\": " << res.n_slerp_fill
       << ", \"n_rotavg_constraints\": " << res.n_rotavg_constraints
       << ", \"n_rotavg_long_constraints\": " << res.n_rotavg_long_constraints << "},\n";
    jf << "  \"convention\": {\"rel_rotation\": \"R_rel = R_{j<-i} = R_wc_i^T R_wc_j (OpenCV recoverPose: X_j = R X_i + t)\", "
       << "\"chain\": \"R_wc(t0)=I; R_wc(j)=R_wc(i)*R_rel; translation t=0 (rotation-only)\", "
       << "\"rotavg\": \"if enabled: SO(3) rotation averaging over multi-lag essential constraints, node 0 fixed, Huber; trajectory_tum.txt = optimized, trajectory_tum_chain.txt = chain-only\", "
       << "\"tum\": \"standard TUM: timestamp_ns tx ty tz qx qy qz qw = T_wc; tx=ty=tz=0; q=xyzw; sensor_timestamp_ns; TRACKING/valid frames only\"},\n";
    jf << "  \"timings_ms\": {\"orb\": " << res.orb_ms << ", \"matching_chain\": " << res.match_ms
       << ", \"rotavg\": " << res.rotavg_ms << ", \"total\": " << msSince(tStart) << "},\n";
    jf << "  \"rotavg\": {\"used\": " << (res.rotavg_used ? "true" : "false")
       << ", \"cost_before\": " << res.rotavg_cost_before << ", \"cost_after\": " << res.rotavg_cost_after
       << ", \"iterations\": " << res.rotavg_iterations << ", \"output_chain\": \"" << jsonEscape(res.output_tum_chain) << "\"},\n";
    jf << "  \"transitions\": [\n";
    for (size_t i = 0; i < res.transitions.size(); ++i) {
      const Transition& t = res.transitions[i];
      jf << "    {\"a\": " << t.a << ", \"b\": " << t.b << ", \"how\": \"" << t.how << "\", \"ok\": " << (t.ok ? "true" : "false")
         << ", \"matches\": " << t.matches << ", \"inliers\": " << t.inliers << ", \"cheirality_inliers\": " << t.cheirality_inliers << ", \"ratio\": " << t.ratio
         << ", \"angle_deg\": " << t.angle_deg << "}" << (i + 1 < res.transitions.size() ? "," : "") << "\n";
    }
    jf << "  ],\n";
    res.elapsed_ms = msSince(tStart);
    jf << "  \"elapsed_ms\": " << res.elapsed_ms << ",\n";
    jf << "  \"output_tum\": \"" << jsonEscape(outTum) << "\"\n}\n";
    jf.close();
    res.output_tum = outTum;
    res.output_json = outJson;
    res.ok = true;
    if (opt.verbose) {
      std::printf("  ORB %.1f ms | match+chain %.1f ms | total %.1f ms\n", res.orb_ms, res.match_ms, res.elapsed_ms);
      std::printf("  frames=%d poses=%d keyframes=%d | ok=%d bridge=%d adjacent_fallback=%d held=%d slerp_fill=%d\n",
                  N, nPoses, res.n_keyframes, res.n_ok, res.n_bridge, res.n_adjacent_fallback, res.n_held, res.n_slerp_fill);
      std::printf("  wrote %s\n  wrote %s\n", outTum.c_str(), outJson.c_str());
    }
    if (resOut) *resOut = res;
    return true;
  } catch (const cv::Exception& e) {
    err = std::string("OpenCV exception: ") + e.what();
  } catch (const std::exception& e) {
    err = std::string("exception: ") + e.what();
  }
  res.ok = false;
  res.error = err;
  if (resOut) *resOut = res;
  if (error) *error = err;
  return false;
}

}  // namespace orb_relrot
}  // namespace xunjing
