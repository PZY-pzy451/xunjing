// Xunjing on-device dense reconstruction engine (task-29 / v5).
// One synchronous call: v4 dense_keyframes.json + map.json + keyframes ->
// MiDaS v2.1 small depth (OpenCV 4.10 DNN) -> per-frame RANSAC depth scale
// alignment against VO map points -> dynamic ROI -> TSDF fusion -> table-free
// Marching Cubes -> dense.xmesh / dense_mesh.ply / dense_points.ply /
// dense_meta.json / depth_alignment.json + JSON stats.
//
// Portability: C++17 + OpenCV core/imgcodecs/imgproc/dnn only.  No calib3d,
// no filesystem/fstream-heavy deps beyond reading inputs; POSIX mkdir/unlink.
// Geometry math (radtan distortion, undistortion iteration, TSDF, MC) is local.

#include "dense_ondevice_core.hpp"
#include "mini_json.hpp"

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace xunjing {
namespace dense_ondevice {
namespace {

using Clock = std::chrono::steady_clock;
double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}
int toIntMs(double ms) { return static_cast<int>(std::lround(ms)); }
std::string nowUtc() {
  std::time_t t = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char b[32];
  std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%SZ", &tm);
  return b;
}

std::string jsonEscape(const std::string& s) {
  std::string o;
  for (unsigned char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", c); o += b; }
        else o.push_back(static_cast<char>(c));
    }
  }
  return o;
}
std::string jstr(const std::string& s) { return "\"" + jsonEscape(s) + "\""; }
std::string jnum(double v, int p = 8) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream os;
  os << std::setprecision(p) << v;
  return os.str();
}

std::string dirnameOf(const std::string& p) {
  const std::size_t pos = p.find_last_of("/\\");
  return pos == std::string::npos ? std::string(".") : p.substr(0, pos);
}
std::string joinPath(const std::string& a, const std::string& b) {
  if (b.empty()) return a;
  if (b[0] == '/' || (b.size() > 1 && b[1] == ':')) return b;
  if (a.empty()) return b;
  if (a.back() == '/') return a + b;
  return a + "/" + b;
}
bool fileExists(const std::string& p) {
  struct stat st{};
  return stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}
bool dirExists(const std::string& p) {
  struct stat st{};
  return stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}
void mkdirs(const std::string& p) {
  if (p.empty() || dirExists(p)) return;
  const std::size_t pos = p.find_last_of('/');
  if (pos != std::string::npos && pos > 0) mkdirs(p.substr(0, pos));
  ::mkdir(p.c_str(), 0775);
}
bool readTextFile(const std::string& p, std::string* out) {
  std::ifstream in(p, std::ios::binary);
  if (!in) return false;
  std::ostringstream ss;
  ss << in.rdbuf();
  *out = ss.str();
  return true;
}
void writeProgress(const std::string& outDir, const std::string& text) {
  if (outDir.empty()) return;
  const std::string p = joinPath(outDir, "progress.txt");
  const std::string tmp = p + ".tmp";
  std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
  if (!f) return;
  f << text << "\n";
  f.close();
  std::rename(tmp.c_str(), p.c_str());
}
bool writeTextFile(const std::string& p, const std::string& text) {
  std::ofstream f(p, std::ios::binary | std::ios::trunc);
  if (!f) return false;
  f.write(text.data(), static_cast<std::streamsize>(text.size()));
  return static_cast<bool>(f);
}
bool writeLE32(std::ofstream& out, std::uint32_t v) {
  unsigned char b[4] = {static_cast<unsigned char>(v & 0xff), static_cast<unsigned char>((v >> 8) & 0xff),
                        static_cast<unsigned char>((v >> 16) & 0xff), static_cast<unsigned char>((v >> 24) & 0xff)};
  out.write(reinterpret_cast<const char*>(b), 4);
  return static_cast<bool>(out);
}
bool writeLEFloat(std::ofstream& out, float v) {
  std::uint32_t u;
  std::memcpy(&u, &v, 4);
  return writeLE32(out, u);
}

// ---------------------------------------------------------------------------
// Input bundle
// ---------------------------------------------------------------------------
struct Frame {
  int index = 0;     // sequence index
  int frame = 0;     // VO frame number
  std::string image_path;
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3] = {0, 0, 0};
  double K[3] = {0, 0, 0};  // fx, fy, cx; cy stored separately below
  double cx = 0, cy = 0;
  double D[5] = {0, 0, 0, 0, 0};
};

struct Bundle {
  std::string map_id = "v4_map";
  std::string source = "v4.0 dense keyframe bundle";
  std::vector<Frame> frames;
  std::vector<std::array<double, 3>> map_points;
  // v23: maps saved by early Stream VIO / tiny scans can have <3 map.json
  // map_points.  In that case we recover sparse VO-frame alignment points by
  // ORB-matching keyframe pairs and triangulating with their KNOWN VO poses.
  bool map_points_fallback = false;
  int map_points_from_map_json = 0;
  int fallback_pairs = 0;
  int fallback_raw_matches = 0;
  // global intrinsics = first frame (EuRoC cam0 constant; per-frame K/D used for alignment)
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double D[5] = {0, 0, 0, 0, 0};
};

bool parseVec3(const mini_json::Value& v, double out[3]) {
  if (!v.isArray() || v.size() < 3) return false;
  for (int i = 0; i < 3; ++i) out[i] = v[static_cast<std::size_t>(i)].asNumber();
  return true;
}

// v23 fallback for maps whose map.json has <3 sparse points.
// ORB matches consecutive (and gap-2) keyframes; matches are undistorted with
// each keyframe's K/D and triangulated in normalized coordinates using the
// KNOWN relative VO pose (R1^T R2, R1^T (t2-t1)).  Resulting 3D points are in
// the same VO relative units as the trajectory, so per-frame MiDaS alignment
// can still run.  No extra scale prior is introduced; quality is only as good
// as ORB matches + pose scale, is logged as fallback, and is NOT GT-validated.
bool triangulateFallbackPoints(const std::vector<Frame>& frames,
                               std::vector<std::array<double, 3>>* out,
                               int* pairs_used, int* raw_matches,
                               std::string* detail) {
  out->clear(); *pairs_used = 0; *raw_matches = 0;
  if (frames.size() < 2) { *detail = "fewer than 2 keyframes"; return false; }
  try {
    cv::Ptr<cv::ORB> orb = cv::ORB::create(1500, 1.2f, 8, 31, 0, 2,
                                           cv::ORB::HARRIS_SCORE, 31, 18);
    cv::BFMatcher matcher(cv::NORM_HAMMING, false);
    std::vector<cv::Mat> gray;
    gray.reserve(frames.size());
    for (const auto& f : frames) {
      cv::Mat im = cv::imread(f.image_path, cv::IMREAD_GRAYSCALE);
      if (im.empty()) { gray.emplace_back(); continue; }
      gray.push_back(im);
    }
    for (int gap : {1, 2}) {
      for (std::size_t i = 0; i + static_cast<std::size_t>(gap) < frames.size(); ++i) {
        if (out->size() >= 3000) break;
        const Frame& f1 = frames[i];
        const Frame& f2 = frames[i + static_cast<std::size_t>(gap)];
        const cv::Mat& g1 = gray[i];
        const cv::Mat& g2 = gray[i + static_cast<std::size_t>(gap)];
        if (g1.empty() || g2.empty()) continue;
        std::vector<cv::KeyPoint> k1, k2;
        cv::Mat d1, d2;
        orb->detectAndCompute(g1, cv::noArray(), k1, d1);
        orb->detectAndCompute(g2, cv::noArray(), k2, d2);
        if (d1.empty() || d2.empty()) continue;
        std::vector<std::vector<cv::DMatch>> knn;
        matcher.knnMatch(d1, d2, knn, 2);
        std::vector<cv::DMatch> matches;
        for (const auto& pair : knn) {
          if (pair.size() < 2) continue;
          if (pair[0].distance < 0.75f * pair[1].distance) matches.push_back(pair[0]);
        }
        *raw_matches += static_cast<int>(matches.size());
        if (matches.size() < 8) continue;
        std::sort(matches.begin(), matches.end(),
                  [](const cv::DMatch& a, const cv::DMatch& b) { return a.distance < b.distance; });
        const int lim = static_cast<int>(std::min<std::size_t>(matches.size(), 500));
        std::vector<cv::Point2f> p1, p2;
        p1.reserve(lim); p2.reserve(lim);
        for (int m = 0; m < lim; ++m) {
          const cv::Point2f a = k1[matches[m].queryIdx].pt;
          const cv::Point2f b = k2[matches[m].trainIdx].pt;
          // Tiny-baseline ORB matches at almost the same pixel (near-infinite
          // depth / repeated texture) are useless for alignment; require a
          // measurable disparity.
          const double disp = cv::norm(b - a);
          if (disp < 1.5 || disp > 120.0) continue;
          p1.push_back(a); p2.push_back(b);
        }
        if (p1.size() < 8) continue;
        cv::Mat K1 = (cv::Mat_<double>(3, 3) << f1.K[0], 0, f1.cx, 0, f1.K[1], f1.cy, 0, 0, 1);
        cv::Mat D1 = (cv::Mat_<double>(1, 5) << f1.D[0], f1.D[1], f1.D[2], f1.D[3], f1.D[4]);
        cv::Mat K2 = (cv::Mat_<double>(3, 3) << f2.K[0], 0, f2.cx, 0, f2.K[1], f2.cy, 0, 0, 1);
        cv::Mat D2 = (cv::Mat_<double>(1, 5) << f2.D[0], f2.D[1], f2.D[2], f2.D[3], f2.D[4]);
        std::vector<cv::Point2f> u1, u2;
        cv::undistortPoints(p1, u1, K1, D1);
        cv::undistortPoints(p2, u2, K2, D2);
        cv::Matx33d R1(f1.R[0], f1.R[1], f1.R[2], f1.R[3], f1.R[4], f1.R[5], f1.R[6], f1.R[7], f1.R[8]);
        cv::Matx33d R2(f2.R[0], f2.R[1], f2.R[2], f2.R[3], f2.R[4], f2.R[5], f2.R[6], f2.R[7], f2.R[8]);
        cv::Vec3d t1(f1.t[0], f1.t[1], f1.t[2]), t2(f2.t[0], f2.t[1], f2.t[2]);
        // p_world = R1 p1 + t1 = R2 p2 + t2  =>  p2 = (R2^T R1) p1 + R2^T (t1 - t2)
        cv::Matx33d R12 = R2.t() * R1;
        cv::Vec3d t12 = R2.t() * (t1 - t2);
        if (cv::norm(t12) < 1e-5) continue;  // no baseline
        cv::Mat P1 = (cv::Mat_<double>(3, 4) << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0);
        cv::Mat P2 = (cv::Mat_<double>(3, 4)
          << R12(0, 0), R12(0, 1), R12(0, 2), t12[0],
             R12(1, 0), R12(1, 1), R12(1, 2), t12[1],
             R12(2, 0), R12(2, 1), R12(2, 2), t12[2]);
        cv::Mat rvec0 = (cv::Mat_<double>(3, 1) << 0, 0, 0), rvec2;
        cv::Rodrigues(cv::Mat(R12), rvec2);
        cv::Mat tvec0 = (cv::Mat_<double>(3, 1) << 0, 0, 0);
        cv::Mat tvec2 = (cv::Mat_<double>(3, 1) << t12[0], t12[1], t12[2]);
        int added = 0, npos = 0, npar = 0, ndepth = 0, nproj = 0;
        for (int j = 0; j < static_cast<int>(p1.size()) && added < 350; ++j) {
          // Two-ray triangulation in undistorted normalized coordinates.
          // p2 = R12*p1 + t12, p1=l1*r1, p2=l2*ray2
          // -> [R12*r1, -ray2] [l1,l2]^T = -t12
          const cv::Vec3d r1(u1[j].x, u1[j].y, 1.0);
          const cv::Vec3d ray2(u2[j].x, u2[j].y, 1.0);
          const cv::Vec3d a = R12 * r1;
          const cv::Vec3d rhs = -t12;
          const double a11 = a.dot(a), a12 = -a.dot(ray2), a22 = ray2.dot(ray2);
          const double b1 = a.dot(rhs), b2 = -ray2.dot(rhs);
          const double det = a11 * a22 - a12 * a12;
          if (std::abs(det) < 1e-12) continue;
          const double l1 = (b1 * a22 - a12 * b2) / det;
          const double l2 = (a11 * b2 - a12 * b1) / det;
          const cv::Vec3d Xc = r1 * l1;
          const cv::Vec3d X2 = ray2 * l2;
          if (!(Xc[2] > 0.05) || !(X2[2] > 0.05)) continue;
          ++npos;
          if (!std::isfinite(Xc[0]) || !std::isfinite(Xc[1]) || !std::isfinite(Xc[2])) continue;
          // parallax gate: angle between the two viewing rays (reject near-zero baseline points)
          const double n1 = cv::norm(Xc), n2 = cv::norm(X2);
          if (n1 < 0.05 || n2 < 0.05) continue;
          const double cosang = std::max(-1.0, std::min(1.0, Xc.dot(X2) / (n1 * n2)));
          const double parallaxDeg = std::acos(cosang) * 180.0 / CV_PI;
          if (parallaxDeg < 1.0 || parallaxDeg > 60.0) continue;
          ++npar;
          if (Xc[2] > 200.0 || X2[2] > 200.0) continue;
          ++ndepth;
          // geometric verification: matched pixels must reproject through K/D
          // in both keyframes (<3 px).  This rejects ORB false matches that
          // otherwise triangulate to huge depths.
          std::vector<cv::Point3d> obj(1, cv::Point3d(Xc[0], Xc[1], Xc[2]));
          std::vector<cv::Point2d> pr1, pr2;
          cv::projectPoints(obj, rvec0, tvec0, K1, D1, pr1);
          cv::projectPoints(obj, rvec2, tvec2, K2, D2, pr2);
          if (cv::norm(cv::Point2d(pr1[0].x - p1[j].x, pr1[0].y - p1[j].y)) > 3.0) continue;
          if (cv::norm(cv::Point2d(pr2[0].x - p2[j].x, pr2[0].y - p2[j].y)) > 3.0) continue;
          ++nproj;
          const cv::Vec3d Xw = R1 * Xc + t1;
          if (!std::isfinite(Xw[0]) || !std::isfinite(Xw[1]) || !std::isfinite(Xw[2])) continue;
          out->push_back({Xw[0], Xw[1], Xw[2]});
          ++added;
        }
        if (added > 0) ++(*pairs_used);
      }
    }
  } catch (const std::exception& e) {
    *detail = std::string("ORB/triangulation exception: ") + e.what();
    return false;
  } catch (...) {
    *detail = "ORB/triangulation unknown exception";
    return false;
  }
  *detail = "ORB matches + known-pose triangulation; pairs=" + std::to_string(*pairs_used) +
            " points=" + std::to_string(out->size()) + " raw_matches=" + std::to_string(*raw_matches);
  return out->size() >= 3;
}

bool loadBundle(const std::string& datasetDir, Bundle* b, std::string* err) {
  const std::string kfPath = joinPath(datasetDir, "dense_keyframes.json");
  const std::string mapPath = joinPath(datasetDir, "map.json");
  std::string kfText, mapText;
  if (!readTextFile(kfPath, &kfText)) { *err = "cannot read dense_keyframes.json: " + kfPath; return false; }
  if (!readTextFile(mapPath, &mapText)) { *err = "cannot read map.json: " + mapPath; return false; }
  mini_json::Value kf, mp;
  try {
    kf = mini_json::Parser(kfText).parse();
    mp = mini_json::Parser(mapText).parse();
  } catch (const std::exception& e) {
    *err = std::string("JSON parse error: ") + e.what();
    return false;
  }
  b->map_id = kf["map_id"].asString().empty() ? kf["id"].asString() : kf["map_id"].asString();
  if (b->map_id.empty()) b->map_id = "v4_map";
  b->source = kf["source"].asString();
  const auto& frames = kf["frames"];
  if (!frames.isArray() || frames.size() == 0) { *err = "dense_keyframes.json has no frames[]"; return false; }
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const mini_json::Value& f = frames[i];
    Frame fr;
    fr.index = static_cast<int>(i);
    fr.frame = static_cast<int>(f["frame"].asNumber(-1));
    std::string rel = f["image_rel"].asString();
    if (rel.empty()) rel = f["image"].asString();
    if (rel.empty()) { *err = "keyframe " + std::to_string(i) + " missing image_rel"; return false; }
    fr.image_path = joinPath(datasetDir, rel);
    const auto& r = f["Rwc"];
    if (!r.isArray() || r.size() < 9) { *err = "keyframe " + std::to_string(i) + " missing Rwc[9]"; return false; }
    for (int k = 0; k < 9; ++k) fr.R[k] = r[static_cast<std::size_t>(k)].asNumber();
    if (!parseVec3(f["twc"], fr.t)) { *err = "keyframe " + std::to_string(i) + " missing twc[3]"; return false; }
    // K: accept K_row_major (9) or K (3x3)
    const mini_json::Value& km = f["K_row_major"];
    double kk[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    if (km.isArray() && km.size() >= 9) {
      for (int k = 0; k < 9; ++k) kk[k] = km[static_cast<std::size_t>(k)].asNumber();
    } else {
      const auto& kmat = f["K"];
      if (!kmat.isArray() || kmat.size() < 3) { *err = "keyframe " + std::to_string(i) + " missing K"; return false; }
      for (int r1 = 0; r1 < 3; ++r1)
        for (int c1 = 0; c1 < 3; ++c1) kk[r1 * 3 + c1] = kmat[static_cast<std::size_t>(r1)][static_cast<std::size_t>(c1)].asNumber();
    }
    b->fx = kk[0]; b->fy = kk[4]; b->cx = kk[2]; b->cy = kk[5];
    fr.K[0] = kk[0]; fr.K[1] = kk[4]; fr.cx = kk[2]; fr.cy = kk[5];
    const auto& dd = f["D"];
    if (dd.isArray()) {
      for (std::size_t k = 0; k < dd.size() && k < 5; ++k) fr.D[k] = dd[k].asNumber();
    }
    fr.D[4] = (dd.isArray() && dd.size() > 4) ? dd[4].asNumber() : 0.0;
    b->width = static_cast<int>(f["width"].asNumber(0));
    b->height = static_cast<int>(f["height"].asNumber(0));
    for (int k = 0; k < 5; ++k) b->D[k] = fr.D[k];
    if (b->width <= 0 || b->height <= 0) { *err = "keyframe " + std::to_string(i) + " missing width/height"; return false; }
    if (!(fr.K[0] > 0 && fr.K[1] > 0) || fr.frame < 0) { *err = "keyframe " + std::to_string(i) + " has invalid K/frame"; return false; }
    b->frames.push_back(fr);
  }
  const auto& pts = mp["map_points"];
  if (pts.isArray()) {
    for (std::size_t i = 0; i < pts.size(); ++i) {
      double xyz[3];
      if (!parseVec3(pts[i]["xyz"], xyz)) continue;
      if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
      b->map_points.push_back({xyz[0], xyz[1], xyz[2]});
    }
  }
  b->map_points_from_map_json = static_cast<int>(b->map_points.size());
  if (b->map_points.size() < 3) {
    // v23: early Stream VIO / tiny maps can have 0-2 sparse points.  Recover
    // alignment points from real keyframes + known VO poses instead of
    // refusing dense reconstruction outright.
    std::vector<std::array<double, 3>> fb;
    int pairs = 0, raw = 0;
    std::string info;
    const bool ok = triangulateFallbackPoints(b->frames, &fb, &pairs, &raw, &info);
    b->fallback_pairs = pairs;
    b->fallback_raw_matches = raw;
    if (!ok) {
      *err = "map.json has too few map_points (<3; valid=" + std::to_string(b->map_points_from_map_json) +
             ") and keyframe ORB triangulation fallback failed (" + info + "). " +
             "Need at least 3 usable keyframe images with valid Rwc/twc/K/D; re-scan/save with tracking or export a map with >=3 map_points.";
      return false;
    }
    b->map_points = std::move(fb);
    b->map_points_fallback = true;
    std::fprintf(stderr, "[dense] fallback ORB triangulation: map_points_from_json=%d pairs=%d raw_matches=%d pts=%zu\n",
                 b->map_points_from_map_json, b->fallback_pairs, b->fallback_raw_matches, b->map_points.size());
  }
  return true;
}

// ---------------------------------------------------------------------------
// Camera model: OpenCV radtan forward/inverse (no calib3d dependency).
// D = [k1,k2,p1,p2,k3].  Distortion maps normalized pinhole -> image pixels;
// depth is z along the camera optical axis.
// ---------------------------------------------------------------------------
void distortPixel(const double K[3], double cx, double cy, const double D[5], double x, double y,
                  double* u, double* v) {
  const double k1 = D[0], k2 = D[1], p1 = D[2], p2 = D[3], k3 = D[4];
  const double r2 = x * x + y * y;
  const double rad = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
  const double xd = x * rad + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
  const double yd = y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
  *u = K[0] * xd + cx;
  *v = K[1] * yd + cy;
}
void undistortRay(const double K[3], double cx, double cy, const double D[5], double u, double v,
                  double* x, double* y) {
  const double k1 = D[0], k2 = D[1], p1 = D[2], p2 = D[3], k3 = D[4];
  const double xd = (u - cx) / K[0], yd = (v - cy) / K[1];
  double xr = xd, yr = yd;
  for (int it = 0; it < 30; ++it) {
    const double r2 = xr * xr + yr * yr;
    const double rad = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2;
    const double dx = 2.0 * p1 * xr * yr + p2 * (r2 + 2.0 * xr * xr);
    const double dy = p1 * (r2 + 2.0 * yr * yr) + 2.0 * p2 * xr * yr;
    xr = (xd - dx) / rad;
    yr = (yd - dy) / rad;
  }
  *x = xr;
  *y = yr;
}
bool projectWorld(const Frame& f, double X, double Y, double Z, double* u, double* v, double* zc) {
  const double dx = X - f.t[0], dy = Y - f.t[1], dz = Z - f.t[2];
  const double xc = f.R[0] * dx + f.R[3] * dy + f.R[6] * dz;
  const double yc = f.R[1] * dx + f.R[4] * dy + f.R[7] * dz;
  const double z = f.R[2] * dx + f.R[5] * dy + f.R[8] * dz;
  if (!(z > 0.05)) return false;
  distortPixel(f.K, f.cx, f.cy, f.D, xc / z, yc / z, u, v);
  if (!std::isfinite(*u) || !std::isfinite(*v)) return false;
  *zc = z;
  return true;
}

// ---------------------------------------------------------------------------
// MiDaS v2.1 small 256 inference (same preprocessing as task-25 depth_cli).
// ---------------------------------------------------------------------------
class MidasRunner {
 public:
  bool load(const std::string& modelPath, std::string* err) {
    try {
      cv::setNumThreads(1);
      net_ = cv::dnn::readNetFromONNX(modelPath);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const std::exception& e) {
      *err = std::string("MiDaS load failed (") + e.what() + "): " + modelPath;
      return false;
    } catch (...) {
      *err = "MiDaS load failed: " + modelPath;
      return false;
    }
    return true;
  }
  // Returns z_rel = 1/max(upsampled raw disp, 1e-3), float32 [H*W], higher=farther.
  bool infer(const cv::Mat& bgr, int W, int H, std::vector<float>* zrel, double* inferMs,
             std::string* err) {
    try {
      cv::Mat rgb, resized;
      cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
      cv::resize(rgb, resized, cv::Size(in_size_, in_size_), 0, 0, cv::INTER_CUBIC);
      cv::Mat f;
      resized.convertTo(f, CV_32FC3, 1.0 / 255.0);
      std::vector<cv::Mat> ch(3);
      cv::split(f, ch);
      for (int c = 0; c < 3; ++c) ch[c] = (ch[c] - mean_[c]) / stdv_[c];
      cv::merge(ch, f);
      cv::Mat blob;
      cv::dnn::blobFromImage(f, blob, 1.0, cv::Size(in_size_, in_size_), cv::Scalar(), false, false, CV_32F);
      const auto t0 = Clock::now();
      net_.setInput(blob);
      cv::Mat out = net_.forward();
      if (inferMs) *inferMs = msSince(t0);
      if (out.empty() || out.type() != CV_32F) { *err = "MiDaS returned empty/non-float output"; return false; }
      cv::Mat dispMat;
      if (out.dims == 3) out.reshape(1, out.size[1]).copyTo(dispMat);
      else dispMat = out.reshape(1, 1);
      if (dispMat.rows != in_size_ && dispMat.cols != in_size_) { *err = "MiDaS unexpected output shape"; return false; }
      if (dispMat.rows == 1) dispMat = dispMat.reshape(1, in_size_);
      if (dispMat.cols != in_size_ || dispMat.rows != in_size_) { *err = "MiDaS output not 256x256"; return false; }
      cv::Mat disp_up;
      cv::resize(dispMat, disp_up, cv::Size(W, H), 0, 0, cv::INTER_LINEAR);
      zrel->resize(static_cast<std::size_t>(W) * H);
      const float* dp = disp_up.ptr<float>(0);
      for (std::size_t k = 0; k < zrel->size(); ++k) {
        double d = dp[k];
        if (!std::isfinite(d) || d < 1e-3) d = 1e-3;
        (*zrel)[k] = static_cast<float>(1.0 / d);
      }
      return true;
    } catch (const std::exception& e) {
      *err = std::string("MiDaS inference failed: ") + e.what();
      return false;
    }
  }
  int inputSize() const { return in_size_; }

 private:
  cv::dnn::Net net_;
  int in_size_ = 256;
  const double mean_[3] = {0.485, 0.456, 0.406};
  const double stdv_[3] = {0.229, 0.224, 0.225};
};

// ---------------------------------------------------------------------------
// Per-frame robust depth-to-VO alignment (RANSAC linear z_vo = a*z_rel + b,
// fallback scale-only z_vo = a*z_rel).  Direct port of task-26 RANSAC logic.
// ---------------------------------------------------------------------------
struct AlignResult {
  bool ok = false;
  std::string model;  // "linear" or "scale"
  double a = 1.0, b = 0.0;
  int n_points = 0, n_inliers = 0;
  double inlier_ratio = 0.0, median_rel_error = 0.0, mean_rel_error = 0.0;
};

AlignResult fitScaleRansac(const std::vector<double>& raw, const std::vector<double>& zvo,
                           std::mt19937& rng, double thr) {
  AlignResult res;
  const int n = static_cast<int>(raw.size());
  if (n < 4) return res;
  auto score = [&](double a) {
    int cnt = 0;
    std::vector<double> errs;
    errs.reserve(raw.size());
    for (int i = 0; i < n; ++i) {
      double z = a * raw[static_cast<std::size_t>(i)];
      if (!(z > 0) || !std::isfinite(z)) continue;
      double e = std::abs(z - zvo[static_cast<std::size_t>(i)]) / std::max(zvo[static_cast<std::size_t>(i)], 1e-9);
      if (e <= thr) { ++cnt; errs.push_back(e); }
    }
    double med = 1e9;
    if (!errs.empty()) {
      std::sort(errs.begin(), errs.end());
      med = errs[errs.size() / 2];
    }
    return std::make_pair(cnt, med);
  };
  double bestA = 0.0;
  int bestCnt = -1;
  double bestMed = 1e9;
  // LS candidate on all points first
  {
    double xy = 0, xx = 0;
    for (int i = 0; i < n; ++i) { xy += raw[i] * zvo[i]; xx += raw[i] * raw[i]; }
    if (xx > 1e-15 && xy > 0) {
      double a = xy / xx;
      auto s = score(a);
      bestA = a; bestCnt = s.first; bestMed = s.second;
    }
  }
  std::uniform_int_distribution<int> pick(0, n - 1);
  for (int it = 0; it < 600; ++it) {
    int i = pick(rng);
    if (!(raw[i] > 0)) continue;
    double a = zvo[i] / raw[i];
    if (!(a > 0) || !std::isfinite(a)) continue;
    auto s = score(a);
    if (s.first > bestCnt || (s.first == bestCnt && s.second < bestMed)) {
      bestA = a; bestCnt = s.first; bestMed = s.second;
    }
  }
  if (bestA <= 0) return res;
  // refit scale LS on inliers
  double xy = 0, xx = 0;
  for (int i = 0; i < n; ++i) {
    double z = bestA * raw[i];
    if (!(z > 0)) continue;
    double e = std::abs(z - zvo[i]) / std::max(zvo[i], 1e-9);
    if (e <= thr) { xy += raw[i] * zvo[i]; xx += raw[i] * raw[i]; }
  }
  double a = (xx > 1e-15) ? xy / xx : bestA;
  if (!(a > 0) || !std::isfinite(a)) a = bestA;
  int cnt = 0;
  double sum = 0;
  std::vector<double> errs;
  for (int i = 0; i < n; ++i) {
    double z = a * raw[i];
    if (!(z > 0)) continue;
    double e = std::abs(z - zvo[i]) / std::max(zvo[i], 1e-9);
    if (e <= thr) { ++cnt; sum += e; errs.push_back(e); }
  }
  if (cnt < 3) return res;
  std::sort(errs.begin(), errs.end());
  res.ok = true; res.model = "scale"; res.a = a; res.b = 0.0;
  res.n_points = n; res.n_inliers = cnt; res.inlier_ratio = double(cnt) / n;
  res.median_rel_error = errs[errs.size() / 2]; res.mean_rel_error = sum / cnt;
  return res;
}

AlignResult fitLinearRansac(const std::vector<double>& raw, const std::vector<double>& zvo,
                            std::mt19937& rng, double thr) {
  AlignResult res;
  const int n = static_cast<int>(raw.size());
  if (n < 4) return res;
  auto predict = [&](double a, double b, double x) { return a * x + b; };
  auto score = [&](double a, double b) {
    int cnt = 0;
    std::vector<double> errs;
    errs.reserve(raw.size());
    for (int i = 0; i < n; ++i) {
      double z = predict(a, b, raw[i]);
      if (!(z > 0) || !std::isfinite(z)) continue;
      double e = std::abs(z - zvo[i]) / std::max(zvo[i], 1e-9);
      if (e <= thr) { ++cnt; errs.push_back(e); }
    }
    double med = 1e9;
    if (!errs.empty()) { std::sort(errs.begin(), errs.end()); med = errs[errs.size() / 2]; }
    return std::make_pair(cnt, med);
  };
  double bestA = 0, bestB = 0;
  int bestCnt = -1;
  double bestMed = 1e9;
  auto consider = [&](double a, double b) {
    if (!(a > 0) || !std::isfinite(a) || !std::isfinite(b)) return;
    auto s = score(a, b);
    if (s.first > bestCnt || (s.first == bestCnt && s.second < bestMed)) {
      bestA = a; bestB = b; bestCnt = s.first; bestMed = s.second;
    }
  };
  // LS candidate
  {
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < n; ++i) { sx += raw[i]; sy += zvo[i]; sxx += raw[i] * raw[i]; sxy += raw[i] * zvo[i]; }
    double den = n * sxx - sx * sx;
    if (std::abs(den) > 1e-15) {
      double a = (n * sxy - sx * sy) / den;
      double b = (sy - a * sx) / n;
      consider(a, b);
    }
  }
  std::uniform_int_distribution<int> pick(0, n - 1);
  for (int it = 0; it < 600; ++it) {
    int i = pick(rng), j = pick(rng);
    if (i == j) continue;
    double dx = raw[j] - raw[i];
    if (std::abs(dx) < 1e-12) continue;
    double a = (zvo[j] - zvo[i]) / dx;
    double b = zvo[i] - a * raw[i];
    consider(a, b);
  }
  if (bestCnt < 3) {
    return fitScaleRansac(raw, zvo, rng, thr);
  }
  // LS refit on inliers
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  int m = 0;
  for (int i = 0; i < n; ++i) {
    double z = bestA * raw[i] + bestB;
    if (!(z > 0)) continue;
    double e = std::abs(z - zvo[i]) / std::max(zvo[i], 1e-9);
    if (e <= thr) { sx += raw[i]; sy += zvo[i]; sxx += raw[i] * raw[i]; sxy += raw[i] * zvo[i]; ++m; }
  }
  double a = bestA, b = bestB;
  if (m >= 3) {
    double den = m * sxx - sx * sx;
    if (std::abs(den) > 1e-15) {
      double na = (m * sxy - sx * sy) / den;
      double nb = (sy - na * sx) / m;
      if (na > 0 && std::isfinite(na) && std::isfinite(nb)) { a = na; b = nb; }
    }
  }
  int cnt = 0;
  double sum = 0;
  std::vector<double> errs;
  for (int i = 0; i < n; ++i) {
    double z = a * raw[i] + b;
    if (!(z > 0)) continue;
    double e = std::abs(z - zvo[i]) / std::max(zvo[i], 1e-9);
    if (e <= thr) { ++cnt; sum += e; errs.push_back(e); }
  }
  if (cnt < 3) return fitScaleRansac(raw, zvo, rng, thr);
  std::sort(errs.begin(), errs.end());
  res.ok = true; res.model = "linear"; res.a = a; res.b = b;
  res.n_points = n; res.n_inliers = cnt; res.inlier_ratio = double(cnt) / n;
  res.median_rel_error = errs[errs.size() / 2]; res.mean_rel_error = sum / cnt;
  return res;
}

// ---------------------------------------------------------------------------
// TSDF volume + table-free Marching Cubes (from task-26 dense_recon, validated
// against an analytic sphere in that task's 10/10 selftest).
// ---------------------------------------------------------------------------
struct Volume {
  int nx = 0, ny = 0, nz = 0;
  double voxel = 0.0;
  double origin[3] = {0, 0, 0};
  std::vector<float> tsdf, weight, cr, cg, cb;
  std::size_t idx(int i, int j, int k) const {
    return (static_cast<std::size_t>(k) * ny + j) * nx + i;
  }
  std::size_t size() const { return static_cast<std::size_t>(nx) * ny * nz; }
};

struct FusionStats {
  double total_ms = 0;
  std::size_t frames = 0, observed_voxels = 0, total_voxels = 0;
  double tsdf_min = 0, tsdf_max = 0;
  long long depth_pixels_valid = 0, depth_pixels_total = 0;
  std::size_t total_updates = 0;
};

struct Mesh {
  std::vector<float> px, py, pz, nx, ny, nz;
  std::vector<unsigned char> cr, cg, cb;
  std::vector<std::uint32_t> indices;
};
struct MeshStats {
  std::size_t sign_change_cells = 0, vertices = 0, triangles = 0;
  std::size_t boundary_edges = 0, nonmanifold_edges = 0;
  double bounds_min[3] = {0, 0, 0}, bounds_max[3] = {0, 0, 0};
  double mc_ms = 0;
};

void tsdfGradient(const Volume& V, const double p[3], double g[3]) {
  const double fx = (p[0] - V.origin[0]) / V.voxel;
  const double fy = (p[1] - V.origin[1]) / V.voxel;
  const double fz = (p[2] - V.origin[2]) / V.voxel;
  int i0 = static_cast<int>(std::floor(fx)), j0 = static_cast<int>(std::floor(fy)), k0 = static_cast<int>(std::floor(fz));
  i0 = std::max(0, std::min(V.nx - 2, i0)); j0 = std::max(0, std::min(V.ny - 2, j0)); k0 = std::max(0, std::min(V.nz - 2, k0));
  const double tx = std::max(0.0, std::min(1.0, fx - i0));
  const double ty = std::max(0.0, std::min(1.0, fy - j0));
  const double tz = std::max(0.0, std::min(1.0, fz - k0));
  g[0] = g[1] = g[2] = 0;
  for (int dz = 0; dz < 2; ++dz)
    for (int dy = 0; dy < 2; ++dy)
      for (int dx = 0; dx < 2; ++dx) {
        const int i = i0 + dx, j = j0 + dy, k = k0 + dz;
        const int im = std::max(0, i - 1), ip = std::min(V.nx - 1, i + 1);
        const int jm = std::max(0, j - 1), jp = std::min(V.ny - 1, j + 1);
        const int km = std::max(0, k - 1), kp = std::min(V.nz - 1, k + 1);
        const double gx = (V.tsdf[V.idx(ip, j, k)] - V.tsdf[V.idx(im, j, k)]) / (double(ip - im) * V.voxel);
        const double gy = (V.tsdf[V.idx(i, jp, k)] - V.tsdf[V.idx(i, jm, k)]) / (double(jp - jm) * V.voxel);
        const double gz = (V.tsdf[V.idx(i, j, kp)] - V.tsdf[V.idx(i, j, km)]) / (double(kp - km) * V.voxel);
        const double w = (dx ? tx : 1 - tx) * (dy ? ty : 1 - ty) * (dz ? tz : 1 - tz);
        g[0] += w * gx; g[1] += w * gy; g[2] += w * gz;
      }
}

void extractSurface(double minWeight, const Volume& V, Mesh* mesh, MeshStats* st) {
  const auto t0 = Clock::now();
  static const int kDx[8] = {0, 1, 0, 1, 0, 1, 0, 1};
  static const int kDy[8] = {0, 0, 1, 1, 0, 0, 1, 1};
  static const int kDz[8] = {0, 0, 0, 0, 1, 1, 1, 1};
  int edgeId[8][3];
  for (auto& row : edgeId) row[0] = row[1] = row[2] = -1;
  int ne = 0;
  for (int c = 0; c < 8; ++c)
    for (int a = 0; a < 3; ++a) {
      if (c & (1 << a)) continue;
      edgeId[c][a] = ne++;
    }
  auto edgeBetween = [&edgeId](int a, int b) {
    const int diff = a ^ b;
    if (diff != 1 && diff != 2 && diff != 4) return -1;
    const int axis = (diff == 1) ? 0 : (diff == 2 ? 1 : 2);
    return edgeId[(a & ~diff)][axis];
  };
  const int faces[6][4] = {{0, 2, 6, 4}, {1, 3, 7, 5}, {0, 1, 5, 4}, {2, 3, 7, 6}, {0, 1, 3, 2}, {4, 5, 7, 6}};
  std::unordered_map<std::uint64_t, std::uint32_t> edge_vertex;
  edge_vertex.reserve(600000);
  mesh->px.clear(); mesh->py.clear(); mesh->pz.clear();
  mesh->nx.clear(); mesh->ny.clear(); mesh->nz.clear();
  mesh->cr.clear(); mesh->cg.clear(); mesh->cb.clear();
  mesh->indices.clear();
  const int nx = V.nx, ny = V.ny, nz = V.nz;
  for (int k = 0; k + 1 < nz; ++k)
    for (int j = 0; j + 1 < ny; ++j)
      for (int i = 0; i + 1 < nx; ++i) {
        std::size_t cidx[8];
        float val[8];
        bool negative = false, positive = false, observed = true;
        for (int c = 0; c < 8; ++c) {
          cidx[c] = V.idx(i + kDx[c], j + kDy[c], k + kDz[c]);
          if (V.weight[cidx[c]] < static_cast<float>(minWeight)) { observed = false; break; }
          val[c] = V.tsdf[cidx[c]];
          if (val[c] > 0.0f) positive = true; else negative = true;
        }
        if (!observed || !(negative && positive)) continue;
        ++st->sign_change_cells;
        bool pos[8];
        for (int c = 0; c < 8; ++c) pos[c] = val[c] > 0.0f;
        auto getEdgeVertex = [&](int c, int axis) -> std::uint32_t {
          const int a = (c & ~(1 << axis));
          const int b = a | (1 << axis);
          const std::size_t ga = cidx[a], gb = cidx[b];
          const std::uint64_t key = (static_cast<std::uint64_t>(std::min(ga, gb)) << 2) | static_cast<std::uint64_t>(axis);
          const auto it = edge_vertex.find(key);
          if (it != edge_vertex.end()) return it->second;
          const float va = val[a], vb = val[b];
          float t = va / (va - vb);
          if (!std::isfinite(t)) t = 0.5f;
          t = std::max(0.0f, std::min(1.0f, t));
          const double ca[3] = {V.origin[0] + (i + kDx[a]) * V.voxel, V.origin[1] + (j + kDy[a]) * V.voxel, V.origin[2] + (k + kDz[a]) * V.voxel};
          const double cb[3] = {V.origin[0] + (i + kDx[b]) * V.voxel, V.origin[1] + (j + kDy[b]) * V.voxel, V.origin[2] + (k + kDz[b]) * V.voxel};
          auto colAt = [&](std::size_t id, int ch) {
            return ch == 0 ? V.cr[id] : (ch == 1 ? V.cg[id] : V.cb[id]);
          };
          const float caR = colAt(cidx[a], 0), caG = colAt(cidx[a], 1), caB = colAt(cidx[a], 2);
          const float cbR = colAt(cidx[b], 0), cbG = colAt(cidx[b], 1), cbB = colAt(cidx[b], 2);
          const std::uint32_t vid = static_cast<std::uint32_t>(mesh->px.size());
          mesh->px.push_back(static_cast<float>(ca[0] + t * (cb[0] - ca[0])));
          mesh->py.push_back(static_cast<float>(ca[1] + t * (cb[1] - ca[1])));
          mesh->pz.push_back(static_cast<float>(ca[2] + t * (cb[2] - ca[2])));
          mesh->nx.push_back(0); mesh->ny.push_back(0); mesh->nz.push_back(0);
          mesh->cr.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caR + t * (cbR - caR))))));
          mesh->cg.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caG + t * (cbG - caG))))));
          mesh->cb.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caB + t * (cbB - caB))))));
          edge_vertex.emplace(key, vid);
          return vid;
        };
        std::vector<std::pair<std::uint32_t, std::uint32_t>> segments;
        segments.reserve(8);
        for (int f = 0; f < 6; ++f) {
          const int* fc = faces[f];
          int cross_vid[4];
          int nc = 0;
          for (int q = 0; q < 4; ++q) {
            const int a = fc[q], b = fc[(q + 1) % 4];
            if (pos[a] != pos[b]) {
              int axis = -1;
              for (int ax = 0; ax < 3; ++ax) if ((a ^ b) == (1 << ax)) { axis = ax; break; }
              cross_vid[nc++] = static_cast<int>(getEdgeVertex(a & ~(1 << axis), axis));
            }
          }
          if (nc == 2) segments.emplace_back(cross_vid[0], cross_vid[1]);
          else if (nc == 4) {
            const double center = 0.25 * (val[fc[0]] + val[fc[1]] + val[fc[2]] + val[fc[3]]);
            if ((center > 0.0) == pos[fc[0]]) {
              segments.emplace_back(cross_vid[0], cross_vid[1]);
              segments.emplace_back(cross_vid[2], cross_vid[3]);
            } else {
              segments.emplace_back(cross_vid[3], cross_vid[0]);
              segments.emplace_back(cross_vid[1], cross_vid[2]);
            }
          }
        }
        if (segments.size() < 2) continue;
        std::vector<char> used(segments.size(), 0);
        for (std::size_t s0 = 0; s0 < segments.size(); ++s0) {
          if (used[s0]) continue;
          used[s0] = 1;
          std::vector<std::uint32_t> loop;
          loop.push_back(segments[s0].first);
          std::uint32_t cur = segments[s0].second;
          while (true) {
            loop.push_back(cur);
            if (cur == loop.front()) break;
            bool found = false;
            for (std::size_t t = 0; t < segments.size(); ++t) {
              if (used[t]) continue;
              if (segments[t].first == cur || segments[t].second == cur) {
                used[t] = 1; cur = segments[t].first == cur ? segments[t].second : segments[t].first; found = true; break;
              }
            }
            if (!found) break;
          }
          if (loop.size() > 1 && loop.front() == loop.back()) loop.pop_back();
          if (loop.size() < 3) continue;
          auto pushTri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            const double ax = mesh->px[a], ay = mesh->py[a], az = mesh->pz[a];
            const double bx = mesh->px[b], by = mesh->py[b], bz = mesh->pz[b];
            const double cxp = mesh->px[c], cyp = mesh->py[c], czp = mesh->pz[c];
            const double ux = bx - ax, uy = by - ay, uz = bz - az;
            const double vx = cxp - ax, vy = cyp - ay, vz = czp - az;
            const double fnx = uy * vz - uz * vy, fny = uz * vx - ux * vz, fnz = ux * vy - uy * vx;
            const double area2 = std::sqrt(fnx * fnx + fny * fny + fnz * fnz);
            if (area2 < 1e-16) return;
            const double pc[3] = {(ax + bx + cxp) / 3.0, (ay + by + cyp) / 3.0, (az + bz + czp) / 3.0};
            double g[3];
            tsdfGradient(V, pc, g);
            const double d = fnx * g[0] + fny * g[1] + fnz * g[2];
            const double sgn = d < 0 ? -1 : 1;
            if (d < 0) { mesh->indices.push_back(a); mesh->indices.push_back(c); mesh->indices.push_back(b); }
            else { mesh->indices.push_back(a); mesh->indices.push_back(b); mesh->indices.push_back(c); }
            const float nx_ = static_cast<float>(sgn * fnx), ny_ = static_cast<float>(sgn * fny), nz_ = static_cast<float>(sgn * fnz);
            mesh->nx[a] += nx_; mesh->ny[a] += ny_; mesh->nz[a] += nz_;
            mesh->nx[b] += nx_; mesh->ny[b] += ny_; mesh->nz[b] += nz_;
            mesh->nx[c] += nx_; mesh->ny[c] += ny_; mesh->nz[c] += nz_;
          };
          if (loop.size() == 3) pushTri(loop[0], loop[1], loop[2]);
          else if (loop.size() == 4) {
            auto d2 = [&](std::uint32_t a, std::uint32_t b) {
              const double dx = mesh->px[a] - mesh->px[b], dy = mesh->py[a] - mesh->py[b], dz = mesh->pz[a] - mesh->pz[b];
              return dx * dx + dy * dy + dz * dz;
            };
            if (d2(loop[0], loop[2]) <= d2(loop[1], loop[3])) { pushTri(loop[0], loop[1], loop[2]); pushTri(loop[0], loop[2], loop[3]); }
            else { pushTri(loop[0], loop[1], loop[3]); pushTri(loop[1], loop[2], loop[3]); }
          } else {
            for (std::size_t q = 1; q + 1 < loop.size(); ++q) pushTri(loop[0], loop[q], loop[q + 1]);
          }
        }
      }
  for (std::size_t i = 0; i < mesh->px.size(); ++i) {
    const double l = std::sqrt(double(mesh->nx[i]) * mesh->nx[i] + double(mesh->ny[i]) * mesh->ny[i] + double(mesh->nz[i]) * mesh->nz[i]);
    if (l > 1e-12) { mesh->nx[i] = float(mesh->nx[i] / l); mesh->ny[i] = float(mesh->ny[i] / l); mesh->nz[i] = float(mesh->nz[i] / l); }
    else { mesh->nx[i] = 0; mesh->ny[i] = 0; mesh->nz[i] = 1; }
  }
  st->vertices = mesh->px.size(); st->triangles = mesh->indices.size() / 3;
  st->bounds_min[0] = st->bounds_min[1] = st->bounds_min[2] = std::numeric_limits<double>::infinity();
  st->bounds_max[0] = st->bounds_max[1] = st->bounds_max[2] = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < mesh->px.size(); ++i) {
    for (int a = 0; a < 3; ++a) {
      const double val = a == 0 ? mesh->px[i] : (a == 1 ? mesh->py[i] : mesh->pz[i]);
      st->bounds_min[a] = std::min(st->bounds_min[a], val);
      st->bounds_max[a] = std::max(st->bounds_max[a], val);
    }
  }
  if (mesh->px.empty()) for (int a = 0; a < 3; ++a) { st->bounds_min[a] = 0; st->bounds_max[a] = 0; }
  std::unordered_map<std::uint64_t, int> edge_count;
  edge_count.reserve(mesh->indices.size());
  auto ekey = [](std::uint32_t a, std::uint32_t b) { if (a > b) std::swap(a, b); return (static_cast<std::uint64_t>(a) << 32) | b; };
  for (std::size_t t = 0; t + 2 < mesh->indices.size(); t += 3) {
    edge_count[ekey(mesh->indices[t], mesh->indices[t + 1])]++;
    edge_count[ekey(mesh->indices[t + 1], mesh->indices[t + 2])]++;
    edge_count[ekey(mesh->indices[t + 2], mesh->indices[t])]++;
  }
  for (const auto& kv : edge_count) { if (kv.second == 1) ++st->boundary_edges; else if (kv.second > 2) ++st->nonmanifold_edges; }
  st->mc_ms = msSince(t0);
}

// ---------------------------------------------------------------------------
// Writers
// ---------------------------------------------------------------------------
struct XmeshLayout {
  std::uint32_t header_bytes = 64, vertex_count = 0, triangle_count = 0;
  std::uint32_t pos_offset = 64, normal_offset = 0, color_offset = 0, index_offset = 0;
  std::uint32_t flags = 0xF, total_bytes = 0;
  float bounds_min[3] = {0, 0, 0}, bounds_max[3] = {0, 0, 0};
};

bool writeMeshPly(const std::string& path, const Mesh& m) {
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  const std::size_t V = m.px.size(), T = m.indices.size() / 3;
  out << "ply\nformat binary_little_endian 1.0\n";
  out << "comment Xunjing on-device dense_recon mesh (VO relative units; RGB; smooth normals)\n";
  out << "element vertex " << V << "\nproperty float x\nproperty float y\nproperty float z\n";
  out << "property float nx\nproperty float ny\nproperty float nz\n";
  out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
  out << "element face " << T << "\nproperty list uchar int vertex_indices\nend_header\n";
  for (std::size_t i = 0; i < V; ++i) {
    writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]);
    writeLEFloat(out, m.nx[i]); writeLEFloat(out, m.ny[i]); writeLEFloat(out, m.nz[i]);
    const unsigned char c[3] = {m.cr[i], m.cg[i], m.cb[i]};
    out.write(reinterpret_cast<const char*>(c), 3);
  }
  for (std::size_t t = 0; t < T; ++t) {
    out.put(3);
    for (int q = 0; q < 3; ++q) {
      const std::int32_t id = static_cast<std::int32_t>(m.indices[3 * t + q]);
      out.write(reinterpret_cast<const char*>(&id), 4);
    }
  }
  return static_cast<bool>(out);
}
bool writePointsPly(const std::string& path, const Mesh& m) {
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  out << "ply\nformat binary_little_endian 1.0\ncomment Xunjing on-device dense points (xyz+rgb, VO relative units)\n";
  out << "element vertex " << m.px.size() << "\nproperty float x\nproperty float y\nproperty float z\n";
  out << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for (std::size_t i = 0; i < m.px.size(); ++i) {
    writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]);
    const unsigned char c[3] = {m.cr[i], m.cg[i], m.cb[i]};
    out.write(reinterpret_cast<const char*>(c), 3);
  }
  return static_cast<bool>(out);
}
bool writeXmesh(const std::string& path, const Mesh& m, const MeshStats& st, XmeshLayout* lay) {
  const std::uint32_t V = static_cast<std::uint32_t>(m.px.size());
  const std::uint32_t T = static_cast<std::uint32_t>(m.indices.size() / 3);
  XmeshLayout L;
  L.vertex_count = V; L.triangle_count = T; L.pos_offset = 64;
  L.normal_offset = 64 + V * 12;
  L.color_offset = (L.normal_offset + V * 3 + 3u) & ~3u;
  L.index_offset = L.color_offset + V * 4;
  L.total_bytes = L.index_offset + T * 12;
  for (int a = 0; a < 3; ++a) { L.bounds_min[a] = static_cast<float>(st.bounds_min[a]); L.bounds_max[a] = static_cast<float>(st.bounds_max[a]); }
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  out.write("XMSH", 4);
  writeLE32(out, 1); writeLE32(out, 64); writeLE32(out, V); writeLE32(out, T);
  for (int a = 0; a < 3; ++a) writeLEFloat(out, L.bounds_min[a]);
  for (int a = 0; a < 3; ++a) writeLEFloat(out, L.bounds_max[a]);
  writeLE32(out, L.pos_offset); writeLE32(out, L.normal_offset); writeLE32(out, L.color_offset);
  writeLE32(out, L.index_offset); writeLE32(out, L.flags);
  for (std::uint32_t i = 0; i < V; ++i) { writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]); }
  for (std::uint32_t i = 0; i < V; ++i) {
    auto q = [](float v) -> signed char { const float c = std::max(-1.0f, std::min(1.0f, v)); return static_cast<signed char>(std::lround(c * 127.0f)); };
    const signed char n[3] = {q(m.nx[i]), q(m.ny[i]), q(m.nz[i])};
    out.write(reinterpret_cast<const char*>(n), 3);
  }
  while (out.tellp() < static_cast<std::streamoff>(L.color_offset)) out.put(0);
  for (std::uint32_t i = 0; i < V; ++i) { const unsigned char c[4] = {m.cr[i], m.cg[i], m.cb[i], 255}; out.write(reinterpret_cast<const char*>(c), 4); }
  for (std::uint32_t i = 0; i < T * 3; ++i) writeLE32(out, m.indices[i]);
  if (lay) *lay = L;
  return static_cast<bool>(out) && static_cast<std::uint64_t>(out.tellp()) == L.total_bytes;
}
bool writeObj(const std::string& path, const Mesh& m) {
  std::ofstream out(path);
  if (!out) return false;
  out << "# Xunjing on-device dense mesh (VO relative units; colors in xmesh/PLY)\n" << std::setprecision(8);
  for (std::size_t i = 0; i < m.px.size(); ++i) out << "v " << m.px[i] << " " << m.py[i] << " " << m.pz[i] << "\n";
  for (std::size_t i = 0; i < m.nx.size(); ++i) out << "vn " << m.nx[i] << " " << m.ny[i] << " " << m.nz[i] << "\n";
  for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    const auto a = m.indices[t] + 1, b = m.indices[t + 1] + 1, c = m.indices[t + 2] + 1;
    out << "f " << a << "//" << a << " " << b << "//" << b << " " << c << "//" << c << "\n";
  }
  return static_cast<bool>(out);
}

// ---------------------------------------------------------------------------
// Helpers: JSON result + file writes
// ---------------------------------------------------------------------------
std::string sanitizeId(const std::string& s) {
  std::string o;
  for (char c : s) o.push_back((std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-') ? c : '_');
  if (o.empty()) o = "v4_map";
  return o;
}
double percentile(std::vector<float>& v, double p) {
  if (v.empty()) return 0.0;
  const std::size_t k = static_cast<std::size_t>(std::max(0.0, std::min(1.0, p)) * (v.size() - 1));
  std::nth_element(v.begin(), v.begin() + static_cast<long>(k), v.end());
  return v[k];
}

struct AlignSummary {
  int valid = 0;
  double mean_inlier = 0, median_inlier = 0, median_err = 0, max_median_err = 0;
  int linear_frames = 0, scale_frames = 0, invalid_frames = 0;
  double a_min = 1e30, a_max = -1e30, b_min = 1e30, b_max = -1e30;
};

}  // namespace

const char* versionString() { return "xunjing-dense-ondevice 0.2.0-v23 (task-29 + ORB/known-pose fallback for <3 sparse map points; MiDaS v2.1 small 256 / RANSAC align / TSDF / table-free MC)"; }

Result reconstruct(const std::string& model_path, const std::string& dataset_dir,
                   const std::string& out_dir, const Options& options) {
  Result R;
  R.output_dir = out_dir;
  const auto tAll = Clock::now();
  std::string err;
  mkdirs(out_dir);
  writeProgress(out_dir, "stage=start");
  int maxDim = options.max_dim > 0 ? options.max_dim : 128;
  maxDim = std::max(64, std::min(192, maxDim));
  const double depthMax = 40.0, truncVoxels = 4.0, minWeight = 3.0, wMax = 64.0;

  auto fail = [&](const std::string& msg) -> Result {
    R.ok = false; R.error = msg; R.total_ms = toIntMs(msSince(tAll));
    writeProgress(out_dir, "stage=error error=" + msg);
    return R;
  };
  if (!fileExists(model_path)) return fail("model file not found: " + model_path);
  if (!dirExists(dataset_dir)) return fail("dataset directory not found: " + dataset_dir);
  Bundle bundle;
  if (!loadBundle(dataset_dir, &bundle, &err)) return fail(err);
  R.keyframes = static_cast<int>(bundle.frames.size());
  if (options.max_frames > 0 && R.keyframes > options.max_frames) {
    bundle.frames.resize(static_cast<std::size_t>(options.max_frames));
    R.keyframes = static_cast<int>(bundle.frames.size());
  }
  const std::string id = !options.asset_id.empty() ? options.asset_id : ("ondevice_" + sanitizeId(bundle.map_id));
  R.id = id;
  MidasRunner midas;
  if (!midas.load(model_path, &err)) return fail(err);

  // ---------------- pass 1: MiDaS + alignment + ROI samples + aligned depth temp ----------------
  struct FrameAlign {
    Frame frame;
    AlignResult al;
    bool used = false;
  };
  std::vector<FrameAlign> fa;
  fa.reserve(bundle.frames.size());
  const std::string tmpDir = joinPath(out_dir, ".od_depth_tmp");
  mkdirs(tmpDir);
  std::vector<float> xs, ys, zs;
  double depthMsSum = 0, alignMsSum = 0;
  long long validPixels = 0, totalPixels = 0;
  const auto tStart = Clock::now();
  for (std::size_t idx = 0; idx < bundle.frames.size(); ++idx) {
    const Frame& fr = bundle.frames[idx];
    if (!fileExists(fr.image_path)) return fail("keyframe image missing: " + fr.image_path);
    writeProgress(out_dir, "stage=depth i=" + std::to_string(idx + 1) + " n=" + std::to_string(bundle.frames.size()));
    cv::Mat img = cv::imread(fr.image_path, cv::IMREAD_COLOR);
    if (img.empty()) return fail("cannot decode keyframe image: " + fr.image_path);
    if (img.cols != bundle.width || img.rows != bundle.height) {
      cv::resize(img, img, cv::Size(bundle.width, bundle.height), 0, 0, cv::INTER_LINEAR);
    }
    std::vector<float> zrel;
    double inferMs = 0;
    if (!midas.infer(img, bundle.width, bundle.height, &zrel, &inferMs, &err)) return fail(err);
    depthMsSum += inferMs;
    totalPixels += static_cast<long long>(bundle.width) * bundle.height;

    writeProgress(out_dir, "stage=align i=" + std::to_string(idx + 1) + " n=" + std::to_string(bundle.frames.size()));
    const auto ta = Clock::now();
    std::vector<double> rawv, zvov;
    rawv.reserve(bundle.map_points.size());
    zvov.reserve(bundle.map_points.size());
    for (const auto& p : bundle.map_points) {
      double u, v, zc;
      if (!projectWorld(fr, p[0], p[1], p[2], &u, &v, &zc)) continue;
      const int ui = static_cast<int>(std::lround(u)), vi = static_cast<int>(std::lround(v));
      if (ui < 1 || ui >= bundle.width - 1 || vi < 1 || vi >= bundle.height - 1) continue;
      const float raw = zrel[static_cast<std::size_t>(vi) * bundle.width + ui];
      if (!(raw > 0.0f) || !std::isfinite(raw)) continue;
      rawv.push_back(raw);
      zvov.push_back(zc);
    }
    std::mt19937 rng(20261228u + static_cast<unsigned>(fr.frame) * 131u);
    AlignResult al = fitLinearRansac(rawv, zvov, rng, 0.18);
    alignMsSum += msSince(ta);
    FrameAlign f;
    f.frame = fr;
    f.al = al;
    f.used = al.ok;
    if (al.ok) {
      std::vector<float> ad(static_cast<std::size_t>(bundle.width) * bundle.height, 0.0f);
      for (std::size_t k = 0; k < ad.size(); ++k) {
        const double raw = zrel[k];
        if (!(raw > 0) || !std::isfinite(raw)) continue;
        const double z = al.model == "linear" ? al.a * raw + al.b : al.a * raw;
        if (z > 0.05 && z <= depthMax && std::isfinite(z)) { ad[k] = static_cast<float>(z); ++validPixels; }
      }
      const std::string tmpPath = joinPath(tmpDir, "d_" + std::to_string(fr.frame) + ".f32");
      std::ofstream tf(tmpPath, std::ios::binary | std::ios::trunc);
      if (!tf) return fail("cannot write temp depth: " + tmpPath);
      tf.write(reinterpret_cast<const char*>(ad.data()), static_cast<std::streamsize>(ad.size() * sizeof(float)));
      if (!tf) return fail("short write temp depth: " + tmpPath);
      // ROI samples from aligned depth (every 4 px), backprojected through inverse radtan.
      for (int v = 0; v < bundle.height; v += 4)
        for (int u = 0; u < bundle.width; u += 4) {
          const float z = ad[static_cast<std::size_t>(v) * bundle.width + u];
          if (!(z > 0.05)) continue;
          double xr, yr;
          undistortRay(fr.K, fr.cx, fr.cy, fr.D, u, v, &xr, &yr);
          const double xc = xr * z, yc = yr * z, zc = z;
          const double X = fr.R[0] * xc + fr.R[1] * yc + fr.R[2] * zc + fr.t[0];
          const double Y = fr.R[3] * xc + fr.R[4] * yc + fr.R[5] * zc + fr.t[1];
          const double Z = fr.R[6] * xc + fr.R[7] * yc + fr.R[8] * zc + fr.t[2];
          xs.push_back(static_cast<float>(X)); ys.push_back(static_cast<float>(Y)); zs.push_back(static_cast<float>(Z));
        }
    }
    fa.push_back(std::move(f));
  }
  const double depthMs = depthMsSum, alignMs = alignMsSum;
  int usedFrames = 0;
  for (const auto& f : fa) if (f.used) ++usedFrames;
  R.used_frames = usedFrames;
  R.depth_ms = toIntMs(depthMs);
  R.align_ms = toIntMs(alignMs);
  if (usedFrames < 3) return fail("too few keyframes with valid depth alignment (" + std::to_string(usedFrames) + "/" + std::to_string(R.keyframes) + ")");
  if (xs.size() < 100) return fail("too few valid aligned depth samples for ROI (" + std::to_string(xs.size()) + ")");

  // ---------------- ROI: 1-99 percentile + 4% margin ----------------
  double roiMin[3], roiMax[3];
  {
    std::vector<float> ax[3] = {xs, ys, zs};
    double lo[3], hi[3];
    for (int a = 0; a < 3; ++a) {
      lo[a] = percentile(ax[a], 0.01);
      hi[a] = percentile(ax[a], 0.99);
    }
    const double span = std::max({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
    const double margin = 0.04 * span;
    for (int a = 0; a < 3; ++a) { roiMin[a] = lo[a] - margin; roiMax[a] = hi[a] + margin; }
  }
  xs.clear(); xs.shrink_to_fit(); ys.clear(); ys.shrink_to_fit(); zs.clear(); zs.shrink_to_fit();
  for (const auto& f : fa) {
    if (!f.used) continue;
    const std::string tp = joinPath(tmpDir, "d_" + std::to_string(f.frame.frame) + ".f32");
    (void)tp;
  }

  // ---------------- TSDF volume allocation ----------------
  double ext[3] = {roiMax[0] - roiMin[0], roiMax[1] - roiMin[1], roiMax[2] - roiMin[2]};
  const double maxExt = std::max({ext[0], ext[1], ext[2]});
  double voxel = maxExt / (maxDim - 1);
  Volume V;
  V.voxel = voxel;
  for (int a = 0; a < 3; ++a) V.origin[a] = roiMin[a];
  V.nx = std::min(maxDim, static_cast<int>(std::floor(ext[0] / voxel)) + 1);
  V.ny = std::min(maxDim, static_cast<int>(std::floor(ext[1] / voxel)) + 1);
  V.nz = std::min(maxDim, static_cast<int>(std::floor(ext[2] / voxel)) + 1);
  const std::size_t totalVox = V.size();
  V.tsdf.assign(totalVox, 0.0f); V.weight.assign(totalVox, 0.0f);
  V.cr.assign(totalVox, 0.0f); V.cg.assign(totalVox, 0.0f); V.cb.assign(totalVox, 0.0f);
  R.voxel_size = voxel; R.grid_nx = V.nx; R.grid_ny = V.ny; R.grid_nz = V.nz;
  FusionStats fs;
  fs.frames = 0; fs.total_voxels = totalVox;
  fs.tsdf_min = 1e30; fs.tsdf_max = -1e30;
  const double trunc = truncVoxels * voxel;
  double fusionMsSum = 0;
  std::vector<float> depth(static_cast<std::size_t>(bundle.width) * bundle.height);
  for (std::size_t idx = 0; idx < fa.size(); ++idx) {
    const FrameAlign& f = fa[idx];
    if (!f.used) continue;
    writeProgress(out_dir, "stage=tsdf i=" + std::to_string(fs.frames + 1) + " n=" + std::to_string(usedFrames));
    const auto tf0 = Clock::now();
    const std::string tp = joinPath(tmpDir, "d_" + std::to_string(f.frame.frame) + ".f32");
    std::ifstream din(tp, std::ios::binary);
    if (!din) return fail("cannot read temp depth: " + tp);
    din.read(reinterpret_cast<char*>(depth.data()), static_cast<std::streamsize>(depth.size() * sizeof(float)));
    if (!din) return fail("short read temp depth: " + tp);
    cv::Mat bgr = cv::imread(f.frame.image_path, cv::IMREAD_COLOR);
    if (bgr.empty()) return fail("cannot read keyframe for fusion: " + f.frame.image_path);
    if (bgr.cols != bundle.width || bgr.rows != bundle.height) cv::resize(bgr, bgr, cv::Size(bundle.width, bundle.height), 0, 0, cv::INTER_LINEAR);
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    const Frame& fr = f.frame;
    const double ox = V.origin[0], oy = V.origin[1], oz = V.origin[2], vx = V.voxel;
    const int nx = V.nx, ny = V.ny, nz = V.nz;
    for (int k = 0; k < nz; ++k) {
      const double wz = oz + k * vx;
      for (int j = 0; j < ny; ++j) {
        const double wy = oy + j * vx;
        const std::size_t rowBase = (static_cast<std::size_t>(k) * ny + j) * nx;
        for (int i = 0; i < nx; ++i) {
          const double wx = ox + i * vx;
          double u, v, zc;
          if (!projectWorld(fr, wx, wy, wz, &u, &v, &zc)) continue;
          if (zc > depthMax) continue;
          const int ui = static_cast<int>(std::lround(u)), vi = static_cast<int>(std::lround(v));
          if (ui < 0 || ui >= bundle.width || vi < 0 || vi >= bundle.height) continue;
          const float d = depth[static_cast<std::size_t>(vi) * bundle.width + ui];
          if (!(d > 0.0f) || !std::isfinite(d) || d > depthMax) continue;
          const double sdf = double(d) - zc;
          if (sdf < -trunc) continue;
          const float val = static_cast<float>(sdf >= trunc ? 1.0 : sdf / trunc);
          const std::size_t id = rowBase + i;
          float w = V.weight[id];
          const unsigned char* pix = rgb.ptr<unsigned char>(vi) + 3 * ui;
          if (w == 0.0f) {
            V.tsdf[id] = val; V.weight[id] = 1.0f;
            V.cr[id] = pix[0]; V.cg[id] = pix[1]; V.cb[id] = pix[2];
          } else if (w < wMax) {
            const float nw = w + 1.0f;
            V.tsdf[id] = (V.tsdf[id] * w + val) / nw;
            V.cr[id] = (V.cr[id] * w + pix[0]) / nw;
            V.cg[id] = (V.cg[id] * w + pix[1]) / nw;
            V.cb[id] = (V.cb[id] * w + pix[2]) / nw;
            V.weight[id] = nw;
          }
          ++fs.total_updates;
        }
      }
    }
    fusionMsSum += msSince(tf0);
    ++fs.frames;
  }
  R.tsdf_ms = toIntMs(fusionMsSum);
  fs.total_ms = fusionMsSum;
  for (std::size_t i = 0; i < totalVox; ++i) {
    if (V.weight[i] > 0.0f) {
      ++fs.observed_voxels;
      fs.tsdf_min = std::min(fs.tsdf_min, double(V.tsdf[i]));
      fs.tsdf_max = std::max(fs.tsdf_max, double(V.tsdf[i]));
    }
  }
  fs.depth_pixels_valid = validPixels;
  fs.depth_pixels_total = totalPixels;
  if (fs.observed_voxels == 0) return fail("TSDF observed 0 voxels (check alignment/ROI/depth)");

  // ---------------- Marching Cubes ----------------
  writeProgress(out_dir, "stage=mc");
  Mesh mesh;
  MeshStats ms;
  extractSurface(minWeight, V, &mesh, &ms);
  R.mc_ms = toIntMs(ms.mc_ms);
  if (mesh.px.empty() || mesh.indices.size() < 3) return fail("Marching Cubes produced an empty mesh");
  for (int a = 0; a < 3; ++a) { R.bounds_min[a] = ms.bounds_min[a]; R.bounds_max[a] = ms.bounds_max[a]; }
  R.vertices = static_cast<int>(mesh.px.size());
  R.triangles = static_cast<int>(mesh.indices.size() / 3);
  R.points = R.vertices;

  // ---------------- export ----------------
  writeProgress(out_dir, "stage=export");
  const auto te = Clock::now();
  XmeshLayout xl;
  if (!writeXmesh(joinPath(out_dir, "dense.xmesh"), mesh, ms, &xl)) return fail("write dense.xmesh failed");
  if (!writeMeshPly(joinPath(out_dir, "dense_mesh.ply"), mesh)) return fail("write dense_mesh.ply failed");
  if (!writePointsPly(joinPath(out_dir, "dense_points.ply"), mesh)) return fail("write dense_points.ply failed");
  if (options.write_obj) writeObj(joinPath(out_dir, "dense_mesh.obj"), mesh);
  const int exportMs = toIntMs(msSince(te));
  R.export_ms = exportMs;

  // alignment summary + depth_alignment.json
  AlignSummary as;
  std::vector<double> irs, errs;
  for (const auto& f : fa) {
    if (!f.used) { ++as.invalid_frames; continue; }
    ++as.valid; irs.push_back(f.al.inlier_ratio); errs.push_back(f.al.median_rel_error);
    if (f.al.model == "linear") ++as.linear_frames; else ++as.scale_frames;
    as.a_min = std::min(as.a_min, f.al.a); as.a_max = std::max(as.a_max, f.al.a);
    as.b_min = std::min(as.b_min, f.al.b); as.b_max = std::max(as.b_max, f.al.b);
  }
  auto meanOf = [](std::vector<double>& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0.0 : s / v.size(); };
  auto medianOf = [](std::vector<double>& v) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[v.size() / 2]; };
  as.mean_inlier = meanOf(irs); as.median_inlier = medianOf(irs);
  as.median_err = medianOf(errs); as.max_median_err = errs.empty() ? 0.0 : *std::max_element(errs.begin(), errs.end());
  std::ostringstream al;
  al << "{\n  \"schema\": \"xunjing.dense_ondevice.depth_alignment.v1\",\n";
  al << "  \"created_utc\": " << jstr(nowUtc()) << ",\n";
  al << "  \"dataset_dir\": " << jstr(dataset_dir) << ", \"data_source\": \"dense_keyframes.json frames[] + map.json map_points\",\n";
  al << "  \"depth_kind\": \"raw_model_relative\",\n  \"global_model\": \"per_frame_linear_or_scale_ransac\",\n";
  al << "  \"fit_threshold_relative\": 0.18, \"alignment_summary\": {\"valid_frames\": " << as.valid
     << ", \"mean_inlier_ratio\": " << jnum(as.mean_inlier) << ", \"median_inlier_ratio\": " << jnum(as.median_inlier)
     << ", \"median_of_median_rel_error\": " << jnum(as.median_err) << ", \"max_median_rel_error\": " << jnum(as.max_median_err)
     << ", \"linear_frames\": " << as.linear_frames << ", \"scale_frames\": " << as.scale_frames
     << ", \"invalid_frames\": " << as.invalid_frames << ", \"a_min\": " << jnum(as.a_min) << ", \"a_max\": " << jnum(as.a_max)
     << ", \"b_min\": " << jnum(as.b_min) << ", \"b_max\": " << jnum(as.b_max)
     << ", \"note\": \"per-frame RANSAC linear (or scale fallback) raw depth -> VO map point z; no GT; inlier threshold 0.18 relative; params can be unstable across frames\"},\n";
  al << "  \"roi\": {\"min\": [" << jnum(roiMin[0]) << "," << jnum(roiMin[1]) << "," << jnum(roiMin[2]) << "], \"max\": ["
     << jnum(roiMax[0]) << "," << jnum(roiMax[1]) << "," << jnum(roiMax[2]) << "], \"percentile_low\": 1.0, \"percentile_high\": 99.0, \"margin_frac\": 0.04},\n";
  al << "  \"depth_valid_fraction\": " << jnum(double(validPixels) / std::max<long long>(1, totalPixels)) << ",\n";
  al << "  \"frames\": [\n";
  for (std::size_t i = 0; i < fa.size(); ++i) {
    const auto& f = fa[i];
    al << "    {\"frame\": " << f.frame.frame << ", \"valid\": " << (f.used ? "true" : "false")
       << ", \"model\": " << jstr(f.al.model) << ", \"a\": " << jnum(f.al.a) << ", \"b\": " << jnum(f.al.b)
       << ", \"n_points\": " << f.al.n_points << ", \"n_inliers\": " << f.al.n_inliers
       << ", \"inlier_ratio\": " << jnum(f.al.inlier_ratio) << ", \"median_rel_error\": " << jnum(f.al.median_rel_error)
       << ", \"mean_rel_error\": " << jnum(f.al.mean_rel_error) << "}" << (i + 1 < fa.size() ? "," : "") << "\n";
  }
  al << "  ]\n}\n";
  writeTextFile(joinPath(out_dir, "depth_alignment.json"), al.str());

  // meta
  const std::string name = !options.name.empty() ? options.name : "本机稠密重建 · EuRoC MH01 (on-device)";
  const int totalMs = toIntMs(msSince(tAll));
  R.total_ms = totalMs;
  std::ostringstream m;
  m << "{\n";
  m << "  \"schema\": \"xunjing.dense_recon.meta.v1\",\n  \"schema_version\": \"1.0\",\n";
  m << "  \"id\": " << jstr(id) << ",\n  \"asset_id\": " << jstr(id) << ",\n  \"name\": " << jstr(name) << ",\n";
  m << "  \"source\": \"on-device v5 (Android native libdense_ondevice.so): v4.0 real keyframe bundle + MiDaS v2.1 small + per-frame VO RANSAC alignment + TSDF + table-free Marching Cubes\",\n";
  m << "  \"depth_source\": \"on-device MiDaS v2.1 small 256 ONNX (OpenCV DNN CPU) -> per-frame RANSAC linear/scale alignment to VO map points\",\n";
  m << "  \"license_note\": \"Research prototype; EuRoC data per its license; MiDaS v2.1 small model MIT; model not bundled in this output directory\",\n";
  m << "  \"note\": \"computed on-device (native C++17 JNI); VO relative units; grayscale EuRoC; monocular depth is not GT; TSDF+MC fragments/holes expected\",\n";
  m << "  \"method\": \"on-device C++17: MiDaS v2.1 small (OpenCV 4.10 DNN, 256x256) -> per-frame RANSAC linear (scale fallback) depth alignment to VO map points -> TSDF volumetric fusion (truncation 4 voxels, weight cap 64) -> table-free Marching Cubes (edge crossings + face contour loops, gradient-oriented smooth normals)\",\n";
  m << "  \"ondevice\": true,\n";
  m << "  \"units\": \"VO world relative_unit (monocular arbitrary scale; NOT metres)\",\n  \"gravity_aligned\": false,\n  \"metric\": false,\n";
  m << "  \"intrinsics\": {\"width\": " << bundle.width << ", \"height\": " << bundle.height << ", \"fx\": " << jnum(bundle.fx)
     << ", \"fy\": " << jnum(bundle.fy) << ", \"cx\": " << jnum(bundle.cx) << ", \"cy\": " << jnum(bundle.cy)
     << ", \"distortion\": \"raw image + raw depth kept in distorted EuRoC radtan pixel grid; projection uses K,D per keyframe; ROI backprojection inverts radtan\"},\n";
  m << "  \"keyframes\": " << usedFrames << ", \"keyframes_used\": " << usedFrames << ", \"keyframe_count\": " << R.keyframes << ",\n";
  m << "  \"frame_ids\": [";
  bool firstF = true;
  for (const auto& f : fa) if (f.used) { if (!firstF) m << ","; m << f.frame.frame; firstF = false; }
  m << "],\n";
  m << "  \"vertices\": " << R.vertices << ", \"triangles\": " << R.triangles << ", \"points\": " << R.points << ",\n";
  m << "  \"counts\": {\"sparse_vo_map_points\": " << bundle.map_points.size() << ", \"vertices\": " << R.vertices
     << ", \"triangles\": " << R.triangles << ", \"point_cloud_points\": " << R.points << ", \"sign_change_cells\": " << ms.sign_change_cells << "},\n";
  m << "  \"map_points_source\": \"" << (bundle.map_points_fallback ? "fallback_orb_known_pose_triangulation" : "map.json") << "\",\n";
  m << "  \"map_points_fallback\": {\"used\": " << (bundle.map_points_fallback ? "true" : "false")
     << ", \"points\": " << bundle.map_points.size() << ", \"from_map_json\": " << bundle.map_points_from_map_json
     << ", \"orb_pairs\": " << bundle.fallback_pairs << ", \"orb_raw_matches\": " << bundle.fallback_raw_matches
     << ", \"note\": \"v23: when map.json has <3 points, ORB matches of keyframe pairs are triangulated with the known VO relative poses (same relative units); fallback is logged, not GT-validated, and may be weaker than map-point alignment\"},\n";
  m << "  \"voxel_size_units\": " << jnum(voxel) << ",\n  \"truncation_units\": " << jnum(trunc) << ",\n  \"min_weight\": " << jnum(minWeight)
     << ",\n  \"depth_max_units\": " << jnum(depthMax) << ",\n";
  m << "  \"grid\": {\"nx\": " << V.nx << ", \"ny\": " << V.ny << ", \"nz\": " << V.nz << ", \"origin\": [" << jnum(V.origin[0]) << "," << jnum(V.origin[1]) << "," << jnum(V.origin[2])
     << "], \"roi_min\": [" << jnum(roiMin[0]) << "," << jnum(roiMin[1]) << "," << jnum(roiMin[2]) << "], \"roi_max\": [" << jnum(roiMax[0]) << "," << jnum(roiMax[1]) << "," << jnum(roiMax[2])
     << "], \"voxel_corner_note\": \"grid corner (i,j,k) = origin + (i,j,k)*voxel_size\"},\n";
  m << "  \"bounds_min\": [" << jnum(ms.bounds_min[0]) << "," << jnum(ms.bounds_min[1]) << "," << jnum(ms.bounds_min[2]) << "],\n";
  m << "  \"bounds_max\": [" << jnum(ms.bounds_max[0]) << "," << jnum(ms.bounds_max[1]) << "," << jnum(ms.bounds_max[2]) << "],\n";
  m << "  \"colour\": {\"type\": \"RGB uint8 per vertex\", \"note\": \"EuRoC cam0 frames are grayscale; R=G=B from the grayscale image. RGB pipeline accepts colour frames.\"},\n";
  m << "  \"mesh_file\": \"dense_mesh.ply\", \"points_file\": \"dense_points.ply\", \"xmesh_file\": \"dense.xmesh\",\n";
  m << "  \"xmesh\": {\"magic\": \"XMSH\", \"version\": 1, \"header_bytes\": 64, \"vertex_count\": " << xl.vertex_count << ", \"triangle_count\": " << xl.triangle_count
     << ", \"pos_offset\": " << xl.pos_offset << ", \"normal_offset\": " << xl.normal_offset << ", \"color_offset\": " << xl.color_offset
     << ", \"index_offset\": " << xl.index_offset << ", \"flags\": " << xl.flags << ", \"total_bytes\": " << xl.total_bytes
     << ", \"normals\": \"int8 xyz, decode /127.0\", \"colors\": \"RGBA8\", \"indices\": \"uint32, 0-based\"},\n";
  m << "  \"tsdf_stats\": {\"total_voxels\": " << totalVox << ", \"observed_voxels\": " << fs.observed_voxels << ", \"observed_fraction\": "
     << jnum(double(fs.observed_voxels) / double(totalVox)) << ", \"tsdf_min\": " << jnum(fs.tsdf_min) << ", \"tsdf_max\": " << jnum(fs.tsdf_max)
     << ", \"depth_pixels_valid_fraction\": " << jnum(double(validPixels) / std::max<long long>(1, totalPixels)) << ", \"total_sdf_update_tests\": " << fs.total_updates << "},\n";
  m << "  \"manifold\": {\"boundary_edges\": " << ms.boundary_edges << ", \"nonmanifold_edges\": " << ms.nonmanifold_edges << "},\n";
  m << "  \"timings_ms\": {\"depth_inference\": " << toIntMs(depthMs) << ", \"depth_alignment\": " << toIntMs(alignMs) << ", \"tsdf_fusion\": " << toIntMs(fusionMsSum)
     << ", \"tsdf_mean_frame\": " << jnum(fusionMsSum / std::max(1, usedFrames)) << ", \"marching_cubes\": " << jnum(ms.mc_ms) << ", \"export\": " << exportMs
     << ", \"total\": " << totalMs << "},\n";
  m << "  \"memory_estimate_mb\": {\"volume_arrays\": " << jnum(double(totalVox) * 20.0 / (1024.0 * 1024.0))
     << ", \"note\": \"tsdf 4B + weight 4B + color sums 12B per voxel; excludes DNN net, image/depth buffers, mesh; peak host RSS measured separately\"},\n";
  m << "  \"depth_alignment\": {\"report_file\": \"depth_alignment.json\", \"global_model\": \"per_frame_linear_or_scale_ransac\", \"summary\": {\"valid_frames\": " << as.valid
     << ", \"mean_inlier_ratio\": " << jnum(as.mean_inlier) << ", \"median_inlier_ratio\": " << jnum(as.median_inlier)
     << ", \"median_of_median_rel_error\": " << jnum(as.median_err) << ", \"max_median_rel_error\": " << jnum(as.max_median_err)
     << ", \"linear_frames\": " << as.linear_frames << ", \"scale_frames\": " << as.scale_frames << ", \"invalid_frames\": " << as.invalid_frames << "}},\n";
  m << "  \"depth_model\": {\"name\": \"MiDaS v2.1 small 256\", \"onnx_file\": \"midas_v21_small.onnx\", \"input_size\": 256, \"preprocess\": \"BGR->RGB, resize INTER_CUBIC 256x256, /255, ImageNet mean [0.485,0.456,0.406] std [0.229,0.224,0.225], NCHW float32\", \"output\": \"raw relative inverse depth 256x256 -> upsample INTER_LINEAR to frame -> z_rel=1/max(disp,1e-3); higher=farther; arbitrary per-frame scale\", \"runtime\": \"OpenCV 4.10 DNN CPU, 1 thread, one frame at a time\"},\n";
  m << "  \"generated_utc\": " << jstr(nowUtc()) << ",\n";
  m << "  \"limitations\": [\"monocular relative scale; no metric/gravity/GT truth\", \"on-device MiDaS depth + sparse VO alignment; per-frame scale params can be unstable\", \"TSDF+MC on monocular depth shows holes/fragments/floaters; not watertight\", \"EuRoC cam0 is grayscale; vertex RGB is grayscale\", \"not validated on physical Android device by cpp-core; host 37KF end-to-end + NDK build only\", \"no loop closure/pose optimization applied\"]\n";
  m << "}\n";
  if (!writeTextFile(joinPath(out_dir, "dense_meta.json"), m.str())) return fail("write dense_meta.json failed");

  // result JSON (returned to Java; also saved)
  std::ostringstream rj;
  rj << "{\"schema\": \"xunjing.dense_ondevice.result.v1\", \"ok\": true, \"version\": " << jstr(versionString())
     << ", \"ms\": " << totalMs << ", \"depth_ms\": " << toIntMs(depthMs) << ", \"align_ms\": " << toIntMs(alignMs)
     << ", \"tsdf_ms\": " << toIntMs(fusionMsSum) << ", \"mc_ms\": " << toIntMs(ms.mc_ms) << ", \"export_ms\": " << exportMs
     << ", \"keyframes\": " << R.keyframes << ", \"used_frames\": " << usedFrames
     << ", \"vertices\": " << R.vertices << ", \"triangles\": " << R.triangles << ", \"points\": " << R.points
     << ", \"output_dir\": " << jstr(out_dir) << ", \"id\": " << jstr(id) << ", \"error\": \"\""
     << ", \"voxel_size_units\": " << jnum(voxel) << ", \"truncation_units\": " << jnum(trunc)
     << ", \"grid\": {\"nx\": " << V.nx << ", \"ny\": " << V.ny << ", \"nz\": " << V.nz << "}"
     << ", \"bounds_min\": [" << jnum(ms.bounds_min[0]) << "," << jnum(ms.bounds_min[1]) << "," << jnum(ms.bounds_min[2]) << "]"
     << ", \"bounds_max\": [" << jnum(ms.bounds_max[0]) << "," << jnum(ms.bounds_max[1]) << "," << jnum(ms.bounds_max[2]) << "]"
     << ", \"avg_inlier_ratio\": " << jnum(as.mean_inlier) << ", \"median_rel_error\": " << jnum(as.median_err)
     << ", \"model_path\": " << jstr(model_path) << ", \"dataset_dir\": " << jstr(dataset_dir)
     << ", \"map_points_source\": \"" << (bundle.map_points_fallback ? "fallback_orb_known_pose_triangulation" : "map.json") << "\""
     << ", \"map_points_fallback\": " << (bundle.map_points_fallback ? "true" : "false")
     << ", \"map_points_used\": " << bundle.map_points.size()
     << ", \"files\": [\"dense.xmesh\", \"dense_mesh.ply\", \"dense_points.ply\", \"dense_meta.json\", \"depth_alignment.json\", \"ondevice_result.json\"]"
     << ", \"depth_model\": \"MiDaS v2.1 small 256\", \"ondevice\": true, \"stage\": \"done\"}\n";
  writeTextFile(joinPath(out_dir, "ondevice_result.json"), rj.str());
  // remove temp depth files
  for (const auto& f : fa) {
    if (!f.used) continue;
    const std::string tp = joinPath(tmpDir, "d_" + std::to_string(f.frame.frame) + ".f32");
    ::unlink(tp.c_str());
  }
  ::rmdir(tmpDir.c_str());
  writeProgress(out_dir, "stage=done");
  R.ok = true;
  R.total_ms = totalMs;
  return R;
}

}  // namespace dense_ondevice
}  // namespace xunjing

#ifndef XUNJING_ONDEVICE_NO_MAIN
int main(int argc, char** argv) {
  using namespace xunjing::dense_ondevice;
  std::string model, dataset, out = "out";
  int maxDim = 128;
  bool obj = false;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto need = [&](int n) { if (i + n >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); } };
    if (a == "--model") { need(1); model = argv[++i]; }
    else if (a == "--dataset") { need(1); dataset = argv[++i]; }
    else if (a == "--out") { need(1); out = argv[++i]; }
    else if (a == "--max-dim") { need(1); maxDim = std::atoi(argv[++i]); }
    else if (a == "--obj") { obj = true; }
    else if (a == "--version") { std::cout << versionString() << "\n"; return 0; }
    else { std::cerr << "unknown arg " << a << "\n"; return 2; }
  }
  if (model.empty() || dataset.empty()) {
    std::cerr << "usage: dense_ondevice_cli --model midas.onnx --dataset <v4 bundle dir> --out <dir> [--max-dim 128] [--obj]\n";
    return 2;
  }
  Options o; o.max_dim = maxDim; o.write_obj = obj;
  Result r = reconstruct(model, dataset, out, o);
  if (r.ok) {
    std::cout << "{\"ok\":true,\"ms\":" << r.total_ms << ",\"depth_ms\":" << r.depth_ms << ",\"align_ms\":" << r.align_ms
              << ",\"tsdf_ms\":" << r.tsdf_ms << ",\"mc_ms\":" << r.mc_ms << ",\"export_ms\":" << r.export_ms
              << ",\"keyframes\":" << r.keyframes << ",\"used_frames\":" << r.used_frames
              << ",\"vertices\":" << r.vertices << ",\"triangles\":" << r.triangles << ",\"points\":" << r.points
              << ",\"voxel_size_units\":" << r.voxel_size << ",\"grid\":[" << r.grid_nx << "," << r.grid_ny << "," << r.grid_nz
              << "],\"output_dir\":\"" << r.output_dir << "\",\"id\":\"" << r.id << "\"}\n";
    return 0;
  }
  std::cout << "{\"ok\":false,\"error\":\"" << r.error << "\",\"ms\":" << r.total_ms << "}\n";
  return 1;
}
#endif
