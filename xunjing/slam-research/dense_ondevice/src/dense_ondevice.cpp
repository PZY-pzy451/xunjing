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
#include <cctype>
#include <cstdarg>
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
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#if defined(__ANDROID__)
#include <android/log.h>
#endif

// v27: ONNX Runtime (NNAPI EP / ORT CPU) is optional.  Host builds without ORT
// still compile the original OpenCV CPU path (and requested ORT backends fall
// back to OpenCV CPU, reported as opencv_cpu_fallback).
#ifdef XUNJING_HAVE_ORT
#include "onnxruntime_cxx_api.h"
#include "nnapi_provider_factory.h"
#endif

namespace xunjing {
namespace dense_ondevice {
namespace {

void denseLog(const char* fmt, ...) {
  char buf[1400];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
#if defined(__ANDROID__)
  __android_log_print(ANDROID_LOG_INFO, "XjDense", "%s", buf);
#else
  std::fprintf(stderr, "[dense] %s\n", buf);
#endif
}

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
// Depth model runner: MiDaS v2.1 small (256, legacy/default) and Depth Anything
// V2 Small static518 (optional stronger model).  Both use ImageNet norm and
// output relative inverse depth; v24 selects the model by the ONNX filename.
// ---------------------------------------------------------------------------
enum class DepthKind { MIDAS, DAV2 };
static DepthKind depthKindFromPath(const std::string& p) {
  std::string s = p;
  for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  if (s.find("depth_anything") != std::string::npos || s.find("dav2") != std::string::npos ||
      s.find("dpt_") != std::string::npos) return DepthKind::DAV2;
  return DepthKind::MIDAS;
}

class MidasRunner {
 public:
  bool load(const std::string& modelPath, DepthKind kind, int requestedBackend, std::string* err) {
    kind_ = kind;
    in_size_ = (kind == DepthKind::DAV2) ? 518 : 256;
    model_path_ = modelPath;
    requested_ = (requestedBackend == 1 || requestedBackend == 2) ? requestedBackend : 0;
    active_ = ACT_OPENCV;
    fallback_ = false;
    actual_ = "opencv_cpu";
    note_.clear();
    if (requested_ == 0) {
      // Original path, unchanged: OpenCV DNN CPU only.
      if (!loadOpenCv(modelPath, err)) return false;
      actual_ = "opencv_cpu";
      note_ = "requested cpu; OpenCV DNN CPU (original path)";
      logBackend("load");
      return true;
    }
#ifdef XUNJING_HAVE_ORT
    if (requested_ == 1) {
      std::string e;
      if (tryLoadOrt(modelPath, /*nnapi=*/true, &e)) {
        actual_ = "nnapi";
        fallback_ = false;
        note_ = "requested nnapi; ONNX Runtime 1.19.2 NNAPI EP (flags=0); which accelerator NNAPI picks is decided by the Android driver; NOT verified as GPU";
        logBackend("load");
        denseLog("DENSE_BACKEND stage=load requested=nnapi actual=nnapi fallback=0 ort=1.19.2");
        return true;
      }
      appendNote(std::string("NNAPI EP session failed: ") + e);
      denseLog("DENSE_BACKEND fallback stage=load from=nnapi to=ort_cpu err=%s", e.c_str());
      std::string e2;
      if (tryLoadOrt(modelPath, /*nnapi=*/false, &e2)) {
        actual_ = "ort_cpu_fallback";
        fallback_ = true;
        appendNote("fell back to ORT CPU after NNAPI failure");
        logBackend("load");
        denseLog("DENSE_BACKEND stage=load requested=nnapi actual=ort_cpu_fallback fallback=1");
        return true;
      }
      appendNote(std::string("ORT CPU session failed: ") + e2);
      std::string e3;
      if (loadOpenCv(modelPath, &e3)) {
        actual_ = "opencv_cpu_fallback";
        fallback_ = true;
        appendNote("fell back to OpenCV CPU after NNAPI and ORT CPU failures");
        logBackend("load");
        denseLog("DENSE_BACKEND stage=load requested=nnapi actual=opencv_cpu_fallback fallback=1");
        return true;
      }
      appendNote(std::string("OpenCV CPU load failed: ") + e3);
      *err = "all depth inference backends failed; " + note_;
      actual_ = "opencv_cpu_fallback";
      fallback_ = true;
      logBackend("load_failed");
      return false;
    }
    // requested ORT CPU
    std::string e;
    if (tryLoadOrt(modelPath, /*nnapi=*/false, &e)) {
      actual_ = "ort_cpu";
      fallback_ = false;
      note_ = "requested ort_cpu; ONNX Runtime 1.19.2 CPU (intra-op threads=2)";
      logBackend("load");
      denseLog("DENSE_BACKEND stage=load requested=ort_cpu actual=ort_cpu fallback=0 ort=1.19.2");
      return true;
    }
    appendNote(std::string("ORT CPU session failed: ") + e);
    std::string e2;
    if (loadOpenCv(modelPath, &e2)) {
      actual_ = "opencv_cpu_fallback";
      fallback_ = true;
      appendNote("fell back to OpenCV CPU after ORT CPU failure");
      logBackend("load");
      denseLog("DENSE_BACKEND stage=load requested=ort_cpu actual=opencv_cpu_fallback fallback=1");
      return true;
    }
    appendNote(std::string("OpenCV CPU load failed: ") + e2);
    *err = "all depth inference backends failed; " + note_;
    actual_ = "opencv_cpu_fallback";
    fallback_ = true;
    logBackend("load_failed");
    return false;
#else
    // Host build without ORT headers/libs: keep original OpenCV CPU semantics.
    // A requested ORT backend is reported honestly as opencv_cpu_fallback.
    std::string e;
    if (loadOpenCv(modelPath, &e)) {
      actual_ = "opencv_cpu_fallback";
      fallback_ = true;
      note_ = "requested " + backendName(requested_) + "; built without ORT (host); fell back to OpenCV CPU";
      logBackend("load");
      denseLog("DENSE_BACKEND stage=load requested=%s actual=opencv_cpu_fallback fallback=1 note=no_ort_in_build", backendName(requested_).c_str());
      return true;
    }
    *err = std::string("depth model load failed (host build without ORT): ") + e;
    actual_ = "opencv_cpu_fallback";
    fallback_ = true;
    logBackend("load_failed");
    return false;
#endif
  }

  // Returns z_rel = 1/max(upsampled raw disp, 1e-3), float32 [H*W], higher=farther.
  bool infer(const cv::Mat& bgr, int W, int H, std::vector<float>* zrel, double* inferMs,
             std::string* err) {
    if (active_ == ACT_OPENCV) return inferOpenCv(bgr, W, H, zrel, inferMs, err);
#ifdef XUNJING_HAVE_ORT
    std::string e;
    bool ok = false;
    try {
      ok = inferOrt(bgr, W, H, zrel, inferMs, &e);
    } catch (const std::exception& ex) { e = std::string("ORT exception: ") + ex.what(); ok = false; }
    catch (...) { e = "ORT unknown exception"; ok = false; }
    if (ok) return true;
    const std::string from = (active_ == ACT_ORT_NNAPI) ? "nnapi" : "ort_cpu";
    denseLog("DENSE_BACKEND fallback stage=infer from=%s err=%s", from.c_str(), e.c_str());
    appendNote("inference failed on " + from + ": " + e);
    if (active_ == ACT_ORT_NNAPI) {
      // NNAPI may build a session successfully yet fail at Run on some drivers/models.
      std::string e2;
      if (tryLoadOrt(model_path_, /*nnapi=*/false, &e2)) {
        active_ = ACT_ORT_CPU;
        actual_ = "ort_cpu_fallback";
        fallback_ = true;
        appendNote("fell back to ORT CPU after NNAPI inference failure");
        denseLog("DENSE_BACKEND fallback stage=infer from=nnapi to=ort_cpu_fallback");
        std::string e3;
        bool ok2 = false;
        try { ok2 = inferOrt(bgr, W, H, zrel, inferMs, &e3); }
        catch (const std::exception& ex) { e3 = std::string("ORT CPU exception: ") + ex.what(); }
        catch (...) { e3 = "ORT CPU unknown exception"; }
        if (ok2) { logBackend("infer"); return true; }
        appendNote("ORT CPU inference failed: " + e3);
      } else {
        appendNote("ORT CPU fallback session failed: " + e2);
      }
    }
    std::string e4;
    actual_ = "opencv_cpu_fallback";
    fallback_ = true;
    if (loadOpenCv(model_path_, &e4)) {
      active_ = ACT_OPENCV;
      appendNote("fell back to OpenCV CPU");
      denseLog("DENSE_BACKEND fallback stage=infer to=opencv_cpu_fallback");
      std::string e5;
      if (inferOpenCv(bgr, W, H, zrel, inferMs, &e5)) { logBackend("infer"); return true; }
      appendNote("OpenCV CPU inference failed: " + e5);
      *err = "all depth inference backends failed; " + note_;
      return false;
    }
    appendNote("OpenCV CPU reload failed: " + e4);
    *err = "all depth inference backends failed; " + note_;
    return false;
#else
    return inferOpenCv(bgr, W, H, zrel, inferMs, err);
#endif
  }

  int inputSize() const { return in_size_; }
  DepthKind kind() const { return kind_; }
  std::string actualBackend() const { return actual_; }
  std::string requestedName() const { return backendName(requested_); }
  bool backendFallback() const { return fallback_; }
  std::string backendNote() const { return note_; }

 private:
  enum Active { ACT_OPENCV = 0, ACT_ORT_NNAPI = 1, ACT_ORT_CPU = 2 };

  static std::string backendName(int b) {
    if (b == 1) return "nnapi";
    if (b == 2) return "ort_cpu";
    return "cpu";
  }

  void appendNote(const std::string& s) {
    if (!note_.empty()) note_ += " | ";
    note_ += s;
  }

  void logBackend(const char* stage) {
    denseLog("DENSE_BACKEND stage=%s requested=%s actual=%s fallback=%d note=%s",
             stage, requestedName().c_str(), actual_.c_str(), fallback_ ? 1 : 0, note_.c_str());
  }

  bool loadOpenCv(const std::string& modelPath, std::string* err) {
    try {
      cv::setNumThreads(1);
      net_ = cv::dnn::readNetFromONNX(modelPath);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      active_ = ACT_OPENCV;
      return true;
    } catch (const std::exception& e) {
      *err = std::string("depth model load failed (") + e.what() + "): " + modelPath;
      return false;
    } catch (...) {
      *err = "depth model load failed: " + modelPath;
      return false;
    }
  }

  static void dispToZrel(const cv::Mat& dispMat, int inSize, int W, int H,
                         std::vector<float>* zrel, std::string* err) {
    if (dispMat.rows != inSize || dispMat.cols != inSize) { *err = "depth model output not NxN"; return; }
    cv::Mat disp_up;
    cv::resize(dispMat, disp_up, cv::Size(W, H), 0, 0, cv::INTER_LINEAR);
    zrel->resize(static_cast<std::size_t>(W) * H);
    const float* dp = disp_up.ptr<float>(0);
    for (std::size_t k = 0; k < zrel->size(); ++k) {
      double d = dp[k];
      if (!std::isfinite(d) || d < 1e-3) d = 1e-3;
      (*zrel)[k] = static_cast<float>(1.0 / d);
    }
  }

  // Original OpenCV DNN CPU inference path (kept behaviour-identical for backend=0).
  bool inferOpenCv(const cv::Mat& bgr, int W, int H, std::vector<float>* zrel, double* inferMs,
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
      if (out.empty() || out.type() != CV_32F) { *err = "depth model returned empty/non-float output"; return false; }
      cv::Mat dispMat;
      if (out.dims == 3) out.reshape(1, out.size[1]).copyTo(dispMat);
      else dispMat = out.reshape(1, 1);
      if (dispMat.rows != in_size_ && dispMat.cols != in_size_) { *err = "depth model unexpected output shape"; return false; }
      if (dispMat.rows == 1) dispMat = dispMat.reshape(1, in_size_);
      if (dispMat.cols != in_size_ || dispMat.rows != in_size_) { *err = "depth model output not NxN"; return false; }
      dispToZrel(dispMat, in_size_, W, H, zrel, err);
      return err->empty();
    } catch (const std::exception& e) {
      *err = std::string("depth model inference failed: ") + e.what();
      return false;
    } catch (...) {
      *err = "depth model inference failed: unknown";
      return false;
    }
  }

#ifdef XUNJING_HAVE_ORT
  bool tryLoadOrt(const std::string& modelPath, bool nnapi, std::string* err) {
    sess_.reset();
    try {
      if (!env_) env_.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "xunjing_dense_ort"));
      Ort::SessionOptions so;
      so.SetIntraOpNumThreads(2);
      so.SetInterOpNumThreads(1);
      if (nnapi) {
        OrtStatus* st = OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0);
        if (st != nullptr) {
          const char* m = Ort::GetApi().GetErrorMessage(st);
          *err = std::string("NNAPI EP append failed: ") + (m ? m : "unknown");
          Ort::GetApi().ReleaseStatus(st);
          return false;
        }
      }
      std::unique_ptr<Ort::Session> ns(new Ort::Session(*env_, modelPath.c_str(), so));
      Ort::AllocatorWithDefaultOptions alloc;
      auto in0 = ns->GetInputNameAllocated(0, alloc);
      auto out0 = ns->GetOutputNameAllocated(0, alloc);
      if (!in0 || !out0) { *err = "ORT model has no input/output 0"; return false; }
      ort_in_name_ = in0.get();
      ort_out_name_ = out0.get();
      sess_ = std::move(ns);
      active_ = nnapi ? ACT_ORT_NNAPI : ACT_ORT_CPU;
      return true;
    } catch (const std::exception& e) {
      *err = e.what();
      sess_.reset();
      return false;
    } catch (...) {
      *err = "unknown ORT exception";
      sess_.reset();
      return false;
    }
  }

  bool inferOrt(const cv::Mat& bgr, int W, int H, std::vector<float>* zrel, double* inferMs,
                std::string* err) {
    if (!sess_) { *err = "ORT session not initialized"; return false; }
    // Identical preprocessing to the OpenCV CPU path: BGR->RGB, INTER_CUBIC NxN,
    // /255, ImageNet mean/std, then HWC->NCHW via blobFromImage.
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
    const std::array<int64_t, 4> dims = {1, 3, in_size_, in_size_};
    auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input = Ort::Value::CreateTensor<float>(mem, blob.ptr<float>(),
                                                       static_cast<size_t>(blob.total()), dims.data(), dims.size());
    const char* in_names[] = {ort_in_name_.c_str()};
    const char* out_names[] = {ort_out_name_.c_str()};
    const auto t0 = Clock::now();
    auto outputs = sess_->Run(Ort::RunOptions{nullptr}, in_names, &input, 1, out_names, 1);
    if (inferMs) *inferMs = msSince(t0);
    if (outputs.empty()) { *err = "ORT returned no output"; return false; }
    auto info = outputs[0].GetTensorTypeAndShapeInfo();
    const size_t count = info.GetElementCount();
    if (count != static_cast<size_t>(in_size_) * static_cast<size_t>(in_size_)) {
      *err = "ORT output element count mismatch: got " + std::to_string(count) + " expected " +
             std::to_string(static_cast<size_t>(in_size_) * static_cast<size_t>(in_size_));
      return false;
    }
    const float* dp = outputs[0].GetTensorData<float>();
    if (dp == nullptr) { *err = "ORT output data null"; return false; }
    cv::Mat dispMat(in_size_, in_size_, CV_32F);
    std::memcpy(dispMat.ptr<float>(), dp, count * sizeof(float));
    dispToZrel(dispMat, in_size_, W, H, zrel, err);
    return err->empty();
  }
#endif

  cv::dnn::Net net_;
#ifdef XUNJING_HAVE_ORT
  std::unique_ptr<Ort::Env> env_;
  std::unique_ptr<Ort::Session> sess_;
  std::string ort_in_name_, ort_out_name_;
#endif
  std::string model_path_;
  int in_size_ = 256;
  DepthKind kind_ = DepthKind::MIDAS;
  int requested_ = 0;
  int active_ = ACT_OPENCV;
  bool fallback_ = false;
  std::string actual_ = "opencv_cpu";
  std::string note_;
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

struct FrameAlign {
  Frame frame;
  AlignResult al;
  bool used = false;
};

// v24: multi-view consistency, bilateral, RANSAC-plane snapping, floater prune.
struct MVStats {
  bool requested = false, used = false, fallback = false;
  double coverage_mean = 0, coverage_min = 0, coverage_max = 0;
  double support_mean = 0, conflict_mean = 0;
  int frames_valid = 0, masks = 0;
  std::string reason;
};

struct Plane {
  double n[3] = {0, 0, 1};
  double d = 0;
  int inliers = 0;
};

struct PlaneStats {
  bool requested = false;
  int found = 0;
  double med_depth = 0, thr = 0, max_disp = 0;
  long long points = 0, snapped_pixels = 0;
};

struct PruneStats {
  bool enabled = false;
  int min_tris = 0, comps_before = 0, comps_after = 0, removed_comps = 0;
  int v_before = 0, t_before = 0, v_after = 0, t_after = 0;
  bool kept_largest_fallback = false;
};

static inline bool maskAt(const std::vector<unsigned char>* mask, int mw, int mh, int u, int v, int step) {
  if (!mask || mask->empty()) return true;
  const int mu = std::min(mw - 1, std::max(0, u / step));
  const int mv = std::min(mh - 1, std::max(0, v / step));
  return (*mask)[static_cast<std::size_t>(mv) * mw + mu] != 0;
}

// Depth-domain edge-aware bilateral.  sigmaColor is relative to median valid
// depth (VO units are arbitrary, so absolute metre sigmas are not portable).
void bilateralDepth(const std::vector<float>& in, int W, int H,
                    const std::vector<unsigned char>* mask, int mw, int mh, int mstep,
                    float sigma_rel, float* med_out, std::vector<float>* out) {
  std::vector<float> sample;
  sample.reserve(static_cast<std::size_t>(W / 4 + 1) * (H / 4 + 1));
  for (int v = 0; v < H; v += 4)
    for (int u = 0; u < W; u += 4) {
      const float d = in[static_cast<std::size_t>(v) * W + u];
      if (d > 0.05f && std::isfinite(d) && maskAt(mask, mw, mh, u, v, mstep)) sample.push_back(d);
    }
  double med = 0.0;
  if (!sample.empty()) {
    std::nth_element(sample.begin(), sample.begin() + sample.size() / 2, sample.end());
    med = sample[sample.size() / 2];
  }
  if (med_out) *med_out = static_cast<float>(med);
  out->assign(static_cast<std::size_t>(W) * H, 0.0f);
  if (med <= 0.0) return;
  const float sc = std::max(1e-3f, sigma_rel * static_cast<float>(med));
  const float ss2 = 2.0f * 2.0f;  // window radius 2, sigmaSpace=2
  for (int v = 0; v < H; ++v)
    for (int u = 0; u < W; ++u) {
      const std::size_t idx = static_cast<std::size_t>(v) * W + u;
      const float d0 = in[idx];
      if (!(d0 > 0.05f) || !std::isfinite(d0) || !maskAt(mask, mw, mh, u, v, mstep)) continue;
      double sw = 0.0, sv = 0.0;
      for (int dv = -2; dv <= 2; ++dv) {
        const int vv = v + dv;
        if (vv < 0 || vv >= H) continue;
        for (int du = -2; du <= 2; ++du) {
          const int uu = u + du;
          if (uu < 0 || uu >= W) continue;
          const float dn = in[static_cast<std::size_t>(vv) * W + uu];
          if (!(dn > 0.05f) || !std::isfinite(dn) || !maskAt(mask, mw, mh, uu, vv, mstep)) continue;
          const double diff = (static_cast<double>(dn) - d0) / sc;
          const double w = std::exp(-(du * du + dv * dv) / ss2 - diff * diff);
          sw += w; sv += w * dn;
        }
      }
      if (sw > 1e-9) (*out)[idx] = static_cast<float>(sv / sw);
      else (*out)[idx] = d0;
    }
}

// Multi-view depth + RGB consistency mask (dense_refine rules ported to VO
// units): support = relative depth error <=12% and mean |RGB diff| <=45;
// conflict = relative depth error >25%; occluded repr. ignored; keep when
// support>=2 and support>=conflict.  Masks are computed at half resolution
// (step=2).  If mean coverage of valid depth < coverage_min the whole stage is
// auto-disabled (EuRoC-style low-overlap guard) and marked in meta.
void computeMVMasks(const std::vector<FrameAlign>& fa, const std::string& tmpDir,
                    int W, int H, float coverage_min,
                    std::vector<std::vector<unsigned char>>* masks,
                    int* mask_w, int* mask_h, MVStats* st) {
  st->requested = true;
  const int sw = (W + 1) / 2, sh = (H + 1) / 2;
  *mask_w = sw; *mask_h = sh;
  masks->assign(fa.size(), {});
  const int gaps[6] = {-4, -2, -1, 1, 2, 4};
  std::vector<double> covs, sups, cons;
  double cov_sum = 0; int cov_n = 0;
  for (std::size_t i = 0; i < fa.size(); ++i) {
    if (!fa[i].used) continue;
    const Frame& fr = fa[i].frame;
    std::ifstream din(joinPath(tmpDir, "d_" + std::to_string(fr.frame) + ".f32"), std::ios::binary);
    std::vector<float> d(static_cast<std::size_t>(W) * H);
    if (!din || !din.read(reinterpret_cast<char*>(d.data()), static_cast<std::streamsize>(d.size() * sizeof(float)))) continue;
    cv::Mat img = cv::imread(fr.image_path, cv::IMREAD_COLOR);
    if (img.empty()) continue;
    if (img.cols != W || img.rows != H) cv::resize(img, img, cv::Size(W, H), 0, 0, cv::INTER_LINEAR);
    struct S { double wx, wy, wz; int u, v; };
    std::vector<S> samples;
    samples.reserve(static_cast<std::size_t>(sw) * sh);
    std::vector<int> sampleIndex(static_cast<std::size_t>(sw) * sh, -1);
    for (int v = 0; v < H; v += 2)
      for (int u = 0; u < W; u += 2) {
        const float z = d[static_cast<std::size_t>(v) * W + u];
        if (!(z > 0.05f) || !std::isfinite(z)) continue;
        double xr, yr;
        undistortRay(fr.K, fr.cx, fr.cy, fr.D, u, v, &xr, &yr);
        const double xc = xr * z, yc = yr * z;
        S s;
        s.wx = fr.R[0] * xc + fr.R[1] * yc + fr.R[2] * z + fr.t[0];
        s.wy = fr.R[3] * xc + fr.R[4] * yc + fr.R[5] * z + fr.t[1];
        s.wz = fr.R[6] * xc + fr.R[7] * yc + fr.R[8] * z + fr.t[2];
        s.u = u; s.v = v;
        sampleIndex[static_cast<std::size_t>(v / 2) * sw + u / 2] = static_cast<int>(samples.size());
        samples.push_back(s);
      }
    std::vector<unsigned char> support(samples.size(), 0), conflict(samples.size(), 0), visible(samples.size(), 0);
    for (int gap : gaps) {
      const int j = static_cast<int>(i) + gap;
      if (j < 0 || j >= static_cast<int>(fa.size()) || !fa[j].used) continue;
      const Frame& fj = fa[j].frame;
      std::ifstream djn(joinPath(tmpDir, "d_" + std::to_string(fj.frame) + ".f32"), std::ios::binary);
      std::vector<float> dj(static_cast<std::size_t>(W) * H);
      if (!djn || !djn.read(reinterpret_cast<char*>(dj.data()), static_cast<std::streamsize>(dj.size() * sizeof(float)))) continue;
      cv::Mat imgj = cv::imread(fj.image_path, cv::IMREAD_COLOR);
      if (imgj.empty()) continue;
      if (imgj.cols != W || imgj.rows != H) cv::resize(imgj, imgj, cv::Size(W, H), 0, 0, cv::INTER_LINEAR);
      for (std::size_t q = 0; q < samples.size(); ++q) {
        const S& s = samples[q];
        double uj, vj, zj;
        if (!projectWorld(fj, s.wx, s.wy, s.wz, &uj, &vj, &zj)) continue;
        const int ui = static_cast<int>(std::lround(uj)), vi = static_cast<int>(std::lround(vj));
        if (ui < 0 || ui >= W || vi < 0 || vi >= H || zj > 40.0) continue;
        const float dnj = dj[static_cast<std::size_t>(vi) * W + ui];
        if (!(dnj > 0.05f) || !std::isfinite(dnj)) continue;
        // relative occlusion guard; VO scale is arbitrary so avoid metre constants
        if (zj > static_cast<double>(dnj) * 1.15 + 0.05) continue;
        ++visible[q];
        const double rel = std::abs(zj - dnj) / std::max<double>(zj, 0.05);
        if (rel > 0.25) { ++conflict[q]; continue; }
        const cv::Vec3b a = img.at<cv::Vec3b>(s.v, s.u), b = imgj.at<cv::Vec3b>(vi, ui);
        const double photo = (std::abs(int(a[0]) - int(b[0])) + std::abs(int(a[1]) - int(b[1])) + std::abs(int(a[2]) - int(b[2]))) / 3.0;
        if (rel <= 0.12 && photo <= 45.0) ++support[q];
      }
    }
    std::vector<unsigned char> m(static_cast<std::size_t>(sw) * sh, 0);
    int valid = 0, kept = 0, sup_sum = 0, con_sum = 0;
    for (std::size_t q = 0; q < samples.size(); ++q) {
      const bool keep = support[q] >= 2 && support[q] >= conflict[q];
      m[static_cast<std::size_t>(samples[q].v / 2) * sw + samples[q].u / 2] = keep ? 1 : 0;
      ++valid; if (keep) ++kept;
      sup_sum += support[q]; con_sum += conflict[q];
    }
    (*masks)[i] = std::move(m);
    ++st->masks;
    const double cov = valid ? double(kept) / valid : 0.0;
    cov_sum += cov; ++cov_n;
    covs.push_back(cov);
    if (valid) { sups.push_back(double(sup_sum) / valid); cons.push_back(double(con_sum) / valid); }
  }
  st->frames_valid = cov_n;
  if (cov_n == 0) { st->fallback = true; st->used = false; st->reason = "no valid aligned depths / masks"; return; }
  st->coverage_mean = cov_sum / cov_n;
  st->coverage_min = *std::min_element(covs.begin(), covs.end());
  st->coverage_max = *std::max_element(covs.begin(), covs.end());
  if (!sups.empty()) {
    st->support_mean = std::accumulate(sups.begin(), sups.end(), 0.0) / sups.size();
    st->conflict_mean = std::accumulate(cons.begin(), cons.end(), 0.0) / cons.size();
  }
  if (cov_n < 3) { st->fallback = true; st->used = false; st->reason = "fewer than 3 frames with MV masks"; return; }
  if (st->coverage_mean < coverage_min) {
    st->fallback = true; st->used = false;
    st->reason = "mean coverage " + std::to_string(st->coverage_mean) + " < " + std::to_string(coverage_min) + "; MV auto-disabled";
    for (auto& m : *masks) m.clear();
    return;
  }
  st->used = true;
  st->reason = "multi-view depth+photo consistency enabled";
}

bool collectPlanePoints(const std::vector<FrameAlign>& fa, const std::string& tmpDir,
                        const std::vector<std::vector<unsigned char>>& masks,
                        int mw, int mh, bool masks_used, int W, int H,
                        std::vector<std::array<double, 3>>* pts, std::vector<float>* zs) {
  pts->clear(); zs->clear();
  for (std::size_t i = 0; i < fa.size(); i += 2) {
    if (!fa[i].used) continue;
    const Frame& fr = fa[i].frame;
    std::ifstream din(joinPath(tmpDir, "d_" + std::to_string(fr.frame) + ".f32"), std::ios::binary);
    std::vector<float> d(static_cast<std::size_t>(W) * H);
    if (!din || !din.read(reinterpret_cast<char*>(d.data()), static_cast<std::streamsize>(d.size() * sizeof(float)))) continue;
    const std::vector<unsigned char>* mp = masks_used && i < masks.size() && !masks[i].empty() ? &masks[i] : nullptr;
    for (int v = 0; v < H; v += 4)
      for (int u = 0; u < W; u += 4) {
        const float z = d[static_cast<std::size_t>(v) * W + u];
        if (!(z > 0.05f) || !std::isfinite(z) || !maskAt(mp, mw, mh, u, v, 2)) continue;
        double xr, yr;
        undistortRay(fr.K, fr.cx, fr.cy, fr.D, u, v, &xr, &yr);
        const double xc = xr * z, yc = yr * z;
        pts->push_back({fr.R[0] * xc + fr.R[1] * yc + fr.R[2] * z + fr.t[0],
                        fr.R[3] * xc + fr.R[4] * yc + fr.R[5] * z + fr.t[1],
                        fr.R[6] * xc + fr.R[7] * yc + fr.R[8] * z + fr.t[2]});
        zs->push_back(z);
      }
  }
  return pts->size() >= 100;
}

void ransacPlanes(std::vector<std::array<double, 3>> pts, int max_planes, double thr,
                  std::mt19937& rng, std::vector<Plane>* out) {
  out->clear();
  if (pts.size() > 30000) {
    std::shuffle(pts.begin(), pts.end(), rng);
    pts.resize(30000);
  }
  std::vector<unsigned char> alive(pts.size(), 1);
  for (int pi = 0; pi < max_planes; ++pi) {
    int alive_n = 0; for (unsigned char a : alive) alive_n += a ? 1 : 0;
    if (alive_n < 200) break;
    double best = -1; cv::Vec3d bn(0, 0, 1); double bd = 0;
    const int iters = 500;
    for (int it = 0; it < iters; ++it) {
      int ia[3]; int got = 0;
      for (int tries = 0; tries < 40 && got < 3; ++tries) {
        std::size_t k = rng() % pts.size();
        if (!alive[k]) continue;
        bool dup = false; for (int q = 0; q < got; ++q) if (ia[q] == static_cast<int>(k)) dup = true;
        if (!dup) ia[got++] = static_cast<int>(k);
      }
      if (got < 3) break;
      cv::Vec3d a(pts[ia[0]][0], pts[ia[0]][1], pts[ia[0]][2]);
      cv::Vec3d b(pts[ia[1]][0], pts[ia[1]][1], pts[ia[1]][2]);
      cv::Vec3d c(pts[ia[2]][0], pts[ia[2]][1], pts[ia[2]][2]);
      cv::Vec3d n = (b - a).cross(c - a);
      const double ln = cv::norm(n);
      if (ln < 1e-7) continue;
      n /= ln; const double d = -n.dot(a);
      int cnt = 0;
      for (std::size_t q = 0; q < pts.size(); ++q) {
        if (!alive[q]) continue;
        const cv::Vec3d p(pts[q][0], pts[q][1], pts[q][2]);
        if (std::abs(n.dot(p) + d) <= thr) ++cnt;
      }
      if (cnt > best) { best = cnt; bn = n; bd = d; }
    }
    if (best < std::max<double>(200, 0.01 * pts.size())) break;
    // refine with covariance eigen (smallest eigenvector = normal)
    cv::Vec3d mean(0, 0, 0); int cnt = 0;
    for (std::size_t q = 0; q < pts.size(); ++q) {
      if (!alive[q]) continue;
      const cv::Vec3d p(pts[q][0], pts[q][1], pts[q][2]);
      if (std::abs(bn.dot(p) + bd) <= thr) { mean += p; ++cnt; }
    }
    if (cnt < 50) break;
    mean *= (1.0 / cnt);
    cv::Mat cov = cv::Mat::zeros(3, 3, CV_64F);
    for (std::size_t q = 0; q < pts.size(); ++q) {
      if (!alive[q]) continue;
      const cv::Vec3d p(pts[q][0], pts[q][1], pts[q][2]);
      if (std::abs(bn.dot(p) + bd) > thr) continue;
      const cv::Vec3d e = p - mean;
      for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) cov.at<double>(r, c) += e[r] * e[c];
    }
    cv::Mat evals, evecs;
    if (!cv::eigen(cov, evals, evecs)) break;
    cv::Vec3d n(evecs.at<double>(2, 0), evecs.at<double>(2, 1), evecs.at<double>(2, 2));
    const double ln = cv::norm(n);
    if (ln < 1e-9) break;
    n /= ln;
    const double d = -n.dot(mean);
    cnt = 0;
    for (std::size_t q = 0; q < pts.size(); ++q) {
      if (!alive[q]) continue;
      const cv::Vec3d p(pts[q][0], pts[q][1], pts[q][2]);
      if (std::abs(n.dot(p) + d) <= thr) ++cnt;
    }
    if (cnt < std::max<double>(200, 0.01 * pts.size())) break;
    Plane pl; pl.n[0] = n[0]; pl.n[1] = n[1]; pl.n[2] = n[2]; pl.d = d; pl.inliers = cnt;
    out->push_back(pl);
    for (std::size_t q = 0; q < pts.size(); ++q) {
      if (!alive[q]) continue;
      const cv::Vec3d p(pts[q][0], pts[q][1], pts[q][2]);
      if (std::abs(n.dot(p) + d) <= thr) alive[q] = 0;
    }
  }
}

// Snap a pixel's world point along its camera ray onto the nearest RANSAC plane
// when the point is within thr and the ray displacement is <= max_disp.
bool snapDepthToPlanes(const Frame& fr, std::vector<float>* depth, int W, int H,
                       const std::vector<unsigned char>* mask, int mw, int mh,
                       const std::vector<Plane>& planes, double thr, double max_disp,
                       long long* snapped) {
  if (planes.empty()) return false;
  bool any = false;
  for (int v = 0; v < H; ++v)
    for (int u = 0; u < W; ++u) {
      const std::size_t idx = static_cast<std::size_t>(v) * W + u;
      const float d0 = (*depth)[idx];
      if (!(d0 > 0.05f) || !std::isfinite(d0) || !maskAt(mask, mw, mh, u, v, 2)) continue;
      double xr, yr;
      undistortRay(fr.K, fr.cx, fr.cy, fr.D, u, v, &xr, &yr);
      const cv::Vec3d dir(fr.R[0] * xr + fr.R[1] * yr + fr.R[2],
                          fr.R[3] * xr + fr.R[4] * yr + fr.R[5],
                          fr.R[6] * xr + fr.R[7] * yr + fr.R[8]);
      const cv::Vec3d C(fr.t[0], fr.t[1], fr.t[2]);
      const cv::Vec3d P = C + dir * d0;
      double bestDist = 1e30, bestLam = 0;
      for (const auto& pl : planes) {
        const cv::Vec3d n(pl.n[0], pl.n[1], pl.n[2]);
        const double dist = std::abs(n.dot(P) + pl.d);
        if (dist > thr || dist >= bestDist) continue;
        const double den = n.dot(dir);
        if (std::abs(den) < 1e-9) continue;
        const double lam = -(n.dot(C) + pl.d) / den;
        if (!(lam > 0.05) || lam > 40.0) continue;
        if (std::abs(lam - d0) * cv::norm(dir) > max_disp) continue;
        bestDist = dist; bestLam = lam;
      }
      if (bestLam > 0.0) { (*depth)[idx] = static_cast<float>(bestLam); ++(*snapped); any = true; }
    }
  return any;
}

void recomputeMeshManifold(Mesh* m, MeshStats* ms);

// Connected-component floater pruning.  Drops components whose triangle count
// is below min_tris; if that would remove every component, keeps the largest.
void pruneSmallComponents(Mesh* m, MeshStats* ms, int min_tris, PruneStats* ps) {
  ps->enabled = true; ps->min_tris = min_tris;
  ps->comps_before = 0; ps->comps_after = 0; ps->removed_comps = 0;
  ps->v_before = static_cast<int>(m->px.size()); ps->t_before = static_cast<int>(m->indices.size() / 3);
  ps->v_after = ps->v_before; ps->t_after = ps->t_before;
  const int V = static_cast<int>(m->px.size());
  if (V == 0 || m->indices.size() < 3) return;
  std::vector<std::vector<int>> adj(V);
  for (std::size_t t = 0; t + 2 < m->indices.size(); t += 3) {
    int a = static_cast<int>(m->indices[t]), b = static_cast<int>(m->indices[t + 1]), c = static_cast<int>(m->indices[t + 2]);
    adj[a].push_back(b); adj[b].push_back(a); adj[b].push_back(c); adj[c].push_back(b); adj[c].push_back(a); adj[a].push_back(c);
  }
  std::vector<int> comp(V, -1);
  std::vector<int> compTris;
  for (int s = 0; s < V; ++s) {
    if (comp[s] >= 0) continue;
    const int cid = static_cast<int>(compTris.size());
    compTris.push_back(0);
    std::vector<int> stack = {s}; comp[s] = cid;
    while (!stack.empty()) {
      int x = stack.back(); stack.pop_back();
      for (int y : adj[x]) if (comp[y] < 0) { comp[y] = cid; stack.push_back(y); }
    }
    ++ps->comps_before;
  }
  for (std::size_t t = 0; t + 2 < m->indices.size(); t += 3) {
    const int cid = comp[static_cast<int>(m->indices[t])];
    if (cid >= 0) ++compTris[cid];
  }
  std::vector<unsigned char> keep(compTris.size(), 0);
  int maxTri = -1, maxCid = -1, kept = 0;
  for (std::size_t c = 0; c < compTris.size(); ++c) {
    if (compTris[c] >= min_tris) { keep[c] = 1; ++kept; }
    if (compTris[c] > maxTri) { maxTri = compTris[c]; maxCid = static_cast<int>(c); }
  }
  if (kept == 0 && maxCid >= 0) { keep[maxCid] = 1; ps->kept_largest_fallback = true; }
  std::vector<int> remap(V, -1); int nv = 0;
  for (int v = 0; v < V; ++v) if (comp[v] >= 0 && keep[comp[v]]) remap[v] = nv++;
  Mesh o;
  o.px.reserve(nv); o.py.reserve(nv); o.pz.reserve(nv);
  o.nx.reserve(nv); o.ny.reserve(nv); o.nz.reserve(nv);
  o.cr.reserve(nv); o.cg.reserve(nv); o.cb.reserve(nv);
  for (int v = 0; v < V; ++v) if (remap[v] >= 0) {
    o.px.push_back(m->px[v]); o.py.push_back(m->py[v]); o.pz.push_back(m->pz[v]);
    o.nx.push_back(m->nx[v]); o.ny.push_back(m->ny[v]); o.nz.push_back(m->nz[v]);
    o.cr.push_back(m->cr[v]); o.cg.push_back(m->cg[v]); o.cb.push_back(m->cb[v]);
  }
  for (std::size_t t = 0; t + 2 < m->indices.size(); t += 3) {
    int a = static_cast<int>(m->indices[t]), b = static_cast<int>(m->indices[t + 1]), c = static_cast<int>(m->indices[t + 2]);
    if (remap[a] < 0 || remap[b] < 0 || remap[c] < 0) continue;
    o.indices.push_back(static_cast<std::uint32_t>(remap[a]));
    o.indices.push_back(static_cast<std::uint32_t>(remap[b]));
    o.indices.push_back(static_cast<std::uint32_t>(remap[c]));
  }
  *m = std::move(o);
  ps->v_after = static_cast<int>(m->px.size()); ps->t_after = static_cast<int>(m->indices.size() / 3);
  ps->comps_after = 0;
  for (std::size_t c = 0; c < keep.size(); ++c) if (keep[c]) ++ps->comps_after;
  ps->removed_comps = ps->comps_before - ps->comps_after;
  ms->vertices = m->px.size(); ms->triangles = m->indices.size() / 3;
  if (!m->px.empty()) {
    ms->bounds_min[0] = ms->bounds_min[1] = ms->bounds_min[2] = 1e30;
    ms->bounds_max[0] = ms->bounds_max[1] = ms->bounds_max[2] = -1e30;
    for (std::size_t i = 0; i < m->px.size(); ++i) {
      ms->bounds_min[0] = std::min(ms->bounds_min[0], double(m->px[i])); ms->bounds_max[0] = std::max(ms->bounds_max[0], double(m->px[i]));
      ms->bounds_min[1] = std::min(ms->bounds_min[1], double(m->py[i])); ms->bounds_max[1] = std::max(ms->bounds_max[1], double(m->py[i]));
      ms->bounds_min[2] = std::min(ms->bounds_min[2], double(m->pz[i])); ms->bounds_max[2] = std::max(ms->bounds_max[2], double(m->pz[i]));
    }
  }
  recomputeMeshManifold(m, ms);
}

void recomputeMeshManifold(Mesh* m, MeshStats* ms) {
  std::map<std::pair<int, int>, int> edges;
  for (std::size_t t = 0; t + 2 < m->indices.size(); t += 3) {
    int v[3] = {static_cast<int>(m->indices[t]), static_cast<int>(m->indices[t + 1]), static_cast<int>(m->indices[t + 2])};
    for (int e = 0; e < 3; ++e) {
      int a = v[e], b = v[(e + 1) % 3];
      if (a > b) std::swap(a, b);
      ++edges[{a, b}];
    }
  }
  ms->boundary_edges = 0; ms->nonmanifold_edges = 0;
  for (const auto& kv : edges) {
    if (kv.second == 1) ++ms->boundary_edges;
    else if (kv.second > 2) ++ms->nonmanifold_edges;
  }
}

}  // namespace

const char* versionString() { return "xunjing-dense-ondevice 0.4.0-v27 (RGB + optional DA V2 518 / MiDaS 256 + optional ONNX Runtime 1.19.2 NNAPI/ORT CPU depth backend, CPU default + ORB fallback + MV consistency + bilateral + RANSAC plane snap + floater prune; TSDF/MC)"; }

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
  auto syncBackend = [&]() {
    R.requested_backend = options.infer_backend;
    R.requested_backend_name = midas.requestedName();
    R.actual_backend = midas.actualBackend();
    R.backend_fallback = midas.backendFallback();
    R.backend_note = midas.backendNote();
    R.depth_input = midas.inputSize();
  };
  DepthKind depth_kind = depthKindFromPath(model_path);
  std::string loaded_model_path = model_path;
  bool model_fallback_used = false;
  if (!midas.load(model_path, depth_kind, options.infer_backend, &err)) {
    // Old-model fallback is explicit: only when an optional DA V2 was requested
    // but failed, try the legacy MiDaS sibling.  Never silently upgrade MiDaS.
    bool fell = false;
    if (depth_kind == DepthKind::DAV2) {
      const std::size_t slash = model_path.find_last_of("/\\");
      const std::string dir = slash == std::string::npos ? std::string(".") : model_path.substr(0, slash);
      const std::string alt = joinPath(dir, "midas_v21_small.onnx");
      if (fileExists(alt) && midas.load(alt, DepthKind::MIDAS, options.infer_backend, &err)) {
        loaded_model_path = alt; depth_kind = DepthKind::MIDAS; model_fallback_used = true; fell = true;
      }
    }
    if (!fell) { syncBackend(); R.depth_model_name = depth_kind == DepthKind::DAV2 ? "Depth Anything V2 Small static518" : "MiDaS v2.1 small 256"; return fail(err); }
  }
  const std::string depth_model_name = depth_kind == DepthKind::DAV2 ? "Depth Anything V2 Small static518" : "MiDaS v2.1 small 256";
  R.depth_model_name = depth_model_name;
  syncBackend();
  denseLog("DENSE_BACKEND stage=model_ready requested=%s actual=%s fallback=%d model=%s input=%d",
           midas.requestedName().c_str(), midas.actualBackend().c_str(), midas.backendFallback() ? 1 : 0,
           depth_model_name.c_str(), midas.inputSize());
  const std::string depth_model_file = loaded_model_path.substr(loaded_model_path.find_last_of("/\\") == std::string::npos ? 0 : loaded_model_path.find_last_of("/\\") + 1);
  bool input_has_chroma = false, color_checked = false;

  // ---------------- pass 1: MiDaS + alignment + ROI samples + aligned depth temp ----------------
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
    if (!color_checked) {
      color_checked = true;
      for (int v = 0; v < img.rows; v += 8)
        for (int u = 0; u < img.cols; u += 8) {
          const cv::Vec3b p = img.at<cv::Vec3b>(v, u);
          if (p[0] != p[1] || p[1] != p[2]) { input_has_chroma = true; break; }
        }
    }
    std::vector<float> zrel;
    double inferMs = 0;
    if (!midas.infer(img, bundle.width, bundle.height, &zrel, &inferMs, &err)) { syncBackend(); return fail(err); }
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
    }
    fa.push_back(std::move(f));
  }
  const double depthMs = depthMsSum, alignMs = alignMsSum;
  syncBackend();
  denseLog("DENSE_BACKEND stage=depth_done requested=%s actual=%s fallback=%d depth_ms=%d",
           midas.requestedName().c_str(), midas.actualBackend().c_str(), midas.backendFallback() ? 1 : 0,
           toIntMs(depthMs));
  int usedFrames = 0;
  for (const auto& f : fa) if (f.used) ++usedFrames;
  R.used_frames = usedFrames;
  R.depth_ms = toIntMs(depthMs);
  R.align_ms = toIntMs(alignMs);
  if (usedFrames < 3) return fail("too few keyframes with valid depth alignment (" + std::to_string(usedFrames) + "/" + std::to_string(R.keyframes) + ")");

  // ---------------- v24 multi-view consistency (before ROI & TSDF) ----------------
  MVStats mv;
  std::vector<std::vector<unsigned char>> mvMasks;
  int maskW = 0, maskH = 0;
  const auto tmv0 = Clock::now();
  if (options.mv) computeMVMasks(fa, tmpDir, bundle.width, bundle.height, options.mv_coverage_min, &mvMasks, &maskW, &maskH, &mv);
  const double mvMs = msSince(tmv0);
  std::fprintf(stderr, "[dense] mv requested=%d used=%d fallback=%d coverage=%.3f support=%.2f conflict=%.2f masks=%d\n",
               mv.requested ? 1 : 0, mv.used ? 1 : 0, mv.fallback ? 1 : 0, mv.coverage_mean, mv.support_mean, mv.conflict_mean, mv.masks);

  // ---------------- ROI samples: masked (+ optional bilateral) depth, every 4 px ----------------
  std::vector<float> sampleZ;
  for (std::size_t idx = 0; idx < fa.size(); ++idx) {
    if (!fa[idx].used) continue;
    const Frame& fr = fa[idx].frame;
    std::ifstream din(joinPath(tmpDir, "d_" + std::to_string(fr.frame) + ".f32"), std::ios::binary);
    std::vector<float> raw(static_cast<std::size_t>(bundle.width) * bundle.height);
    if (!din || !din.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size() * sizeof(float)))) continue;
    const std::vector<unsigned char>* mp = mv.used && idx < mvMasks.size() && !mvMasks[idx].empty() ? &mvMasks[idx] : nullptr;
    std::vector<float> filt;
    if (options.bilateral) bilateralDepth(raw, bundle.width, bundle.height, mp, maskW, maskH, 2, 0.08f, nullptr, &filt);
    else {
      filt = raw;
      if (mp) for (int v = 0; v < bundle.height; ++v) for (int u = 0; u < bundle.width; ++u)
        if (!maskAt(mp, maskW, maskH, u, v, 2)) filt[static_cast<std::size_t>(v) * bundle.width + u] = 0.0f;
    }
    for (int v = 0; v < bundle.height; v += 4)
      for (int u = 0; u < bundle.width; u += 4) {
        const float z = filt[static_cast<std::size_t>(v) * bundle.width + u];
        if (!(z > 0.05f) || !std::isfinite(z)) continue;
        double xr, yr;
        undistortRay(fr.K, fr.cx, fr.cy, fr.D, u, v, &xr, &yr);
        const double xc = xr * z, yc = yr * z;
        xs.push_back(static_cast<float>(fr.R[0] * xc + fr.R[1] * yc + fr.R[2] * z + fr.t[0]));
        ys.push_back(static_cast<float>(fr.R[3] * xc + fr.R[4] * yc + fr.R[5] * z + fr.t[1]));
        zs.push_back(static_cast<float>(fr.R[6] * xc + fr.R[7] * yc + fr.R[8] * z + fr.t[2]));
        sampleZ.push_back(z);
      }
  }
  if (xs.size() < 100) return fail("too few valid aligned depth samples for ROI (" + std::to_string(xs.size()) + ")");
  double medianDepth = 0.0;
  if (!sampleZ.empty()) {
    std::nth_element(sampleZ.begin(), sampleZ.begin() + sampleZ.size() / 2, sampleZ.end());
    medianDepth = sampleZ[sampleZ.size() / 2];
  }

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

  // ---------------- v24 RANSAC planes (on masked aligned world points) ----------------
  PlaneStats pl;
  pl.requested = options.planes;
  std::vector<Plane> planes;
  const auto tpl0 = Clock::now();
  if (options.planes && medianDepth > 0.0) {
    pl.med_depth = medianDepth;
    pl.thr = std::max(1e-4, options.plane_thr_rel * medianDepth);
    pl.max_disp = std::max(1e-4, options.plane_disp_rel * medianDepth);
    std::vector<std::array<double, 3>> planePts;
    std::vector<float> planeZ;
    if (collectPlanePoints(fa, tmpDir, mvMasks, maskW, maskH, mv.used, bundle.width, bundle.height, &planePts, &planeZ)) {
      pl.points = static_cast<long long>(planePts.size());
      std::mt19937 prng(20261229u);
      ransacPlanes(planePts, std::max(0, std::min(8, options.max_planes)), pl.thr, prng, &planes);
      pl.found = static_cast<int>(planes.size());
      for (const auto& q : planes)
        std::fprintf(stderr, "[dense] plane n=(%.3f,%.3f,%.3f) d=%.3f inliers=%d\n", q.n[0], q.n[1], q.n[2], q.d, q.inliers);
    }
  }
  const double planeMs = msSince(tpl0);
  std::fprintf(stderr, "[dense] rgb=%d model=%s input=%d planes=%d (thr=%.4f) med_depth=%.3f\n",
               input_has_chroma ? 1 : 0, depth_model_name.c_str(), midas.inputSize(), pl.found, pl.thr, medianDepth);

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
  long long validPixelsRefined = 0;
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
    // v24: apply MV mask + bilateral + plane ray-snap, then fuse the refined depth.
    const std::vector<unsigned char>* mp = mv.used && idx < mvMasks.size() && !mvMasks[idx].empty() ? &mvMasks[idx] : nullptr;
    std::vector<float> workDepth;
    if (options.bilateral) {
      bilateralDepth(depth, bundle.width, bundle.height, mp, maskW, maskH, 2, 0.08f, nullptr, &workDepth);
    } else {
      workDepth = depth;
      if (mp) for (int v = 0; v < bundle.height; ++v) for (int u = 0; u < bundle.width; ++u)
        if (!maskAt(mp, maskW, maskH, u, v, 2)) workDepth[static_cast<std::size_t>(v) * bundle.width + u] = 0.0f;
    }
    if (options.planes && !planes.empty()) {
      long long snappedHere = 0;
      snapDepthToPlanes(fr, &workDepth, bundle.width, bundle.height, nullptr, 0, 0, planes, pl.thr, pl.max_disp, &snappedHere);
      pl.snapped_pixels += snappedHere;
    }
    for (float z : workDepth) if (z > 0.05f && std::isfinite(z)) ++validPixelsRefined;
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
          const float d = workDepth[static_cast<std::size_t>(vi) * bundle.width + ui];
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
  fs.depth_pixels_valid = validPixelsRefined > 0 ? validPixelsRefined : validPixels;
  fs.depth_pixels_total = totalPixels;
  if (fs.observed_voxels == 0) return fail("TSDF observed 0 voxels (check alignment/ROI/depth)");

  // ---------------- Marching Cubes ----------------
  writeProgress(out_dir, "stage=mc");
  Mesh mesh;
  MeshStats ms;
  extractSurface(minWeight, V, &mesh, &ms);
  R.mc_ms = toIntMs(ms.mc_ms);
  if (mesh.px.empty() || mesh.indices.size() < 3) return fail("Marching Cubes produced an empty mesh");
  PruneStats ps;
  const auto tpr0 = Clock::now();
  if (options.prune && options.prune_min_tris > 0) pruneSmallComponents(&mesh, &ms, options.prune_min_tris, &ps);
  const double pruneMs = msSince(tpr0);
  std::fprintf(stderr, "[dense] prune enabled=%d comps %d->%d removed=%d verts %d->%d tris %d->%d\n",
               ps.enabled ? 1 : 0, ps.comps_before, ps.comps_after, ps.removed_comps, ps.v_before, ps.v_after, ps.t_before, ps.t_after);
  if (mesh.px.empty() || mesh.indices.size() < 3) return fail("mesh empty after floater pruning");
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
  auto backendDesc = [&]() -> std::string {
    const std::string a = midas.actualBackend();
    if (a == "nnapi") return "ONNX Runtime 1.19.2 NNAPI EP";
    if (a == "ort_cpu") return "ONNX Runtime 1.19.2 CPU";
    if (a == "ort_cpu_fallback") return "ONNX Runtime 1.19.2 CPU (fallback from NNAPI)";
    if (a == "opencv_cpu_fallback") return "OpenCV DNN CPU (fallback from ORT/NNAPI)";
    return "OpenCV DNN CPU";
  };
  const std::string name = !options.name.empty() ? options.name : "本机稠密重建 · EuRoC MH01 (on-device)";
  const int totalMs = toIntMs(msSince(tAll));
  R.total_ms = totalMs;
  std::ostringstream m;
  m << "{\n";
  m << "  \"schema\": \"xunjing.dense_recon.meta.v1\",\n  \"schema_version\": \"1.0\",\n";
  m << "  \"id\": " << jstr(id) << ",\n  \"asset_id\": " << jstr(id) << ",\n  \"name\": " << jstr(name) << ",\n";
  m << "  \"source\": \"on-device v24 (Android native libdense_ondevice.so): v4.0 real keyframe bundle + RGB-aware depth model + per-frame VO RANSAC alignment + v24 MV/bilateral/plane/prune + TSDF + table-free Marching Cubes\",\n";
  m << "  \"depth_source\": " << jstr("on-device " + depth_model_name + " ONNX (" + backendDesc() + ", input " + std::to_string(midas.inputSize()) + ") -> per-frame RANSAC linear/scale alignment to VO map points") << ",\n";
  m << "  \"inference_backend\": {\"requested\": " << jstr(midas.requestedName()) << ", \"actual\": " << jstr(midas.actualBackend())
     << ", \"fallback\": " << (midas.backendFallback() ? "true" : "false") << ", \"requested_code\": " << options.infer_backend
     << ", \"ort_version\": \"1.19.2\", \"note\": " << jstr(midas.backendNote()) << "},\n";
  m << "  \"license_note\": \"Research prototype; EuRoC data per its license; MiDaS v2.1 small model MIT; model not bundled in this output directory\",\n";
  m << "  \"note\": \"computed on-device (native C++17 JNI); VO relative units; RGB images are read with IMREAD_COLOR and vertex RGB comes from the source images (grayscale inputs give R=G=B); monocular depth is not GT; TSDF+MC fragments/holes expected\",\n";
  m << "  \"method\": " << jstr("on-device C++17: " + depth_model_name + " (input " + std::to_string(midas.inputSize()) + ") -> per-frame RANSAC linear (scale fallback) depth alignment to VO map points -> v24 MV consistency (auto fallback if coverage low) -> bilateral + RANSAC-plane ray snap -> TSDF volumetric fusion (truncation 4 voxels, weight cap 64) -> table-free Marching Cubes -> connected-component floater pruning") << ",\n";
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
  m << "  \"colour\": {\"type\": \"RGB uint8 per vertex\", \"rgb_input\": true, \"input_has_chroma\": " << (input_has_chroma ? "true" : "false") << ", \"note\": \"imread COLOR; vertex RGB is averaged from source RGB per TSDF voxel. Grayscale inputs (EuRoC) yield R=G=B; colour inputs (e.g. Isaac P0/live) keep real colour.\"},\n";
  m << "  \"mesh_file\": \"dense_mesh.ply\", \"points_file\": \"dense_points.ply\", \"xmesh_file\": \"dense.xmesh\",\n";
  m << "  \"xmesh\": {\"magic\": \"XMSH\", \"version\": 1, \"header_bytes\": 64, \"vertex_count\": " << xl.vertex_count << ", \"triangle_count\": " << xl.triangle_count
     << ", \"pos_offset\": " << xl.pos_offset << ", \"normal_offset\": " << xl.normal_offset << ", \"color_offset\": " << xl.color_offset
     << ", \"index_offset\": " << xl.index_offset << ", \"flags\": " << xl.flags << ", \"total_bytes\": " << xl.total_bytes
     << ", \"normals\": \"int8 xyz, decode /127.0\", \"colors\": \"RGBA8\", \"indices\": \"uint32, 0-based\"},\n";
  m << "  \"tsdf_stats\": {\"total_voxels\": " << totalVox << ", \"observed_voxels\": " << fs.observed_voxels << ", \"observed_fraction\": "
     << jnum(double(fs.observed_voxels) / double(totalVox)) << ", \"tsdf_min\": " << jnum(fs.tsdf_min) << ", \"tsdf_max\": " << jnum(fs.tsdf_max)
     << ", \"depth_pixels_valid_fraction\": " << jnum(double(validPixels) / std::max<long long>(1, totalPixels)) << ", \"total_sdf_update_tests\": " << fs.total_updates << "},\n";
  m << "  \"manifold\": {\"boundary_edges\": " << ms.boundary_edges << ", \"nonmanifold_edges\": " << ms.nonmanifold_edges << "},\n";
  m << "  \"timings_ms\": {\"depth_inference\": " << toIntMs(depthMs) << ", \"depth_alignment\": " << toIntMs(alignMs) << ", \"mv_consistency\": " << toIntMs(mvMs) << ", \"plane_ransac\": " << toIntMs(planeMs) << ", \"prune\": " << toIntMs(pruneMs) << ", \"tsdf_fusion\": " << toIntMs(fusionMsSum)
     << ", \"tsdf_mean_frame\": " << jnum(fusionMsSum / std::max(1, usedFrames)) << ", \"marching_cubes\": " << jnum(ms.mc_ms) << ", \"export\": " << exportMs
     << ", \"total\": " << totalMs << "},\n";
  m << "  \"memory_estimate_mb\": {\"volume_arrays\": " << jnum(double(totalVox) * 20.0 / (1024.0 * 1024.0))
     << ", \"note\": \"tsdf 4B + weight 4B + color sums 12B per voxel; excludes DNN net, image/depth buffers, mesh; peak host RSS measured separately\"},\n";
  m << "  \"depth_alignment\": {\"report_file\": \"depth_alignment.json\", \"global_model\": \"per_frame_linear_or_scale_ransac\", \"summary\": {\"valid_frames\": " << as.valid
     << ", \"mean_inlier_ratio\": " << jnum(as.mean_inlier) << ", \"median_inlier_ratio\": " << jnum(as.median_inlier)
     << ", \"median_of_median_rel_error\": " << jnum(as.median_err) << ", \"max_median_rel_error\": " << jnum(as.max_median_err)
     << ", \"linear_frames\": " << as.linear_frames << ", \"scale_frames\": " << as.scale_frames << ", \"invalid_frames\": " << as.invalid_frames << "}},\n";
  m << "  \"depth_model\": {\"name\": " << jstr(depth_model_name) << ", \"kind\": " << jstr(depth_kind == DepthKind::DAV2 ? "dav2_static518" : "midas_v21_small")
     << ", \"onnx_file\": " << jstr(depth_model_file) << ", \"input_size\": " << midas.inputSize()
     << ", \"preprocess\": \"BGR->RGB, resize INTER_CUBIC NxN, /255, ImageNet mean [0.485,0.456,0.406] std [0.229,0.224,0.225], NCHW float32\", \"output\": \"raw relative inverse depth NxN -> upsample INTER_LINEAR to frame -> z_rel=1/max(disp,1e-3); higher=farther; arbitrary per-frame scale\", \"runtime\": \"OpenCV 4.10 DNN CPU, 1 thread, one frame at a time\", \"model_fallback_used\": " << (model_fallback_used ? "true" : "false") << ", \"requested_model_path\": " << jstr(model_path) << ", \"loaded_model_path\": " << jstr(loaded_model_path) << "},\n";
  m << "  \"v24\": {\"rgb_input\": true, \"input_has_chroma\": " << (input_has_chroma ? "true" : "false")
     << ", \"legacy_midas256_available\": true, \"higher_midas_input_384_512\": \"tested host 2026-12-29: MiDaS v2.1 small ONNX is fixed 256; --input 384/512 fail reshape (computeShapeByReshapeMask). DA V2 static518 is the higher-res/stronger path.\"},\n";
  m << "  \"mv_consistency\": {\"requested\": " << (mv.requested ? "true" : "false") << ", \"used\": " << (mv.used ? "true" : "false")
     << ", \"fallback\": " << (mv.fallback ? "true" : "false") << ", \"auto_fallback\": " << (mv.fallback ? "true" : "false")
     << ", \"coverage_min_threshold\": " << jnum(options.mv_coverage_min) << ", \"coverage_mean\": " << jnum(mv.coverage_mean)
     << ", \"coverage_min\": " << jnum(mv.coverage_min) << ", \"coverage_max\": " << jnum(mv.coverage_max)
     << ", \"support_mean\": " << jnum(mv.support_mean) << ", \"conflict_mean\": " << jnum(mv.conflict_mean)
     << ", \"masks\": " << mv.masks << ", \"frames_valid\": " << mv.frames_valid << ", \"mask_subsample\": 2, \"mask_grid\": [" << maskW << "," << maskH << "]"
     << ", \"gaps\": [-4,-2,-1,1,2,4], \"rules\": \"depth rel<=0.12 & mean|RGB diff|<=45 -> support; rel>0.25 -> conflict; occluded (rel>1.15+0.05) ignored; keep support>=2 && support>=conflict; MEAN coverage below threshold auto-disables MV\""
     << ", \"reason\": " << jstr(mv.reason) << "},\n";
  m << "  \"bilateral\": {\"enabled\": " << (options.bilateral ? "true" : "false") << ", \"applied\": " << (options.bilateral ? "true" : "false")
     << ", \"window_radius\": 2, \"sigma_space\": 2.0, \"sigma_color_rel\": 0.08, \"note\": \"depth-domain edge-aware bilateral with sigmaColor=0.08*median depth; VO units relative; applied in ROI sampling and TSDF pass\"},\n";
  m << "  \"planes\": {\"enabled\": " << (options.planes ? "true" : "false") << ", \"requested\": " << (pl.requested ? "true" : "false")
     << ", \"found\": " << pl.found << ", \"point_samples\": " << pl.points << ", \"median_depth\": " << jnum(pl.med_depth)
     << ", \"thr\": " << jnum(pl.thr) << ", \"max_disp\": " << jnum(pl.max_disp) << ", \"thr_rel\": " << jnum(options.plane_thr_rel)
     << ", \"disp_rel\": " << jnum(options.plane_disp_rel) << ", \"snapped_pixels\": " << pl.snapped_pixels << ", \"planes\": [";
  for (std::size_t i = 0; i < planes.size(); ++i) {
    if (i) m << ",";
    m << "{\"n\":[" << jnum(planes[i].n[0]) << "," << jnum(planes[i].n[1]) << "," << jnum(planes[i].n[2]) << "],\"d\":" << jnum(planes[i].d) << ",\"inliers\":" << planes[i].inliers << "}";
  }
  m << "], \"note\": \"RANSAC planes on masked aligned depth world points; per-pixel ray snap to nearest plane if |dist|<=thr and displacement<=max_disp; no GT; no gravity assumption\"},\n";
  m << "  \"prune\": {\"enabled\": " << (ps.enabled ? "true" : "false") << ", \"min_triangles\": " << ps.min_tris
     << ", \"components_before\": " << ps.comps_before << ", \"components_after\": " << ps.comps_after << ", \"removed_components\": " << ps.removed_comps
     << ", \"vertices_before\": " << ps.v_before << ", \"triangles_before\": " << ps.t_before
     << ", \"vertices_after\": " << ps.v_after << ", \"triangles_after\": " << ps.t_after
     << ", \"kept_largest_fallback\": " << (ps.kept_largest_fallback ? "true" : "false") << "},\n";
  m << "  \"vertices_raw_before_prune\": " << ps.v_before << ", \"triangles_raw_before_prune\": " << ps.t_before << ",\n";
  m << "  \"readability\": {\"note\": \"MV/bilateral/plane/prune are post-processing/regularization on monocular MiDaS/DA depth; they can improve readability/topology but do not fix scale/pose/calibration and are not a claim of metric accuracy\"},\n";
  m << "  \"v23_map_points_fallback\": {\"preserved\": true, \"used\": " << (bundle.map_points_fallback ? "true" : "false") << ", \"map_points_source\": " << jstr(bundle.map_points_fallback ? "fallback_orb_known_pose_triangulation" : "map.json") << "},\n";
  m << "  \"generated_utc\": " << jstr(nowUtc()) << ",\n";
  m << "  \"limitations\": [\"monocular relative scale; no metric/gravity/GT truth\", \"on-device depth model (MiDaS 256 or optional DA V2 518) + sparse VO alignment; per-frame scale params can be unstable\", \"MV/bilateral/RANSAC-plane/prune are post-processing/regularization; they can improve readability/topology but cannot fix pose/scale/calibration or systematic depth bias\", \"TSDF+MC on monocular depth shows holes/fragments/floaters; not watertight\", \"EuRoC cam0 is grayscale -> R=G=B; RGB captures keep real colour\", \"host tested on EuRoC 40KF and Isaac P0 RGB; Android x86/arm64 build only unless stated in artifacts\", \"no loop closure/pose optimization applied\"]\n";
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
     << ", \"depth_model\": " << jstr(R.depth_model_name.empty() ? depth_model_name : R.depth_model_name) << ", \"depth_input\": " << midas.inputSize()
     << ", \"requested_backend\": " << jstr(midas.requestedName()) << ", \"actual_backend\": " << jstr(midas.actualBackend())
     << ", \"backend_fallback\": " << (midas.backendFallback() ? "true" : "false")
     << ", \"backend_note\": " << jstr(midas.backendNote())
     << ", \"inference_backend\": {\"requested\": " << jstr(midas.requestedName()) << ", \"actual\": " << jstr(midas.actualBackend())
     << ", \"fallback\": " << (midas.backendFallback() ? "true" : "false") << ", \"ort_version\": \"1.19.2\"}"
     << ", \"rgb_input\": true, \"input_has_chroma\": " << (input_has_chroma ? "true" : "false")
     << ", \"mv_used\": " << (mv.used ? "true" : "false") << ", \"mv_fallback\": " << (mv.fallback ? "true" : "false")
     << ", \"mv_coverage_mean\": " << jnum(mv.coverage_mean) << ", \"planes_found\": " << pl.found
     << ", \"snapped_pixels\": " << pl.snapped_pixels << ", \"pruned_components\": " << ps.removed_comps
     << ", \"vertices_raw_before_prune\": " << ps.v_before << ", \"triangles_raw_before_prune\": " << ps.t_before
     << ", \"model_fallback_used\": " << (model_fallback_used ? "true" : "false")
     << ", \"ondevice\": true, \"stage\": \"done\"}\n";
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
  bool legacy = false;
  Options o;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto need = [&](int n) { if (i + n >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); } };
    if (a == "--model") { need(1); model = argv[++i]; }
    else if (a == "--dataset") { need(1); dataset = argv[++i]; }
    else if (a == "--out") { need(1); out = argv[++i]; }
    else if (a == "--max-dim") { need(1); maxDim = std::atoi(argv[++i]); }
    else if (a == "--obj") { obj = true; }
    else if (a == "--legacy") { legacy = true; }
    else if (a == "--no-mv") { o.mv = false; }
    else if (a == "--no-bilateral") { o.bilateral = false; }
    else if (a == "--no-planes") { o.planes = false; }
    else if (a == "--no-prune") { o.prune = false; }
    else if (a == "--mv-coverage-min") { need(1); o.mv_coverage_min = static_cast<float>(std::atof(argv[++i])); }
    else if (a == "--max-planes") { need(1); o.max_planes = std::atoi(argv[++i]); }
    else if (a == "--prune-min-tris") { need(1); o.prune_min_tris = std::atoi(argv[++i]); }
    else if (a == "--plane-thr-rel") { need(1); o.plane_thr_rel = static_cast<float>(std::atof(argv[++i])); }
    else if (a == "--plane-disp-rel") { need(1); o.plane_disp_rel = static_cast<float>(std::atof(argv[++i])); }
    else if (a == "--infer-backend") { need(1); o.infer_backend = std::atoi(argv[++i]); }
    else if (a == "--version") { std::cout << versionString() << "\n"; return 0; }
    else { std::cerr << "unknown arg " << a << "\n"; return 2; }
  }
  if (model.empty() || dataset.empty()) {
    std::cerr << "usage: dense_ondevice_cli --model midas.onnx --dataset <v4 bundle dir> --out <dir> [--max-dim 128] [--obj]\n";
    return 2;
  }
  o.max_dim = maxDim; o.write_obj = obj;
  if (legacy) { o.mv = false; o.bilateral = false; o.planes = false; o.prune = false; }
  Result r = reconstruct(model, dataset, out, o);
  if (r.ok) {
    std::cout << "{\"ok\":true,\"ms\":" << r.total_ms << ",\"depth_ms\":" << r.depth_ms << ",\"align_ms\":" << r.align_ms
              << ",\"tsdf_ms\":" << r.tsdf_ms << ",\"mc_ms\":" << r.mc_ms << ",\"export_ms\":" << r.export_ms
              << ",\"keyframes\":" << r.keyframes << ",\"used_frames\":" << r.used_frames
              << ",\"vertices\":" << r.vertices << ",\"triangles\":" << r.triangles << ",\"points\":" << r.points
              << ",\"voxel_size_units\":" << r.voxel_size << ",\"grid\":[" << r.grid_nx << "," << r.grid_ny << "," << r.grid_nz
              << "],\"output_dir\":\"" << r.output_dir << "\",\"id\":\"" << r.id
              << "\",\"requested_backend\":\"" << r.requested_backend_name << "\",\"actual_backend\":\"" << r.actual_backend
              << "\",\"backend_fallback\":" << (r.backend_fallback ? "true" : "false") << "}\n";
    return 0;
  }
  std::cout << "{\"ok\":false,\"error\":\"" << r.error << "\",\"ms\":" << r.total_ms << "}\n";
  return 1;
}
#endif
