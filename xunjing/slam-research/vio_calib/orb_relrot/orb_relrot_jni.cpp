// orb_relrot_jni.cpp -- JNI bridge for xunjing_orb_relrot (task-59; C++17/OpenCV).
// Package/class: com.xunjing.slam.calib.OrbRelrotNative
// Build options:
//   (a) compile this + orb_relrot.cpp into the existing libmono_slam JNI (OpenCV features2d/calib3d/
//       imgcodecs/core + Eigen already linked there), or
//   (b) build a standalone liborb_relrot_jni.so linking OpenCV Android libs + Eigen.
// No prebuilt .so was shipped in task-59 (host validation only; KLT is the recommended v12 primary).
// All methods return UTF-8 JSON strings; never throw across JNI.
#include <jni.h>
#include "orb_relrot.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace xunjing::orb_relrot;

namespace {
std::string js(JNIEnv* env, jstring s) {
  if (!s) return "";
  const char* p = env->GetStringUTFChars(s, nullptr);
  if (!p) return "";
  std::string out(p);
  env->ReleaseStringUTFChars(s, p);
  return out;
}
jstring to_j(JNIEnv* env, const std::string& s) { return env->NewStringUTF(s.c_str()); }
std::string readText(const std::string& path) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return "";
  std::string out;
  char buf[65536];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
  std::fclose(f);
  return out;
}
std::string errJson(const std::string& msg) {
  return "{\"schema\":\"xunjing.orb_relrot.result.v1\",\"status\":\"error\",\"error\":\"" + msg + "\"}";
}
// tiny key:number/int/string lookup in a flat options JSON (no external JSON lib)
bool jsonNum(const std::string& s, const std::string& key, double& out) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat);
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
std::string jsonStr(const std::string& s, const std::string& key) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat);
  if (p == std::string::npos) return "";
  p = s.find(':', p + pat.size());
  if (p == std::string::npos) return "";
  p = s.find('"', p + 1);
  if (p == std::string::npos) return "";
  size_t e = s.find('"', p + 1);
  if (e == std::string::npos) return "";
  return s.substr(p + 1, e - p - 1);
}
}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_OrbRelrotNative_nativeVersion(JNIEnv* env, jclass) {
  return to_j(env, version());
}

// nativeOrbRelativeTrajectory(fixtureDir, outDir, optionsJson) -> result JSON string.
//   fixtureDir: directory containing frames.csv, meta.json, frames/*.jpg
//   outDir    : writable output directory (trajectory_tum.txt, orb_relrot_result.json, optional chain TUM)
//   optionsJson: optional, e.g. {"step":1,"nfeatures":800,"ratio":0.75,"use_dist":true,
//                "rotavg":false,"lags":"1,2,4,8","long_lags":"20,40,80,160"}
// Writes standard TUM: timestamp_ns 0 0 0 qx qy qz qw  (T_wc, rotation-only, t=0; sensor_timestamp_ns).
// Call from a background thread; host 800 frames: ~14 s (chain) / ~37-46 s (rotavg). No GT used.
JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_OrbRelrotNative_nativeOrbRelativeTrajectory(
    JNIEnv* env, jclass, jstring jFixture, jstring jOutDir, jstring jOptions) {
  try {
    const std::string fixture = js(env, jFixture);
    const std::string outDir = js(env, jOutDir);
    const std::string oj = js(env, jOptions);
    if (fixture.empty() || outDir.empty()) return to_j(env, errJson("fixtureDir and outDir are required"));
    Options opt;
    opt.fixture_dir = fixture;
    double v = 0.0;
    if (jsonNum(oj, "step", v)) opt.step = static_cast<int>(v);
    if (jsonNum(oj, "nfeatures", v)) opt.nfeatures = static_cast<int>(v);
    if (jsonNum(oj, "fast", v)) opt.fast_threshold = static_cast<int>(v);
    if (jsonNum(oj, "ratio", v)) opt.match_ratio = v;
    if (jsonNum(oj, "max_hamming", v)) opt.max_hamming = static_cast<int>(v);
    if (jsonNum(oj, "min_inliers", v)) opt.min_inliers = static_cast<int>(v);
    if (jsonNum(oj, "min_inlier_ratio", v)) opt.min_inlier_ratio = v;
    if (jsonNum(oj, "min_cheirality", v)) opt.min_cheirality_inliers = static_cast<int>(v);
    if (jsonNum(oj, "ransac_thresh", v)) opt.ransac_thresh_px = v;
    if (jsonNum(oj, "max_frames", v)) opt.max_frames = static_cast<int>(v);
    if (jsonNum(oj, "use_dist", v)) opt.use_dist = (v != 0.0);
    if (jsonNum(oj, "rotavg", v)) opt.rotavg = (v != 0.0);
    const std::string lags = jsonStr(oj, "lags"); if (!lags.empty()) opt.lags = lags;
    const std::string ll = jsonStr(oj, "long_lags"); if (!ll.empty()) opt.long_lags = ll;
    Result res;
    std::string err;
    const bool ok = run(opt, outDir, &res, &err);
    if (!ok) return to_j(env, errJson(err.empty() ? res.error : err));
    const std::string full = readText(res.output_json);
    return to_j(env, full.empty() ? std::string("{\"status\":\"ok\",\"output_tum\":\"" + res.output_tum + "\"}") : full);
  } catch (const std::exception& e) {
    return to_j(env, errJson(std::string("exception: ") + e.what()));
  } catch (...) {
    return to_j(env, errJson("unknown exception"));
  }
}

}  // extern "C"
