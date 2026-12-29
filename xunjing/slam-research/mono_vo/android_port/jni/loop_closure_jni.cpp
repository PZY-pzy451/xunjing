// loop_closure_jni.cpp -- task-72: Android JNI wrapper for the offline C++ loop-closure
// post-processing library (mono_vo_loop_closure.h/.cpp; task-53).
//
// Java class: com.xunjing.slam.LoopClosureNative   (loaded from existing libmono_slam.so)
//   public static native String nativeVersion();
//   public static native String nativeRunLoopClosure(String demoDir, String outDir);
//
// demoDir must contain the host-600 demo four-piece set:
//   loop_db.bin, frames.csv, trajectory_tum.txt, calib_used.json
// outDir must be writable (Java should call outDir.mkdirs(); wrapper also mkdirs recursively).
// Writes outDir/{trajectory_tum.txt, loopclosure_cpp.json, frames.csv, calib_used.json}.
// Returns a JSON string; never throws across JNI:
//   success: {"ok":true,"schema":"xunjing.loopclosure.jni.v1", ...summary..., "result_json":"<loopclosure_cpp.json text>"}
//   failure: {"ok":false,"schema":"xunjing.loopclosure.jni.v1","error":"missing input: ..."}
// Offline only: does NOT run online loop closure, does NOT change mono_vo/SLAM state, does NOT use GT.
// Call from a background thread; host EuRoC600: ~25.4 s / peak RSS 26 MB; AVD/arm64 not measured
// (estimate 40-100 s; use a >=180 s timeout and a progress UI). NOT re-entrant for the same outDir.
#include <jni.h>
#include "mono_vo_loop_closure.h"

#include <sys/stat.h>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

using namespace xunjing::mono_vo;

namespace {
std::string js(JNIEnv* env, jstring s) {
  if (!s) return "";
  const char* p = env->GetStringUTFChars(s, nullptr);
  if (!p) return "";
  std::string out(p);
  env->ReleaseStringUTFChars(s, p);
  return out;
}
jstring toJ(JNIEnv* env, const std::string& s) { return env->NewStringUTF(s.c_str()); }
std::string jesc(const std::string& s) {
  std::string o;
  o.reserve(s.size() + 32);
  for (unsigned char c : s) {
    if (c == '\\') o += "\\\\";
    else if (c == '"') o += "\\\"";
    else if (c == '\n') o += "\\n";
    else if (c == '\r') o += "\\r";
    else if (c == '\t') o += "\\t";
    else if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", (unsigned)c); o += b; }
    else o += (char)c;
  }
  return o;
}
std::string errJson(const std::string& msg) {
  return "{\"ok\":false,\"schema\":\"xunjing.loopclosure.jni.v1\",\"error\":\"" + jesc(msg) + "\"}";
}
bool fileExists(const std::string& p) {
  struct stat st;
  return ::stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}
// recursive mkdir (single-threaded, called once before the run)
bool mkdirs(const std::string& path) {
  if (path.empty()) return false;
  struct stat st;
  if (::stat(path.c_str(), &st) == 0) return S_ISDIR(st.st_mode);
  const size_t pos = path.find_last_of('/');
  if (pos != std::string::npos && pos > 0) {
    if (!mkdirs(path.substr(0, pos))) return false;
  }
  if (::mkdir(path.c_str(), 0777) == 0) return true;
  return errno == EEXIST;
}
bool readText(const std::string& p, std::string& out) {
  std::ifstream f(p, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss;
  ss << f.rdbuf();
  out = ss.str();
  return true;
}
int countRows(const std::string& p) {
  std::ifstream f(p);
  if (!f) return 0;
  int n = 0;
  std::string line;
  while (std::getline(f, line)) {
    size_t a = 0;
    while (a < line.size() && (line[a] == ' ' || line[a] == '\t' || line[a] == '\r')) ++a;
    if (a < line.size() && line[a] != '#' && line[a] != '\n') ++n;
  }
  return n;
}
std::string num(double v) {
  std::ostringstream o;
  o << std::setprecision(12) << v;
  return o.str();
}
}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_LoopClosureNative_nativeVersion(JNIEnv* env, jclass) {
  return toJ(env, monoVoLoopClosureVersion());
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_LoopClosureNative_nativeRunLoopClosure(
    JNIEnv* env, jclass, jstring jDemoDir, jstring jOutDir) {
  try {
    const std::string demoDir = js(env, jDemoDir);
    std::string outDir = js(env, jOutDir);
    if (demoDir.empty() || outDir.empty()) return toJ(env, errJson("demoDir and outDir are required"));
    while (outDir.size() > 1 && outDir.back() == '/') outDir.pop_back();
    const std::string db = demoDir + "/loop_db.bin";
    const std::string frames = demoDir + "/frames.csv";
    const std::string traj = demoDir + "/trajectory_tum.txt";
    const std::string calib = demoDir + "/calib_used.json";
    std::string missing;
    for (const auto& p : {db, frames, traj, calib}) {
      if (!fileExists(p)) { if (!missing.empty()) missing += ", "; missing += p; }
    }
    if (!missing.empty()) return toJ(env, errJson("missing input: " + missing + " (demoDir must contain loop_db.bin, frames.csv, trajectory_tum.txt, calib_used.json)"));
    if (!mkdirs(outDir)) return toJ(env, errJson("cannot create outDir: " + outDir));

    MonoVoLoopClosureOptions opt;  // defaults = task-53 C++ port (optimize=true, pose graph)
    MonoVoLoopClosureResult res;
    std::string err;
    const bool ok = monoVoRunLoopClosureFiles(db, frames, traj, calib, outDir, opt, &res, &err);
    if (!ok) return toJ(env, errJson(err.empty() ? res.error : err));

    std::string resultJson;
    readText(res.output_json, resultJson);  // loopclosure_cpp.json
    const int rows = countRows(res.output_tum);

    std::ostringstream j;
    j << "{\"ok\":true,\"schema\":\"xunjing.loopclosure.jni.v1\""
      << ",\"module\":\"" << jesc(monoVoLoopClosureVersion()) << "\""
      << ",\"out_dir\":\"" << jesc(outDir) << "\""
      << ",\"trajectory_tum\":\"" << jesc(res.output_tum) << "\""
      << ",\"loopclosure_json\":\"" << jesc(res.output_json) << "\""
      << ",\"corrected_rows\":" << rows
      << ",\"accepted_loops\":" << res.accepted_loops
      << ",\"candidate_pairs\":" << res.candidate_pairs
      << ",\"verified_pairs\":" << res.verified_pairs
      << ",\"loop_db_kfs\":" << res.loop_db_kfs
      << ",\"tracked_kfs\":" << res.tracked_kfs
      << ",\"graph_nodes\":" << res.graph_nodes
      << ",\"odom_edges\":" << res.odom_edges
      << ",\"loop_edges\":" << res.loop_edges
      << ",\"graph_cost_before\":" << num(res.graph_cost_before)
      << ",\"graph_cost_after\":" << num(res.graph_cost_after)
      << ",\"optimized\":" << (res.optimized ? "true" : "false")
      << ",\"runtime_ms\":" << num(res.runtime_ms)
      << ",\"segment_scale_to_ref0\":{";
    bool first = true;
    for (const auto& kv : res.segment_scale_to_ref0) {
      if (!first) j << ",";
      first = false;
      j << "\"" << kv.first << "\":" << num(kv.second);
    }
    j << "},\"result_json\":\"" << jesc(resultJson) << "\"}";
    return toJ(env, j.str());
  } catch (const std::exception& e) {
    return toJ(env, errJson(std::string("exception: ") + e.what()));
  } catch (...) {
    return toJ(env, errJson("unknown exception"));
  }
}

}  // extern "C"
