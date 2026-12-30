// loop_closure_jni.cpp -- v17.0.0 Android JNI bridge for the offline C++17 loop-closure
// post-processing library (mono_vo_loop_closure 2.2.0-cpp, task-53 / task-72).
//
// OFFLINE / EXPERIMENTAL ONLY: called by LoopClosureActivity on a background thread for a
// demo package pushed into the app's external files dir. It is NOT called by MonoVoEngine,
// does not touch the live/replayed map, does not feed corrections back into VO and does not
// modify calibration profiles. GT is not read; on-device results are not an ATE claim.
#include <jni.h>
#include <android/log.h>

#include <sys/stat.h>
#include <sys/types.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "mono_vo_loop_closure.h"
#include "mono_vo_map_loop.h"

namespace {

constexpr const char* kTag = "LoopClosureJNI";
constexpr const char* kSchema = "xunjing.loopclosure.jni.v1";

std::string jstr(JNIEnv* env, jstring s) {
    if (s == nullptr) return std::string();
    const char* c = env->GetStringUTFChars(s, nullptr);
    std::string out = c ? std::string(c) : std::string();
    if (c) env->ReleaseStringUTFChars(s, c);
    return out;
}

std::string jsonEscape(const std::string& s) {
    std::ostringstream o;
    for (unsigned char ch : s) {
        switch (ch) {
            case '"': o << "\\\""; break;
            case '\\': o << "\\\\"; break;
            case '\n': o << "\\n"; break;
            case '\r': o << "\\r"; break;
            case '\t': o << "\\t"; break;
            case '\b': o << "\\b"; break;
            case '\f': o << "\\f"; break;
            default:
                if (ch < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", ch); o << b; }
                else o << (char)ch;
        }
    }
    return o.str();
}

bool fileExists(const std::string& p) {
    struct stat st;
    return stat(p.c_str(), &st) == 0 && S_ISREG(st.st_mode);
}
long long fileSize(const std::string& p) {
    struct stat st;
    if (stat(p.c_str(), &st) != 0) return -1;
    return (long long)st.st_size;
}
bool dirExists(const std::string& p) {
    struct stat st;
    return stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}
bool ensureDir(const std::string& p) {
    if (dirExists(p)) return true;
    if (mkdir(p.c_str(), 0777) == 0) return true;
    return dirExists(p);
}
std::string readText(const std::string& p, size_t maxBytes = 16u * 1024u * 1024u) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return std::string();
    std::string s; in.seekg(0, std::ios::end); std::streamoff n = in.tellg(); in.seekg(0, std::ios::beg);
    if (n < 0 || (size_t)n > maxBytes) n = (std::streamoff)std::min<size_t>((size_t)(n < 0 ? 0 : n), maxBytes);
    s.resize((size_t)n);
    if (n > 0) in.read(&s[0], n);
    return s;
}
int countTrajectoryRows(const std::string& p) {
    std::ifstream in(p);
    if (!in) return 0;
    std::string line; int n = 0;
    while (std::getline(in, line)) {
        size_t a = line.find_first_not_of(" \t\r\n");
        if (a == std::string::npos) continue;
        if (line[a] == '#') continue;
        n++;
    }
    return n;
}
std::string fnum(double v) {
    std::ostringstream o; o << std::setprecision(12) << v; return o.str();
}

std::string failJson(const std::string& error, const std::string& outDir, double wallMs,
                     const std::string& missingCsv) {
    std::ostringstream o;
    o << "{\"ok\":false,\"schema\":\"" << kSchema << "\",\"error\":\"" << jsonEscape(error) << "\"";
    if (!missingCsv.empty()) o << ",\"missing\":[" << missingCsv << "]";
    o << ",\"out_dir\":\"" << jsonEscape(outDir) << "\",\"wall_ms\":" << fnum(wallMs)
      << ",\"engine\":\"mono_vo_loop_closure " << jsonEscape(xunjing::mono_vo::monoVoLoopClosureVersion()) << " (C++17 on-device JNI)\"}";
    return o.str();
}

}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_LoopClosureNative_nativeRunLoopClosure(JNIEnv* env, jclass, jstring jDemoDir, jstring jOutDir) {
    const std::string demoDir = jstr(env, jDemoDir);
    const std::string outDir = jstr(env, jOutDir);
    const auto t0 = std::chrono::steady_clock::now();
    auto elapsedMs = [&]() -> double {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };

    const std::string db = demoDir + "/loop_db.bin";
    const std::string frames = demoDir + "/frames.csv";
    const std::string traj = demoDir + "/trajectory_tum.txt";
    const std::string calib = demoDir + "/calib_used.json";
    std::vector<std::string> missing;
    for (const auto& f : {db, frames, traj, calib}) {
        if (!fileExists(f) || fileSize(f) <= 0) missing.push_back(f);
    }
    if (!missing.empty()) {
        std::string msg = "missing input: ";
        std::ostringstream mc;
        for (size_t i = 0; i < missing.size(); ++i) {
            if (i) { msg += ", "; mc << ","; }
            msg += missing[i].substr(missing[i].find_last_of('/') + 1);
            mc << "\"" << jsonEscape(missing[i]) << "\"";
        }
        const std::string js = failJson(msg, outDir, elapsedMs(), mc.str());
        __android_log_print(ANDROID_LOG_WARN, kTag, "LOOPC_JNI fail %s", js.c_str());
        return env->NewStringUTF(js.c_str());
    }
    // Validate DB magic early for a readable error.
    {
        std::ifstream in(db, std::ios::binary);
        char magic[8] = {0};
        if (!in || !in.read(magic, 8) || std::memcmp(magic, "MOEV2LOP", 8) != 0) {
            const std::string js = failJson("invalid loop_db.bin (expected MOEV2LOP v1 magic)", outDir, elapsedMs(), "");
            __android_log_print(ANDROID_LOG_WARN, kTag, "LOOPC_JNI fail %s", js.c_str());
            return env->NewStringUTF(js.c_str());
        }
    }
    if (!ensureDir(outDir)) {
        const std::string js = failJson("cannot create writable out_dir: " + outDir, outDir, elapsedMs(), "");
        __android_log_print(ANDROID_LOG_WARN, kTag, "LOOPC_JNI fail %s", js.c_str());
        return env->NewStringUTF(js.c_str());
    }

    xunjing::mono_vo::MonoVoLoopClosureOptions opt;  // defaults: optimize=true, same pipeline as host CLI
    xunjing::mono_vo::MonoVoLoopClosureResult res;
    std::string err;
    bool ok = false;
    try {
        ok = xunjing::mono_vo::monoVoRunLoopClosureFiles(db, frames, traj, calib, outDir, opt, &res, &err);
    } catch (const std::exception& e) {
        err = std::string("C++ exception: ") + e.what();
        ok = false;
    } catch (...) {
        err = "unknown C++ exception";
        ok = false;
    }
    const double wallMs = elapsedMs();
    if (err.empty() && !res.error.empty()) err = res.error;
    if (!ok || !res.ok) {
        if (err.empty()) err = "monoVoRunLoopClosureFiles returned false";
        std::ostringstream o;
        o << "{\"ok\":false,\"schema\":\"" << kSchema << "\",\"error\":\"" << jsonEscape(err) << "\""
          << ",\"out_dir\":\"" << jsonEscape(outDir) << "\",\"wall_ms\":" << fnum(wallMs)
          << ",\"engine\":\"mono_vo_loop_closure " << jsonEscape(xunjing::mono_vo::monoVoLoopClosureVersion()) << " (C++17 on-device JNI)\"}";
        const std::string js = o.str();
        __android_log_print(ANDROID_LOG_WARN, kTag, "LOOPC_JNI fail %s", js.c_str());
        return env->NewStringUTF(js.c_str());
    }

    const std::string outJsonPath = outDir + "/loopclosure_cpp.json";
    const std::string outTrajPath = outDir + "/trajectory_tum.txt";
    const int rows = countTrajectoryRows(outTrajPath);
    const std::string inner = readText(outJsonPath);
    const double runtimeMs = res.runtime_ms > 0.0 ? res.runtime_ms : wallMs;

    std::ostringstream o;
    o << "{\"ok\":true,\"schema\":\"" << kSchema << "\""
      << ",\"engine\":\"mono_vo_loop_closure " << jsonEscape(xunjing::mono_vo::monoVoLoopClosureVersion()) << " (C++17 on-device JNI)\""
      << ",\"accepted_loops\":" << res.accepted_loops
      << ",\"candidate_pairs\":" << res.candidate_pairs
      << ",\"verified_pairs\":" << res.verified_pairs
      << ",\"tracked_kfs\":" << res.tracked_kfs
      << ",\"loop_db_kfs\":" << res.loop_db_kfs
      << ",\"corrected_rows\":" << rows
      << ",\"runtime_ms\":" << fnum(runtimeMs)
      << ",\"wall_ms\":" << fnum(wallMs)
      << ",\"out_dir\":\"" << jsonEscape(outDir) << "\""
      << ",\"trajectory_tum\":\"" << jsonEscape(outTrajPath) << "\""
      << ",\"result_json_path\":\"" << jsonEscape(outJsonPath) << "\""
      << ",\"graph_cost_before\":" << fnum(res.graph_cost_before)
      << ",\"graph_cost_after\":" << fnum(res.graph_cost_after)
      << ",\"graph_nodes\":" << res.graph_nodes
      << ",\"odom_edges\":" << res.odom_edges
      << ",\"loop_edges\":" << res.loop_edges
      << ",\"optimized\":" << (res.optimized ? "true" : "false")
      << ",\"segment_scale_to_ref0\":{";
    {
        bool first = true;
        if (res.segment_scale_to_ref0.find(0) == res.segment_scale_to_ref0.end()) {
            o << "\"0\":1.0"; first = false;
        }
        for (const auto& kv : res.segment_scale_to_ref0) {
            if (!first) o << ",";
            first = false;
            o << "\"" << kv.first << "\":" << fnum(kv.second);
        }
    }
    o << "},\"loops\":[";
    for (size_t i = 0; i < res.loops.size(); ++i) {
        const auto& l = res.loops[i];
        if (i) o << ",";
        o << "{\"old_frame\":" << l.old_frame << ",\"new_frame\":" << l.new_frame
          << ",\"old_seg\":" << l.old_seg << ",\"new_seg\":" << l.new_seg
          << ",\"cross_seg\":" << (l.cross_seg ? "true" : "false")
          << ",\"matches\":" << l.matches << ",\"inliers\":" << l.inliers
          << ",\"inlier_ratio\":" << fnum(l.inlier_ratio) << ",\"rms_px\":" << fnum(l.rms_px) << "}";
    }
    o << "],\"result_json\":\"" << jsonEscape(inner) << "\"}";
    const std::string js = o.str();
    __android_log_print(ANDROID_LOG_INFO, kTag,
                        "LOOPC_JNI ok loops=%d rows=%d runtime_ms=%.2f wall_ms=%.2f cost=%.6f->%.6f",
                        res.accepted_loops, rows, runtimeMs, wallMs, res.graph_cost_before, res.graph_cost_after);
    return env->NewStringUTF(js.c_str());
}

JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_LoopClosureNative_nativeRunMapLoopClosure(JNIEnv* env, jclass,
                                                               jstring jMapDir, jstring jOutDir,
                                                               jint jMinFrameGap) {
    // v24-C: POST-PROCESSING on a saved map directory
    // (map.json + dense_keyframes.json + keyframes/).  NOT online, NOT fed back
    // into live tracking.  Writes outDir/{maploop_result.json,
    // corrected_trajectory_tum.txt, corrected_keyframes.json}; returns the
    // result JSON.  Defaults: replay a single saved map; no GT; arbitrary scale.
    const std::string mapDir = jstr(env, jMapDir);
    const std::string outDir = jstr(env, jOutDir);
    const auto t0 = std::chrono::steady_clock::now();
    auto elapsedMs = [&]() -> double {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };
    xunjing::mono_vo::MonoVoMapLoopOptions opt;
    if (jMinFrameGap > 0) opt.min_frame_gap = static_cast<int>(jMinFrameGap);
    xunjing::mono_vo::MonoVoMapLoopResult res;
    std::string err;
    bool ok = false;
    try {
        ok = xunjing::mono_vo::monoVoRunMapLoopPostprocess(mapDir, outDir, opt, &res, &err);
    } catch (const std::exception& e) {
        err = std::string("C++ exception: ") + e.what(); ok = false;
    } catch (...) {
        err = "unknown C++ exception"; ok = false;
    }
    if (err.empty() && !res.error.empty()) err = res.error;
    if (ok && res.ok) {
        const std::string js = readText(res.out_json);
        if (!js.empty()) {
            __android_log_print(ANDROID_LOG_INFO, kTag,
                                "MAPLOOP_JNI ok kfs=%d cand=%d verified=%d loops=%d opt=%d cost=%.5f->%.5f runtime_ms=%.1f (posthoc saved map only)",
                                res.keyframes, res.candidate_pairs, res.verified_pairs, res.accepted_loops,
                                res.optimized ? 1 : 0, res.graph_cost_before, res.graph_cost_after, res.runtime_ms);
            return env->NewStringUTF(js.c_str());
        }
        err = "maploop_result.json missing after success";
        ok = false;
    }
    std::ostringstream o;
    o << "{\"ok\":false,\"schema\":\"xunjing.maploop.v1\",\"error\":\"" << jsonEscape(err.empty() ? "map loop failed" : err)
      << "\",\"mode\":\"posthoc_saved_map_only\",\"online_loop_closure\":false,\"auto_applied_to_live\":false"
      << ",\"map_dir\":\"" << jsonEscape(mapDir) << "\",\"out_dir\":\"" << jsonEscape(outDir)
      << "\",\"wall_ms\":" << fnum(elapsedMs()) << "}";
    const std::string js = o.str();
    __android_log_print(ANDROID_LOG_WARN, kTag, "MAPLOOP_JNI fail %s", js.c_str());
    return env->NewStringUTF(js.c_str());
}

JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_LoopClosureNative_nativeVersion(JNIEnv* env, jclass) {
    const std::string v = std::string("mono_vo_loop_closure ") + xunjing::mono_vo::monoVoLoopClosureVersion()
        + " | " + xunjing::mono_vo::monoVoMapLoopVersion()
        + " | loop_closure_jni v24.0.0 (offline/posthoc C++17 JNI)";
    return env->NewStringUTF(v.c_str());
}

}  // extern "C"
