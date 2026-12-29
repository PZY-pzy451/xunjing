// JNI bridge for xunjing_dyn_calib_cpp (Android NDK). Package/class: com.xunjing.slam.calib.DynCalibNative
// Build: link this + dyn_calib_core, export libdyn_calib_jni.so (C++17, Eigen header-only). No OpenCV required.
// All methods return UTF-8 JSON strings (same schema as dyn_calib_cli result.json); never throw across JNI.
#include <jni.h>
#include "dyn_calib/dyn_calib.hpp"

#include <string>

using namespace xunjing::dyncalib;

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
std::string read_file_str(const std::string& path) {
    FILE* f = fopen(path.c_str(), "rb"); if (!f) return "";
    std::string out; char buf[65536]; size_t n;
    while ((n = fread(buf, 1, sizeof buf, f)) > 0) out.append(buf, n);
    fclose(f); return out;
}
std::string error_json(const std::string& msg) {
    return "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":\"" + msg + "\"}";
}
} // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_DynCalibNative_nativeVersion(JNIEnv* env, jclass) {
    return to_j(env, version());
}

// Primary on-device API: pass camera TUM text (standard TUM, T_wc, absolute elapsed ns or s), imu.csv text,
// meta.json text, options JSON (may be "{}" or null). Returns result JSON string.
JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_DynCalibNative_nativeCalibrateFromStrings(
    JNIEnv* env, jclass, jstring trajText, jstring imuCsvText, jstring metaJson, jstring optionsJson) {
    try {
        Options opt; std::string err;
        std::string oj = js(env, optionsJson);
        if (!oj.empty() && !options_from_json(oj, opt, &err)) return to_j(env, error_json(err));
        RunResult r = run_from_strings(js(env, trajText), js(env, imuCsvText), js(env, metaJson), opt, "inline TUM text (JNI)");
        return to_j(env, r.json);
    } catch (const std::exception& e) { return to_j(env, error_json(std::string("exception: ") + e.what())); }
    catch (...) { return to_j(env, error_json("unknown native exception")); }
}

// File-path variant (ASCII or UTF-8 paths readable by the app process). Empty trajPath -> QC-only.
JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_DynCalibNative_nativeCalibrateFromFiles(
    JNIEnv* env, jclass, jstring trajPath, jstring imuPath, jstring metaPath, jstring optionsJson) {
    try {
        Options opt; std::string err;
        std::string oj = js(env, optionsJson);
        if (!oj.empty() && !options_from_json(oj, opt, &err)) return to_j(env, error_json(err));
        RunResult r = run_from_files(js(env, trajPath), js(env, imuPath), js(env, metaPath), opt);
        return to_j(env, r.json);
    } catch (const std::exception& e) { return to_j(env, error_json(std::string("exception: ") + e.what())); }
    catch (...) { return to_j(env, error_json("unknown native exception")); }
}

// QC-only: imu.csv + meta.json (no camera trajectory). Returns JSON with qc + status (camera_traj_missing or qc fail).
JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_DynCalibNative_nativeQcOnly(
    JNIEnv* env, jclass, jstring imuCsvText, jstring metaJson, jstring optionsJson) {
    try {
        Options opt; std::string err;
        std::string oj = js(env, optionsJson);
        if (!oj.empty() && !options_from_json(oj, opt, &err)) return to_j(env, error_json(err));
        RunResult r = run_from_strings("", js(env, imuCsvText), js(env, metaJson), opt, "(none: QC-only)");
        return to_j(env, r.json);
    } catch (const std::exception& e) { return to_j(env, error_json(std::string("exception: ") + e.what())); }
    catch (...) { return to_j(env, error_json("unknown native exception")); }
}

// Built-in synthetic numerical self-test. Returns text "selftest: ... pass=true|false".
JNIEXPORT jstring JNICALL Java_com_xunjing_slam_calib_DynCalibNative_nativeSelfTest(JNIEnv* env, jclass) {
    try { std::string rep; self_test(&rep); return to_j(env, rep); }
    catch (...) { return to_j(env, "selftest: exception"); }
}

} // extern "C"
