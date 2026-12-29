// JNI bridge for the self-developed feature-based stereo VO (stereo_vo) on Android.
//
// Java: com.xunjing.slam.NativeBridge.runFeatureVoIsaacReplay(String dataRoot, String outDir, int maxFrames)
//   -> Java_com_xunjing_slam_NativeBridge_runFeatureVoIsaacReplay
//
// It launches the UNCHANGED upstream stereo_vo CLI entry (compiled as
// xunjing_stereo_vo_main via -Dmain=xunjing_stereo_vo_main) with
//   --dataset isaac --data-root <Isaac P0 dir> --out <outDir> --max-frames N
// The upstream algorithm reads left/right 640x480 PNGs (OpenCV imread), runs
// Shi-Tomasi + KLT + StereoSGBM + PnP-RANSAC/LM and writes trajectory_tum.txt,
// frames.csv, calib_used.json, vo_run.json. This bridge then evaluates the
// resulting camera trajectory against Isaac gt.csv natively (SE3 Umeyama,
// ATE/RPE etc., same definitions as stereo_vo/scripts/evaluate_vo.py) and
// returns a JSON summary. GT is used only for evaluation, never by the VO.
//
// Scope: OFFLINE replay of Isaac Sim RTX-rendered RGB image pairs. VO only
// (no IMU/VIO, no live camera, no physical-device claim). OpenCV 4.10.0 Android
// SDK shared library is linked and packaged in the APK.
#include <jni.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "vo_eval.h"

#ifndef XUNJING_OPENCV_VERSION
#define XUNJING_OPENCV_VERSION "4.10.0"
#endif

// Upstream stereo_vo.cpp is compiled with -Dmain=xunjing_stereo_vo_main.
extern int xunjing_stereo_vo_main(int argc, char** argv);

namespace {

constexpr const char* kEngineVersion = "task-11 stereo_vo (upstream 0.1.0 source, verbatim)";
constexpr const char* kOpenCvVersion = XUNJING_OPENCV_VERSION;

std::string jsonEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size() + 8);
    for (const char c : in) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x",
                                  static_cast<unsigned>(static_cast<unsigned char>(c)));
                    out += buf;
                } else {
                    out += c;
                }
        }
    }
    return out;
}

std::string jsonString(const std::string& value) {
    return "\"" + jsonEscape(value) + "\"";
}

std::string jsonNumber(const double value, const char* format = "%.6f") {
    if (!std::isfinite(value)) return "null";
    char buf[64];
    std::snprintf(buf, sizeof(buf), format, value);
    return buf;
}

std::string toString(JNIEnv* env, jstring value) {
    if (value == nullptr) return std::string();
    const char* chars = env->GetStringUTFChars(value, nullptr);
    if (chars == nullptr) return std::string();
    std::string out(chars);
    env->ReleaseStringUTFChars(value, chars);
    return out;
}

std::string buildErrorJson(const std::string& code, const std::string& message) {
    std::string j;
    j.reserve(512);
    j += "{\n";
    j += "  \"schema\": \"xunjing.android.feature_vo_replay.v1\",\n";
    j += "  \"status\": \"ERROR\",\n";
    j += "  \"errorCode\": " + jsonString(code) + ",\n";
    j += "  \"error\": " + jsonString(message) + "\n";
    j += "}\n";
    return j;
}

struct VoStats {
    int frames = 0;
    int pose_ok = 0;
    int pose_fail = 0;
    int resets = 0;
    int map_size = 0;
    int min_inliers = 0;
    int max_inliers = 0;
    double mean_pnp_ms = 0.0;
    double mean_total_ms = 0.0;
    bool parsed = false;
};

VoStats parseFramesCsv(const std::string& path) {
    VoStats s;
    std::ifstream in(path);
    if (!in) return s;
    std::string line;
    if (!std::getline(in, line)) return s;
    // Locate columns by header names.
    auto col = [](const std::vector<std::string>& h, const std::string& name) -> int {
        for (std::size_t i = 0; i < h.size(); ++i)
            if (h[i] == name) return static_cast<int>(i);
        return -1;
    };
    std::vector<std::string> header;
    {
        std::string cur;
        for (const char c : line) {
            if (c == ',') { header.push_back(cur); cur.clear(); }
            else if (c != '\r') cur.push_back(c);
        }
        header.push_back(cur);
    }
    const int c_frame = col(header, "frame"), c_ok = col(header, "ok"), c_inl = col(header, "inliers");
    const int c_map = col(header, "map_size"), c_reset = col(header, "reset"), c_pnp = col(header, "pnp_ms");
    const int c_total = col(header, "total_ms");
    if (c_frame < 0 || c_ok < 0 || c_inl < 0 || c_map < 0 || c_reset < 0 || c_pnp < 0 || c_total < 0)
        return s;
    double sum_pnp = 0.0, sum_total = 0.0;
    int min_inl = 1000000, max_inl = 0;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '\r') continue;
        std::vector<std::string> v;
        std::string cur;
        for (const char c : line) {
            if (c == ',') { v.push_back(cur); cur.clear(); }
            else if (c != '\r') cur.push_back(c);
        }
        v.push_back(cur);
        const std::size_t need = static_cast<std::size_t>(
            std::max({c_frame, c_ok, c_inl, c_map, c_reset, c_pnp, c_total}));
        if (v.size() <= need) continue;
        try {
            const int frame = std::stoi(v[c_frame]);
            const int ok = std::stoi(v[c_ok]);
            const int inl = std::stoi(v[c_inl]);
            s.map_size = std::stoi(v[c_map]);
            s.resets += std::stoi(v[c_reset]);
            sum_pnp += std::stod(v[c_pnp]);
            sum_total += std::stod(v[c_total]);
            ++s.frames;
            if (ok != 0) ++s.pose_ok; else ++s.pose_fail;
            if (frame > 0) {
                min_inl = std::min(min_inl, inl);
                max_inl = std::max(max_inl, inl);
            }
        } catch (...) {
            continue;
        }
    }
    if (s.frames > 0) {
        s.mean_pnp_ms = sum_pnp / static_cast<double>(s.frames);
        s.mean_total_ms = sum_total / static_cast<double>(s.frames);
        s.min_inliers = min_inl == 1000000 ? 0 : min_inl;
        s.max_inliers = max_inl;
        s.parsed = true;
    }
    return s;
}

std::string buildSuccessJson(const std::string& data_root, const std::string& out_dir, int max_frames,
                             const VoStats& st, const xunjing::vo::EvalMetrics& ev, double elapsed_sec) {
    std::string j;
    j.reserve(4096);
    j += "{\n";
    j += "  \"schema\": \"xunjing.android.feature_vo_replay.v1\",\n";
    j += "  \"status\": \"OK\",\n";
    j += "  \"engine\": \"self-developed stereo_vo (Shi-Tomasi + KLT + SGBM-depth landmarks + PnP-RANSAC/LM)\",\n";
    j += "  \"engineVersion\": " + jsonString(kEngineVersion) + ",\n";
    j += "  \"opencvVersion\": " + jsonString(kOpenCvVersion) + ",\n";
    j += "  \"dataset\": \"isaac_p0_warehouse_smoke_01\",\n";
    j += "  \"imageSource\": \"Isaac Sim RTX-rendered RGB PNG pairs (simulation; NOT a physical camera); offline replay\",\n";
    j += "  \"realImages\": true,\n";
    j += "  \"imuFused\": false,\n";
    j += "  \"cameraLive\": false,\n";
    j += "  \"note\": \"Real self-developed feature VO executed on Android against actual Isaac image files; VO only, no IMU/VIO, no live camera. GT is used only for evaluation, never by the VO.\",\n";
    j += "  \"dataRoot\": " + jsonString(data_root) + ",\n";
    j += "  \"outDir\": " + jsonString(out_dir) + ",\n";
    j += "  \"files\": {\n";
    j += "    \"trajectoryTum\": " + jsonString(out_dir + "/trajectory_tum.txt") + ",\n";
    j += "    \"framesCsv\": " + jsonString(out_dir + "/frames.csv") + ",\n";
    j += "    \"calibUsed\": " + jsonString(out_dir + "/calib_used.json") + ",\n";
    j += "    \"voRun\": " + jsonString(out_dir + "/vo_run.json") + "\n";
    j += "  },\n";
    j += "  \"config\": {\n";
    j += "    \"dataset\": \"isaac\",\n";
    j += "    \"maxFrames\": " + std::to_string(max_frames) + ",\n";
    j += "    \"targetFeatures\": 280,\n";
    j += "    \"minCorr\": 15,\n";
    j += "    \"minInliers\": 12,\n";
    j += "    \"pnpReprojPx\": 2.5,\n";
    j += "    \"keepReprojPx\": 3.5,\n";
    j += "    \"fbThreshPx\": 5.0,\n";
    j += "    \"maxNewPerFrame\": 120,\n";
    j += "    \"sgbmNumDisparities\": 96\n";
    j += "  },\n";
    j += "  \"vo\": {\n";
    j += "    \"frames\": " + std::to_string(st.frames) + ",\n";
    j += "    \"poseOk\": " + std::to_string(st.pose_ok) + ",\n";
    j += "    \"poseFail\": " + std::to_string(st.pose_fail) + ",\n";
    j += "    \"resets\": " + std::to_string(st.resets) + ",\n";
    j += "    \"mapSizeFinal\": " + std::to_string(st.map_size) + ",\n";
    j += "    \"minInliers\": " + std::to_string(st.min_inliers) + ",\n";
    j += "    \"maxInliers\": " + std::to_string(st.max_inliers) + ",\n";
    j += "    \"meanPnpMs\": " + jsonNumber(st.mean_pnp_ms, "%.3f") + ",\n";
    j += "    \"meanTotalMs\": " + jsonNumber(st.mean_total_ms, "%.3f") + ",\n";
    j += "    \"elapsedWallSec\": " + jsonNumber(elapsed_sec, "%.3f") + "\n";
    j += "  },\n";
    j += "  \"evaluation\": {\n";
    j += "    \"ok\": " + std::string(ev.ok ? "true" : "false") + ",\n";
    j += "    \"error\": " + jsonString(ev.error) + ",\n";
    j += "    \"definition\": \"SE3 Umeyama alignment (no scale) est camera trajectory -> GT camera trajectory; GT camera = T_WB * T_BS (Isaac); nearest timestamp match tol 4 ms\",\n";
    j += "    \"nEstPoses\": " + std::to_string(ev.n_est_poses) + ",\n";
    j += "    \"nMatched\": " + std::to_string(ev.n_matched) + ",\n";
    j += "    \"coverageFraction\": " + jsonNumber(ev.coverage_fraction) + ",\n";
    j += "    \"ateRmseM\": " + jsonNumber(ev.ate_rmse_m, "%.9f") + ",\n";
    j += "    \"ateMeanM\": " + jsonNumber(ev.ate_mean_m, "%.9f") + ",\n";
    j += "    \"ateMedianM\": " + jsonNumber(ev.ate_median_m, "%.9f") + ",\n";
    j += "    \"ateP95M\": " + jsonNumber(ev.ate_p95_m, "%.9f") + ",\n";
    j += "    \"ateMaxM\": " + jsonNumber(ev.ate_max_m, "%.9f") + ",\n";
    j += "    \"terminalErrorM\": " + jsonNumber(ev.terminal_error_m, "%.9f") + ",\n";
    j += "    \"ateRmseOrientationAnchoredM\": " + jsonNumber(ev.ate_rmse_orientation_anchored_m, "%.9f") + ",\n";
    j += "    \"rotRmseDegOrientationAnchored\": " + jsonNumber(ev.rot_rmse_deg_orientation_anchored, "%.6f") + ",\n";
    j += "    \"rotRmseDeg\": " + jsonNumber(ev.rot_rmse_deg, "%.6f") + ",\n";
    j += "    \"rpe05TransRmseM\": " + jsonNumber(ev.rpe_05_trans_rmse_m, "%.9f") + ",\n";
    j += "    \"rpe05RotRmseDeg\": " + jsonNumber(ev.rpe_05_rot_rmse_deg, "%.6f") + ",\n";
    j += "    \"rpe10TransRmseM\": " + jsonNumber(ev.rpe_10_trans_rmse_m, "%.9f") + ",\n";
    j += "    \"rpe10RotRmseDeg\": " + jsonNumber(ev.rpe_10_rot_rmse_deg, "%.6f") + ",\n";
    j += "    \"lateQuarterAteRmseM\": " + jsonNumber(ev.late_quarter_ate_rmse_m, "%.9f") + ",\n";
    j += "    \"gtPathLengthM\": " + jsonNumber(ev.gt_path_length_m, "%.9f") + ",\n";
    j += "    \"estPathLengthM\": " + jsonNumber(ev.est_path_length_m, "%.9f") + ",\n";
    j += "    \"pathCollinearityDiagnostic\": " + jsonNumber(ev.path_collinearity_diagnostic, "%.9f") + ",\n";
    j += "    \"divergedFlag\": " + std::string(ev.diverged_flag ? "true" : "false") + "\n";
    j += "  }\n";
    j += "}\n";
    return j;
}

}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_NativeBridge_runFeatureVoIsaacReplay(JNIEnv* env, jclass /*clazz*/,
                                                           jstring data_root_j,
                                                           jstring out_dir_j, jint max_frames) {
    const std::string data_root = toString(env, data_root_j);
    const std::string out_dir = toString(env, out_dir_j);
    int frames_limit = static_cast<int>(max_frames);
    if (frames_limit <= 0) frames_limit = 100;
    const std::string result = [&]() -> std::string {
        try {
            if (data_root.empty() || out_dir.empty()) {
                return buildErrorJson("BAD_ARGS", "dataRoot and outDir must be non-empty");
            }
            std::error_code ec;
            std::filesystem::create_directories(out_dir, ec);
            if (ec) {
                return buildErrorJson("OUT_DIR", "cannot create outDir: " + out_dir + " (" + ec.message() + ")");
            }
            const std::string sim_meta = data_root + "/sim_meta.csv";
            const std::string gt_csv = data_root + "/gt.csv";
            std::ifstream meta_in(sim_meta);
            if (!meta_in) {
                return buildErrorJson("DATASET_MISSING",
                                      "Isaac dataset not found at dataRoot (missing sim_meta.csv): " + data_root +
                                          ". Push cam0/, cam1/, sim_meta.csv, gt.csv to this directory first.");
            }
            meta_in.close();
            if (!std::ifstream(gt_csv)) {
                return buildErrorJson("DATASET_MISSING", "Isaac GT not found: " + gt_csv);
            }

            std::vector<std::string> args = {
                "stereo_vo", "--dataset", "isaac", "--data-root", data_root, "--out", out_dir,
                "--max-frames", std::to_string(frames_limit)};
            std::vector<char*> argv;
            argv.reserve(args.size() + 1);
            for (auto& a : args) argv.push_back(a.data());
            argv.push_back(nullptr);

            const auto t0 = std::chrono::steady_clock::now();
            int rc = -999;
            try {
                rc = xunjing_stereo_vo_main(static_cast<int>(args.size()), argv.data());
            } catch (const std::exception& e) {
                return buildErrorJson("VO_EXCEPTION", std::string("stereo_vo threw: ") + e.what());
            } catch (...) {
                return buildErrorJson("VO_EXCEPTION", "stereo_vo threw an unknown exception");
            }
            const double elapsed =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            if (rc != 0) {
                return buildErrorJson("VO_FAILED", "upstream stereo_vo main returned " + std::to_string(rc) +
                                                       " (outputs may be partial; see outDir)");
            }
            const VoStats st = parseFramesCsv(out_dir + "/frames.csv");
            if (!st.parsed) {
                return buildErrorJson("VO_OUTPUT", "VO returned 0 but frames.csv could not be parsed in " + out_dir);
            }
            const xunjing::vo::EvalMetrics ev =
                xunjing::vo::evaluateIsaacVo(out_dir + "/trajectory_tum.txt", gt_csv);
            return buildSuccessJson(data_root, out_dir, frames_limit, st, ev, elapsed);
        } catch (const std::exception& e) {
            return buildErrorJson("BRIDGE_EXCEPTION", std::string("std::exception: ") + e.what());
        } catch (...) {
            return buildErrorJson("BRIDGE_EXCEPTION", "unknown bridge exception");
        }
    }();
    return env->NewStringUTF(result.c_str());
}
