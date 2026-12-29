// JNI glue for the real C++ SLAM research engine.
//
// Java method: com.xunjing.slam.NativeBridge.runSyntheticSlamSelfTest()
//   -> Java_com_xunjing_slam_NativeBridge_runSyntheticSlamSelfTest
//
// This runs the linked stereo-inertial-iekf engine's built-in closed-loop
// synthetic replay (defaultSyntheticConfig() -> runSynthetic(cfg, false)) and
// returns a JSON string containing status + measured metrics. It is REAL engine
// computation (1201 IMU samples, 121 depth frames, IESKF updates, ikd-Tree map)
// on SYNTHETIC ray-cast depth + synthetic IMU, not real camera or IMU data.
//
// Scope reminders are included in the returned JSON:
//   * synthetic=true, opencvLinked=false, realSensors=false
//   * groundTruthAnchoredFirstFrameMap=true (GT first-frame map seed; documented
//     limitation of the primary run in the research report; first frame only)
//   * no loop closure / no long-term drift guarantee; engine is an offline
//     research validator, not a production SLAM system.
#include <jni.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <string>

#include "xunjing/slam/engine.hpp"

#ifndef XUNJING_ENGINE_VERSION
#define XUNJING_ENGINE_VERSION "0.1.0"
#endif

namespace {

std::string jsonEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size() + 8);
    for (const char c : in) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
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

// Fixed-point number formatting that always emits valid JSON (null for NaN/Inf).
std::string jsonNumber(const double value, const char* format = "%.6f") {
    if (!std::isfinite(value)) {
        return "null";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), format, value);
    return buf;
}

std::string buildErrorJson(const std::string& message) {
    std::string out;
    out.reserve(256);
    out += "{\n";
    out += "  \"schema\": \"xunjing.android.slam_selftest.v1\",\n";
    out += "  \"status\": \"ERROR\",\n";
    out += "  \"error\": " + jsonString(message) + "\n";
    out += "}\n";
    return out;
}

std::string buildSelfTestJson(const xunjing::slam::pipeline::SyntheticConfig& cfg,
                              const xunjing::slam::pipeline::RunMetrics& m) {
    using std::to_string;
    std::string j;
    j.reserve(4096);

    j += "{\n";
    j += "  \"schema\": \"xunjing.android.slam_selftest.v1\",\n";
    j += "  \"status\": \"OK\",\n";
    j += "  \"engine\": \"xunjing_stereo_inertial_iekf\",\n";
    j += "  \"engineVersion\": " + jsonString(XUNJING_ENGINE_VERSION) + ",\n";
    j += "  \"enginePath\": \"third_party/slam (copied from xunjing/slam-research/stereo-inertial-iekf)\",\n";
    j += "  \"synthetic\": true,\n";
    j += "  \"opencvLinked\": false,\n";
    j += "  \"realSensors\": false,\n";
    j += "  \"groundTruthAnchoredFirstFrameMap\": " + std::string(cfg.gt_seeded_map ? "true" : "false") + ",\n";
    j += "  \"note\": \"Synthetic ray-cast stereo depth + 200 Hz synthetic IMU; real C++ IESKF + ikd-Tree engine execution; NOT real camera/IMU data and NOT a hardware SLAM run.\",\n";
    j += "  \"config\": {\n";
    j += "    \"seed\": " + to_string(cfg.seed) + ",\n";
    j += "    \"durationSec\": " + jsonNumber(cfg.duration) + ",\n";
    j += "    \"imuRateHz\": " + jsonNumber(cfg.imu_rate) + ",\n";
    j += "    \"depthRateHz\": " + jsonNumber(cfg.depth_rate) + ",\n";
    j += "    \"gtSeededMap\": " + std::string(cfg.gt_seeded_map ? "true" : "false") + ",\n";
    j += "    \"disparityNoisePx\": " + jsonNumber(cfg.disparity_noise_px, "%.4f") + "\n";
    j += "  },\n";
    j += "  \"metrics\": {\n";
    j += "    \"imuSamples\": " + to_string(m.imu_samples) + ",\n";
    j += "    \"depthFrames\": " + to_string(m.depth_frames) + ",\n";
    j += "    \"runtimeSec\": " + jsonNumber(m.runtime_sec, "%.3f") + ",\n";
    j += "    \"initialPosErrM\": " + jsonNumber(m.initial_pos_err_m) + ",\n";
    j += "    \"initialRotErrDeg\": " + jsonNumber(m.initial_rot_err_deg) + ",\n";
    j += "    \"openRmsePosM\": " + jsonNumber(m.open_rmse_pos_m) + ",\n";
    j += "    \"closedRmsePosM\": " + jsonNumber(m.closed_rmse_pos_m) + ",\n";
    j += "    \"openTerminalPosErrM\": " + jsonNumber(m.open_terminal_pos_err_m) + ",\n";
    j += "    \"closedTerminalPosErrM\": " + jsonNumber(m.closed_terminal_pos_err_m) + ",\n";
    j += "    \"openMaxPosErrM\": " + jsonNumber(m.open_max_pos_err_m) + ",\n";
    j += "    \"closedMaxPosErrM\": " + jsonNumber(m.closed_max_pos_err_m) + ",\n";
    j += "    \"openRmseRotDeg\": " + jsonNumber(m.open_rmse_rot_deg) + ",\n";
    j += "    \"closedRmseRotDeg\": " + jsonNumber(m.closed_rmse_rot_deg) + ",\n";
    j += "    \"openTerminalRotErrDeg\": " + jsonNumber(m.open_terminal_rot_err_deg) + ",\n";
    j += "    \"closedTerminalRotErrDeg\": " + jsonNumber(m.closed_terminal_rot_err_deg) + ",\n";
    j += "    \"openTerminalVelErrMps\": " + jsonNumber(m.open_terminal_vel_err_mps) + ",\n";
    j += "    \"closedTerminalVelErrMps\": " + jsonNumber(m.closed_terminal_vel_err_mps) + ",\n";
    j += "    \"updateAttempts\": " + to_string(m.update_attempts) + ",\n";
    j += "    \"updateSuccesses\": " + to_string(m.update_successes) + ",\n";
    j += "    \"updateFailures\": " + to_string(m.update_failures) + ",\n";
    j += "    \"updateSuccessRatio\": " + jsonNumber(m.update_success_ratio) + ",\n";
    j += "    \"totalCandidates\": " + to_string(m.total_candidates) + ",\n";
    j += "    \"totalAssociated\": " + to_string(m.total_associated) + ",\n";
    j += "    \"totalInliers\": " + to_string(m.total_inliers) + ",\n";
    j += "    \"inlierRatioOfCandidates\": " + jsonNumber(m.inlier_ratio_of_candidates) + ",\n";
    j += "    \"inlierRatioOfAssociated\": " + jsonNumber(m.inlier_ratio_of_associated) + ",\n";
    j += "    \"associationRatio\": " + jsonNumber(m.association_ratio) + ",\n";
    j += "    \"meanIterationsPerAttempt\": " + jsonNumber(m.mean_iterations_per_attempt, "%.4f") + ",\n";
    j += "    \"meanUpdateMs\": " + jsonNumber(m.mean_update_ms, "%.3f") + ",\n";
    j += "    \"mapPointsFirstFrame\": " + to_string(m.map_points_first_frame) + ",\n";
    j += "    \"mapPointsFinal\": " + to_string(m.map_points_final) + ",\n";
    j += "    \"mapInsertions\": " + to_string(m.map_insertions) + ",\n";
    j += "    \"mapInsertionFrames\": " + to_string(m.map_insertion_frames) + ",\n";
    j += "    \"treeValid\": " + std::string(m.tree_valid ? "true" : "false") + ",\n";
    j += "    \"treeHeight\": " + to_string(m.tree_height) + ",\n";
    j += "    \"treeStoredNodes\": " + to_string(m.tree_stored_nodes) + ",\n";
    j += "    \"treeRebuilds\": " + to_string(m.tree_rebuilds) + ",\n";
    j += "    \"anchorNormalMedianErrDegEvalOnly\": " + jsonNumber(m.anchor_normal_median_err_deg) + "\n";
    j += "  }\n";
    j += "}\n";
    return j;
}

}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_NativeBridge_runSyntheticSlamSelfTest(JNIEnv* env, jclass /*clazz*/) {
    try {
        using namespace xunjing::slam::pipeline;
        const SyntheticConfig cfg = defaultSyntheticConfig();
        const RunResult result = runSynthetic(cfg, false);
        const std::string json = buildSelfTestJson(cfg, result.metrics);
        return env->NewStringUTF(json.c_str());
    } catch (const std::exception& e) {
        const std::string json = buildErrorJson(std::string("std::exception: ") + e.what());
        return env->NewStringUTF(json.c_str());
    } catch (...) {
        const std::string json = buildErrorJson("unknown native exception");
        return env->NewStringUTF(json.c_str());
    }
}
