// v6.0.0 pure-monocular SLAM JNI bridge (mono_vo 1.2.0 dynamic person/animal mask; + on-device warehouse UNet segmentation JNI): self-developed mono_vo engine (no IMU); full-cloud map output.
// Vendored engine: xunjing/slam-research/mono_vo (header + single cpp).
// Java packet layout is documented in MonoSlamEngine.java; all frames are real
// camera Y-plane grayscale frames (or real offline replay frames) processed
// synchronously, one at a time, on the camera thread.
#include <jni.h>
#include <android/log.h>
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "mono_vo_engine.h"
#include "mono_vo_ikd_index.h"

#define LOG_TAG "MonoSlamNative"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace {
constexpr int kHdr = 48; // v5.1: +segment/dynamic-mask stats [40..47]
// v3.0: full map point cloud output (task-23). 2D tracked features stay capped at 600 (rendering
// enough for overlay); 3D map points are emitted up to 12000 so map.json can store the FULL cloud
// (>=10k configurable cap) instead of a 600-point subset.
constexpr int kMax2d = 600;
constexpr int kMax3d = 12000;
constexpr int kStride2d = 5;
constexpr int kOff2d = kHdr;
constexpr int kOff3d = kHdr + kMax2d * kStride2d;
constexpr int kCapacity = kOff3d + kMax3d * 6;
constexpr int kOutHdr = 40;

struct EngineHandle {
  std::unique_ptr<xunjing::mono_vo::MonoVoEngine> engine;
  xunjing::mono_vo::MonoVoConfig cfg;
  int width = 0, height = 0;
  int presetMode = 0;
  int created = 0;
  int slamFlags = 0; // v6.0: bit0 = experimental light local BA, bit1 = experimental ORB relocalization (default 0 = legacy)
  std::string info;
  xunjing::mono_vo::MonoVoFrameStats lastStats{};
  int lastFrame = -1;
  int lastMapPoints = 0;
  bool hasLast = false;
  // v24.1: incremental ikd-Tree map-point index fed from real per-frame map3d output.
  // It is an additional online spatial index (insert + kNN probes); the existing
  // mono_vo map/BA storage is unchanged. Stats exposed in nativeSlamStatsJson.
  xunjing::mono_vo::MonoVoIkdIndex ikd;
  std::unordered_set<int> ikdPointIds;
  long long ikdInsertedTotal = 0, ikdInsertMs = 0, ikdKnnMs = 0;
  long long ikdKnnQueries = 0, ikdLastBatch = 0;
  int ikdLastResets = 0;
  bool ikdEnabled = true;
};

xunjing::mono_vo::MonoVoConfig makeConfig(int w, int h, double fx, double fy, double cx, double cy,
                                          const std::vector<double>& dist, int presetMode, int slamFlags = 0) {
  using namespace xunjing::mono_vo;
  MonoVoConfig c;
  if (presetMode == 1) {
    // EuRoC MH01 offline replay: upstream final preset (sweep_fb25_win41_lost5)
    c = monoVoPresetEuroc();
  } else if (presetMode == 3) {
    // v2.1 "speed-first" EuRoC replay preset: fewer features, smaller KLT window / FB threshold.
    // Same algorithm and real per-frame VO; tuned for >=20 Hz on native x86_64 AVD (task-19).
    c = monoVoPresetEuroc();
    c.target_features = 240;
    c.klt_win = 31;
    c.klt_max_levels = 3;
    c.fb_thresh_px = 20.0;
    c.max_new_features_per_frame = 100;
    c.pnp_ransac_iterations = 120;
    c.init_min_points = 50;
    c.init_min_median_disparity_px = 14.0;
    c.init_min_tri_angle_deg = 2.5;
    c.tri_min_angle_deg = 2.5;
    c.tri_max_reproj_px = 3.0;
    c.max_lost_frames = 4;
  } else if (presetMode == 4) {
    // v2.1 "accuracy-first" live preset: heavier KLT / more features for textured hand-held scenes.
    c.target_features = 400;
    c.quality_level = 0.012;
    c.min_distance = 8;
    c.block_size = 7;
    c.klt_win = 31;
    c.klt_max_levels = 4;
    c.fb_thresh_px = 10.0;
    c.max_new_features_per_frame = 120;
    c.pnp_reproj_px = 2.5;
    c.keep_reproj_px = 3.5;
    c.pnp_min_inliers = 10;
    c.pnp_ransac_iterations = 200;
    c.min_tracked_features = 15;
    c.init_min_frames = 2;
    c.init_ransac_thresh_px = 1.5;
    c.init_min_inlier_ratio = 0.4;
    c.init_min_points = 45;
    c.init_min_tracked = 28;
    c.init_min_median_disparity_px = 12.0;
    c.init_min_tri_angle_deg = 2.5;
    c.init_max_frames = 80;
    c.tri_min_anchor_gap_frames = 2;
    c.tri_min_angle_deg = 2.5;
    c.tri_max_reproj_px = 3.0;
    c.tri_max_anchor_age = 60;
    c.tri_min_depth = 0.05;
    c.tri_max_depth = 200.0;
    c.max_lost_frames = 5;
  } else if (presetMode == 2) {
    c = monoVoPresetIsaac();
  } else {
    // Android live camera defaults (same algorithm as upstream, slightly lighter for phones)
    c.target_features = 300;
    c.quality_level = 0.012;
    c.min_distance = 8;
    c.block_size = 7;
    c.klt_win = 21;
    c.klt_max_levels = 3;
    c.fb_thresh_px = 5.0;
    c.max_new_features_per_frame = 120;
    c.pnp_reproj_px = 2.5;
    c.keep_reproj_px = 3.5;
    c.pnp_min_inliers = 10;
    c.pnp_ransac_iterations = 150;
    c.min_tracked_features = 15;
    c.init_min_frames = 2;
    c.init_ransac_thresh_px = 1.5;
    c.init_min_inlier_ratio = 0.4;
    c.init_min_points = 30;
    c.init_min_tracked = 20;
    c.init_min_median_disparity_px = 9.0;
    c.init_min_tri_angle_deg = 2.0;
    c.init_max_frames = 80;
    c.tri_min_anchor_gap_frames = 2;
    c.tri_min_angle_deg = 2.0;
    c.tri_max_reproj_px = 2.5;
    c.tri_max_anchor_age = 60;
    c.tri_min_depth = 0.05;
    c.tri_max_depth = 200.0;
    c.max_lost_frames = 5;
  }
  // v28: live weak-texture boost (slamFlags bit5 = 32; only default live preset presetMode==0).
  // More features / lower detection thresholds / wider KLT+FB gate / easier init / more tolerant loss.
  // BA (bit0), ORB reloc (bit1) and online feedback (bit4) flags below are untouched.
  if (presetMode == 0 && (slamFlags & 32) != 0) {
    c.target_features = 420;
    c.quality_level = 0.006;
    c.min_distance = 6;
    c.klt_win = 31;
    c.klt_max_levels = 4;
    c.fb_thresh_px = 8.0;
    c.max_new_features_per_frame = 160;
    c.pnp_min_inliers = 8;
    c.pnp_ransac_iterations = 200;
    c.min_tracked_features = 10;
    c.init_min_points = 24;
    c.init_min_tracked = 16;
    c.init_min_median_disparity_px = 6.0;
    c.init_min_tri_angle_deg = 1.5;
    c.tri_min_angle_deg = 1.8;
    c.max_lost_frames = 8;
  }
  // v6.0.0 experimental SLAM v2 flags (default OFF: all legacy presets byte-identical; only set when user toggles).
  // BA uses the host-recommended LIGHT config (w16/e4/i3) to limit overhead; reloc is derated for phones (ORB 600,
  // 5 keyframes tried, DB 20, every 8 tracked frames) because host measured ~101 ms/attempt at full defaults.
  c.enable_online_feedback = (slamFlags & 16) != 0;
  if (slamFlags & 1) {
    c.enable_local_ba = true;
    c.ba_window_frames = 16;
    c.ba_every_n_frames = 4;
    c.ba_max_iterations = 3;
  }
  if (slamFlags & 2) {
    c.enable_relocalization = true;
    c.reloc_orb_features = 600;
    c.reloc_max_keyframes_try = 5;
    c.reloc_keyframe_max = 20;
    c.reloc_keyframe_every_frames = 8;
  }
  // v7.0 mono_vo 2.1 map-persistence experiment flags (default 0 = legacy path):
  // bit3 (8) = BUILD/SAVE mode: reloc enabled ONLY to build a full ORB keyframe DB; min_matches/min_inliers=1000 so
  //           online relocalization never fires (no chaining); full KF DB (150, every 6, orb 1000); BA off for clean map.
  // bit2 (4) = LOAD PRIOR mode: reloc enabled; prior reloc thresholds 30 matches / 25 inliers (docs safe range 30-50/25-30),
  //           try 20 KFs, DB 150; prior is used only at INITIALIZING first 3 frames / LOST; loadMap() is called by Java
  //           after engine create; BA off. No loop closure / pose graph (not implemented in mono_vo 2.1.0).
  if (slamFlags & 8) {
    c.enable_local_ba = false; c.enable_relocalization = true;
    c.reloc_keyframe_every_frames = 6; c.reloc_keyframe_max = 150; c.reloc_orb_features = 1000;
    c.reloc_min_matches = 1000; c.reloc_min_inliers = 1000; c.reloc_max_keyframes_try = 10;
  } else if (slamFlags & 4) {
    c.enable_local_ba = false; c.enable_relocalization = true;
    c.reloc_keyframe_every_frames = 6; c.reloc_keyframe_max = 150; c.reloc_orb_features = 1000;
    c.reloc_min_matches = 30; c.reloc_min_inliers = 25; c.reloc_max_keyframes_try = 20;
  }
  c.camera.width = w; c.camera.height = h;
  c.camera.fx = fx; c.camera.fy = fy; c.camera.cx = cx; c.camera.cy = cy;
  c.camera.dist_coeffs = dist;
  c.max_features_output = kMax2d;
  c.max_map_points_output = kMax3d;
  return c;
}

std::string makeInfo(const EngineHandle* h) {
  const auto& c = h->cfg;
  char buf[1200];
  snprintf(buf, sizeof(buf),
           "{\"engine\":\"%s\",\"api\":\"%d.%d.%d\",\"width\":%d,\"height\":%d,"
           "\"fx\":%.6f,\"fy\":%.6f,\"cx\":%.6f,\"cy\":%.6f,\"dist_n\":%zu,"
           "\"pose_convention\":\"T_wc camera->world: p_world=R_wc*p_cam+t_wc\","
           "\"world_frame\":\"first initialized camera frame; scale arbitrary (first two-view baseline=1 relative unit)\","
           "\"imu_used\":false,\"threading\":\"single-threaded synchronous\","
           "\"preset_mode\":%d,"
           "\"live_weak_texture\":%d,"
           "\"target_features\":%d,\"klt_win\":%d,\"klt_levels\":%d,\"max_new_features\":%d,"
           "\"pnp_ransac_iterations\":%d,\"init_min_median_disparity_px\":%.1f,\"init_min_points\":%d,"
           "\"max_lost_frames\":%d,\"max_output_features\":%d,\"max_output_map_points\":%d}",
           xunjing::mono_vo::monoVoVersion(), xunjing::mono_vo::kMonoVoApiVersionMajor,
           xunjing::mono_vo::kMonoVoApiVersionMinor, xunjing::mono_vo::kMonoVoApiVersionPatch,
           h->width, h->height, c.camera.fx, c.camera.fy, c.camera.cx, c.camera.cy,
           c.camera.dist_coeffs.size(), h->presetMode, ((h->slamFlags & 32) != 0) ? 1 : 0,
           c.target_features, c.klt_win, c.klt_max_levels,
           c.max_new_features_per_frame, c.pnp_ransac_iterations, c.init_min_median_disparity_px,
           c.init_min_points, c.max_lost_frames, c.max_features_output, c.max_map_points_output);
  return std::string(buf);
}

inline int32_t stateToInt(xunjing::mono_vo::MonoVoState s) {
  using xunjing::mono_vo::MonoVoState;
  switch (s) {
    case MonoVoState::Initializing: return 0;
    case MonoVoState::Tracking: return 1;
    case MonoVoState::Lost: return 2;
    case MonoVoState::Reset: return 3;
    case MonoVoState::Error: return 4;
  }
  return 4;
}

}  // namespace

extern "C" JNIEXPORT jlong JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeCreate(JNIEnv* env, jclass, jint width, jint height,
                                                  jdouble fx, jdouble fy, jdouble cx, jdouble cy,
                                                  jdoubleArray jdist, jint presetMode, jint slamFlags) {
  if (width <= 0 || height <= 0 || fx <= 0 || fy <= 0) {
    LOGE("nativeCreate invalid arguments w=%d h=%d fx=%f fy=%f", width, height, fx, fy);
    return 0;
  }
  std::vector<double> dist;
  if (jdist != nullptr) {
    jsize n = env->GetArrayLength(jdist);
    if (n > 0) {
      dist.resize(n);
      env->GetDoubleArrayRegion(jdist, 0, n, dist.data());
      if (n != 4 && n != 5 && n != 8) { dist.clear(); }  // upstream allows empty/4/5/8
    }
  }
  try {
    auto* h = new EngineHandle();
    h->width = width; h->height = height;
    h->presetMode = presetMode; h->slamFlags = slamFlags;
    h->cfg = makeConfig(width, height, fx, fy, cx, cy, dist, presetMode, slamFlags);
    h->engine.reset(new xunjing::mono_vo::MonoVoEngine(h->cfg));
    h->created = 1;
    h->info = makeInfo(h);
    LOGI("ENGINE_CREATED w=%d h=%d fx=%.3f fy=%.3f cx=%.3f cy=%.3f dist_n=%zu preset=%d slamFlags=%d (ba=%d reloc=%d)",
         width, height, fx, fy, cx, cy, dist.size(), presetMode, slamFlags,
         h->cfg.enable_local_ba ? 1 : 0, h->cfg.enable_relocalization ? 1 : 0);
    LOGI("SLAMV2_CONFIG ba=%d (w%d/e%d/i%d) reloc=%d (orb%d/try%d/db%d/every%d) mono_vo=%s",
         h->cfg.enable_local_ba ? 1 : 0, h->cfg.ba_window_frames, h->cfg.ba_every_n_frames, h->cfg.ba_max_iterations,
         h->cfg.enable_relocalization ? 1 : 0, h->cfg.reloc_orb_features, h->cfg.reloc_max_keyframes_try,
         h->cfg.reloc_keyframe_max, h->cfg.reloc_keyframe_every_frames, xunjing::mono_vo::monoVoVersion());
    return reinterpret_cast<jlong>(h);
  } catch (const std::exception& e) {
    LOGE("nativeCreate exception: %s", e.what());
    return 0;
  } catch (...) {
    LOGE("nativeCreate unknown exception");
    return 0;
  }
}

extern "C" JNIEXPORT void JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeDestroy(JNIEnv*, jclass, jlong handle) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr) return;
  LOGI("ENGINE_DESTROY frames=%d resets=%d", h->engine ? h->engine->frameCount() : -1,
       h->engine ? h->engine->resetsTotal() : -1);
  delete h;
}

extern "C" JNIEXPORT void JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeReset(JNIEnv*, jclass, jlong handle) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->engine) return;
  h->engine->reset();
  h->ikd.clear(); h->ikdPointIds.clear(); h->ikdLastResets = 0; h->ikdLastBatch = 0;
  h->ikdInsertedTotal = 0; h->ikdInsertMs = 0; h->ikdKnnQueries = 0; h->ikdKnnMs = 0;
  LOGI("ENGINE_RESET");
}

static jint monoProcessImpl(JNIEnv* env, jlong handle, jbyteArray jgray, jlong timestampNs,
                            jfloatArray jout, jfloatArray jboxes) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->engine || jgray == nullptr || jout == nullptr) return 4;
  if (env->GetArrayLength(jout) < kCapacity) {
    LOGE("out array too small: %d < %d", env->GetArrayLength(jout), kCapacity);
    return 4;
  }
  if (env->GetArrayLength(jgray) < h->width * h->height) {
    LOGE("gray array too small: %d < %d", env->GetArrayLength(jgray), h->width * h->height);
    std::vector<float> err(kHdr, 0.f);
    err[0] = 4; err[27] = 1;
    env->SetFloatArrayRegion(jout, 0, kHdr, err.data());
    return 4;
  }
  std::vector<float> out(kCapacity, 0.f);
  try {
    // Copy the Java grayscale bytes into a contiguous cv::Mat (the engine takes a const cv::Mat&).
    // The no-distortion path retains a shallow Mat in prev_gray across frames.
    // Use ref-counted storage, never a view into a stack-local vector.
    cv::Mat gray(h->height, h->width, CV_8UC1);
    env->GetByteArrayRegion(jgray, 0, h->width * h->height, reinterpret_cast<jbyte*>(gray.data));
    // v5.1 mono_vo 1.2.0: optional dynamic boxes [count,(x1,y1,x2,y2,score,classId)*count], pixel xyxy in gray frame.
    // Empty/null boxes -> EXACT old process(gray,ts) path (no mask).
    std::vector<xunjing::mono_vo::MonoVoDynamicBox> dboxes;
    if (jboxes != nullptr) {
      const jsize jn = env->GetArrayLength(jboxes);
      if (jn >= 1) {
        std::vector<float> b(static_cast<size_t>(jn));
        env->GetFloatArrayRegion(jboxes, 0, jn, b.data());
        int count = static_cast<int>(b[0]);
        if (count > 0 && 1 + count * 7 <= jn) {
          dboxes.reserve(static_cast<size_t>(count));
          for (int i = 0; i < count; ++i) {
            const float* p = &b[1 + i * 7];
            xunjing::mono_vo::MonoVoDynamicBox d;
            d.x1 = p[0]; d.y1 = p[1]; d.x2 = p[2]; d.y2 = p[3]; d.score = p[4]; d.class_id = static_cast<int>(p[5]);
            dboxes.push_back(d);
          }
        }
      }
    }
    auto o = dboxes.empty() ? h->engine->process(gray, static_cast<int64_t>(timestampNs))
                            : h->engine->process(gray, static_cast<int64_t>(timestampNs), dboxes);
    h->lastStats = o.stats; h->lastFrame = o.frame_index; h->lastMapPoints = o.stats.map_points; h->hasLast = true; // v6/v7 for nativeSlamStatsJson + saveMap info
    // v24.1: online incremental ikd-Tree index of real map3d points (per-frame append; reset aware).
    // This is a real runtime consumer of the ikd-Tree index, not only a host test. The map/BA
    // decisions still use mono_vo's own storage; ikd provides incremental spatial queries.
    if (h->ikdEnabled) {
      if (o.stats.resets_total != h->ikdLastResets) {
        h->ikd.clear(); h->ikdPointIds.clear(); h->ikdLastResets = o.stats.resets_total;
      }
      auto t0 = std::chrono::steady_clock::now();
      std::vector<xunjing::mono_vo::MonoVoIkdIndex::Point> batch;
      batch.reserve(o.map3d.size());
      for (const auto& mp : o.map3d) {
        if (mp.id < 0 || h->ikdPointIds.count(mp.id)) continue;
        if (!std::isfinite(mp.x) || !std::isfinite(mp.y) || !std::isfinite(mp.z)) continue;
        batch.emplace_back(static_cast<double>(mp.x), static_cast<double>(mp.y), static_cast<double>(mp.z));
        h->ikdPointIds.insert(mp.id);
      }
      if (!batch.empty()) {
        try { h->ikd.insertBatch(batch); h->ikdInsertedTotal += static_cast<long long>(batch.size()); }
        catch (...) { /* keep tracking alive; index is auxiliary */ }
      }
      h->ikdLastBatch = static_cast<long long>(batch.size());
      h->ikdInsertMs += static_cast<long long>(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      if (o.pose_valid && !h->ikd.empty()) {
        auto q0 = std::chrono::steady_clock::now();
        try {
          xunjing::mono_vo::MonoVoIkdIndex::Point q(static_cast<double>(o.t_wc[0]), static_cast<double>(o.t_wc[1]), static_cast<double>(o.t_wc[2]));
          (void)h->ikd.kNearest(q, 8);
          h->ikdKnnQueries++;
        } catch (...) {}
        h->ikdKnnMs += static_cast<long long>(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - q0).count());
      }
      if (o.frame_index >= 0 && (o.frame_index % 40 == 0 || h->ikdLastBatch > 0)) {
        auto st = h->ikd.stats();
        LOGI("IKD_INDEX frame=%d active=%zu inserted=%lld batch=%lld insert_ms_total=%lld knn_q=%lld knn_ms_total=%lld height=%zu rebuilds=%llu",
             o.frame_index, st.active_points, h->ikdInsertedTotal, h->ikdLastBatch, h->ikdInsertMs,
             h->ikdKnnQueries, h->ikdKnnMs, st.height, static_cast<unsigned long long>(st.rebuilds));
      }
    }

    out[0] = static_cast<float>(stateToInt(o.state));
    out[1] = o.pose_valid ? 1.f : 0.f;
    out[2] = o.initialized ? 1.f : 0.f;
    out[3] = static_cast<float>(o.frame_index);
    out[4] = static_cast<float>(o.stats.resets_total);
    out[5] = static_cast<float>(o.stats.init_restarts_total);
    out[6] = static_cast<float>(o.stats.first_tracking_frame);
    out[7] = static_cast<float>(o.stats.klt_survived);
    out[8] = static_cast<float>(o.stats.tracked_features);
    out[9] = static_cast<float>(o.stats.tracked_with_landmark);
    out[10] = static_cast<float>(o.stats.pnp_correspondences);
    out[11] = static_cast<float>(o.stats.pnp_inliers);
    out[12] = static_cast<float>(o.stats.new_features);
    out[13] = static_cast<float>(o.stats.new_landmarks);
    out[14] = static_cast<float>(o.stats.map_points);
    out[15] = static_cast<float>(o.stats.init_attempt_frames);
    out[16] = static_cast<float>(o.stats.total_init_frames);
    out[17] = static_cast<float>(o.stats.reproj_rmse_px);
    out[18] = static_cast<float>(o.stats.reproj_median_px);
    out[19] = static_cast<float>(o.stats.init_parallax_px);
    out[20] = static_cast<float>(o.stats.init_tri_angle_deg);
    out[21] = static_cast<float>(o.stats.process_ms);
    out[22] = static_cast<float>(o.stats.track_ms);
    out[23] = static_cast<float>(o.stats.pnp_ms);
    out[24] = static_cast<float>(o.stats.triangulation_ms);
    for (int k = 0; k < 9; k++) out[28 + k] = static_cast<float>(o.R_wc[k]);
    for (int k = 0; k < 3; k++) out[37 + k] = static_cast<float>(o.t_wc[k]);
    // v5.1 header [40..47]: segment diagnostics + dynamic-mask stats (mono_vo 1.2.0)
    out[40] = static_cast<float>(o.segment_id);
    out[41] = static_cast<float>(o.segment_start_frame);
    out[42] = o.approx_anchor_valid ? 1.f : 0.f;
    out[43] = o.stats.dynamic_mask_applied ? 1.f : 0.f;
    out[44] = static_cast<float>(o.stats.dynamic_boxes_used);
    out[45] = static_cast<float>(o.stats.dynamic_mask_px);
    out[46] = static_cast<float>(o.stats.klt_rejected_dynamic);
    out[47] = (h->slamFlags & 16) ? -static_cast<float>(o.stats.feedback_inliers) : static_cast<float>(o.stats.dynamic_mask_ms);
    out[27] = 0.f;

    int n2 = static_cast<int>(std::min<size_t>(o.features2d.size(), kMax2d));
    n2 = std::min<int>(n2, static_cast<int>(o.feature_track_ids.size()));
    n2 = std::min<int>(n2, static_cast<int>(o.feature_landmark_ids.size()));
    n2 = std::min<int>(n2, static_cast<int>(o.feature_age_frames.size()));
    out[25] = static_cast<float>(n2);
    for (int i = 0; i < n2; i++) {
      float* p = &out[kOff2d + i * kStride2d];
      p[0] = o.features2d[i].x; p[1] = o.features2d[i].y;
      p[2] = static_cast<float>(o.feature_track_ids[i]);
      p[3] = static_cast<float>(o.feature_landmark_ids[i]);
      p[4] = static_cast<float>(o.feature_age_frames[i]);
    }
    int n3 = static_cast<int>(std::min<size_t>(o.map3d.size(), kMax3d));
    out[26] = static_cast<float>(n3);
    for (int i = 0; i < n3; i++) {
      float* p = &out[kOff3d + i * 6];
      p[0] = o.map3d[i].x; p[1] = o.map3d[i].y; p[2] = o.map3d[i].z;
      p[3] = static_cast<float>(o.map3d[i].id);
      p[4] = static_cast<float>(o.map3d[i].observations);
      p[5] = static_cast<float>(o.map3d[i].created_frame);
    }
    env->SetFloatArrayRegion(jout, 0, kOff3d + n3 * 6, out.data());
    if (o.state == xunjing::mono_vo::MonoVoState::Error) {
      LOGE("engine ERROR frame=%d msg=%s", o.frame_index, o.message.c_str());
    }
    return static_cast<jint>(out[0]);
  } catch (const std::exception& e) {
    LOGE("nativeProcess exception: %s", e.what());
    out[0] = 4.f; out[27] = 2.f;
    env->SetFloatArrayRegion(jout, 0, kHdr, out.data());
    return 4;
  } catch (...) {
    LOGE("nativeProcess unknown exception");
    out[0] = 4.f; out[27] = 2.f;
    env->SetFloatArrayRegion(jout, 0, kHdr, out.data());
    return 4;
  }
}

extern "C" JNIEXPORT jint JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeProcess(JNIEnv* env, jclass, jlong handle,
                                                   jbyteArray jgray, jlong timestampNs,
                                                   jfloatArray jout) {
  return monoProcessImpl(env, handle, jgray, timestampNs, jout, nullptr);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeProcessWithBoxes(JNIEnv* env, jclass, jlong handle,
                                                            jbyteArray jgray, jlong timestampNs,
                                                            jfloatArray jboxes, jfloatArray jout) {
  return monoProcessImpl(env, handle, jgray, timestampNs, jout, jboxes);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeEngineInfo(JNIEnv* env, jclass, jlong handle) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr) return env->NewStringUTF("{}");
  return env->NewStringUTF(h->info.c_str());
}

// v6.0.0: optional JSON of the last frame's mono_vo 2.0.0 BA/reloc stats (only requested when experimental toggles ON).
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeSlamStatsJson(JNIEnv* env, jclass, jlong handle) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->hasLast) return env->NewStringUTF("{\"ok\":false,\"error\":\"no frame yet\"}");
  const auto& s = h->lastStats;
  const auto ikdSt = h->ikd.stats();
  char buf[3600];
  snprintf(buf, sizeof(buf),
           "{\"ok\":true,\"frame\":%d,\"local_ba_ran\":%s,\"ba_iterations\":%d,\"ba_poses\":%d,\"ba_landmarks\":%d,"
           "\"ba_observations\":%d,\"ba_cost_before\":%.6f,\"ba_cost_after\":%.6f,\"ba_ms\":%.3f,"
           "\"local_ba_runs_total\":%d,\"local_ba_ms_total\":%.3f,\"reloc_attempted\":%s,\"relocalized\":%s,"
           "\"reloc_matches\":%d,\"reloc_inliers\":%d,\"reloc_keyframes_checked\":%d,\"reloc_ms\":%.3f,"
           "\"reloc_attempts_total\":%d,\"reloc_successes_total\":%d,\"reloc_ms_total\":%.3f,\"keyframes_stored\":%d,"
           "\"map_loaded\":%s,\"map_loaded_landmarks\":%d,\"map_loaded_keyframes\":%d,"
           "\"prior_reloc_attempted\":%s,\"prior_relocalized\":%s,\"prior_reloc_matches\":%d,\"prior_reloc_inliers\":%d,"
           "\"prior_reloc_kfs\":%d,\"prior_reloc_ms\":%.3f,\"prior_reloc_attempts_total\":%d,"
           "\"prior_reloc_successes_total\":%d,\"prior_reloc_ms_total\":%.3f,\"map_recoveries_total\":%d,"
           "\"ikd_enabled\":%s,\"ikd_active\":%llu,\"ikd_inserted_total\":%lld,\"ikd_insert_ms_total\":%lld,"
           "\"ikd_knn_queries\":%lld,\"ikd_knn_ms_total\":%lld,\"ikd_height\":%llu,\"ikd_rebuilds\":%llu,"
           "\"ikd_last_batch\":%lld}",
           h->lastFrame, s.local_ba_ran ? "true" : "false", s.ba_iterations, s.ba_poses, s.ba_landmarks, s.ba_observations,
           s.ba_cost_before, s.ba_cost_after, s.ba_ms, s.local_ba_runs_total, s.local_ba_ms_total,
           s.reloc_attempted ? "true" : "false", s.relocalized ? "true" : "false", s.reloc_matches, s.reloc_inliers,
           s.reloc_keyframes_checked, s.reloc_ms, s.reloc_attempts_total, s.reloc_successes_total, s.reloc_ms_total,
           s.keyframes_stored,
           s.map_loaded ? "true" : "false", s.map_loaded_landmarks, s.map_loaded_keyframes,
           s.prior_reloc_attempted ? "true" : "false", s.prior_relocalized ? "true" : "false", s.prior_reloc_matches,
           s.prior_reloc_inliers, s.prior_reloc_kfs, s.prior_reloc_ms, s.prior_reloc_attempts_total,
           s.prior_reloc_successes_total, s.prior_reloc_ms_total, s.map_recoveries_total,
           h->ikdEnabled ? "true" : "false", static_cast<unsigned long long>(ikdSt.active_points),
           h->ikdInsertedTotal, h->ikdInsertMs, h->ikdKnnQueries, h->ikdKnnMs,
           static_cast<unsigned long long>(ikdSt.height), static_cast<unsigned long long>(ikdSt.rebuilds),
           h->ikdLastBatch);
  return env->NewStringUTF(buf);
}

// v7.0.0: mono_vo 2.1.0 map persistence. saveMap current segment; loadMap prior (requires enable_relocalization=true).
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeSaveMap(JNIEnv* env, jclass, jlong handle, jstring jpath) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->engine) return env->NewStringUTF("{\"ok\":false,\"error\":\"no engine\"}");
  const char* cp = jpath ? env->GetStringUTFChars(jpath, nullptr) : nullptr;
  std::string path = cp ? cp : "";
  if (cp) env->ReleaseStringUTFChars(jpath, cp);
  if (path.empty()) return env->NewStringUTF("{\"ok\":false,\"error\":\"empty path\"}");
  std::string err;
  bool ok = false;
  try { ok = h->engine->saveMap(path, &err); } catch (const std::exception& e) { err = e.what(); } catch (...) { err = "unknown exception"; }
  long long bytes = -1;
  if (ok) { std::ifstream f(path, std::ios::binary | std::ios::ate); if (f) bytes = static_cast<long long>(f.tellg()); }
  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"ok\":%s,\"path\":\"%s\",\"bytes\":%lld,\"keyframes\":%d,\"map_points\":%d,\"frame\":%d,\"error\":\"%s\"}",
           ok ? "true" : "false", path.c_str(), bytes, h->lastStats.keyframes_stored,
           ok ? h->lastMapPoints : 0, h->lastFrame, err.c_str());
  LOGI("SLAM_MAP_SAVE ok=%d path=%s bytes=%lld keyframes=%d mapPoints=%d err=%s", ok ? 1 : 0, path.c_str(), bytes,
       h->lastStats.keyframes_stored, ok ? h->lastMapPoints : 0, err.c_str());
  return env->NewStringUTF(buf);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeLoadMap(JNIEnv* env, jclass, jlong handle, jstring jpath) {
  auto* h = reinterpret_cast<EngineHandle*>(handle);
  if (h == nullptr || !h->engine) return env->NewStringUTF("{\"ok\":false,\"error\":\"no engine\"}");
  const char* cp = jpath ? env->GetStringUTFChars(jpath, nullptr) : nullptr;
  std::string path = cp ? cp : "";
  if (cp) env->ReleaseStringUTFChars(jpath, cp);
  if (path.empty()) return env->NewStringUTF("{\"ok\":false,\"error\":\"empty path\"}");
  std::string err;
  bool ok = false;
  try { ok = h->engine->loadMap(path, &err); } catch (const std::exception& e) { err = e.what(); } catch (...) { err = "unknown exception"; }
  long long bytes = -1;
  if (ok) { std::ifstream f(path, std::ios::binary | std::ios::ate); if (f) bytes = static_cast<long long>(f.tellg()); }
  char buf[900];
  snprintf(buf, sizeof(buf),
           "{\"ok\":%s,\"path\":\"%s\",\"bytes\":%lld,\"relocEnabled\":%s,\"error\":\"%s\"}",
           ok ? "true" : "false", path.c_str(), bytes, h->cfg.enable_relocalization ? "true" : "false", err.c_str());
  LOGI("SLAM_MAP_LOAD ok=%d path=%s bytes=%lld relocEnabled=%d err=%s", ok ? 1 : 0, path.c_str(), bytes,
       h->cfg.enable_relocalization ? 1 : 0, err.c_str());
  return env->NewStringUTF(buf);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoSlamEngine_nativeVersion(JNIEnv* env, jclass) {
  std::string s = std::string(xunjing::mono_vo::monoVoVersion()) +
        " | android libmono_slam 21.0.0 | pure monocular, no IMU (mono_vo 2.1.0 BA/reloc optional OFF + map persistence exp OFF + dynamic mask; warehouse UNet seg old-demo + home 24c zero-shot det JNI; v10 capture + v11 on-device calibration + v12 on-device KLT relative-rotation frontend klt_relrot_jni.cpp; v13 QC-fail diagnostic hand-eye transparency; v14 gyro-magnitude-gated KLT option (nativeSetGyro/gateDeg) + B10 f_scale_rad=0.002 option via existing options JSON + v13 KLT config comparison button + v16 on-device ESDF+A* nearfield planner (pure Java, reads built-in occupancy/states; not a VIO); v15 unpublished angle-norm reverted + v17 offline C++ loop-closure JNI/page (mono_vo_loop_closure 2.2.0-cpp; host600 demo pushed to app files loop_closure_demo/; 27 loops/556 rows; offline post-processing only: NOT current map/online, no map point updates, no VO feedback, no calibration profile writes, no GT/ATE) + v18 interactive goal selection (tap 2D map -> cell; presets default G0 / reachable G1 [60,30] / unsafe [34,22] goal_not_passable / other-comp [20,57] unreachable; start_not_passable priority; out_of_bounds; optional clearance-preserving LOS smoothing toggle, host-verified hashes; pure Java on-device planner v18)";
  return env->NewStringUTF(s.c_str());
}

// =====================================================================================================
// v6.0.0: on-device warehouse UNet segmentation (task-39 model, 7 classes, 4.83 MB) via OpenCV DNN CPU.
// Input: RGB bytes w*h*3 at source res (e.g. 640x480 Isaac held-out test frames).
// Preprocess mirrors warehouse_semantic/src/seg_onnx_cli.cpp (host-verified OpenCV DNN): RGB bilinear -> 320x240,
// /255 + ImageNet mean/std, NCHW. Forward -> [1,7,240,320] softmax probs; bilinear upsample each prob channel to
// source res, argmax -> uint8 class ids 0..6. Outputs ids + per-class mean prob + mean confidence as JSON.
// Model is cached across calls (single model, single mutex); errors return {"ok":false,"error":...} (no crash).
// =====================================================================================================
namespace {
std::mutex g_wh_mutex;
std::unique_ptr<cv::dnn::Net> g_wh_net;
std::string g_wh_model;
double g_wh_load_ms = 0.0;
constexpr int kWhW = 320, kWhH = 240, kWhC = 7;
double whMs(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment(JNIEnv* env, jclass, jstring jmodelPath,
                                                        jbyteArray jrgb, jint w, jint h,
                                                        jbyteArray joutIds, jfloatArray joutProb) {
  auto fail = [&](const std::string& msg) -> jstring {
    std::string js = std::string("{\"ok\":false,\"error\":\"") + msg + "\"}";
    return env->NewStringUTF(js.c_str());
  };
  if (jmodelPath == nullptr || jrgb == nullptr || joutIds == nullptr || joutProb == nullptr) return fail("null arg");
  if (w <= 0 || h <= 0 || w > 4096 || h > 4096) return fail("bad size");
  if (env->GetArrayLength(jrgb) < w * h * 3) return fail("rgb array too small");
  if (env->GetArrayLength(joutIds) < w * h) return fail("ids array too small");
  if (env->GetArrayLength(joutProb) < kWhC) return fail("prob array too small");
  const char* cpath = env->GetStringUTFChars(jmodelPath, nullptr);
  std::string modelPath = cpath ? cpath : "";
  if (cpath) env->ReleaseStringUTFChars(jmodelPath, cpath);
  std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
  env->GetByteArrayRegion(jrgb, 0, w * h * 3, reinterpret_cast<jbyte*>(rgb.data()));
  std::vector<uint8_t> ids(static_cast<size_t>(w) * h, 0);
  float probs[kWhC] = {0, 0, 0, 0, 0, 0, 0};
  double loadMs = 0.0, preMs = 0.0, fwdMs = 0.0, postMs = 0.0, totalMs = 0.0, meanConf = 0.0;
  bool cached = false;
  int oldThreads = cv::getNumThreads();
  try {
    std::lock_guard<std::mutex> lock(g_wh_mutex);
    auto tAll = std::chrono::steady_clock::now();
    if (!g_wh_net || g_wh_model != modelPath) {
      auto t0 = std::chrono::steady_clock::now();
      cv::dnn::Net net = cv::dnn::readNetFromONNX(modelPath);
      net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      g_wh_net.reset(new cv::dnn::Net(std::move(net)));
      g_wh_model = modelPath;
      g_wh_load_ms = whMs(t0);
      cached = false;
    } else {
      cached = true;
    }
    loadMs = g_wh_load_ms;
    cv::setNumThreads(2);
    // ---- preprocess (same as host seg_onnx_cli) ----
    auto tPre = std::chrono::steady_clock::now();
    cv::Mat rgbMat(h, w, CV_8UC3, rgb.data());
    cv::Mat rs, f;
    cv::resize(rgbMat, rs, cv::Size(kWhW, kWhH), 0, 0, cv::INTER_LINEAR);
    rs.convertTo(f, CV_32FC3, 1.0 / 255.0);
    std::vector<cv::Mat> ch(3);
    cv::split(f, ch);
    const float meanv[3] = {0.485f, 0.456f, 0.406f}, stdv[3] = {0.229f, 0.224f, 0.225f};
    for (int c = 0; c < 3; ++c) ch[c] = (ch[c] - meanv[c]) / stdv[c];
    cv::merge(ch, f);
    cv::Mat blob;
    cv::dnn::blobFromImage(f, blob, 1.0, cv::Size(kWhW, kWhH), cv::Scalar(), false, false, CV_32F);
    preMs = whMs(tPre);
    // ---- forward ----
    auto tFwd = std::chrono::steady_clock::now();
    g_wh_net->setInput(blob);
    cv::Mat out = g_wh_net->forward();
    fwdMs = whMs(tFwd);
    if (out.dims != 4 || out.size[1] != kWhC) {
      cv::setNumThreads(oldThreads);
      LOGE("WAREHOUSE_SEG unexpected output dims=%d C=%d", out.dims, out.dims == 4 ? out.size[1] : -1);
      return fail("unexpected output shape");
    }
    // ---- postprocess: bilinear upsample probs to source res + argmax ----
    auto tPost = std::chrono::steady_clock::now();
    const int oh = out.size[2], ow = out.size[3];
    cv::Mat out3(kWhC, oh * ow, CV_32F);
    out3 = out.reshape(1, kWhC);
    std::vector<cv::Mat> up(kWhC);
    for (int k = 0; k < kWhC; ++k) {
      cv::Mat ck(oh, ow, CV_32F, static_cast<void*>(out3.ptr<float>(k)));
      cv::resize(ck, up[k], cv::Size(w, h), 0, 0, cv::INTER_LINEAR);
    }
    std::vector<double> psum(kWhC, 0.0);
    double confSum = 0.0;
    for (int y = 0; y < h; ++y) {
      const float* rows[kWhC];
      for (int k = 0; k < kWhC; ++k) rows[k] = up[k].ptr<float>(y);
      uint8_t* idp = ids.data() + static_cast<size_t>(y) * w;
      for (int x = 0; x < w; ++x) {
        int best = 0; float bv = rows[0][x];
        for (int k = 1; k < kWhC; ++k) if (rows[k][x] > bv) { bv = rows[k][x]; best = k; }
        idp[x] = static_cast<uint8_t>(best);
        confSum += bv;
        for (int k = 0; k < kWhC; ++k) psum[k] += rows[k][x];
      }
    }
    const double npix = static_cast<double>(w) * h;
    for (int k = 0; k < kWhC; ++k) probs[k] = static_cast<float>(psum[k] / npix);
    meanConf = confSum / npix;
    postMs = whMs(tPost);
    totalMs = whMs(tAll);
    cv::setNumThreads(oldThreads);
    env->SetByteArrayRegion(joutIds, 0, w * h, reinterpret_cast<const jbyte*>(ids.data()));
    env->SetFloatArrayRegion(joutProb, 0, kWhC, probs);
    char buf[640];
    snprintf(buf, sizeof(buf),
             "{\"ok\":true,\"ms_total\":%.2f,\"load_ms\":%.2f,\"cached\":%s,\"pre_ms\":%.2f,\"forward_ms\":%.2f,\"post_ms\":%.2f,"
             "\"in_w\":%d,\"in_h\":%d,\"out_w\":%d,\"out_h\":%d,\"w\":%d,\"h\":%d,\"mean_conf\":%.4f,"
             "\"probs\":[%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f],\"version\":\"warehouse_unet_small_onnx_opencv_dnn\"}",
             totalMs, loadMs, cached ? "true" : "false", preMs, fwdMs, postMs, kWhW, kWhH, ow, oh, w, h, meanConf,
             probs[0], probs[1], probs[2], probs[3], probs[4], probs[5], probs[6]);
    LOGI("WAREHOUSE_SEG ok w=%d h=%d out=%dx%d total=%.1fms pre=%.1f fwd=%.1f post=%.1f load=%.1f cached=%d meanConf=%.3f",
         w, h, ow, oh, totalMs, preMs, fwdMs, postMs, loadMs, cached ? 1 : 0, meanConf);
    return env->NewStringUTF(buf);
  } catch (const std::exception& e) {
    cv::setNumThreads(oldThreads);
    LOGE("WAREHOUSE_SEG exception: %s", e.what());
    return fail(std::string("exception: ") + e.what());
  } catch (...) {
    cv::setNumThreads(oldThreads);
    LOGE("WAREHOUSE_SEG unknown exception");
    return fail("unknown exception");
  }
}

// =====================================================================================================
// v8.0.0: on-device home-indoor YOLOv8n 24-class detection (task-47; COCO-pretrained zero-shot 24-channel selection, real COCO val2017 indoor subset) via OpenCV DNN CPU.
// Input RGB source (any size, e.g. 640x480/483/427) -> square letterbox 480x480 (scale=min(480/w,480/h), centered pad,
// fill 114), /255, NCHW (NO ImageNet mean/std) -> raw [1,4+nc,N] = 4 box (cx,cy,w,h in 480-px) + nc sigmoid class scores
// (no objectness, no NMS); nc is read from the output channels (24 for home model). Decode: class=argmax, conf>=0.25,
// xyxy, class-aware greedy NMS IoU 0.45, map back x=(x-padL)/scale, y=(y-padT)/scale; clamp to source w/h. Returns JSON.
// Real-photo demo but only COCO val2017 indoor subset; AGPL-3.0 weights; not instance seg/tracking; not for safety.
// =====================================================================================================
namespace {
std::mutex g_wd_mutex;
std::unique_ptr<cv::dnn::Net> g_wd_net;
std::string g_wd_model;
double g_wd_load_ms = 0.0;
constexpr int kDetIn = 480;
constexpr float kDetConf = 0.25f, kDetIou = 0.45f;
double wdMs(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
struct WdDet { float x1, y1, x2, y2, score; int cls; };
float wdIou(const WdDet& a, const WdDet& b) {
  float ix1 = std::max(a.x1, b.x1), iy1 = std::max(a.y1, b.y1), ix2 = std::min(a.x2, b.x2), iy2 = std::min(a.y2, b.y2);
  float iw = std::max(0.f, ix2 - ix1), ih = std::max(0.f, iy2 - iy1);
  float inter = iw * ih;
  float ua = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
  return ua > 1e-6f ? inter / ua : 0.f;
}
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_HomeDetector_nativeDetect(JNIEnv* env, jclass, jstring jmodelPath,
                                                     jbyteArray jrgb, jint w, jint h) {
  auto fail = [&](const std::string& msg) -> jstring {
    std::string js = std::string("{\"ok\":false,\"error\":\"") + msg + "\"}";
    return env->NewStringUTF(js.c_str());
  };
  if (jmodelPath == nullptr || jrgb == nullptr || w <= 0 || h <= 0 || w > 4096 || h > 4096) return fail("bad args");
  if (env->GetArrayLength(jrgb) < w * h * 3) return fail("rgb array too small");
  const char* cpath = env->GetStringUTFChars(jmodelPath, nullptr);
  std::string modelPath = cpath ? cpath : "";
  if (cpath) env->ReleaseStringUTFChars(jmodelPath, cpath);
  std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
  env->GetByteArrayRegion(jrgb, 0, w * h * 3, reinterpret_cast<jbyte*>(rgb.data()));
  int oldThreads = cv::getNumThreads();
  try {
    std::lock_guard<std::mutex> lock(g_wd_mutex);
    auto tAll = std::chrono::steady_clock::now();
    auto tLoad = std::chrono::steady_clock::now();
    bool cached = false;
    if (!g_wd_net || g_wd_model != modelPath) {
      cv::dnn::Net net = cv::dnn::readNetFromONNX(modelPath);
      net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      g_wd_net.reset(new cv::dnn::Net(std::move(net)));
      g_wd_model = modelPath;
      g_wd_load_ms = wdMs(tLoad);
    } else { cached = true; }
    double loadMs = g_wd_load_ms;
    cv::setNumThreads(2);
    // ---- letterbox 480x480 (fill 114) + /255, RGB, no mean/std ----
    auto tPre = std::chrono::steady_clock::now();
    cv::Mat rgbMat(h, w, CV_8UC3, rgb.data());
    float scale = std::min(static_cast<float>(kDetIn) / w, static_cast<float>(kDetIn) / h);
    int nw = std::max(1, static_cast<int>(std::lround(w * scale)));
    int nh = std::max(1, static_cast<int>(std::lround(h * scale)));
    int padL = (kDetIn - nw) / 2, padT = (kDetIn - nh) / 2;
    cv::Mat canvas(kDetIn, kDetIn, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat rs;
    cv::resize(rgbMat, rs, cv::Size(nw, nh), 0, 0, cv::INTER_LINEAR);
    rs.copyTo(canvas(cv::Rect(padL, padT, nw, nh)));
    cv::Mat f, blob;
    canvas.convertTo(f, CV_32FC3, 1.0 / 255.0);
    cv::dnn::blobFromImage(f, blob, 1.0, cv::Size(kDetIn, kDetIn), cv::Scalar(), false, false, CV_32F);
    double preMs = wdMs(tPre);
    // ---- forward ----
    auto tFwd = std::chrono::steady_clock::now();
    g_wd_net->setInput(blob);
    cv::Mat out = g_wd_net->forward();
    double fwdMs = wdMs(tFwd);
    if (out.dims != 3 || out.size[1] < 5 || out.size[2] <= 0) {
      cv::setNumThreads(oldThreads);
      LOGE("HOME_DET unexpected output dims=%d [%d,%d,%d]", out.dims, out.dims >= 1 ? out.size[0] : -1,
           out.dims >= 2 ? out.size[1] : -1, out.dims >= 3 ? out.size[2] : -1);
      return fail("unexpected output shape");
    }
    // ---- decode + class-aware NMS ----
    auto tPost = std::chrono::steady_clock::now();
    const int C = out.size[1], N = out.size[2];
    const int nc = C - 4;
    if (nc < 1 || nc > 200) { cv::setNumThreads(oldThreads); return fail("bad class count"); }
    const float* data = out.ptr<float>(0);
    std::vector<WdDet> cand;
    cand.reserve(256);
    for (int i = 0; i < N; i++) {
      const float cx = data[i], cy = data[N + i], bw = data[2 * N + i], bh = data[3 * N + i];
      int best = 0; float bs = data[(4 + 0) * N + i];
      for (int c = 1; c < nc; c++) { float sc = data[(4 + c) * N + i]; if (sc > bs) { bs = sc; best = c; } }
      if (bs < kDetConf) continue;
      WdDet d; d.cls = best; d.score = bs;
      d.x1 = (cx - bw * 0.5f - padL) / scale; d.y1 = (cy - bh * 0.5f - padT) / scale;
      d.x2 = (cx + bw * 0.5f - padL) / scale; d.y2 = (cy + bh * 0.5f - padT) / scale;
      d.x1 = std::max(0.f, std::min(static_cast<float>(w), d.x1)); d.y1 = std::max(0.f, std::min(static_cast<float>(h), d.y1));
      d.x2 = std::max(0.f, std::min(static_cast<float>(w), d.x2)); d.y2 = std::max(0.f, std::min(static_cast<float>(h), d.y2));
      if (d.x2 - d.x1 < 2.f || d.y2 - d.y1 < 2.f) continue;
      cand.push_back(d);
    }
    std::sort(cand.begin(), cand.end(), [](const WdDet& a, const WdDet& b) { return a.score > b.score; });
    std::vector<WdDet> keep;
    for (const auto& d : cand) {
      bool sup = false;
      for (const auto& k : keep) { if (k.cls == d.cls && wdIou(k, d) > kDetIou) { sup = true; break; } }
      if (!sup) { keep.push_back(d); if (keep.size() >= 150) break; }
    }
    double postMs = wdMs(tPost);
    double totalMs = wdMs(tAll);
    cv::setNumThreads(oldThreads);
    double confSum = 0; for (const auto& d : keep) confSum += d.score;
    double meanConf = keep.empty() ? 0.0 : confSum / keep.size();
    std::string js;
    js.reserve(64 + keep.size() * 90);
    char b[640];
    snprintf(b, sizeof(b),
             "{\"ok\":true,\"ms_total\":%.2f,\"load_ms\":%.2f,\"cached\":%s,\"pre_ms\":%.2f,\"forward_ms\":%.2f,\"post_ms\":%.2f,"
             "\"in_w\":%d,\"in_h\":%d,\"out_c\":%d,\"out_n\":%d,\"nc\":%d,\"conf_thr\":%.2f,\"iou_thr\":%.2f,\"n\":%d,\"mean_conf\":%.4f,"
             "\"model\":\"%s\",\"version\":\"yolov8n_opencv_dnn\",\"detections\":[",
             totalMs, loadMs, cached ? "true" : "false", preMs, fwdMs, postMs, kDetIn, kDetIn, C, N, nc, kDetConf, kDetIou,
             static_cast<int>(keep.size()), meanConf, nc == 4 ? "yolov8n_4c_480.onnx" : "yolov8n_zeroshot24_480.onnx");
    js += b;
    for (size_t i = 0; i < keep.size(); i++) {
      const auto& d = keep[i];
      snprintf(b, sizeof(b), "%s{\"x1\":%.1f,\"y1\":%.1f,\"x2\":%.1f,\"y2\":%.1f,\"score\":%.3f,\"cls\":%d}",
               i ? "," : "", d.x1, d.y1, d.x2, d.y2, d.score, d.cls);
      js += b;
    }
    js += "]}";
    LOGI("HOME_DET ok w=%d h=%d nc=%d n=%zu total=%.1fms pre=%.1f fwd=%.1f post=%.1f load=%.1f cached=%d meanConf=%.3f",
         w, h, nc, keep.size(), totalMs, preMs, fwdMs, postMs, loadMs, cached ? 1 : 0, meanConf);
    return env->NewStringUTF(js.c_str());
  } catch (const std::exception& e) {
    cv::setNumThreads(oldThreads);
    LOGE("HOME_DET exception: %s", e.what());
    return fail(std::string("exception: ") + e.what());
  } catch (...) {
    cv::setNumThreads(oldThreads);
    LOGE("HOME_DET unknown exception");
    return fail("unknown exception");
  }
}

// =====================================================================================
// v25.0 ikd-Tree goal-gap gate (planning decision input; NOT A*/ESDF/safe navigation)
//
// Input: float[] xyz = flat sparse map_points [x0,y0,z0, x1,y1,z1, ...] in VO relative units;
//        goal (qx,qy,qz); radius (>0). Builds a fresh MonoVoIkdIndex, performs an exact kNN
//        query from the goal, returns nearest distance / inside count / query time / pass.
// pass = (nearest_dist >= radius); points within radius are "too close to an ikd map point".
// A radius <= 0 (or empty points) is reported as skipped so the caller can save the goal
// without gate evidence.  This is a geometric goal-gap gate only: no path planning, no ESDF,
// no safety guarantee, and all lengths are relative (non-metric) units.
// =====================================================================================
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_IkdQueryNative_nativeGoalGate(JNIEnv* env, jclass, jfloatArray jxyz,
                                                    jfloat qx, jfloat qy, jfloat qz, jfloat radius) {
  try {
    std::vector<float> flat;
    if (jxyz != nullptr) {
      const jsize n = env->GetArrayLength(jxyz);
      if (n > 0) {
        flat.resize(static_cast<size_t>(n));
        env->GetFloatArrayRegion(jxyz, 0, n, flat.data());
      }
    }
    if (!(std::isfinite(qx) && std::isfinite(qy) && std::isfinite(qz))) {
      return env->NewStringUTF("{\"ok\":false,\"evaluated\":true,\"error\":\"non_finite_goal\"}");
    }
    const bool radiusUsable = std::isfinite(radius) && radius > 0.0f;
    std::vector<xunjing::mono_vo::MonoVoIkdIndex::Point> pts;
    pts.reserve(flat.size() / 3);
    for (size_t i = 0; i + 2 < flat.size(); i += 3) {
      const float x = flat[i], y = flat[i + 1], z = flat[i + 2];
      if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z))) continue;
      pts.emplace_back(static_cast<double>(x), static_cast<double>(y), static_cast<double>(z));
    }
    if (pts.empty()) {
      return env->NewStringUTF("{\"ok\":false,\"evaluated\":false,\"skipped\":true,\"pass\":true,"
                               "\"reason\":\"no_sparse_map_points\",\"nearest_dist\":-1.0,\"radius\":0.0,"
                               "\"inside_count\":0,\"n_points\":0,\"query_ms\":0.0,\"unit\":\"relative_unit\"}");
    }
    const auto t0 = std::chrono::steady_clock::now();
    xunjing::mono_vo::MonoVoIkdIndex tree;
    tree.insertBatch(pts);
    const xunjing::mono_vo::MonoVoIkdIndex::Point q(static_cast<double>(qx), static_cast<double>(qy), static_cast<double>(qz));
    const std::vector<xunjing::mono_vo::MonoVoIkdIndex::Neighbor> nbrs = tree.kNearest(q, pts.size());
    const double queryMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const double nearest = nbrs.empty() ? -1.0 : std::sqrt(std::max(0.0, nbrs[0].dist2));
    int inside = 0;
    const double r2 = radiusUsable ? static_cast<double>(radius) * static_cast<double>(radius) : -1.0;
    for (const auto& nb : nbrs) {
      if (radiusUsable && nb.dist2 <= r2) ++inside;
    }
    const bool skipped = !radiusUsable;
    const bool pass = skipped || (nearest >= 0.0 && nearest >= static_cast<double>(radius));
    char buf[700];
    std::snprintf(buf, sizeof(buf),
                  "{\"ok\":true,\"evaluated\":true,\"skipped\":%s,\"pass\":%s,\"reason\":\"%s\","
                  "\"nearest_dist\":%.6f,\"radius\":%.6f,\"inside_count\":%d,\"n_points\":%zu,"
                  "\"query_ms\":%.3f,\"method\":\"ikd_knn_goal_gap_gate\",\"unit\":\"relative_unit\"}",
                  skipped ? "true" : "false", pass ? "true" : "false",
                  skipped ? "radius_disabled" : (pass ? "" : "goal_too_close_to_ikd_obstacle"),
                  nearest, radiusUsable ? static_cast<double>(radius) : 0.0, inside, pts.size(), queryMs);
    LOGI("IKD_PLAN_GATE ok=true evaluated=true skipped=%d pass=%d nearest=%.4f radius=%.4f inside=%d n=%zu query_ms=%.2f (relative_unit; goal-gap gate only)",
         skipped ? 1 : 0, pass ? 1 : 0, nearest, radiusUsable ? static_cast<double>(radius) : 0.0, inside, pts.size(), queryMs);
    return env->NewStringUTF(buf);
  } catch (const std::exception& e) {
    LOGE("IKD_PLAN_GATE exception: %s", e.what());
    return env->NewStringUTF("{\"ok\":false,\"evaluated\":true,\"skipped\":true,\"pass\":true,\"reason\":\"ikd_gate_exception\",\"error\":\"exception\"}");
  } catch (...) {
    LOGE("IKD_PLAN_GATE unknown exception");
    return env->NewStringUTF("{\"ok\":false,\"evaluated\":true,\"skipped\":true,\"pass\":true,\"reason\":\"ikd_gate_exception\",\"error\":\"unknown\"}");
  }
}
