// v25 JNI: 2D semantic segmentation for the 3D semantic map pipeline.
// Separate JNI class com.xunjing.slam.SemanticSeg (does not touch WarehouseSegmenter/mono_slam_jni).
#include <jni.h>
#include <android/log.h>

#include <cstdio>
#include <string>
#include <vector>

#include "semantic_seg_core.hpp"

#define LOG_TAG "SemanticSeg"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

namespace {
std::string jstr(JNIEnv* env, jstring js) {
  if (!js) return "";
  const char* c = env->GetStringUTFChars(js, nullptr);
  std::string s = c ? c : "";
  if (c) env->ReleaseStringUTFChars(js, c);
  return s;
}

std::string jsonEscape(const std::string& s) {
  std::string o;
  for (char c : s) {
    switch (c) {
      case '\\': o += "\\\\"; break;
      case '"': o += "\\\""; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default: if (static_cast<unsigned char>(c) >= 0x20) o += c; break;
    }
  }
  return o;
}

jstring runSegJni(JNIEnv* env, jstring jmodel, jbyteArray jrgb, jint w, jint h,
                  jbyteArray joutIds, jfloatArray joutConf, int classes) {
  constexpr int kW = 320, kH = 240;
  auto fail = [&](const std::string& msg) -> jstring {
    std::string js = "{\"ok\":false,\"error\":\"" + jsonEscape(msg) + "\"}";
    return env->NewStringUTF(js.c_str());
  };
  if (!jmodel || !jrgb || !joutIds || !joutConf) return fail("null arg");
  if (w <= 0 || h <= 0 || w > 8192 || h > 8192) return fail("bad size");
  if (env->GetArrayLength(jrgb) < w * h * 3) return fail("rgb array too small");
  if (env->GetArrayLength(joutIds) < kW * kH) return fail("ids array too small (need 76800)");
  if (env->GetArrayLength(joutConf) < kW * kH) return fail("conf array too small (need 76800)");
  const std::string model = jstr(env, jmodel);
  std::vector<uint8_t> rgb(static_cast<size_t>(w) * h * 3);
  env->GetByteArrayRegion(jrgb, 0, w * h * 3, reinterpret_cast<jbyte*>(rgb.data()));
  std::vector<uint8_t> ids;
  std::vector<float> conf;
  xunjing::semantic::SegStats st;
  const bool ok = xunjing::semantic::runSegment(model, rgb.data(), w, h, classes, &ids, &conf, &st);
  if (!ok) {
    LOGE("SEG_FAIL classes=%d w=%d h=%d err=%s", classes, w, h, st.error.c_str());
    return fail(st.error.empty() ? "segment failed" : st.error);
  }
  env->SetByteArrayRegion(joutIds, 0, kW * kH, reinterpret_cast<const jbyte*>(ids.data()));
  env->SetFloatArrayRegion(joutConf, 0, kW * kH, conf.data());
  std::string js = "{\"ok\":true,\"classes\":" + std::to_string(classes) +
                   ",\"in_w\":320,\"in_h\":240,\"w\":" + std::to_string(w) + ",\"h\":" + std::to_string(h) +
                   ",\"mean_conf\":" + std::to_string(st.mean_conf) +
                   ",\"total_ms\":" + std::to_string(st.total_ms) +
                   ",\"load_ms\":" + std::to_string(st.load_ms) +
                   ",\"pre_ms\":" + std::to_string(st.pre_ms) +
                   ",\"fwd_ms\":" + std::to_string(st.fwd_ms) +
                   ",\"post_ms\":" + std::to_string(st.post_ms) +
                   ",\"cached\":" + (st.cached ? "true" : "false") +
                   ",\"version\":\"" + jsonEscape(xunjing::semantic::versionString()) + "\",\"mean_probs\":[";
  for (int k = 0; k < classes; ++k) {
    if (k) js += ",";
    char b[32]; snprintf(b, sizeof(b), "%.5f", k < static_cast<int>(st.mean_probs.size()) ? st.mean_probs[k] : 0.0f);
    js += b;
  }
  js += "]}";
  LOGI("SEG_OK classes=%d src=%dx%d mean_conf=%.3f total=%.1f fwd=%.1f cached=%d", classes, w, h, st.mean_conf, st.total_ms, st.fwd_ms, st.cached ? 1 : 0);
  return env->NewStringUTF(js.c_str());
}
}  // namespace

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_SemanticSeg_nativeVersion(JNIEnv* env, jclass) {
  return env->NewStringUTF(xunjing::semantic::versionString());
}

// Home24 DeepLab: 25 channels (24 home objects + background=24). IDs/conf at 320x240.
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_SemanticSeg_nativeSegmentHome(JNIEnv* env, jclass, jstring jmodel,
                                                     jbyteArray jrgb, jint w, jint h,
                                                     jbyteArray joutIds, jfloatArray joutConf) {
  return runSegJni(env, jmodel, jrgb, w, h, joutIds, joutConf, 25);
}

// Warehouse7 UNet: 7 classes (floor/wall/ceiling/shelf/pallet/carton/other). IDs/conf at 320x240.
extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_SemanticSeg_nativeSegmentWarehouse(JNIEnv* env, jclass, jstring jmodel,
                                                          jbyteArray jrgb, jint w, jint h,
                                                          jbyteArray joutIds, jfloatArray joutConf) {
  return runSegJni(env, jmodel, jrgb, w, h, joutIds, joutConf, 7);
}
