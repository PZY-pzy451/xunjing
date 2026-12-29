// v2.0.0 YOLO JNI: wraps xunjing::semantic::YoloDetector (semantic-dev,
// xunjing/slam-research/semantic_mvp) with OpenCV DNN + labels baked in.
// Java packet (float[]): [ok, totalMs, preMs, fwdMs, postMs, count, imgW, imgH,
//                          (x1,y1,x2,y2,score,classId,0) * count]
#include <jni.h>
#include <android/log.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "xunjing/semantic/yolo_detector.hpp"

#define YLOG_TAG "MonoYoloNative"
#define YLOGI(...) __android_log_print(ANDROID_LOG_INFO, YLOG_TAG, __VA_ARGS__)
#define YLOGE(...) __android_log_print(ANDROID_LOG_ERROR, YLOG_TAG, __VA_ARGS__)

namespace {
struct YoloHandle {
  std::unique_ptr<xunjing::semantic::YoloDetector> det;
  std::mutex mu;
  std::string lastError;
  std::string info;
  int inputSize = 0;
  float conf = 0.f, iou = 0.f;
};

jfloatArray packResult(JNIEnv* env, bool ok, const xunjing::semantic::DetectTimings& t,
                       int w, int h, const std::vector<xunjing::semantic::Detection>& dets,
                       const std::string& err) {
  const int n = ok ? static_cast<int>(dets.size()) : 0;
  const int total = 8 + n * 7;
  std::vector<float> out(static_cast<size_t>(total), 0.f);
  out[0] = ok ? 1.f : 0.f;
  out[1] = static_cast<float>(t.total_ms);
  out[2] = static_cast<float>(t.preprocess_ms);
  out[3] = static_cast<float>(t.forward_ms);
  out[4] = static_cast<float>(t.postprocess_ms);
  out[5] = static_cast<float>(n);
  out[6] = static_cast<float>(w);
  out[7] = static_cast<float>(h);
  for (int i = 0; i < n; i++) {
    const auto& d = dets[i];
    float* p = &out[8 + i * 7];
    p[0] = d.box.x1; p[1] = d.box.y1; p[2] = d.box.x2; p[3] = d.box.y2;
    p[4] = d.score; p[5] = static_cast<float>(d.class_id); p[6] = 0.f;
  }
  jfloatArray arr = env->NewFloatArray(total);
  if (arr != nullptr) env->SetFloatArrayRegion(arr, 0, total, out.data());
  if (!ok && !err.empty()) YLOGE("detect failed: %s", err.c_str());
  return arr;
}
}  // namespace

extern "C" JNIEXPORT jlong JNICALL
Java_com_xunjing_slam_MonoYolo_nativeCreate(JNIEnv* env, jclass, jstring jmodel, jint inputSize,
                                            jfloat conf, jfloat iou, jint threads, jint indoorFilter) {
  if (jmodel == nullptr) return 0;
  const char* mp = env->GetStringUTFChars(jmodel, nullptr);
  std::string model = mp ? mp : "";
  if (mp) env->ReleaseStringUTFChars(jmodel, mp);
  try {
    auto* h = new YoloHandle();
    xunjing::semantic::DetectorConfig cfg;
    cfg.model_path = model;
    cfg.input_size = inputSize;
    cfg.conf_threshold = conf;
    cfg.iou_threshold = iou;
    cfg.max_detections = 50;
    cfg.num_threads = threads;
    // v3.1: hybrid = COCO-320 (indoor_filter ignored) + OIV7-320 with indoor_filter=3 (new_indoor29);
    // mode 1 COCO-only; mode 2 OIV7-320 new29; mode 3 OIV7-416 core107 filtered in Java.
    // Ignored for COCO-80 fallback models. Keeps out-of-scope OIV7 classes (e.g. non-indoor) out.
    cfg.indoor_filter = indoorFilter;
    cfg.verbose = false;
    h->det.reset(new xunjing::semantic::YoloDetector());
    std::string err;
    if (!h->det->load(cfg, &err)) {
      YLOGE("YOLO load failed: %s", err.c_str());
      delete h;
      return 0;
    }
    h->inputSize = h->det->inputSize();
    h->conf = conf; h->iou = iou;
    char buf[512];
    snprintf(buf, sizeof(buf),
             "{\"version\":\"%s\",\"input_size\":%d,\"conf\":%.2f,\"iou\":%.2f,\"classes\":%d,\"flavor\":%d,\"model\":\"%s\"}",
             xunjing::semantic::YoloDetector::version(), h->inputSize, conf, iou,
             h->det->numClasses(), static_cast<int>(h->det->flavor()), model.c_str());
    h->info = buf;
    YLOGI("YOLO loaded %s", h->info.c_str());
    return reinterpret_cast<jlong>(h);
  } catch (const std::exception& e) {
    YLOGE("nativeCreate exception: %s", e.what());
    return 0;
  } catch (...) {
    return 0;
  }
}

extern "C" JNIEXPORT void JNICALL
Java_com_xunjing_slam_MonoYolo_nativeDestroy(JNIEnv*, jclass, jlong handle) {
  auto* h = reinterpret_cast<YoloHandle*>(handle);
  if (h) { YLOGI("YOLO destroyed"); delete h; }
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_xunjing_slam_MonoYolo_nativeDetectI420(JNIEnv* env, jclass, jlong handle, jbyteArray jdata,
                                                jint w, jint h) {
  auto* yh = reinterpret_cast<YoloHandle*>(handle);
  xunjing::semantic::DetectTimings tm;
  if (yh == nullptr || jdata == nullptr || w <= 0 || h <= 0 || (w & 1) || (h & 1)) {
    if (yh) yh->lastError = "invalid detector handle or odd dimensions";
    return packResult(env, false, tm, w, h, {}, "invalid input");
  }
  const int need = w * h * 3 / 2;
  if (env->GetArrayLength(jdata) < need) {
    yh->lastError = "i420 buffer too small";
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  }
  try {
    std::vector<uint8_t> buf(static_cast<size_t>(need));
    env->GetByteArrayRegion(jdata, 0, need, reinterpret_cast<jbyte*>(buf.data()));
    cv::Mat yuv(h * 3 / 2, w, CV_8UC1, buf.data());
    cv::Mat bgr;
    cv::cvtColor(yuv, bgr, cv::COLOR_YUV2BGR_I420);
    std::vector<xunjing::semantic::Detection> dets;
    std::string err;
    std::lock_guard<std::mutex> lk(yh->mu);
    bool ok = yh->det->detect(bgr, dets, &err, &tm);
    yh->lastError = ok ? "" : err;
    return packResult(env, ok, tm, w, h, dets, err);
  } catch (const std::exception& e) {
    yh->lastError = e.what();
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  } catch (...) {
    yh->lastError = "unknown exception";
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  }
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_xunjing_slam_MonoYolo_nativeDetectGray(JNIEnv* env, jclass, jlong handle, jbyteArray jdata,
                                                jint w, jint h) {
  auto* yh = reinterpret_cast<YoloHandle*>(handle);
  xunjing::semantic::DetectTimings tm;
  if (yh == nullptr || jdata == nullptr || w <= 0 || h <= 0) {
    if (yh) yh->lastError = "invalid input";
    return packResult(env, false, tm, w, h, {}, "invalid input");
  }
  if (env->GetArrayLength(jdata) < w * h) {
    yh->lastError = "gray buffer too small";
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  }
  try {
    std::vector<uint8_t> buf(static_cast<size_t>(w) * h);
    env->GetByteArrayRegion(jdata, 0, w * h, reinterpret_cast<jbyte*>(buf.data()));
    cv::Mat gray(h, w, CV_8UC1, buf.data());
    std::vector<xunjing::semantic::Detection> dets;
    std::string err;
    std::lock_guard<std::mutex> lk(yh->mu);
    bool ok = yh->det->detect(gray, dets, &err, &tm);
    yh->lastError = ok ? "" : err;
    return packResult(env, ok, tm, w, h, dets, err);
  } catch (const std::exception& e) {
    yh->lastError = e.what();
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  } catch (...) {
    yh->lastError = "unknown exception";
    return packResult(env, false, tm, w, h, {}, yh->lastError);
  }
}

extern "C" JNIEXPORT jfloatArray JNICALL
Java_com_xunjing_slam_MonoYolo_nativeDetectFile(JNIEnv* env, jclass, jlong handle, jstring jpath) {
  auto* yh = reinterpret_cast<YoloHandle*>(handle);
  xunjing::semantic::DetectTimings tm;
  if (yh == nullptr || jpath == nullptr) {
    if (yh) yh->lastError = "invalid input";
    return packResult(env, false, tm, 0, 0, {}, "invalid input");
  }
  const char* p = env->GetStringUTFChars(jpath, nullptr);
  std::string path = p ? p : "";
  if (p) env->ReleaseStringUTFChars(jpath, p);
  try {
    cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      yh->lastError = "cv::imread failed: " + path;
      return packResult(env, false, tm, 0, 0, {}, yh->lastError);
    }
    std::vector<xunjing::semantic::Detection> dets;
    std::string err;
    std::lock_guard<std::mutex> lk(yh->mu);
    bool ok = yh->det->detect(bgr, dets, &err, &tm);
    yh->lastError = ok ? "" : err;
    return packResult(env, ok, tm, bgr.cols, bgr.rows, dets, err);
  } catch (const std::exception& e) {
    yh->lastError = e.what();
    return packResult(env, false, tm, 0, 0, {}, yh->lastError);
  } catch (...) {
    yh->lastError = "unknown exception";
    return packResult(env, false, tm, 0, 0, {}, yh->lastError);
  }
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoYolo_nativeInfo(JNIEnv* env, jclass, jlong handle) {
  auto* h = reinterpret_cast<YoloHandle*>(handle);
  return env->NewStringUTF(h ? h->info.c_str() : "{}");
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoYolo_nativeLastError(JNIEnv* env, jclass, jlong handle) {
  auto* h = reinterpret_cast<YoloHandle*>(handle);
  return env->NewStringUTF(h ? h->lastError.c_str() : "no handle");
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoYolo_nativeLabelEn(JNIEnv* env, jclass, jint id) {
  return env->NewStringUTF(xunjing::semantic::YoloDetector::labelEn(id));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoYolo_nativeLabelZh(JNIEnv* env, jclass, jint id) {
  return env->NewStringUTF(xunjing::semantic::YoloDetector::labelZh(id));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_xunjing_slam_MonoYolo_nativeVersion(JNIEnv* env, jclass) {
  std::string s = std::string(xunjing::semantic::YoloDetector::version()) + " | android yolo_jni 1.0";
  return env->NewStringUTF(s.c_str());
}
