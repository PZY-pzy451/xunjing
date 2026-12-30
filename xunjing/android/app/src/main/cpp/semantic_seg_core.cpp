#include "semantic_seg_core.hpp"

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#ifdef XUNJING_HAVE_ORT
#include <onnxruntime_cxx_api.h>
#include <nnapi_provider_factory.h>
#endif

#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace xunjing {
namespace semantic {
namespace {

constexpr int kInW = 320, kInH = 240;
std::mutex g_mutex;

struct Cached {
  bool ort = false;
  cv::dnn::Net net;
  int classes = 0;
  double load_ms = 0.0;
#ifdef XUNJING_HAVE_ORT
  std::unique_ptr<Ort::Env> env;
  std::unique_ptr<Ort::Session> session;
  std::vector<float> inbuf;   // reused ORT input  [1,3,240,320] float NCHW
  std::vector<float> outbuf;  // reused ORT output [1,C,240,320] float
#endif
};

std::map<std::string, std::shared_ptr<Cached>> g_cache;

double msSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

std::string cacheKey(const std::string& model, int classes, int backend) {
  const char* tag = backend == 1 ? "nnapi" : (backend == 2 ? "ort_cpu" : "opencv_cpu");
  return model + "#" + std::to_string(classes) + "#" + tag;
}

// Same preprocessing as v25 OpenCV path: RGB -> bilinear 320x240 -> /255 -> ImageNet mean/std
// -> NCHW float32 blob [1,3,240,320].
void preprocess(const uint8_t* rgb, int w, int h, cv::Mat* blob, double* pre_ms) {
  auto t = std::chrono::steady_clock::now();
  cv::Mat rgbMat(h, w, CV_8UC3, const_cast<uint8_t*>(rgb));
  cv::Mat rs, f;
  cv::resize(rgbMat, rs, cv::Size(kInW, kInH), 0, 0, cv::INTER_LINEAR);
  rs.convertTo(f, CV_32FC3, 1.0 / 255.0);
  std::vector<cv::Mat> ch(3);
  cv::split(f, ch);
  const float meanv[3] = {0.485f, 0.456f, 0.406f};
  const float stdv[3] = {0.229f, 0.224f, 0.225f};
  for (int k = 0; k < 3; ++k) ch[k] = (ch[k] - meanv[k]) / stdv[k];
  cv::merge(ch, f);
  cv::dnn::blobFromImage(f, *blob, 1.0, cv::Size(kInW, kInH), cv::Scalar(), false, false, CV_32F);
  if (!blob->isContinuous()) *blob = blob->clone();
  *pre_ms = msSince(t);
  if (blob->total() != static_cast<size_t>(3) * kInH * kInW) {
    throw std::runtime_error("preprocess blob size mismatch");
  }
}

// Same postprocessing as v25: argmax over C planes [C,240,320], max prob as confidence,
// mean per-class probability, mean confidence over all 76800 pixels.
void postprocess(const float* probs, int num_classes, int oh, int ow,
                 std::vector<uint8_t>* out_ids, std::vector<float>* out_conf,
                 SegStats& st, std::chrono::steady_clock::time_point tPost) {
  if (oh != kInH || ow != kInW) {
    throw std::runtime_error("unexpected output grid " + std::to_string(ow) + "x" + std::to_string(oh) + " (expected 320x240)");
  }
  const int plane = oh * ow;
  std::vector<uint8_t> ids(static_cast<size_t>(kInW) * kInH, 0);
  std::vector<float> confs(static_cast<size_t>(kInW) * kInH, 0.0f);
  double confSum = 0.0;
  for (int y = 0; y < kInH; ++y) {
    const int base = y * kInW;
    for (int x = 0; x < kInW; ++x) {
      int best = 0;
      float bv = probs[base + x];
      for (int k = 1; k < num_classes; ++k) {
        const float v = probs[k * plane + base + x];
        if (v > bv) { bv = v; best = k; }
      }
      const int idx = base + x;
      ids[idx] = static_cast<uint8_t>(best);
      confs[idx] = bv;
      confSum += bv;
    }
  }
  std::vector<float> meanP(num_classes, 0.0f);
  for (int k = 0; k < num_classes; ++k) {
    const float* row = probs + k * plane;
    double s = 0.0;
    for (int i = 0; i < plane; ++i) s += row[i];
    meanP[k] = static_cast<float>(s / static_cast<double>(plane));
  }
  st.mean_conf = confSum / (static_cast<double>(kInW) * kInH);
  st.mean_probs = std::move(meanP);
  st.post_ms = msSince(tPost);
  *out_ids = std::move(ids);
  *out_conf = std::move(confs);
}

// Original OpenCV DNN CPU path (v25 behaviour preserved; cache key now includes backend tag).
void runOpenCvCpu(const std::string& model_path, const uint8_t* rgb, int w, int h,
                  int num_classes, std::vector<uint8_t>* out_ids,
                  std::vector<float>* out_conf, SegStats& st,
                  std::chrono::steady_clock::time_point tAll) {
  const std::string key = cacheKey(model_path, num_classes, 0);
  auto it = g_cache.find(key);
  std::shared_ptr<Cached> c;
  bool cached = false;
  if (it == g_cache.end()) {
    auto nc = std::make_shared<Cached>();
    auto tLoad = std::chrono::steady_clock::now();
    nc->net = cv::dnn::readNetFromONNX(model_path);
    nc->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    nc->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    nc->classes = num_classes;
    nc->load_ms = msSince(tLoad);
    g_cache[key] = nc;
    c = nc;
  } else {
    c = it->second;
    cached = true;
  }
  st.load_ms = c->load_ms;
  st.cached = cached;

  cv::Mat blob;
  double preMs = 0.0;
  preprocess(rgb, w, h, &blob, &preMs);
  st.pre_ms = preMs;

  auto tFwd = std::chrono::steady_clock::now();
  c->net.setInput(blob);
  cv::Mat out = c->net.forward();
  st.fwd_ms = msSince(tFwd);
  if (out.dims != 4 || out.size[1] != num_classes) {
    throw std::runtime_error("unexpected output shape (want [1," + std::to_string(num_classes) + ",240,320])");
  }
  if (out.size[2] != kInH || out.size[3] != kInW) {
    throw std::runtime_error("unexpected output grid " + std::to_string(out.size[3]) + "x" + std::to_string(out.size[2]) + " (expected 320x240)");
  }
  cv::Mat probs = out.reshape(1, num_classes);
  if (!probs.isContinuous()) probs = probs.clone();
  auto tPost = std::chrono::steady_clock::now();
  postprocess(probs.ptr<float>(0), num_classes, kInH, kInW, out_ids, out_conf, st, tPost);
  st.total_ms = msSince(tAll);
}

#ifdef XUNJING_HAVE_ORT
// ONNX Runtime 1.19.2 path. backendKind=1 -> NNAPI EP appended; backendKind=2 -> ORT CPU.
// Throws std::exception on session-creation or inference failure; the caller erases the cache
// entry and falls back. Uses the exact same preprocess/postprocess buffers as the CPU path.
void runOrt(const std::string& model_path, const uint8_t* rgb, int w, int h,
            int num_classes, int backendKind, std::vector<uint8_t>* out_ids,
            std::vector<float>* out_conf, SegStats& st,
            std::chrono::steady_clock::time_point tAll) {
  const std::string key = cacheKey(model_path, num_classes, backendKind);
  auto it = g_cache.find(key);
  std::shared_ptr<Cached> c;
  bool cached = false;
  if (it == g_cache.end()) {
    auto nc = std::make_shared<Cached>();
    nc->ort = true;
    nc->classes = num_classes;
    auto tLoad = std::chrono::steady_clock::now();
    Ort::SessionOptions so;
    so.SetIntraOpNumThreads(2);
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    if (backendKind == 1) {
      // flags=0: allow NNAPI's own CPU fallback / let the vendor driver partition;
      // NNAPI may pick GPU/NPU/CPU. Failure is handled by the caller (ORT CPU -> OpenCV CPU).
      Ort::ThrowOnError(OrtSessionOptionsAppendExecutionProvider_Nnapi(so, 0u));
    }
    nc->env.reset(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "xunjing_semantic"));
    nc->session.reset(new Ort::Session(*nc->env, model_path.c_str(), so));
    nc->inbuf.assign(static_cast<size_t>(3) * kInH * kInW, 0.0f);
    nc->outbuf.assign(static_cast<size_t>(num_classes) * kInH * kInW, 0.0f);
    nc->load_ms = msSince(tLoad);
    g_cache[key] = nc;
    c = nc;
  } else {
    c = it->second;
    cached = true;
  }
  st.load_ms = c->load_ms;
  st.cached = cached;

  cv::Mat blob;
  double preMs = 0.0;
  preprocess(rgb, w, h, &blob, &preMs);
  st.pre_ms = preMs;
  if (blob.total() != c->inbuf.size()) throw std::runtime_error("ORT input blob size mismatch");
  std::memcpy(c->inbuf.data(), blob.ptr<float>(0), c->inbuf.size() * sizeof(float));

  Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  int64_t ishape[4] = {1, 3, kInH, kInW};
  int64_t oshape[4] = {1, num_classes, kInH, kInW};
  Ort::Value inTen = Ort::Value::CreateTensor<float>(mem, c->inbuf.data(), c->inbuf.size(), ishape, 4);
  Ort::Value outTen = Ort::Value::CreateTensor<float>(mem, c->outbuf.data(), c->outbuf.size(), oshape, 4);

  Ort::AllocatorWithDefaultOptions alloc;
  auto inName = c->session->GetInputNameAllocated(0, alloc);
  auto outName = c->session->GetOutputNameAllocated(0, alloc);
  const char* inNames[] = {inName.get()};
  const char* outNames[] = {outName.get()};

  auto tFwd = std::chrono::steady_clock::now();
  c->session->Run(Ort::RunOptions{nullptr}, inNames, &inTen, 1, outNames, &outTen, 1);
  st.fwd_ms = msSince(tFwd);

  auto info = outTen.GetTensorTypeAndShapeInfo();
  std::vector<int64_t> dims = info.GetShape();
  if (dims.size() != 4 || dims[0] != 1 || dims[1] != num_classes || dims[2] != kInH || dims[3] != kInW) {
    throw std::runtime_error("unexpected ORT output shape (want [1," + std::to_string(num_classes) + ",240,320])");
  }
  auto tPost = std::chrono::steady_clock::now();
  postprocess(c->outbuf.data(), num_classes, kInH, kInW, out_ids, out_conf, st, tPost);
  st.total_ms = msSince(tAll);
}
#endif

}  // namespace

const char* versionString() {
#ifdef XUNJING_HAVE_ORT
  return "semantic_seg_core 1.1.0-v27 (home24 DeepLab 25c / warehouse7 UNet 7c; OpenCV DNN CPU + ONNX Runtime 1.19.2 NNAPI EP / ORT CPU optional with automatic ORT-then-OpenCV fallback; 320x240; separate class spaces)";
#else
  return "semantic_seg_core 1.1.0-v27 (home24 DeepLab 25c / warehouse7 UNet 7c; OpenCV DNN CPU; ORT not compiled; 320x240; separate class spaces)";
#endif
}

bool runSegment(const std::string& model_path,
                const uint8_t* rgb, int w, int h, int num_classes,
                std::vector<uint8_t>* out_ids,
                std::vector<float>* out_conf,
                SegStats* stats,
                int backend) {
  SegStats st;
  st.classes = num_classes;
  st.src_w = w; st.src_h = h;
  const int requested = backend == 1 ? 1 : (backend == 2 ? 2 : 0);
  st.backend_requested = requested;
  st.backend_actual = requested == 0 ? "opencv_cpu" : "";
  if (stats) *stats = st;
  if (!out_ids || !out_conf || !rgb) { st.error = "null argument"; if (stats) *stats = st; return false; }
  if (w <= 0 || h <= 0 || w > 8192 || h > 8192) { st.error = "bad image size"; if (stats) *stats = st; return false; }
  if (!(num_classes == 25 || num_classes == 7)) { st.error = "num_classes must be 25 (home24+bg) or 7 (warehouse7)"; if (stats) *stats = st; return false; }
  if (model_path.empty()) { st.error = "empty model path"; if (stats) *stats = st; return false; }

  const int oldThreads = cv::getNumThreads();
  const auto tAll = std::chrono::steady_clock::now();
  bool ok = false;
  std::string reason;
  std::string lastError;
  try {
    std::lock_guard<std::mutex> lock(g_mutex);
    cv::setNumThreads(2);
    if (requested == 0) {
      // Default: original OpenCV DNN CPU path, no fallback chain.
      try {
        runOpenCvCpu(model_path, rgb, w, h, num_classes, out_ids, out_conf, st, tAll);
        st.backend_actual = "opencv_cpu";
        ok = true;
      } catch (const std::exception& e) {
        lastError = std::string("opencv_cpu: ") + e.what();
      } catch (...) {
        lastError = "opencv_cpu: unknown exception";
      }
    } else {
#ifdef XUNJING_HAVE_ORT
      if (requested == 1) {
        // 1) NNAPI EP
        try {
          runOrt(model_path, rgb, w, h, num_classes, 1, out_ids, out_conf, st, tAll);
          st.backend_actual = "nnapi";
          ok = true;
        } catch (const std::exception& e) {
          reason = std::string("nnapi: ") + e.what();
          g_cache.erase(cacheKey(model_path, num_classes, 1));
        } catch (...) {
          reason = "nnapi: unknown exception";
          g_cache.erase(cacheKey(model_path, num_classes, 1));
        }
        // 2) ORT CPU (fallback)
        if (!ok) {
          try {
            runOrt(model_path, rgb, w, h, num_classes, 2, out_ids, out_conf, st, tAll);
            st.backend_actual = "ort_cpu_fallback";
            st.fallback_reason = reason;
            ok = true;
          } catch (const std::exception& e) {
            reason += std::string("; ort_cpu: ") + e.what();
            g_cache.erase(cacheKey(model_path, num_classes, 2));
          } catch (...) {
            reason += "; ort_cpu: unknown exception";
            g_cache.erase(cacheKey(model_path, num_classes, 2));
          }
        }
      } else {
        // requested == 2: ORT CPU (inference backend comparison path)
        try {
          runOrt(model_path, rgb, w, h, num_classes, 2, out_ids, out_conf, st, tAll);
          st.backend_actual = "ort_cpu";
          ok = true;
        } catch (const std::exception& e) {
          reason = std::string("ort_cpu: ") + e.what();
          g_cache.erase(cacheKey(model_path, num_classes, 2));
        } catch (...) {
          reason = "ort_cpu: unknown exception";
          g_cache.erase(cacheKey(model_path, num_classes, 2));
        }
      }
#else
      reason = "onnxruntime_not_compiled";
#endif
      // 3) Final fallback: original OpenCV CPU path.
      if (!ok) {
        try {
          runOpenCvCpu(model_path, rgb, w, h, num_classes, out_ids, out_conf, st, tAll);
          st.backend_actual = "opencv_cpu_fallback";
          st.fallback_reason = reason;
          ok = true;
        } catch (const std::exception& e) {
          lastError = reason.empty() ? (std::string("opencv_cpu: ") + e.what())
                                     : (reason + "; opencv_cpu: " + e.what());
          g_cache.erase(cacheKey(model_path, num_classes, 0));
        } catch (...) {
          lastError = reason.empty() ? "opencv_cpu: unknown exception" : (reason + "; opencv_cpu: unknown exception");
          g_cache.erase(cacheKey(model_path, num_classes, 0));
        }
      }
    }
  } catch (const std::exception& e) {
    lastError = std::string("exception: ") + e.what();
  } catch (...) {
    lastError = "unknown exception";
  }
  cv::setNumThreads(oldThreads);
  st.ok = ok;
  if (!ok) {
    st.error = lastError.empty() ? (reason.empty() ? "segment failed" : reason) : lastError;
    st.total_ms = msSince(tAll);
  }
  if (stats) *stats = st;
  return ok;
}

}  // namespace semantic
}  // namespace xunjing
