#include "semantic_seg_core.hpp"

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace xunjing {
namespace semantic {
namespace {

constexpr int kInW = 320, kInH = 240;
std::mutex g_mutex;
struct Cached {
  cv::dnn::Net net;
  int classes = 0;
  double load_ms = 0.0;
};
std::map<std::string, std::shared_ptr<Cached>> g_cache;

double msSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

const char* versionString() {
  return "semantic_seg_core 1.0.0-v25 (DeepLabV3-MobileNetV3 home24+bg 25c / warehouse UNet 7c; OpenCV DNN CPU; inference grid 320x240; separate class spaces)";
}

bool runSegment(const std::string& model_path,
                const uint8_t* rgb, int w, int h, int num_classes,
                std::vector<uint8_t>* out_ids,
                std::vector<float>* out_conf,
                SegStats* stats) {
  SegStats st;
  st.classes = num_classes;
  st.src_w = w; st.src_h = h;
  if (stats) *stats = st;
  if (!out_ids || !out_conf || !rgb) { st.error = "null argument"; if (stats) *stats = st; return false; }
  if (w <= 0 || h <= 0 || w > 8192 || h > 8192) { st.error = "bad image size"; if (stats) *stats = st; return false; }
  if (!(num_classes == 25 || num_classes == 7)) { st.error = "num_classes must be 25 (home24+bg) or 7 (warehouse7)"; if (stats) *stats = st; return false; }
  if (model_path.empty()) { st.error = "empty model path"; if (stats) *stats = st; return false; }
  int oldThreads = cv::getNumThreads();
  try {
    auto tAll = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(g_mutex);
    auto tLoad = std::chrono::steady_clock::now();
    auto it = g_cache.find(model_path + "#" + std::to_string(num_classes));
    std::shared_ptr<Cached> c;
    if (it == g_cache.end()) {
      c = std::make_shared<Cached>();
      c->net = cv::dnn::readNetFromONNX(model_path);
      c->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      c->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      c->classes = num_classes;
      c->load_ms = msSince(tLoad);
      g_cache[model_path + "#" + std::to_string(num_classes)] = c;
      st.cached = false;
    } else {
      c = it->second; st.cached = true;
    }
    st.load_ms = c->load_ms;
    cv::setNumThreads(2);
    auto tPre = std::chrono::steady_clock::now();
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
    cv::Mat blob;
    cv::dnn::blobFromImage(f, blob, 1.0, cv::Size(kInW, kInH), cv::Scalar(), false, false, CV_32F);
    st.pre_ms = msSince(tPre);

    auto tFwd = std::chrono::steady_clock::now();
    c->net.setInput(blob);
    cv::Mat out = c->net.forward();
    st.fwd_ms = msSince(tFwd);
    if (out.dims != 4 || out.size[1] != num_classes) {
      cv::setNumThreads(oldThreads);
      st.error = "unexpected output shape (want [1," + std::to_string(num_classes) + ",240,320])";
      if (stats) *stats = st;
      return false;
    }

    auto tPost = std::chrono::steady_clock::now();
    const int oh = out.size[2], ow = out.size[3];
    if (oh <= 0 || ow <= 0) { cv::setNumThreads(oldThreads); st.error = "empty output"; if (stats) *stats = st; return false; }
    cv::Mat probs = out.reshape(1, num_classes);  // C x (oh*ow)
    std::vector<float> meanP(num_classes, 0.0f);
    std::vector<uint8_t> ids(static_cast<size_t>(kInW) * kInH, 0);
    std::vector<float> confs(static_cast<size_t>(kInW) * kInH, 0.0f);
    double confSum = 0.0;
    // The two frozen models both output 240x320 probabilities (verified host); handle only that grid
    // for deterministic pixel mapping. If a future model has another output grid, fail clearly.
    if (oh != kInH || ow != kInW) {
      cv::setNumThreads(oldThreads);
      st.error = "unexpected output grid " + std::to_string(ow) + "x" + std::to_string(oh) + " (expected 320x240)";
      if (stats) *stats = st;
      return false;
    }
    for (int y = 0; y < kInH; ++y) {
      const float* rows[25];
      // num_classes <= 25; allocate fixed rows pointers (7 or 25).
      std::vector<const float*> rp(num_classes);
      for (int k = 0; k < num_classes; ++k) rp[k] = probs.ptr<float>(k) + y * ow;
      (void)rows;
      for (int x = 0; x < kInW; ++x) {
        int best = 0; float bv = rp[0][x];
        for (int k = 1; k < num_classes; ++k) {
          const float v = rp[k][x];
          if (v > bv) { bv = v; best = k; }
          meanP[k] += v;
        }
        meanP[0] += 0.0f;  // keep mean sum over all rows including class 0 via below
        // rp[0] value must also be accumulated for mean; do it separately:
        if (num_classes > 0) meanP[0] += 0.0f;
        // (we add class 0's value here once; simpler loop below recomputes mean)
        const size_t idx = static_cast<size_t>(y) * kInW + x;
        ids[idx] = static_cast<uint8_t>(best);
        confs[idx] = bv;
        confSum += bv;
      }
    }
    // Recompute mean probs cleanly (avoid subtle class-0 bookkeeping above).
    std::fill(meanP.begin(), meanP.end(), 0.0f);
    for (int k = 0; k < num_classes; ++k) {
      const float* row = probs.ptr<float>(k);
      double s = 0.0;
      for (int i = 0; i < oh * ow; ++i) s += row[i];
      meanP[k] = static_cast<float>(s / (static_cast<double>(oh) * ow));
    }
    st.mean_conf = confSum / (static_cast<double>(kInW) * kInH);
    st.mean_probs = meanP;
    st.post_ms = msSince(tPost);
    st.total_ms = msSince(tAll);
    st.ok = true;
    cv::setNumThreads(oldThreads);
    *out_ids = std::move(ids);
    *out_conf = std::move(confs);
    if (stats) *stats = st;
    return true;
  } catch (const std::exception& e) {
    cv::setNumThreads(oldThreads);
    st.error = std::string("exception: ") + e.what();
    if (stats) *stats = st;
    return false;
  } catch (...) {
    cv::setNumThreads(oldThreads);
    st.error = "unknown exception";
    if (stats) *stats = st;
    return false;
  }
}

}  // namespace semantic
}  // namespace xunjing
