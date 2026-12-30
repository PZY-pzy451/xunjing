// Host validation CLI for v25 semantic_seg_core (shared with Android JNI).
// Usage: host_seg_cli --model <onnx> --classes 25|7 --images <dir-or-file> --out <json> [--limit N]
#include "semantic_seg_core.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static std::string esc(const std::string& s) {
  std::string o;
  for (char c : s) { if (c == '"' || c == '\\') o += '\\'; if (c == '\n') o += ' '; else o += c; }
  return o;
}

int main(int argc, char** argv) {
  std::string model, images, out = "host_seg_result.json", dumpDir;
  int classes = 25, limit = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--model" && i + 1 < argc) model = argv[++i];
    else if (a == "--classes" && i + 1 < argc) classes = std::atoi(argv[++i]);
    else if (a == "--images" && i + 1 < argc) images = argv[++i];
    else if (a == "--out" && i + 1 < argc) out = argv[++i];
    else if (a == "--limit" && i + 1 < argc) limit = std::atoi(argv[++i]);
    else if (a == "--dump-dir" && i + 1 < argc) dumpDir = argv[++i];
  }
  if (model.empty() || images.empty()) { std::cerr << "missing --model/--images\n"; return 2; }
  std::vector<std::string> files;
  if (fs::is_directory(images)) {
    for (auto& de : fs::directory_iterator(images)) {
      const std::string p = de.path().string();
      std::string ext = de.path().extension().string();
      std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
      if (ext == ".jpg" || ext == ".jpeg" || ext == ".png") files.push_back(p);
    }
    std::sort(files.begin(), files.end());
  } else files.push_back(images);
  if (limit > 0 && (int)files.size() > limit) files.resize(limit);
  std::ofstream o(out);
  o << "{\n  \"schema\": \"xunjing.v25.semantic_seg_host.v1\",\n  \"version\": \"" << esc(xunjing::semantic::versionString()) << "\",\n";
  o << "  \"model\": \"" << esc(model) << "\", \"classes\": " << classes << ",\n  \"images\": [\n";
  int nOk = 0;
  for (size_t fi = 0; fi < files.size(); ++fi) {
    const std::string& p = files[fi];
    cv::Mat bgr = cv::imread(p, cv::IMREAD_COLOR);
    if (bgr.empty()) { std::cerr << "read fail " << p << "\n"; continue; }
    const int w = bgr.cols, h = bgr.rows;
    cv::Mat rgb; cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    std::vector<uint8_t> in(rgb.data, rgb.data + rgb.total() * 3);
    std::vector<uint8_t> ids; std::vector<float> conf;
    xunjing::semantic::SegStats st;
    bool ok = xunjing::semantic::runSegment(model, in.data(), w, h, classes, &ids, &conf, &st);
    if (fi) o << ",\n";
    o << "    {\"file\": \"" << esc(fs::path(p).filename().string()) << "\", \"ok\": " << (ok ? "true" : "false");
    if (!ok) { o << ", \"error\": \"" << esc(st.error) << "\"}"; std::cerr << "seg fail " << p << ": " << st.error << "\n"; continue; }
    ++nOk;
    if (!dumpDir.empty()) {
      std::string base = fs::path(p).stem().string();
      std::ofstream df(dumpDir + "/" + base + ".seg", std::ios::binary);
      df.write(reinterpret_cast<const char*>(ids.data()), ids.size());
      df.write(reinterpret_cast<const char*>(conf.data()), conf.size() * sizeof(float));
      df.write(reinterpret_cast<const char*>(&w), sizeof(int));
      df.write(reinterpret_cast<const char*>(&h), sizeof(int));
    }
    std::vector<int> hist(classes, 0);
    double csum = 0;
    for (int i = 0; i < (int)ids.size(); ++i) { hist[ids[i]]++; csum += conf[i]; }
    const double np = (double)ids.size();
    o << ", \"w\": " << w << ", \"h\": " << h << ", \"total_ms\": " << st.total_ms << ", \"fwd_ms\": " << st.fwd_ms
      << ", \"load_ms\": " << st.load_ms << ", \"cached\": " << (st.cached ? "true" : "false")
      << ", \"mean_conf\": " << (csum / np) << ", \"hist\": [";
    for (int k = 0; k < classes; ++k) { if (k) o << ","; o << hist[k]; }
    o << "], \"mean_probs\": [";
    for (int k = 0; k < classes; ++k) { if (k) o << ","; o << st.mean_probs[k]; }
    o << "]}";
    std::cerr << "OK " << fs::path(p).filename().string() << " total=" << st.total_ms << "ms fwd=" << st.fwd_ms << "ms mean_conf=" << (csum / np) << "\n";
  }
  o << "\n  ],\n  \"n_ok\": " << nOk << ", \"n_total\": " << files.size() << "\n}\n";
  std::cerr << "wrote " << out << " n_ok=" << nOk << "/" << files.size() << "\n";
  return nOk > 0 ? 0 : 1;
}
