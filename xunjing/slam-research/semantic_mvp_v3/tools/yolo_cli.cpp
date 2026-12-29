// yolo_cli -- host benchmark / inference / COCO-128 raw-detection dump tool for
// xunjing::semantic::YoloDetector (OpenCV DNN C++).
//
// Modes:
//   bench   : real CPU latency / FPS over one or more images (warmup excluded)
//   predict : detections + optional annotated JPEGs for sample images
//   eval    : run over a directory of images at low conf and dump raw detections JSON
//             (consumed by scripts/evaluate_coco.py to compute AP50 / precision / recall)
//
// Build: see scripts/build_host.sh (OpenCV 4.10 in /opt/opencv-4.10.0 by default).

#include "xunjing/semantic/yolo_detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using xunjing::semantic::BBox;
using xunjing::semantic::Detection;
using xunjing::semantic::DetectTimings;
using xunjing::semantic::DetectorConfig;
using xunjing::semantic::YoloDetector;

namespace {

const char* kSchemaBench = "xunjing.semantic.yolo_bench/1";
const char* kSchemaPredict = "xunjing.semantic.yolo_predict/1";
const char* kSchemaEvalRaw = "xunjing.semantic.yolo_eval_raw/1";

struct Options {
    std::string mode;
    std::string model;
    int size = 0;
    float conf = 0.25f;
    float iou = 0.45f;
    int max_det = 100;
    int threads = 1;
    int warmup = 3;
    int iters = 20;
    int limit = 0;
    std::string images;         // comma separated list
    std::string images_dir;
    std::string out;
    std::string annotated_dir;
    std::string tag;
    std::string filter = "core";   // all | core (default, indoor allowlist) | extended
    bool verbose = false;
};

struct Stats {
    double mean = 0, median = 0, p90 = 0, p95 = 0, min = 0, max = 0, stddev = 0;
};

double percentileSorted(const std::vector<double>& sorted, double p) {
    if (sorted.empty()) return 0.0;
    if (sorted.size() == 1) return sorted[0];
    const double pos = p * static_cast<double>(sorted.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
    if (lo == hi) return sorted[lo];
    return sorted[lo] + (sorted[hi] - sorted[lo]) * (pos - static_cast<double>(lo));
}

Stats computeStats(const std::vector<double>& values) {
    Stats s;
    if (values.empty()) return s;
    std::vector<double> sorted = values;
    std::sort(sorted.begin(), sorted.end());
    s.min = sorted.front();
    s.max = sorted.back();
    s.median = percentileSorted(sorted, 0.5);
    s.p90 = percentileSorted(sorted, 0.90);
    s.p95 = percentileSorted(sorted, 0.95);
    s.mean = std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
    double var = 0.0;
    for (double v : values) var += (v - s.mean) * (v - s.mean);
    s.stddev = std::sqrt(var / static_cast<double>(values.size()));
    return s;
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
        }
    }
    return out;
}

std::string num(double v, int prec = 3) {
    if (!std::isfinite(v)) return "null";
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    return oss.str();
}

std::string nowUtc() {
    std::time_t t = std::time(nullptr);
    std::tm tm{};
#if defined(_WIN32)
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tm);
    return std::string(buf);
}

std::string basenameOf(const std::string& p) {
    return fs::path(p).filename().string();
}

std::string stemOf(const std::string& p) {
    return fs::path(p).stem().string();
}

uintmax_t fileSize(const std::string& p) {
    std::error_code ec;
    const auto n = fs::file_size(p, ec);
    return ec ? 0 : static_cast<uintmax_t>(n);
}

std::vector<std::string> splitCsv(const std::string& s) {
    std::vector<std::string> out;
    std::string cur;
    for (char c : s) {
        if (c == ',') {
            if (!cur.empty()) out.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
        }
    }
    if (!cur.empty()) out.push_back(cur);
    return out;
}

void printHelp() {
    std::cout << "yolo_cli (" << YoloDetector::version() << ") -- indoor-biased OIV7-601 / COCO-80 YOLO on OpenCV DNN\n\n"
              << "Usage:\n"
              << "  yolo_cli bench   --model M.onnx --images a.jpg,b.jpg [--size 640] [--warmup 5] [--iters 30]\n"
              << "                   [--threads 1] [--conf 0.25] [--iou 0.45] [--max-det 100] [--filter all|core|extended] --out bench.json\n"
              << "  yolo_cli predict --model M.onnx --images a.jpg,b.jpg [--size 640] [--conf 0.25] [--iou 0.45]\n"
              << "                   [--filter all|core|extended] [--annotated-dir DIR] [--tag NAME] --out detections.json\n"
              << "  yolo_cli eval    --model M.onnx --images-dir DIR [--size 640] [--conf 0.001] [--iou 0.7]\n"
              << "                   [--max-det 300] [--limit N] [--threads 1] [--filter all|core|extended] --out raw_detections.json\n"
              << "  yolo_cli labels  [--model M.onnx] [--out labels_dump.json]\n\n"
              << "  --size 0 = infer from model file suffix (-320.onnx / -416.onnx / -640.onnx), else 640.\n"
              << "  --filter: OIV7 indoor filtering. all=601 classes for AP eval; core=~103 (default for app); extended=~188.\n"
              << "            ignored for COCO-80 models. --annotated boxes use each class's fixed color.\n"
              << "  OpenCV: " << CV_VERSION << "; model: " << YoloDetector::version() << " (OIV7-601 / COCO-80).\n";
}

bool parseArgs(int argc, char** argv, Options* o) {
    if (argc < 2) return false;
    o->mode = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const std::string& name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--model") o->model = need(a);
        else if (a == "--size") o->size = std::stoi(need(a));
        else if (a == "--conf") o->conf = std::stof(need(a));
        else if (a == "--iou") o->iou = std::stof(need(a));
        else if (a == "--max-det") o->max_det = std::stoi(need(a));
        else if (a == "--threads") o->threads = std::stoi(need(a));
        else if (a == "--warmup") o->warmup = std::stoi(need(a));
        else if (a == "--iters") o->iters = std::stoi(need(a));
        else if (a == "--limit") o->limit = std::stoi(need(a));
        else if (a == "--images") o->images = need(a);
        else if (a == "--images-dir") o->images_dir = need(a);
        else if (a == "--out") o->out = need(a);
        else if (a == "--annotated-dir") o->annotated_dir = need(a);
        else if (a == "--tag") o->tag = need(a);
        else if (a == "--filter") o->filter = need(a);
        else if (a == "--verbose") o->verbose = true;
        else if (a == "--help" || a == "-h") { printHelp(); std::exit(0); }
        else {
            std::cerr << "unknown argument: " << a << "\n";
            return false;
        }
    }
    return true;
}

int filterMode(const std::string& f) {
    if (f == "all" || f == "0") return 0;
    if (f == "extended" || f == "2") return 2;
    if (f == "new" || f == "new_indoor" || f == "3") return 3;
    return 1;  // core (default)
}

void applyFilter(const Options& o, DetectorConfig* cfg) {
    cfg->indoor_filter = filterMode(o.filter);
}

cv::Scalar colorFromArgb(uint32_t argb) {
    return cv::Scalar(static_cast<double>((argb >> 16) & 0xFF), static_cast<double>((argb >> 8) & 0xFF),
                      static_cast<double>(argb & 0xFF));
}

void drawDetections(cv::Mat& img, const std::vector<Detection>& dets) {
    const double scale = std::max(0.45, std::min(0.9, std::min(img.cols, img.rows) / 1300.0));
    const int thickness = std::max(1, static_cast<int>(std::lround(std::min(img.cols, img.rows) / 500.0)));
    for (const auto& d : dets) {
        const cv::Scalar color = colorFromArgb(d.color_argb);
        cv::rectangle(img, cv::Point(static_cast<int>(std::lround(d.box.x1)), static_cast<int>(std::lround(d.box.y1))),
                      cv::Point(static_cast<int>(std::lround(d.box.x2)), static_cast<int>(std::lround(d.box.y2))),
                      color, thickness, cv::LINE_AA);
        char text[96];
        std::snprintf(text, sizeof(text), "%s %.2f", d.label_en, static_cast<double>(d.score));
        int baseline = 0;
        const cv::Size ts = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
        int tx = static_cast<int>(std::lround(d.box.x1));
        int ty = static_cast<int>(std::lround(d.box.y1)) - 6;
        if (ty - ts.height - 4 < 0) ty = static_cast<int>(std::lround(d.box.y1)) + ts.height + 8;
        tx = std::max(0, std::min(tx, img.cols - ts.width - 6));
        cv::rectangle(img, cv::Rect(tx, ty - ts.height - 4, ts.width + 6, ts.height + 8), color, cv::FILLED);
        cv::putText(img, text, cv::Point(tx + 3, ty - 2), cv::FONT_HERSHEY_SIMPLEX, scale,
                    (color[0] * 0.299 + color[1] * 0.587 + color[2] * 0.114 > 150) ? cv::Scalar(20, 20, 20)
                                                                                     : cv::Scalar(255, 255, 255),
                    1, cv::LINE_AA);
    }
}

std::string detectionJson(const Detection& d, int prec = 4) {
    std::ostringstream o;
    o << "{\"class_id\":" << d.class_id << ",\"label_en\":\"" << jsonEscape(d.label_en) << "\",\"label_zh\":\""
      << jsonEscape(d.label_zh) << "\",\"score\":" << num(d.score, prec) << ",\"x1\":" << num(d.box.x1, 2)
      << ",\"y1\":" << num(d.box.y1, 2) << ",\"x2\":" << num(d.box.x2, 2) << ",\"y2\":" << num(d.box.y2, 2)
      << ",\"nx1\":" << num(d.nx1, 5) << ",\"ny1\":" << num(d.ny1, 5) << ",\"nx2\":" << num(d.nx2, 5)
      << ",\"ny2\":" << num(d.ny2, 5) << ",\"group\":\"" << jsonEscape(d.group_id) << "\",\"group_zh\":\""
      << jsonEscape(d.group_zh) << "\",\"color\":\"#"
      << [&] { char b[8]; std::snprintf(b, sizeof(b), "%06X", d.color_argb & 0xFFFFFFu); return std::string(b); }()
      << "\",\"argb\":" << d.color_argb << ",\"indoor\":" << (d.indoor ? "true" : "false") << "}";
    return o.str();
}

std::string statsJson(const Stats& s) {
    std::ostringstream o;
    o << "{\"mean\":" << num(s.mean) << ",\"median\":" << num(s.median) << ",\"p90\":" << num(s.p90)
      << ",\"p95\":" << num(s.p95) << ",\"min\":" << num(s.min) << ",\"max\":" << num(s.max)
      << ",\"stddev\":" << num(s.stddev) << "}";
    return o.str();
}

bool loadImage(const std::string& path, cv::Mat* img, std::string* err) {
    cv::Mat m = cv::imread(path, cv::IMREAD_COLOR);
    if (m.empty()) {
        *err = "failed to read image: " + path;
        return false;
    }
    *img = m;
    return true;
}

bool createDir(const std::string& dir) {
    if (dir.empty()) return true;
    std::error_code ec;
    fs::create_directories(dir, ec);
    return !ec;
}

std::vector<std::string> listImages(const std::string& dir, int limit) {
    std::vector<std::string> files;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file()) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".jpg" || ext == ".jpeg" || ext == ".png" || ext == ".bmp") {
            files.push_back(entry.path().string());
        }
    }
    std::sort(files.begin(), files.end());
    if (limit > 0 && static_cast<int>(files.size()) > limit) files.resize(static_cast<std::size_t>(limit));
    return files;
}

// ---------------------------------------------------------------------------------------------
// bench
// ---------------------------------------------------------------------------------------------
int runBench(const Options& o) {
    if (o.model.empty() || o.images.empty() || o.out.empty() || o.iters <= 0 || o.warmup < 0) {
        std::cerr << "bench requires --model --images --out and --iters > 0\n";
        return 2;
    }
    const std::vector<std::string> paths = splitCsv(o.images);
    std::vector<cv::Mat> images;
    for (const auto& p : paths) {
        cv::Mat img;
        std::string err;
        if (!loadImage(p, &img, &err)) {
            std::cerr << err << "\n";
            return 1;
        }
        images.push_back(img);
    }

    YoloDetector det;
    DetectorConfig cfg;
    cfg.model_path = o.model;
    cfg.input_size = o.size;
    cfg.conf_threshold = o.conf;
    cfg.iou_threshold = o.iou;
    cfg.max_detections = o.max_det;
    cfg.num_threads = o.threads;
    cfg.verbose = o.verbose;
    applyFilter(o, &cfg);
    std::string err;
    const auto t_load0 = std::chrono::steady_clock::now();
    if (!det.load(cfg, &err)) {
        std::cerr << "load failed: " << err << "\n";
        return 1;
    }
    const double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_load0).count();
    std::cerr << "[bench] loaded " << o.model << " input=" << det.inputSize() << " threads=" << cv::getNumThreads()
              << " in " << num(load_ms, 1) << " ms\n";

    std::ostringstream js;
    js << "{\n  \"schema\": \"" << kSchemaBench << "\",\n"
       << "  \"tool\": \"yolo_cli bench\",\n"
       << "  \"created_utc\": \"" << nowUtc() << "\",\n"
       << "  \"model\": \"" << jsonEscape(o.model) << "\",\n"
       << "  \"model_bytes\": " << fileSize(o.model) << ",\n"
       << "  \"input_size\": " << det.inputSize() << ",\n"
       << "  \"label_family\": \"" << det.activeLabelFamily() << "\",\n"
       << "  \"num_classes\": " << det.numClasses() << ",\n"
       << "  \"indoor_filter\": " << filterMode(o.filter) << ",\n"
       << "  \"conf_threshold\": " << num(o.conf, 3) << ",\n"
       << "  \"iou_threshold\": " << num(o.iou, 3) << ",\n"
       << "  \"max_detections\": " << o.max_det << ",\n"
       << "  \"warmup\": " << o.warmup << ",\n"
       << "  \"iters\": " << o.iters << ",\n"
       << "  \"threads\": " << cv::getNumThreads() << ",\n"
       << "  \"opencv_version\": \"" << CV_VERSION << "\",\n"
       << "  \"cpu_count_visible\": " << cv::getNumberOfCPUs() << ",\n"
       << "  \"compiler\": \"" << jsonEscape(__VERSION__) << "\",\n"
       << "  \"load_ms\": " << num(load_ms, 3) << ",\n"
       << "  \"images\": [\n";

    std::vector<double> all_lat;
    std::vector<double> all_pre, all_fwd, all_post;
    double all_fps_sum = 0;
    std::size_t all_dets = 0;
    for (std::size_t idx = 0; idx < images.size(); ++idx) {
        const cv::Mat& img = images[idx];
        for (int w = 0; w < o.warmup; ++w) {
            std::vector<Detection> tmp;
            std::string e;
            if (!det.detect(img, tmp, &e)) {
                std::cerr << "warmup detect failed: " << e << "\n";
                return 1;
            }
        }
        std::vector<double> lat;
        lat.reserve(static_cast<std::size_t>(o.iters));
        double sum_pre = 0, sum_fwd = 0, sum_post = 0;
        std::vector<Detection> dets;
        for (int it = 0; it < o.iters; ++it) {
            DetectTimings tm;
            std::string e;
            const auto t0 = std::chrono::steady_clock::now();
            if (!det.detect(img, dets, &e, &tm)) {
                std::cerr << "detect failed: " << e << "\n";
                return 1;
            }
            const double wall = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            lat.push_back(wall);
            sum_pre += tm.preprocess_ms;
            sum_fwd += tm.forward_ms;
            sum_post += tm.postprocess_ms;
        }
        const Stats st = computeStats(lat);
        all_lat.insert(all_lat.end(), lat.begin(), lat.end());
        all_pre.push_back(sum_pre / o.iters);
        all_fwd.push_back(sum_fwd / o.iters);
        all_post.push_back(sum_post / o.iters);
        all_fps_sum += 1000.0 / st.mean;
        all_dets += dets.size();
        js << "    {\n"
           << "      \"file\": \"" << jsonEscape(paths[idx]) << "\",\n"
           << "      \"width\": " << img.cols << ", \"height\": " << img.rows << ",\n"
           << "      \"iterations\": " << o.iters << ",\n"
           << "      \"latency_ms\": " << statsJson(st) << ",\n"
           << "      \"fps_mean\": " << num(1000.0 / st.mean) << ", \"fps_median\": " << num(1000.0 / st.median) << ",\n"
           << "      \"stage_mean_ms\": {\"preprocess\":" << num(sum_pre / o.iters) << ",\"forward\":"
           << num(sum_fwd / o.iters) << ",\"postprocess\":" << num(sum_post / o.iters) << ",\"total\":"
           << num(st.mean) << "},\n"
           << "      \"detections_count\": " << dets.size() << ",\n"
           << "      \"latency_ms_samples\": [";
        for (std::size_t k = 0; k < lat.size(); ++k) js << (k ? "," : "") << num(lat[k], 3);
        js << "],\n      \"top_detections\": [";
        const std::size_t topn = std::min<std::size_t>(dets.size(), 8);
        for (std::size_t k = 0; k < topn; ++k) {
            js << (k ? "," : "") << "[\"" << jsonEscape(dets[k].label_en) << "\"," << num(dets[k].score, 3) << ","
               << dets[k].class_id << "]";
        }
        js << "]\n    }" << (idx + 1 < images.size() ? "," : "") << "\n";
        std::cerr << "[bench] " << basenameOf(paths[idx]) << " (" << img.cols << "x" << img.rows << "): mean "
                  << num(st.mean, 1) << " ms  median " << num(st.median, 1) << " ms  p95 " << num(st.p95, 1)
                  << " ms  => " << num(1000.0 / st.mean, 1) << " FPS  dets=" << dets.size() << "\n";
    }
    const Stats agg = computeStats(all_lat);
    auto meanOf = [](const std::vector<double>& v) {
        return v.empty() ? 0.0 : std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
    };
    js << "  ],\n"
       << "  \"aggregate\": {\n"
       << "    \"samples\": " << all_lat.size() << ",\n"
       << "    \"latency_ms\": " << statsJson(agg) << ",\n"
       << "    \"fps_mean\": " << num(1000.0 / agg.mean) << ", \"fps_median\": " << num(1000.0 / agg.median) << ",\n"
       << "    \"stage_mean_ms\": {\"preprocess\":" << num(meanOf(all_pre)) << ",\"forward\":" << num(meanOf(all_fwd))
       << ",\"postprocess\":" << num(meanOf(all_post)) << ",\"total\":" << num(agg.mean) << "}\n"
       << "  }\n}\n";

    std::ofstream f(o.out, std::ios::binary);
    if (!f) {
        std::cerr << "cannot write " << o.out << "\n";
        return 1;
    }
    f << js.str();
    f.close();
    std::cerr << "[bench] aggregate mean " << num(agg.mean, 1) << " ms, median " << num(agg.median, 1)
              << " ms, p95 " << num(agg.p95, 1) << " ms => " << num(1000.0 / agg.mean, 1) << " FPS (mean) / "
              << num(1000.0 / agg.median, 1) << " FPS (median). wrote " << o.out << "\n";
    return 0;
}

// ---------------------------------------------------------------------------------------------
// predict
// ---------------------------------------------------------------------------------------------
int runPredict(const Options& o) {
    if (o.model.empty() || o.images.empty() || o.out.empty()) {
        std::cerr << "predict requires --model --images --out\n";
        return 2;
    }
    const std::vector<std::string> paths = splitCsv(o.images);
    YoloDetector det;
    DetectorConfig cfg;
    cfg.model_path = o.model;
    cfg.input_size = o.size;
    cfg.conf_threshold = o.conf;
    cfg.iou_threshold = o.iou;
    cfg.max_detections = o.max_det;
    cfg.num_threads = o.threads;
    cfg.verbose = o.verbose;
    applyFilter(o, &cfg);
    std::string err;
    const auto t_load0 = std::chrono::steady_clock::now();
    if (!det.load(cfg, &err)) {
        std::cerr << "load failed: " << err << "\n";
        return 1;
    }
    const double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_load0).count();

    if (!o.annotated_dir.empty() && !createDir(o.annotated_dir)) {
        std::cerr << "cannot create annotated dir " << o.annotated_dir << "\n";
        return 1;
    }

    std::ostringstream js;
    js << "{\n  \"schema\": \"" << kSchemaPredict << "\",\n"
       << "  \"tool\": \"yolo_cli predict\",\n"
       << "  \"created_utc\": \"" << nowUtc() << "\",\n"
       << "  \"model\": \"" << jsonEscape(o.model) << "\",\n"
       << "  \"model_bytes\": " << fileSize(o.model) << ",\n"
       << "  \"input_size\": " << det.inputSize() << ",\n"
       << "  \"label_family\": \"" << det.activeLabelFamily() << "\",\n"
       << "  \"num_classes\": " << det.numClasses() << ",\n"
       << "  \"indoor_filter\": " << filterMode(o.filter) << ",\n"
       << "  \"conf_threshold\": " << num(o.conf, 3) << ",\n"
       << "  \"iou_threshold\": " << num(o.iou, 3) << ",\n"
       << "  \"max_detections\": " << o.max_det << ",\n"
       << "  \"opencv_version\": \"" << CV_VERSION << "\",\n"
       << "  \"threads\": " << cv::getNumThreads() << ",\n"
       << "  \"load_ms\": " << num(load_ms, 3) << ",\n"
       << "  \"images\": [\n";

    for (std::size_t idx = 0; idx < paths.size(); ++idx) {
        cv::Mat img;
        if (!loadImage(paths[idx], &img, &err)) {
            std::cerr << err << "\n";
            return 1;
        }
        std::vector<Detection> dets;
        DetectTimings tm;
        if (!det.detect(img, dets, &err, &tm)) {
            std::cerr << "detect failed: " << err << "\n";
            return 1;
        }
        std::string annotated_rel;
        if (!o.annotated_dir.empty()) {
            cv::Mat vis = img.clone();
            drawDetections(vis, dets);
            std::string name = stemOf(paths[idx]) + "_annotated_" + std::to_string(det.inputSize()) + ".jpg";
            if (!o.tag.empty()) name = o.tag + "_" + name;
            const fs::path outpath = fs::path(o.annotated_dir) / name;
            if (!cv::imwrite(outpath.string(), vis)) {
                std::cerr << "cannot write annotated image " << outpath.string() << "\n";
                return 1;
            }
            annotated_rel = outpath.string();
        }
        js << "    {\n"
           << "      \"file\": \"" << jsonEscape(paths[idx]) << "\", \"filename\": \"" << jsonEscape(basenameOf(paths[idx]))
           << "\",\n      \"width\": " << img.cols << ", \"height\": " << img.rows << ",\n"
           << "      \"detect_ms\": " << num(tm.total_ms) << ",\n"
           << "      \"timings_ms\": {\"preprocess\":" << num(tm.preprocess_ms) << ",\"forward\":" << num(tm.forward_ms)
           << ",\"postprocess\":" << num(tm.postprocess_ms) << ",\"total\":" << num(tm.total_ms) << "},\n"
           << "      \"annotated\": " << (annotated_rel.empty() ? "null" : "\"" + jsonEscape(annotated_rel) + "\"") << ",\n"
           << "      \"detections\": [";
        for (std::size_t k = 0; k < dets.size(); ++k) {
            js << (k ? ",\n        " : "\n        ") << detectionJson(dets[k]);
        }
        js << (dets.empty() ? "]\n    }" : "\n      ]\n    }") << (idx + 1 < paths.size() ? "," : "") << "\n";
        std::cerr << "[predict] " << basenameOf(paths[idx]) << ": " << dets.size() << " detections in "
                  << num(tm.total_ms, 1) << " ms (fwd " << num(tm.forward_ms, 1) << " ms)\n";
        for (const auto& d : dets) {
            std::cerr << "    " << d.class_id << " " << d.label_en << " (" << d.label_zh << ") score="
                      << num(d.score, 3) << " box=[" << num(d.box.x1, 1) << "," << num(d.box.y1, 1) << ","
                      << num(d.box.x2, 1) << "," << num(d.box.y2, 1) << "]\n";
        }
    }
    js << "  ]\n}\n";
    std::ofstream f(o.out, std::ios::binary);
    if (!f) {
        std::cerr << "cannot write " << o.out << "\n";
        return 1;
    }
    f << js.str();
    f.close();
    std::cerr << "[predict] wrote " << o.out << "\n";
    return 0;
}

// ---------------------------------------------------------------------------------------------
// eval (raw detections over a directory, low confidence; AP computed by Python)
// ---------------------------------------------------------------------------------------------
int runEval(const Options& o) {
    if (o.model.empty() || o.images_dir.empty() || o.out.empty()) {
        std::cerr << "eval requires --model --images-dir --out\n";
        return 2;
    }
    const std::vector<std::string> paths = listImages(o.images_dir, o.limit);
    if (paths.empty()) {
        std::cerr << "no images found under " << o.images_dir << "\n";
        return 1;
    }
    YoloDetector det;
    DetectorConfig cfg;
    cfg.model_path = o.model;
    cfg.input_size = o.size;
    cfg.conf_threshold = o.conf;
    cfg.iou_threshold = o.iou;
    cfg.max_detections = o.max_det;
    cfg.num_threads = o.threads;
    cfg.verbose = o.verbose;
    applyFilter(o, &cfg);
    std::string err;
    const auto t_load0 = std::chrono::steady_clock::now();
    if (!det.load(cfg, &err)) {
        std::cerr << "load failed: " << err << "\n";
        return 1;
    }
    const double load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_load0).count();
    std::cerr << "[eval] " << o.model << " input=" << det.inputSize() << " conf=" << o.conf << " iou=" << o.iou
              << " max_det=" << o.max_det << " images=" << paths.size() << " threads=" << cv::getNumThreads() << "\n";

    std::ostringstream js;
    js << "{\n  \"schema\": \"" << kSchemaEvalRaw << "\",\n"
       << "  \"tool\": \"yolo_cli eval\",\n"
       << "  \"created_utc\": \"" << nowUtc() << "\",\n"
       << "  \"model\": \"" << jsonEscape(o.model) << "\",\n"
       << "  \"model_bytes\": " << fileSize(o.model) << ",\n"
       << "  \"input_size\": " << det.inputSize() << ",\n"
       << "  \"label_family\": \"" << det.activeLabelFamily() << "\",\n"
       << "  \"num_classes\": " << det.numClasses() << ",\n"
       << "  \"indoor_filter\": " << filterMode(o.filter) << ",\n"
       << "  \"conf_threshold\": " << num(o.conf, 3) << ",\n"
       << "  \"iou_threshold\": " << num(o.iou, 3) << ",\n"
       << "  \"max_detections\": " << o.max_det << ",\n"
       << "  \"opencv_version\": \"" << CV_VERSION << "\",\n"
       << "  \"threads\": " << cv::getNumThreads() << ",\n"
       << "  \"cpu_count_visible\": " << cv::getNumberOfCPUs() << ",\n"
       << "  \"load_ms\": " << num(load_ms, 3) << ",\n"
       << "  \"images_dir\": \"" << jsonEscape(o.images_dir) << "\",\n"
       << "  \"num_images\": " << paths.size() << ",\n"
       << "  \"images\": [\n";

    double total_ms = 0.0;
    std::vector<double> lat;
    std::vector<double> fwd;
    std::size_t total_dets = 0;
    const auto t_all = std::chrono::steady_clock::now();
    for (std::size_t idx = 0; idx < paths.size(); ++idx) {
        cv::Mat img;
        if (!loadImage(paths[idx], &img, &err)) {
            std::cerr << err << "\n";
            return 1;
        }
        std::vector<Detection> dets;
        DetectTimings tm;
        if (!det.detect(img, dets, &err, &tm)) {
            std::cerr << "detect failed on " << paths[idx] << ": " << err << "\n";
            return 1;
        }
        total_ms += tm.total_ms;
        lat.push_back(tm.total_ms);
        fwd.push_back(tm.forward_ms);
        total_dets += dets.size();
        js << "    {\"file\": \"" << jsonEscape(basenameOf(paths[idx])) << "\", \"width\": " << img.cols
           << ", \"height\": " << img.rows << ", \"detect_ms\": " << num(tm.total_ms) << ", \"detections\": [";
        for (std::size_t k = 0; k < dets.size(); ++k) {
            const auto& d = dets[k];
            js << (k ? "," : "") << detectionJson(d, 4);
        }
        js << "]}" << (idx + 1 < paths.size() ? "," : "") << "\n";
        if ((idx + 1) % 16 == 0 || idx + 1 == paths.size()) {
            std::cerr << "[eval] " << (idx + 1) << "/" << paths.size() << " images, " << total_dets
                      << " raw detections, elapsed " << num(std::chrono::duration<double, std::milli>(
                                                             std::chrono::steady_clock::now() - t_all).count() / 1000.0, 1)
                      << " s\n";
        }
    }
    const Stats st = computeStats(lat);
    const Stats fs = computeStats(fwd);
    js << "  ],\n  \"total_detect_ms\": " << num(total_ms, 3) << ",\n"
       << "  \"latency_ms\": " << statsJson(st) << ",\n"
       << "  \"fps_mean\": " << num(1000.0 / st.mean) << ",\n"
       << "  \"forward_ms\": " << statsJson(fs) << "\n}\n";
    std::ofstream f(o.out, std::ios::binary);
    if (!f) {
        std::cerr << "cannot write " << o.out << "\n";
        return 1;
    }
    f << js.str();
    f.close();
    std::cerr << "[eval] done: " << paths.size() << " images, " << total_dets << " raw detections, mean "
              << num(st.mean, 1) << " ms/image. wrote " << o.out << "\n";
    return 0;
}

int runDumpLabels(const Options& o) {
    // Load the model (if given) so the active label/color family is resolved.
    YoloDetector det;
    if (!o.model.empty()) {
        DetectorConfig cfg;
        cfg.model_path = o.model;
        cfg.input_size = o.size;
        cfg.indoor_filter = 0;
        cfg.verbose = false;
        std::string err;
        if (!det.load(cfg, &err)) {
            std::cerr << "load failed: " << err << "\n";
            return 1;
        }
    }
    const int n = YoloDetector::numLabels();
    std::ostringstream js;
    js << "{\"schema\":\"xunjing.semantic.labels_dump/3\",\"version\":\"" << YoloDetector::version()
       << "\",\"label_family\":\"" << YoloDetector::activeLabelFamily() << "\",\"num_classes\":" << n
       << ",\"labels\":[";
    for (int i = 0; i < n; ++i) {
        js << (i ? "," : "") << "{\"id\":" << i << ",\"en\":\"" << jsonEscape(YoloDetector::labelEn(i))
           << "\",\"zh\":\"" << jsonEscape(YoloDetector::labelZh(i)) << "\",\"group\":\""
           << jsonEscape(YoloDetector::groupId(i)) << "\",\"group_zh\":\"" << jsonEscape(YoloDetector::groupZh(i))
           << "\",\"color\":\"" << YoloDetector::colorHex(i) << "\",\"argb\":" << YoloDetector::colorArgb(i)
           << ",\"indoor\":" << (YoloDetector::isIndoorClass(i) ? "true" : "false")
           << ",\"core\":" << (YoloDetector::isCoreClass(i) ? "true" : "false") << "}";
    }
    js << "]}\n";
    if (o.out.empty()) {
        std::cout << js.str();
        return 0;
    }
    std::ofstream f(o.out, std::ios::binary);
    if (!f) {
        std::cerr << "cannot write " << o.out << "\n";
        return 1;
    }
    f << js.str();
    f.close();
    std::cerr << "[labels] wrote " << o.out << "\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        printHelp();
        return 2;
    }
    Options o;
    try {
        if (!parseArgs(argc, argv, &o)) {
            printHelp();
            return 2;
        }
        if (o.mode == "help" || o.mode == "--help" || o.mode == "-h") {
            printHelp();
            return 0;
        }
        if (o.mode == "bench") return runBench(o);
        if (o.mode == "predict") return runPredict(o);
        if (o.mode == "eval") return runEval(o);
        if (o.mode == "labels") return runDumpLabels(o);
        std::cerr << "unknown mode: " << o.mode << "\n";
        printHelp();
        return 2;
    } catch (const std::exception& e) {
        std::cerr << "fatal: " << e.what() << "\n";
        return 1;
    }
}
