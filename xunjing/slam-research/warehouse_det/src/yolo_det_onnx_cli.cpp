// yolo_det_onnx_cli — OpenCV 4.10 DNN reference postprocess for fine-tuned YOLOv8n/YOLO11n warehouse detector ONNX.
// Pipeline: RGB square-letterbox (imgsz, pad 114) -> /255 -> NCHW -> forward -> raw [1,4+nc,N] -> conf -> class-aware NMS
// -> map boxes back to original 640x480 -> JSON detections + annotated PNG + bench.json.
// Usage: yolo_det_onnx_cli --model M.onnx --names floor,wall,ceiling,shelf,pallet,carton,other --imgsz 480
//          --images-dir DIR --out-dir DIR [--conf 0.25] [--iou 0.45] [--threads 1] [--bench-iters 15]
//          [--palette "#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA"] [--class-map 3,4,5,6]
#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>
namespace fs = std::filesystem;

static double msSince(std::chrono::steady_clock::time_point t0) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); }
static std::string num(double v, int p = 2) { std::ostringstream o; o << std::fixed << std::setprecision(p) << v; return o.str(); }
static double pct(std::vector<double> v, double p) { if (v.empty()) return 0; std::sort(v.begin(), v.end()); double pos = p * (v.size() - 1); size_t lo = (size_t)std::floor(pos), hi = (size_t)std::ceil(pos); return lo == hi ? v[lo] : v[lo] + (v[hi] - v[lo]) * (pos - lo); }
static std::vector<std::string> split(const std::string& s, char d) { std::vector<std::string> out; std::string cur; for (char c : s) { if (c == d) { out.push_back(cur); cur.clear(); } else if (c != ' ') cur.push_back(c); } out.push_back(cur); return out; }
static std::vector<int> parseHex(const std::string& s) { std::vector<int> out; for (auto& c : split(s, ',')) { if (c.size() == 7 && c[0] == '#') { out.push_back(std::stoi(c.substr(1, 2), nullptr, 16)); out.push_back(std::stoi(c.substr(3, 2), nullptr, 16)); out.push_back(std::stoi(c.substr(5, 2), nullptr, 16)); } } return out; }

struct Det { int cls; float score; float x1, y1, x2, y2; };
static float iou(const Det& a, const Det& b) {
    float x1 = std::max(a.x1, b.x1), y1 = std::max(a.y1, b.y1), x2 = std::min(a.x2, b.x2), y2 = std::min(a.y2, b.y2);
    float iw = std::max(0.f, x2 - x1), ih = std::max(0.f, y2 - y1), inter = iw * ih;
    float ua = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
    return inter / std::max(1e-9f, ua);
}

int main(int argc, char** argv) {
    std::string model, namesStr, imagesDir, outDir, paletteHex = "#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA", classMapStr;
    int imgsz = 480, threads = 1, benchIters = 15, limit = 0;
    float confThr = 0.25f, iouThr = 0.45f;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&]() { if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); } return std::string(argv[++i]); };
        if (a == "--model") model = need();
        else if (a == "--names") namesStr = need();
        else if (a == "--images-dir") imagesDir = need();
        else if (a == "--out-dir") outDir = need();
        else if (a == "--imgsz") imgsz = std::stoi(need());
        else if (a == "--conf") confThr = std::stof(need());
        else if (a == "--iou") iouThr = std::stof(need());
        else if (a == "--threads") threads = std::stoi(need());
        else if (a == "--bench-iters") benchIters = std::stoi(need());
        else if (a == "--limit") limit = std::stoi(need());
        else if (a == "--palette") paletteHex = need();
        else if (a == "--class-map") classMapStr = need();
        else if (a == "--help") { std::cout << "yolo_det_onnx_cli --model M.onnx --names a,b,c --imgsz 480 --images-dir DIR --out-dir DIR [--conf .25 --iou .45 --threads 1 --bench-iters 15]\n"; return 0; }
        else { std::cerr << "unknown arg " << a << "\n"; return 2; }
    }
    if (model.empty() || namesStr.empty() || imagesDir.empty() || outDir.empty()) { std::cerr << "need --model --names --images-dir --out-dir\n"; return 2; }
    std::vector<std::string> names = split(namesStr, ',');
    std::vector<int> cmap; if (!classMapStr.empty()) { for (auto& s : split(classMapStr, ',')) cmap.push_back(std::stoi(s)); }
    int nc = (int)names.size();
    std::vector<int> pal = parseHex(paletteHex); if ((int)pal.size() < 3 * nc) { std::cerr << "palette too short\n"; return 2; }
    std::vector<std::string> files;
    for (auto& e : fs::directory_iterator(imagesDir)) { if (!e.is_regular_file()) continue; std::string ext = e.path().extension().string(); std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); }); if (ext == ".png" || ext == ".jpg" || ext == ".jpeg") files.push_back(e.path().string()); }
    std::sort(files.begin(), files.end());
    if (limit > 0 && (int)files.size() > limit) files.resize(limit);
    if (files.empty()) { std::cerr << "no images\n"; return 1; }
    fs::create_directories(outDir); fs::create_directories(fs::path(outDir) / "render");
    cv::setNumThreads(threads);
    cv::dnn::Net net;
    try { net = cv::dnn::readNetFromONNX(model); net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV); net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU); }
    catch (const std::exception& e) { std::cerr << "load failed: " << e.what() << "\n"; return 1; }

    auto preprocess = [&](const cv::Mat& bgr, cv::Mat* blob, double* scale, int* padL, int* padT) {
        int w = bgr.cols, h = bgr.rows; double r = std::min((double)imgsz / w, (double)imgsz / h);
        int nw = (int)std::round(w * r), nh = (int)std::round(h * r);
        cv::Mat rs; cv::resize(bgr, rs, cv::Size(nw, nh), 0, 0, cv::INTER_LINEAR);
        cv::Mat canvas(imgsz, imgsz, CV_8UC3, cv::Scalar(114, 114, 114));
        int l = (imgsz - nw) / 2, t = (imgsz - nh) / 2;
        rs.copyTo(canvas(cv::Rect(l, t, nw, nh)));
        cv::Mat rgb, f; cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB); rgb.convertTo(f, CV_32FC3, 1.0 / 255.0);
        cv::dnn::blobFromImage(f, *blob, 1.0, cv::Size(imgsz, imgsz), cv::Scalar(), false, false, CV_32F);
        *scale = r; *padL = l; *padT = t;
    };
    cv::Mat first = cv::imread(files[0], cv::IMREAD_COLOR);
    cv::Mat blob0; double sc0; int pl0, pt0; preprocess(first, &blob0, &sc0, &pl0, &pt0);
    for (int w = 0; w < 2; ++w) { net.setInput(blob0); net.forward(); }
    std::vector<double> bench;
    for (int it = 0; it < benchIters; ++it) { auto t0 = std::chrono::steady_clock::now(); net.setInput(blob0); cv::Mat o = net.forward(); bench.push_back(msSince(t0)); }

    const auto tAll = std::chrono::steady_clock::now();
    std::vector<double> fullMs; std::string js = "{\n  \"schema\": \"xunjing.warehouse_det.cpp_detections/1\",\n  \"model\": \"" + fs::path(model).filename().string() + "\",\n  \"imgsz\": " + std::to_string(imgsz) + ",\n  \"conf\": " + num(confThr) + ", \"iou\": " + num(iouThr) + ",\n  \"names\": [";
    for (int i = 0; i < nc; ++i) js += (i ? ", \"" : "\"") + names[i] + "\"";
    js += "],\n  \"images\": [\n";
    size_t imgIdx = 0; int totalDets = 0;
    for (auto& fp : files) {
        cv::Mat img = cv::imread(fp, cv::IMREAD_COLOR); if (img.empty()) continue;
        auto t0 = std::chrono::steady_clock::now();
        cv::Mat blob; double r; int pl, pt; preprocess(img, &blob, &r, &pl, &pt);
        net.setInput(blob); cv::Mat out = net.forward();
        int A = out.size[1], N = out.size[2]; const float* raw = out.ptr<float>(0);
        bool chanFirst = (A == 4 + nc);
        if (!chanFirst && N != 4 + nc) { std::cerr << "unexpected output shape " << A << "x" << N << " nc=" << nc << "\n"; return 1; }
        int nAnch = chanFirst ? N : A, nAttr = chanFirst ? A : N;
        auto at = [&](int attr, int i) -> float { return chanFirst ? raw[attr * nAnch + i] : raw[i * nAttr + attr]; };
        std::vector<Det> cand;
        for (int i = 0; i < nAnch; ++i) {
            int bc = 0; float bs = -1;
            for (int c = 0; c < nc; ++c) { float s = at(4 + c, i); if (s > bs) { bs = s; bc = c; } }
            if (bs < confThr) continue;
            float cx = at(0, i), cy = at(1, i), w = at(2, i), h = at(3, i);
            Det d; d.cls = bc; d.score = bs;
            d.x1 = (float)((cx - w / 2 - pl) / r); d.y1 = (float)((cy - h / 2 - pt) / r);
            d.x2 = (float)((cx + w / 2 - pl) / r); d.y2 = (float)((cy + h / 2 - pt) / r);
            d.x1 = std::max(0.f, std::min(d.x1, (float)img.cols - 1)); d.y1 = std::max(0.f, std::min(d.y1, (float)img.rows - 1));
            d.x2 = std::max(0.f, std::min(d.x2, (float)img.cols - 1)); d.y2 = std::max(0.f, std::min(d.y2, (float)img.rows - 1));
            if (d.x2 > d.x1 && d.y2 > d.y1) cand.push_back(d);
        }
        std::sort(cand.begin(), cand.end(), [](const Det& a, const Det& b) { return a.score > b.score; });
        std::vector<Det> keep; std::vector<bool> used(cand.size(), false);
        for (size_t i = 0; i < cand.size(); ++i) { if (used[i]) continue; keep.push_back(cand[i]); for (size_t j = i + 1; j < cand.size(); ++j) if (!used[j] && cand[j].cls == cand[i].cls && iou(cand[i], cand[j]) > iouThr) used[j] = true; }
        totalDets += (int)keep.size();
        double ms = msSince(t0); fullMs.push_back(ms);
        std::string stem = fs::path(fp).stem().string();
        // render
        cv::Mat vis = img.clone();
        for (auto& d : keep) {
            int oc = (!cmap.empty() && d.cls < (int)cmap.size()) ? cmap[d.cls] : d.cls;
            int ci = d.cls % (int)names.size(); cv::Scalar col(pal[3 * ci + 2], pal[3 * ci + 1], pal[3 * ci]);
            cv::rectangle(vis, cv::Point((int)d.x1, (int)d.y1), cv::Point((int)d.x2, (int)d.y2), col, 2);
            std::string lab = names[d.cls] + " " + num(d.score, 2);
            int base = 0; cv::Size ts = cv::getTextSize(lab, cv::FONT_HERSHEY_SIMPLEX, 0.42, 1, &base);
            int ty = std::max((int)d.y1 - 4, ts.height + 4);
            cv::rectangle(vis, cv::Point((int)d.x1, ty - ts.height - 3), cv::Point((int)d.x1 + ts.width + 4, ty + 3), col, cv::FILLED);
            cv::putText(vis, lab, cv::Point((int)d.x1 + 2, ty), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(15, 15, 15), 1, cv::LINE_AA);
        }
        cv::imwrite((fs::path(outDir) / "render" / (stem + ".png")).string(), vis);
        js += "    {\"frame\": " + std::to_string(std::stoi(stem)) + ", \"file\": \"" + stem + ".png\", \"width\": " + std::to_string(img.cols) + ", \"height\": " + std::to_string(img.rows) + ", \"detections\": [";
        for (size_t k = 0; k < keep.size(); ++k) {
            auto& d = keep[k]; int oc = (!cmap.empty() && d.cls < (int)cmap.size()) ? cmap[d.cls] : d.cls;
            js += (k ? ",\n      " : "\n      ") + std::string("{\"class_id\": ") + std::to_string(oc) + ", \"label_en\": \"" + names[d.cls] + "\", \"score\": " + num(d.score, 4) +
                  ", \"x1\": " + num(d.x1) + ", \"y1\": " + num(d.y1) + ", \"x2\": " + num(d.x2) + ", \"y2\": " + num(d.y2) + "}";
        }
        js += "\n    ]}";
        js += (++imgIdx < files.size() ? "," : "");
        js += "\n";
        std::cout << "[yolo] " << stem << " " << num(ms, 1) << " ms dets=" << keep.size() << "\n";
    }
    js += "  ]\n}\n";
    std::ofstream jf((fs::path(outDir) / "detections.json").string()); jf << js; jf.close();
    double mean = std::accumulate(fullMs.begin(), fullMs.end(), 0.0) / std::max(1, (int)fullMs.size());
    double bmean = std::accumulate(bench.begin(), bench.end(), 0.0) / std::max(1, (int)bench.size());
    double totalS = std::chrono::duration<double>(std::chrono::steady_clock::now() - tAll).count();
    std::cout << "[yolo] done n=" << fullMs.size() << " mean " << num(mean) << " ms (" << num(1000.0 / mean) << " FPS), bench fwd mean " << num(bmean) << " ms, total " << num(totalS, 2) << "s; dets=" << totalDets << "; threads=" << threads << " OpenCV " << CV_VERSION << "\n";
    std::ofstream bf((fs::path(outDir) / "bench.json").string());
    bf << "{\n  \"schema\": \"xunjing.warehouse_det.cpp_bench/1\",\n  \"model\": \"" << model << "\",\n  \"imgsz\": " << imgsz << ", \"conf\": " << num(confThr) << ", \"iou\": " << num(iouThr) << ",\n  \"threads\": " << threads << ", \"images\": " << fullMs.size() << ", \"total_dets\": " << totalDets << ",\n  \"preprocess_forward_post_ms\": {\"mean\": " << num(mean) << ", \"median\": " << num(pct(fullMs, 0.5)) << ", \"p95\": " << num(pct(fullMs, 0.95)) << ", \"min\": " << num(*std::min_element(fullMs.begin(), fullMs.end())) << ", \"max\": " << num(*std::max_element(fullMs.begin(), fullMs.end())) << "},\n  \"fps_mean\": " << num(1000.0 / mean) << ",\n  \"bench_forward_ms\": {\"iters\": " << benchIters << ", \"mean\": " << num(bmean) << ", \"median\": " << num(pct(bench, 0.5)) << ", \"p95\": " << num(pct(bench, 0.95)) << "},\n  \"total_s\": " << num(totalS, 3) << "\n}\n";
    return 0;
}
