// seg_onnx_cli — host OpenCV 4.10 DNN inference for warehouse UNet segmentation ONNX.
// Input:  [1,3,H,W] RGB float32, /255 + ImageNet mean/std (see export meta)
// Output: [1,C,H,W] softmax probabilities; argmax at model res -> bilinear upsample probs -> argmax at source res.
// Usage: seg_onnx_cli --model models/warehouse_unet_small.onnx --images-dir DIR [--limit N] --out-dir DIR
//                     [--input-size 384 288] [--threads 1] [--bench-iters 20] [--palette "#..,#..,.."]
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

static double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
static std::string num(double v, int p = 2) {
    std::ostringstream o; o << std::fixed << std::setprecision(p) << v; return o.str();
}
static std::vector<int> parseHexPalette(const std::string& s) {
    std::vector<int> out; std::string cur;
    for (size_t i = 0; i <= s.size(); ++i) {
        if (i == s.size() || s[i] == ',') {
            if (!cur.empty() && cur[0] == '#') {
                int r = std::stoi(cur.substr(1, 2), nullptr, 16), g = std::stoi(cur.substr(3, 2), nullptr, 16), b = std::stoi(cur.substr(5, 2), nullptr, 16);
                out.push_back(r); out.push_back(g); out.push_back(b);
            }
            cur.clear();
        } else if (s[i] != ' ') cur.push_back(s[i]);
    }
    return out;
}
static double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0; std::sort(v.begin(), v.end());
    double pos = p * (v.size() - 1); size_t lo = (size_t)std::floor(pos), hi = (size_t)std::ceil(pos);
    return lo == hi ? v[lo] : v[lo] + (v[hi] - v[lo]) * (pos - lo);
}

int main(int argc, char** argv) {
    std::string model, imagesDir, outDir, paletteHex = "#8C8F94,#B8BEC6,#D9DDE3,#4E9BD6,#E6A34D,#E06666,#B07CC6";
    int inW = 384, inH = 288, threads = 1, benchIters = 20, limit = 0;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&]() { if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); } return std::string(argv[++i]); };
        if (a == "--model") model = need();
        else if (a == "--images-dir") imagesDir = need();
        else if (a == "--out-dir") outDir = need();
        else if (a == "--input-size") { inW = std::stoi(need()); inH = std::stoi(need()); }
        else if (a == "--threads") threads = std::stoi(need());
        else if (a == "--bench-iters") benchIters = std::stoi(need());
        else if (a == "--limit") limit = std::stoi(need());
        else if (a == "--palette") paletteHex = need();
        else if (a == "--help") { std::cout << "seg_onnx_cli --model M.onnx --images-dir DIR --out-dir DIR [--limit N] [--input-size 384 288] [--threads 1] [--bench-iters 20] [--palette ...]\n"; return 0; }
        else { std::cerr << "unknown arg " << a << "\n"; return 2; }
    }
    if (model.empty() || imagesDir.empty() || outDir.empty()) { std::cerr << "need --model --images-dir --out-dir\n"; return 2; }
    std::vector<std::string> files;
    for (auto& e : fs::directory_iterator(imagesDir)) {
        if (!e.is_regular_file()) continue;
        std::string ext = e.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); });
        if (ext == ".png" || ext == ".jpg" || ext == ".jpeg") files.push_back(e.path().string());
    }
    std::sort(files.begin(), files.end());
    if (limit > 0 && (int)files.size() > limit) files.resize(limit);
    if (files.empty()) { std::cerr << "no images in " << imagesDir << "\n"; return 1; }
    fs::create_directories(outDir);
    std::vector<int> pal = parseHexPalette(paletteHex);
    if ((int)pal.size() < 7 * 3) { std::cerr << "palette needs 7 RGB hex colors\n"; return 2; }

    cv::setNumThreads(threads);
    cv::dnn::Net net;
    try {
        net = cv::dnn::readNetFromONNX(model);
        net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const std::exception& e) { std::cerr << "load failed: " << e.what() << "\n"; return 1; }
    const float meanv[3] = {0.485f, 0.456f, 0.406f}, stdvv[3] = {0.229f, 0.224f, 0.225f};
    cv::Mat firstBgr = cv::imread(files[0], cv::IMREAD_COLOR);
    if (firstBgr.empty()) { std::cerr << "cannot read " << files[0] << "\n"; return 1; }
    auto preprocess = [&](const cv::Mat& bgr, cv::Mat* blob) {
        cv::Mat rgb, rs, f;
        cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
        cv::resize(rgb, rs, cv::Size(inW, inH), 0, 0, cv::INTER_LINEAR);
        rs.convertTo(f, CV_32FC3, 1.0 / 255.0);
        std::vector<cv::Mat> ch(3); cv::split(f, ch);
        for (int c = 0; c < 3; ++c) ch[c] = (ch[c] - meanv[c]) / stdvv[c];
        cv::merge(ch, f);
        cv::dnn::blobFromImage(f, *blob, 1.0, cv::Size(inW, inH), cv::Scalar(), false, false, CV_32F);
    };
    cv::Mat blob0; preprocess(firstBgr, &blob0);
    for (int w = 0; w < 2; ++w) { net.setInput(blob0); net.forward(); }
    std::vector<double> bench;
    for (int it = 0; it < benchIters; ++it) {
        auto t0 = std::chrono::steady_clock::now(); net.setInput(blob0); cv::Mat o = net.forward(); bench.push_back(msSince(t0));
    }
    double bmean = 0; for (double x : bench) bmean += x; bmean /= std::max(1, (int)bench.size());
    const auto tAll = std::chrono::steady_clock::now();
    std::vector<double> inferTimes;
    int C = 0, outH = 0, outW = 0;
    for (auto& fpath : files) {
        cv::Mat img = cv::imread(fpath, cv::IMREAD_COLOR);
        if (img.empty()) { std::cerr << "cannot read " << fpath << "\n"; continue; }
        auto t0 = std::chrono::steady_clock::now();
        cv::Mat blob; preprocess(img, &blob); net.setInput(blob); cv::Mat out = net.forward();
        std::vector<int> outShape(out.size.p, out.size.p + out.dims);
        if (out.dims != 4 || out.size[1] != 7) { std::cerr << "unexpected output dims\n"; return 1; }
        int c = out.size[1], oh = out.size[2], ow = out.size[3];
        C = c; outH = oh; outW = ow;
        cv::Mat out3(c, oh * ow, CV_32F); out3 = out.reshape(1, c);
        // upsample each prob channel to source size, then argmax
        std::vector<cv::Mat> up(c);
        for (int k = 0; k < c; ++k) {
            cv::Mat ch(oh, ow, CV_32F, (void*)out3.ptr<float>(k));
            cv::resize(ch, up[k], img.size(), 0, 0, cv::INTER_LINEAR);
        }
        cv::Mat ids(img.rows, img.cols, CV_8U), color(img.rows, img.cols, CV_8UC3);
        for (int y = 0; y < img.rows; ++y) {
            const float* p0 = up[0].ptr<float>(y); const float* p1 = up[1].ptr<float>(y); const float* p2 = up[2].ptr<float>(y);
            const float* p3 = up[3].ptr<float>(y); const float* p4 = up[4].ptr<float>(y); const float* p5 = up[5].ptr<float>(y); const float* p6 = up[6].ptr<float>(y);
            uint8_t* idp = ids.ptr<uint8_t>(y); cv::Vec3b* cp = color.ptr<cv::Vec3b>(y);
            for (int x = 0; x < img.cols; ++x) {
                float vals[7] = {p0[x], p1[x], p2[x], p3[x], p4[x], p5[x], p6[x]};
                int best = 0; for (int k = 1; k < 7; ++k) if (vals[k] > vals[best]) best = k;
                idp[x] = (uint8_t)best; cp[x] = cv::Vec3b((uchar)pal[best * 3 + 2], (uchar)pal[best * 3 + 1], (uchar)pal[best * 3]);
            }
        }
        double ms = msSince(t0); inferTimes.push_back(ms);
        std::string stem = fs::path(fpath).stem().string();
        cv::imwrite((fs::path(outDir) / (stem + "_ids.png")).string(), ids);
        cv::imwrite((fs::path(outDir) / (stem + "_color.png")).string(), color);
        std::cout << "[seg] " << stem << " " << ms << " ms; classes=" << ids.size() << "\n";
    }
    // stats
    std::vector<double> sorted = inferTimes;
    double mean = std::accumulate(inferTimes.begin(), inferTimes.end(), 0.0) / std::max(1, (int)inferTimes.size());
    double totalS = std::chrono::duration<double>(std::chrono::steady_clock::now() - tAll).count();
    std::cout << "[seg] done n=" << inferTimes.size() << " mean " << num(mean) << " ms (" << num(1000.0 / mean) << " FPS) total " << num(totalS) << " s; output C=" << C << " " << outW << "x" << outH << " -> source res; bench " << benchIters << " iters mean " << num(bmean) << " ms median " << num(pct(bench, 0.5)) << " p95 " << num(pct(bench, 0.95)) << " (threads=" << threads << ", OpenCV " << CV_VERSION << ")\n";
    std::ofstream js((fs::path(outDir) / "bench.json").string());
    js << "{\n  \"schema\": \"xunjing.warehouse_semantic.cpp_bench/1\",\n  \"model\": \"" << model << "\",\n  \"images\": " << inferTimes.size() << ",\n  \"threads\": " << threads << ",\n  \"input_w\": " << inW << ", \"input_h\": " << inH << ",\n  \"out_c\": " << C << ", \"out_w\": " << outW << ", \"out_h\": " << outH << ",\n  \"preprocess_forward_post_ms\": {\"mean\": " << num(mean) << ", \"median\": " << num(pct(inferTimes, 0.5)) << ", \"p95\": " << num(pct(inferTimes, 0.95)) << ", \"min\": " << num(*std::min_element(inferTimes.begin(), inferTimes.end())) << ", \"max\": " << num(*std::max_element(inferTimes.begin(), inferTimes.end())) << "},\n  \"fps_mean\": " << num(1000.0 / mean) << ",\n  \"bench_forward_ms\": {\"iters\": " << benchIters << ", \"mean\": " << num(bmean) << ", \"median\": " << num(pct(bench, 0.5)) << ", \"p95\": " << num(pct(bench, 0.95)) << "},\n  \"total_s\": " << num(totalS, 3) << "\n}\n";
    return 0;
}
