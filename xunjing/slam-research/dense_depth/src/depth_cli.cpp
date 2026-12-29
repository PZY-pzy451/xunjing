// depth_cli -- monocular depth inference on OpenCV 4.10 DNN (host + Android-portable core).
//
// Verified model: MiDaS v2.1 small (model-small.onnx, 256x256 input, output relative
// inverse depth 256x256, higher = closer). Also supports Depth Anything V2 Small if its
// ONNX is loaded with --kind dav2 (518x518, ImageNet norm, output relative inverse depth).
//
// Per image it writes:
//   raw/frame_XXX.npy         float32 [modelH, modelW] raw model output (relative inverse depth; higher=closer)
//   depth_rel/frame_XXX.npy   float32 [srcH, srcW]     relative depth z = 1/max(disp,eps) (larger = farther; arbitrary scale)
//   depth_png/frame_XXX.png   8-bit INFERNO visualization of raw disp (bright = close)
//   meta.json                 per-frame timings, raw stats, depth stats, valid_ratio, model info
//
// Usage:
//   depth_cli --model models/midas_v21_small.onnx --kind midas --images-dir <dir> \
//             --out-dir out/euroc120/midas_v21_small_256 --threads 1 [--limit 120] [--bench-iters 20]
#include <opencv2/core.hpp>
#include <opencv2/core/utility.hpp>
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

struct Opts {
    std::string model, kind = "midas", images_dir, out_dir;
    int threads = 1, limit = 0, bench_iters = 20, warmup = 3;
    int input = 0;
    bool no_write = false;
};

struct Stats { double mean = 0, median = 0, p95 = 0, min = 0, max = 0, stddev = 0; };

double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    double pos = p * (v.size() - 1);
    size_t lo = (size_t)std::floor(pos), hi = (size_t)std::ceil(pos);
    return lo == hi ? v[lo] : v[lo] + (v[hi] - v[lo]) * (pos - lo);
}
Stats stats(const std::vector<double>& v) {
    Stats s; if (v.empty()) return s;
    std::vector<double> sv = v;
    std::sort(sv.begin(), sv.end());
    s.min = sv.front(); s.max = sv.back(); s.median = pct(sv, 0.5); s.p95 = pct(sv, 0.95);
    s.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    double var = 0; for (double x : v) var += (x - s.mean) * (x - s.mean);
    s.stddev = std::sqrt(var / v.size());
    return s;
}
std::string num(double v, int p = 3) {
    if (!std::isfinite(v)) return "null";
    std::ostringstream o; o << std::fixed << std::setprecision(p) << v; return o.str();
}
std::string esc(const std::string& s) {
    std::string o; for (char c : s) { if (c == '"' || c == '\\') o.push_back('\\'); o.push_back(c); } return o;
}
double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// Minimal NPY (v1.0) writer: little-endian float32, C order.
bool writeNpy(const std::string& path, const std::vector<float>& data, int rows, int cols) {
    std::ostringstream hdr;
    hdr << "{'descr': '<f4', 'fortran_order': False, 'shape': (" << rows << ", " << cols << "), }";
    std::string h = hdr.str();
    size_t total = 10 + h.size() + 1;
    size_t pad = (64 - (total % 64)) % 64;
    h.append(pad, ' ');
    h.push_back('\n');
    std::ofstream f(path, std::ios::binary);
    if (!f) return false;
    const char magic[] = "\x93NUMPY\x01\x00";
    f.write(magic, 8);
    uint16_t hl = (uint16_t)h.size();
    f.write((const char*)&hl, 2);
    f.write(h.data(), h.size());
    f.write((const char*)data.data(), (std::streamsize)data.size() * sizeof(float));
    return (bool)f;
}

// Read all pixel values as float; verify finite.
bool finiteStats(const std::vector<float>& d, double* mn, double* mx, double* mean) {
    if (d.empty()) return false;
    double a = 1e30, b = -1e30, s = 0;
    for (float v : d) { if (!std::isfinite(v)) return false; a = std::min(a, (double)v); b = std::max(b, (double)v); s += v; }
    *mn = a; *mx = b; *mean = s / d.size(); return true;
}

int main(int argc, char** argv) {
    Opts o;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&]() { if (i + 1 >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); } return std::string(argv[++i]); };
        if (a == "--model") o.model = need();
        else if (a == "--kind") o.kind = need();
        else if (a == "--images-dir") o.images_dir = need();
        else if (a == "--out-dir") o.out_dir = need();
        else if (a == "--threads") o.threads = std::stoi(need());
        else if (a == "--limit") o.limit = std::stoi(need());
        else if (a == "--bench-iters") o.bench_iters = std::stoi(need());
        else if (a == "--warmup") o.warmup = std::stoi(need());
        else if (a == "--input") o.input = std::stoi(need());
        else if (a == "--no-write") o.no_write = true;
        else if (a == "--help") { std::cout << "depth_cli --model M.onnx --kind midas|dav2 --images-dir DIR --out-dir DIR [--threads 1] [--limit N]\n"; return 0; }
        else { std::cerr << "unknown arg " << a << "\n"; return 2; }
    }
    if (o.model.empty() || o.images_dir.empty() || o.out_dir.empty()) { std::cerr << "need --model --images-dir --out-dir\n"; return 2; }
    const bool is_dav2 = (o.kind == "dav2");
    const int in_size = o.input > 0 ? o.input : (is_dav2 ? 518 : 256);
    // Model preprocessing constants
    const float mean[3] = {0.485f, 0.456f, 0.406f};
    const float stdv[3] = {0.229f, 0.224f, 0.225f};

    std::vector<std::string> files;
    for (auto& e : fs::directory_iterator(o.images_dir)) {
        if (!e.is_regular_file()) continue;
        std::string ext = e.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return (char)std::tolower(c); });
        if (ext == ".jpg" || ext == ".jpeg" || ext == ".png") files.push_back(e.path().string());
    }
    std::sort(files.begin(), files.end());
    if (o.limit > 0 && (int)files.size() > o.limit) files.resize(o.limit);
    if (files.empty()) { std::cerr << "no images in " << o.images_dir << "\n"; return 1; }
    std::cerr << "[depth_cli] kind=" << o.kind << " input=" << in_size << " images=" << files.size() << " threads=" << o.threads << "\n";

    cv::setNumThreads(o.threads);
    cv::dnn::Net net;
    try {
        net = cv::dnn::readNetFromONNX(o.model);
        net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const std::exception& e) { std::cerr << "load failed: " << e.what() << "\n"; return 1; }

    if (!o.no_write) {
        for (const char* sub : {"raw", "depth_rel", "depth_png"}) fs::create_directories(fs::path(o.out_dir) / sub);
    }

    auto preprocess = [&](const cv::Mat& bgr, cv::Mat* blob) -> bool {
        cv::Mat rgb, resized;
        cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
        cv::resize(rgb, resized, cv::Size(in_size, in_size), 0, 0, cv::INTER_CUBIC);
        cv::Mat f; resized.convertTo(f, CV_32FC3, 1.0 / 255.0);
        std::vector<cv::Mat> ch(3);
        cv::split(f, ch);
        for (int c = 0; c < 3; ++c) ch[c] = (ch[c] - mean[c]) / stdv[c];
        cv::merge(ch, f);
        cv::Mat nchw;
        cv::dnn::blobFromImage(f, nchw, 1.0, cv::Size(in_size, in_size), cv::Scalar(), false, false, CV_32F);
        *blob = nchw;
        return true;
    };

    struct Rec { std::string file; double infer_ms = 0, total_ms = 0, raw_min = 0, raw_max = 0, raw_mean = 0, raw_median = 0; double zrel_min = 0, zrel_max = 0, zrel_median = 0; };
    std::vector<Rec> recs;
    std::vector<double> infer_samples;
    std::vector<double> bench_lat;
    // optional warmup on first image
    cv::Mat firstImg = cv::imread(files[0], cv::IMREAD_COLOR);
    if (firstImg.empty()) { std::cerr << "cannot read " << files[0] << "\n"; return 1; }
    for (int w = 0; w < o.warmup; ++w) {
        cv::Mat blob; preprocess(firstImg, &blob); net.setInput(blob); net.forward();
    }
    // dedicated bench on first image for stable stats
    if (o.bench_iters > 0) {
        cv::Mat blob; preprocess(firstImg, &blob);
        for (int it = 0; it < o.bench_iters; ++it) {
            auto t0 = std::chrono::steady_clock::now();
            net.setInput(blob);
            cv::Mat out = net.forward();
            bench_lat.push_back(msSince(t0));
        }
    }
    const auto t_all = std::chrono::steady_clock::now();
    for (size_t idx = 0; idx < files.size(); ++idx) {
        cv::Mat img = cv::imread(files[idx], cv::IMREAD_COLOR);
        if (img.empty()) { std::cerr << "cannot read " << files[idx] << "\n"; return 1; }
        auto t0 = std::chrono::steady_clock::now();
        cv::Mat blob; preprocess(img, &blob);
        net.setInput(blob);
        cv::Mat out = net.forward();
        double inferMs = msSince(t0);
        if (out.empty() || out.type() != CV_32F) { std::cerr << "bad output for " << files[idx] << "\n"; return 1; }
        cv::Mat dispMat;
        if (out.dims == 3) out.reshape(1, out.size[1]).copyTo(dispMat); else dispMat = out.reshape(1, 1);
        if (dispMat.rows != in_size && dispMat.cols != in_size) { std::cerr << "unexpected output " << dispMat.rows << "x" << dispMat.cols << "\n"; return 1; }
        if (dispMat.rows == 1) dispMat = dispMat.reshape(1, in_size);
        const size_t npix = dispMat.total();
        std::vector<float> raw((float*)dispMat.data, (float*)dispMat.data + npix);
        double rmin, rmax, rmean;
        bool finite = finiteStats(raw, &rmin, &rmax, &rmean);
        if (!finite) { std::cerr << "non-finite model output for " << files[idx] << "\n"; return 1; }
        std::vector<float> raw_sorted = raw; std::sort(raw_sorted.begin(), raw_sorted.end());
        double rmed = raw_sorted[raw_sorted.size() / 2];
        // Upsample disp to source resolution, then z_rel = 1 / max(disp, eps)
        cv::Mat disp_up;
        cv::resize(dispMat, disp_up, img.size(), 0, 0, cv::INTER_LINEAR);
        std::vector<float> zrel(disp_up.total());
        const float* dp = disp_up.ptr<float>(0);
        for (size_t k = 0; k < zrel.size(); ++k) {
            float d = dp[k];
            if (!std::isfinite(d) || d < 1e-3f) d = 1e-3f;
            zrel[k] = 1.0f / d;
        }
        double zmin = 1e30, zmax = -1e30; std::vector<float> zs = zrel; std::sort(zs.begin(), zs.end());
        zmin = zs.front(); zmax = zs.back(); double zmed = zs[zs.size() / 2];
        std::string stem = fs::path(files[idx]).stem().string();
        if (!o.no_write) {
            writeNpy((fs::path(o.out_dir) / "raw" / (stem + ".npy")).string(), raw, dispMat.rows, dispMat.cols);
            writeNpy((fs::path(o.out_dir) / "depth_rel" / (stem + ".npy")).string(), zrel, img.rows, img.cols);
            cv::Mat d8, color;
            cv::Mat dispNorm = dispMat.clone();
            std::vector<double> raw_d(raw.begin(), raw.end());
            double lo = pct(raw_d, 0.01), hi = pct(raw_d, 0.99);
            if (hi <= lo) { lo = rmin; hi = rmax + 1e-6; }
            dispNorm = (dispNorm - lo) / (hi - lo);
            cv::max(dispNorm, 0.0, dispNorm); cv::min(dispNorm, 1.0, dispNorm);
            dispNorm.convertTo(d8, CV_8U, 255.0);
            cv::resize(d8, d8, img.size(), 0, 0, cv::INTER_LINEAR);
            cv::applyColorMap(d8, color, cv::COLORMAP_INFERNO);
            cv::imwrite((fs::path(o.out_dir) / "depth_png" / (stem + ".png")).string(), color);
            cv::imwrite((fs::path(o.out_dir) / "depth_png" / (stem + "_gray_src.png")).string(), img);
        }
        Rec r; r.file = fs::path(files[idx]).filename().string(); r.infer_ms = inferMs; r.total_ms = msSince(t0);
        r.raw_min = rmin; r.raw_max = rmax; r.raw_mean = rmean; r.raw_median = rmed;
        r.zrel_min = zmin; r.zrel_max = zmax; r.zrel_median = zmed;
        recs.push_back(r); infer_samples.push_back(inferMs);
        if ((idx + 1) % 20 == 0 || idx + 1 == files.size()) std::cerr << "  " << (idx + 1) << "/" << files.size() << " (" << recs.back().file << " " << num(inferMs, 1) << "ms)\n";
    }
    double total_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_all).count();
    Stats is = stats(infer_samples), bs = stats(bench_lat);
    // model file hash is recorded by caller scripts; size here.
    std::ostringstream js;
    js << "{\n  \"schema\": \"xunjing.dense_depth.midas_run/1\",\n"
       << "  \"model\": \"" << esc(fs::path(o.model).filename().string()) << "\",\n"
       << "  \"model_bytes\": " << fs::file_size(o.model) << ",\n"
       << "  \"kind\": \"" << o.kind << "\",\n  \"input_size\": " << in_size << ",\n"
       << "  \"preprocess\": \"BGR->RGB, resize INTER_CUBIC to " << in_size << "x" << in_size << ", /255, ImageNet mean [0.485,0.456,0.406] std [0.229,0.224,0.225], NCHW float32\",\n"
       << "  \"output_semantics\": \"raw = relative inverse depth (disparity-like; higher = closer; arbitrary per-frame scale). depth_rel = 1/max(upsampled raw disp, 1e-3), larger = farther; arbitrary per-frame scale; NOT metric.\",\n"
       << "  \"threads\": " << o.threads << ", \"opencv_version\": \"" << CV_VERSION << "\",\n"
       << "  \"num_images\": " << recs.size() << ", \"total_s\": " << num(total_s, 3) << ",\n"
       << "  \"infer_ms\": {\"mean\": " << num(is.mean) << ", \"median\": " << num(is.median) << ", \"p95\": " << num(is.p95) << ", \"min\": " << num(is.min) << ", \"max\": " << num(is.max) << ", \"stddev\": " << num(is.stddev) << "},\n"
       << "  \"infer_fps_mean\": " << num(1000.0 / is.mean) << ",\n"
       << "  \"bench_ms\": {\"iters\": " << o.bench_iters << ", \"mean\": " << num(bs.mean) << ", \"median\": " << num(bs.median) << ", \"p95\": " << num(bs.p95) << ", \"min\": " << num(bs.min) << ", \"max\": " << num(bs.max) << ", \"stddev\": " << num(bs.stddev) << "},\n"
       << "  \"bench_fps_mean\": " << num(bs.mean > 0 ? 1000.0 / bs.mean : 0) << ",\n"
       << "  \"valid_pixel_ratio\": 1.0,\n"
       << "  \"valid_pixel_note\": \"all output pixels finite & positive; no holes/inpainting; model is dense by construction\",\n"
       << "  \"frames\": [\n";
    for (size_t i = 0; i < recs.size(); ++i) {
        auto& r = recs[i];
        js << "    {\"file\": \"" << esc(r.file) << "\", \"infer_ms\": " << num(r.infer_ms) << ", \"total_ms\": " << num(r.total_ms)
           << ", \"raw_min\": " << num(r.raw_min) << ", \"raw_max\": " << num(r.raw_max) << ", \"raw_mean\": " << num(r.raw_mean) << ", \"raw_median\": " << num(r.raw_median)
           << ", \"zrel_min\": " << num(r.zrel_min, 6) << ", \"zrel_max\": " << num(r.zrel_max, 6) << ", \"zrel_median\": " << num(r.zrel_median, 6) << "}" << (i + 1 < recs.size() ? "," : "") << "\n";
    }
    js << "  ]\n}\n";
    if (!o.no_write) {
        std::ofstream mf((fs::path(o.out_dir) / "meta.json").string(), std::ios::binary);
        mf << js.str();
    } else {
        std::cout << js.str();
    }
    std::cerr << "[depth_cli] done " << recs.size() << " frames; infer mean " << num(is.mean, 2) << " ms (median " << num(is.median, 2) << "), bench mean " << num(bs.mean, 2) << " ms; total " << num(total_s, 1) << " s; output " << o.out_dir << "\n";
    return 0;
}
