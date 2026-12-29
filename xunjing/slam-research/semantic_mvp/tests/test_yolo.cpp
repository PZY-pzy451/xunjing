// Host self-tests for xunjing::semantic::YoloDetector.
// Exercises real YOLOv8n inference on the bundled real COCO sample image
// (bus.jpg from Ultralytics assets) at 640 / 416 / 320, label tables, IoU/NMS,
// determinism, grayscale fallback, error paths and concurrent detect() calls.
//
// Run from semantic_mvp root:  ./build/test_yolo
// Optional argv[1]: project root directory (default ".").

#include "xunjing/semantic/yolo_detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using xunjing::semantic::BBox;
using xunjing::semantic::Detection;
using xunjing::semantic::DetectorConfig;
using xunjing::semantic::ModelFlavor;
using xunjing::semantic::YoloDetector;

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const std::string& what) {
    if (cond) {
        ++g_pass;
        std::cout << "  [PASS] " << what << "\n";
    } else {
        ++g_fail;
        std::cout << "  [FAIL] " << what << "\n";
    }
}

bool approx(double a, double b, double eps = 1e-3) { return std::fabs(a - b) <= eps; }

std::string fmtScore(double v) {
    std::ostringstream o;
    o.setf(std::ios::fixed);
    o.precision(3);
    o << v;
    return o.str();
}

const Detection* findClass(const std::vector<Detection>& dets, const std::string& label, float min_score = 0.0f) {
    const Detection* best = nullptr;
    for (const auto& d : dets) {
        if (label == d.label_en && d.score >= min_score && (best == nullptr || d.score > best->score)) best = &d;
    }
    return best;
}

int countClass(const std::vector<Detection>& dets, const std::string& label, float min_score = 0.0f) {
    int n = 0;
    for (const auto& d : dets) {
        if (label == d.label_en && d.score >= min_score) ++n;
    }
    return n;
}

void run(const std::string& root) {
    const std::string models = root + "/models";
    const std::string bus_path = root + "/samples/bus.jpg";

    std::cout << "\n== 1. COCO-80 label tables ==\n";
    {
        const auto& en = YoloDetector::coco80LabelsEn();
        const auto& zh = YoloDetector::coco80LabelsZh();
        check(en.size() == 80 && zh.size() == 80, "80 English + 80 Chinese labels");
        check(en[0] == "person" && zh[0] == "人", "class 0 = person / 人");
        check(en[39] == "bottle" && zh[39] == "瓶子", "class 39 = bottle / 瓶子");
        check(en[41] == "cup" && zh[41] == "杯子", "class 41 = cup / 杯子");
        check(en[56] == "chair" && zh[56] == "椅子", "class 56 = chair / 椅子");
        check(en[57] == "couch" && zh[57] == "沙发", "class 57 = couch / 沙发");
        check(en[58] == "potted plant" && zh[58] == "盆栽", "class 58 = potted plant / 盆栽");
        check(en[60] == "dining table" && zh[60] == "餐桌", "class 60 = dining table / 餐桌");
        check(en[62] == "tv" && zh[62] == "电视", "class 62 = tv / 电视");
        check(en[63] == "laptop" && zh[63] == "笔记本电脑", "class 63 = laptop / 笔记本电脑");
        check(en[73] == "book" && zh[73] == "书", "class 73 = book / 书");
        check(en[79] == "toothbrush" && zh[79] == "牙刷", "class 79 = toothbrush / 牙刷");
        check(std::string(YoloDetector::labelEn(0)) == "person" && std::string(YoloDetector::labelZh(56)) == "椅子",
              "labelEn/labelZh accessors");
        check(std::string(YoloDetector::labelEn(-1)).empty() && std::string(YoloDetector::labelZh(80)).empty(),
              "out-of-range labels return empty string");
        bool all_nonempty = true;
        for (int i = 0; i < 80; ++i) all_nonempty = all_nonempty && !en[i].empty() && !zh[i].empty();
        check(all_nonempty, "no empty label entries");
        check(std::string(YoloDetector::version()) == "xunjing-yolo/1.0.0", "version string");
    }

    std::cout << "\n== 2. IoU + class-aware NMS (synthetic) ==\n";
    {
        BBox a{0, 0, 10, 10};
        BBox b{0, 0, 10, 10};
        BBox c{5, 5, 15, 15};
        BBox d{20, 20, 30, 30};
        check(approx(YoloDetector::boxIoU(a, b), 1.0), "IoU identical = 1.0");
        check(approx(YoloDetector::boxIoU(a, c), 25.0 / 175.0), "IoU 10x10 vs shifted 10x10 = 25/175");
        check(approx(YoloDetector::boxIoU(a, d), 0.0), "IoU disjoint = 0");
        check(approx(YoloDetector::boxIoU(a, BBox{10, 0, 20, 10}), 0.0), "IoU touching edges = 0");

        std::vector<Detection> dets;
        auto mk = [](float x1, float y1, float x2, float y2, float s, int c) {
            Detection d;
            d.box = {x1, y1, x2, y2};
            d.score = s;
            d.class_id = c;
            d.label_en = YoloDetector::labelEn(c);
            d.label_zh = YoloDetector::labelZh(c);
            return d;
        };
        dets.push_back(mk(0, 0, 10, 10, 0.60f, 0));   // person low
        dets.push_back(mk(1, 1, 11, 11, 0.90f, 0));   // person high, overlaps -> suppresses 0.60
        dets.push_back(mk(0, 0, 10, 10, 0.50f, 1));   // bicycle, same box, different class -> kept
        dets.push_back(mk(100, 100, 120, 120, 0.80f, 2));  // car disjoint -> kept
        YoloDetector::applyClassAwareNMS(dets, 0.45f, 100);
        check(dets.size() == 3, "NMS keeps 3 (suppresses only same-class overlap)");
        check(approx(dets[0].score, 0.90) && dets[0].class_id == 0, "NMS sorted by score, highest first");
        check(dets[1].class_id == 2 && approx(dets[1].score, 0.80), "second highest = disjoint car");
        check(dets[2].class_id == 1 && approx(dets[2].score, 0.50), "different-class overlapping box kept");

        std::vector<Detection> dets2 = dets;
        YoloDetector::applyClassAwareNMS(dets2, 0.45f, 2);
        check(dets2.size() == 2, "max_detections=2 respected");
        std::vector<Detection> dets3 = dets;
        YoloDetector::applyClassAwareNMS(dets3, 0.45f, 0);
        check(dets3.empty(), "max_detections=0 -> no detections");
        std::vector<Detection> dets4;
        YoloDetector::applyClassAwareNMS(dets4, 0.45f, 10);
        check(dets4.empty(), "NMS on empty input");
    }

    std::cout << "\n== 3. Error paths ==\n";
    {
        YoloDetector det;
        std::vector<Detection> out;
        std::string err;
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        check(!img.empty(), "can read samples/bus.jpg");
        check(!det.detect(img, out, &err), "detect before load fails");
        check(!err.empty() && out.empty(), "error reported and output cleared before load");

        DetectorConfig cfg;
        cfg.model_path = models + "/does-not-exist.onnx";
        check(!det.load(cfg, &err) && !det.isLoaded(), "load missing model fails cleanly");
        check(!err.empty(), "missing-model error non-empty");

        cfg.model_path = models + "/yolov8n-640.onnx";
        cfg.input_size = 640;
        cfg.verbose = false;
        check(det.load(cfg, &err), "load 640 model succeeds");
        check(det.isLoaded() && det.inputSize() == 640 && det.numClasses() == 80, "loaded metadata: size 640, 80 classes");

        cv::Mat empty;
        check(!det.detect(empty, out, &err) && !err.empty(), "empty image rejected");
        cv::Mat two_channel(48, 48, CV_8UC2, cv::Scalar(0, 0));
        check(!det.detect(two_channel, out, &err) && !err.empty(), "2-channel image rejected");
        cv::Mat float_img(48, 48, CV_32FC3, cv::Scalar(0, 0, 0));
        check(!det.detect(float_img, out, &err) && !err.empty(), "non-8U image rejected");

        det.unload();
        check(!det.isLoaded() && det.inputSize() == 0 && det.numClasses() == 0, "unload resets state");
        check(!det.detect(img, out, &err), "detect after unload fails");
        // reload after unload works
        check(det.load(cfg, &err), "reload after unload succeeds");
    }

    std::cout << "\n== 4. Real inference: YOLOv8n 640 on bus.jpg ==\n";
    std::vector<Detection> dets640;
    Detection bus640;
    bool have_bus640 = false;
    {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = models + "/yolov8n-640.onnx";
        cfg.input_size = 640;
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        check(det.load(cfg, &err), "load 640 model");
        xunjing::semantic::DetectTimings tm;
        check(det.detect(img, dets640, &err, &tm), "detect 640 succeeds");
        std::cout << "    detect total=" << fmtScore(tm.total_ms) << " ms (pre " << fmtScore(tm.preprocess_ms)
                  << ", fwd " << fmtScore(tm.forward_ms) << ", post " << fmtScore(tm.postprocess_ms) << "), "
                  << dets640.size() << " detections\n";
        for (const auto& d : dets640) {
            std::cout << "      " << d.class_id << " " << d.label_en << " / " << d.label_zh << " "
                      << fmtScore(d.score) << " [" << fmtScore(d.box.x1) << "," << fmtScore(d.box.y1) << ","
                      << fmtScore(d.box.x2) << "," << fmtScore(d.box.y2) << "]\n";
        }
        check(dets640.size() >= 4 && dets640.size() <= 10, "brake bus.jpg yields ~5 detections (>=4)");
        const Detection* bus = findClass(dets640, "bus", 0.70f);
        check(bus != nullptr, "bus detected with score >= 0.70");
        check(countClass(dets640, "person", 0.30f) >= 3, ">=3 persons with score >= 0.30");
        check(dets640.size() >= 1 && dets640[0].score >= dets640.back().score, "results sorted by descending score");
        if (bus != nullptr) {
            bus640 = *bus;
            have_bus640 = true;
            check(bus->label_zh == std::string("公交车"), "bus label_zh is 公交车");
            // Known reference box from Ultralytics ONNX Runtime on bus.jpg [31.5, 230.7, 801.4, 775.8].
            const BBox ref{31.5f, 230.7f, 801.4f, 775.8f};
            const float iou = YoloDetector::boxIoU(bus->box, ref);
            std::cout << "    bus box IoU vs Ultralytics ONNX-Runtime reference = " << fmtScore(iou) << "\n";
            check(iou >= 0.95f, "bus box matches ONNX-Runtime reference (IoU >= 0.95)");
            check(bus->box.x1 >= 0 && bus->box.y1 >= 0 && bus->box.x2 <= img.cols && bus->box.y2 <= img.rows,
                  "bus pixel box inside image");
        }
        bool norm_consistent = true;
        bool all_bounds = true;
        for (const auto& d : dets640) {
            norm_consistent = norm_consistent && approx(d.nx1, d.box.x1 / img.cols, 1e-5) &&
                              approx(d.ny1, d.box.y1 / img.rows, 1e-5) &&
                              approx(d.nx2, d.box.x2 / img.cols, 1e-5) &&
                              approx(d.ny2, d.box.y2 / img.rows, 1e-5);
            all_bounds = all_bounds && d.nx1 >= 0.f && d.nx2 <= 1.f && d.ny1 >= 0.f && d.ny2 <= 1.f &&
                         d.nx2 > d.nx1 && d.ny2 > d.ny1 && d.class_id >= 0 && d.class_id < 80 &&
                         d.score >= 0.25f && d.score <= 1.0f;
        }
        check(norm_consistent, "normalized coords consistent with pixel boxes");
        check(all_bounds, "all boxes valid, within image, score >= conf");
    }

    std::cout << "\n== 5. Determinism, grayscale and threshold behaviour ==\n";
    {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = models + "/yolov8n-640.onnx";
        cfg.input_size = 640;
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        check(det.load(cfg, &err), "reload 640 for determinism tests");
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        std::vector<Detection> a, b;
        check(det.detect(img, a, &err) && det.detect(img, b, &err), "two repeated detects succeed");
        bool same = a.size() == b.size();
        for (std::size_t i = 0; same && i < a.size(); ++i) {
            same = a[i].class_id == b[i].class_id && approx(a[i].score, b[i].score, 1e-5) &&
                   approx(a[i].box.x1, b[i].box.x1, 1e-3) && approx(a[i].box.y1, b[i].box.y1, 1e-3) &&
                   approx(a[i].box.x2, b[i].box.x2, 1e-3) && approx(a[i].box.y2, b[i].box.y2, 1e-3);
        }
        check(same, "repeat detect() is deterministic (same classes/scores/boxes)");

        cv::Mat gray;
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
        std::vector<Detection> gd;
        check(det.detect(gray, gd, &err), "grayscale CV_8UC1 input accepted");
        const Detection* gbus = findClass(gd, "bus", 0.60f);
        check(gbus != nullptr, "bus still detected on grayscale input");
        if (gbus != nullptr && have_bus640) {
            const float iou = YoloDetector::boxIoU(gbus->box, bus640.box);
            std::cout << "    grayscale bus IoU vs BGR bus = " << fmtScore(iou) << " (" << gd.size()
                      << " vs " << dets640.size() << " detections)\n";
            check(iou >= 0.90f, "grayscale bus box aligns with BGR bus box (IoU >= 0.90)");
        }

        // Conf threshold 0.5 must drop low-confidence people but keep high-score bus.
        cfg.conf_threshold = 0.5f;
        check(det.load(cfg, &err), "reload with conf 0.5");
        std::vector<Detection> hi;
        check(det.detect(img, hi, &err), "detect with conf 0.5");
        check(hi.size() < dets640.size() && hi.size() >= 4, "conf 0.5 reduces detections (still bus + 3 persons)");
        check(findClass(hi, "bus", 0.5f) != nullptr, "bus survives conf 0.5");
        bool all_hi = true;
        for (const auto& d : hi) all_hi = all_hi && d.score >= 0.5f;
        check(all_hi, "all returned scores >= conf 0.5");

        // max_detections caps output.
        cfg.conf_threshold = 0.25f;
        cfg.max_detections = 2;
        check(det.load(cfg, &err), "reload with max_det=2");
        std::vector<Detection> capped;
        check(det.detect(img, capped, &err) && capped.size() == 2, "max_detections=2 caps output");
        check(capped[0].score >= capped[1].score, "capped output sorted by score");

        // High confidence threshold yields zero detections and still success.
        cfg.max_detections = 100;
        cfg.conf_threshold = 0.9999f;
        check(det.load(cfg, &err), "reload with conf 0.9999");
        std::vector<Detection> none;
        check(det.detect(img, none, &err) && none.empty(), "conf 0.9999 returns success with zero detections");
    }

    std::cout << "\n== 6. 416 and 320 models + auto input size ==\n";
    for (int size : {416, 320}) {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = models + "/yolov8n-" + std::to_string(size) + ".onnx";
        cfg.input_size = 0;  // auto from filename suffix
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        check(det.load(cfg, &err), "load " + std::to_string(size) + " model (auto size)");
        check(det.inputSize() == size, "auto-detected input_size == " + std::to_string(size));
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        std::vector<Detection> ds;
        xunjing::semantic::DetectTimings tm;
        check(det.detect(img, ds, &err, &tm), "detect " + std::to_string(size) + " succeeds");
        std::cout << "    " << size << ": " << ds.size() << " detections, total=" << fmtScore(tm.total_ms)
                  << " ms, fwd=" << fmtScore(tm.forward_ms) << " ms";
        const Detection* bus = findClass(ds, "bus", 0.60f);
        std::cout << ", bus=" << (bus ? fmtScore(bus->score) : std::string("none")) << "\n";
        check(bus != nullptr, std::to_string(size) + " detects bus with score >= 0.60");
        check(countClass(ds, "person", 0.20f) >= 2, std::to_string(size) + " detects >=2 persons");
        check(ds.size() >= 3 && ds.size() <= 10, std::to_string(size) + " yields plausible count");
        check(det.flavor() == ModelFlavor::YOLOv8, "resolved flavor == YOLOv8");
        bool bounds = true;
        for (const auto& d : ds) {
            bounds = bounds && d.box.x1 >= 0 && d.box.y1 >= 0 && d.box.x2 <= img.cols && d.box.y2 <= img.rows &&
                     d.nx1 >= 0 && d.nx2 <= 1 && d.label_zh != nullptr && std::string(d.label_zh).size() > 0;
        }
        check(bounds, std::to_string(size) + " boxes in bounds and labels populated");
    }

    std::cout << "\n== 6b. loadFromMemory (Android asset bytes path) ==\n";
    {
        std::ifstream f(models + "/yolov8n-320.onnx", std::ios::binary);
        std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        check(bytes.size() > 1000000, "read 320 ONNX bytes into memory");
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = "assets:yolov8n-320.onnx";
        cfg.input_size = 320;
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        check(det.loadFromMemory(bytes.data(), bytes.size(), cfg, &err), "loadFromMemory(320) succeeds");
        check(det.isLoaded() && det.inputSize() == 320 && det.numClasses() == 80, "in-memory loaded metadata ok");
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        std::vector<Detection> ds;
        check(det.detect(img, ds, &err), "detect after loadFromMemory succeeds");
        const Detection* bus = findClass(ds, "bus", 0.60f);
        check(bus != nullptr && countClass(ds, "person", 0.20f) >= 2, "in-memory model detects bus + persons");
        YoloDetector empty_det;
        check(!empty_det.loadFromMemory(nullptr, 0, cfg, &err), "loadFromMemory(nullptr, 0) rejected");
    }

    std::cout << "\n== 7. Concurrent detect() on a shared detector ==\n";
    {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = models + "/yolov8n-320.onnx";
        cfg.input_size = 320;
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        check(det.load(cfg, &err), "load 320 model for concurrency test");
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        std::vector<Detection> single;
        check(det.detect(img, single, &err), "single-thread baseline detect");
        std::atomic<int> errors{0};
        std::atomic<int> mismatches{0};
        constexpr int kThreads = 2;
        constexpr int kIters = 3;
        std::vector<std::thread> threads;
        for (int t = 0; t < kThreads; ++t) {
            threads.emplace_back([&]() {
                for (int k = 0; k < kIters; ++k) {
                    std::vector<Detection> d;
                    std::string e;
                    if (!det.detect(img, d, &e)) {
                        errors.fetch_add(1);
                        continue;
                    }
                    bool ok = d.size() == single.size();
                    for (std::size_t i = 0; ok && i < d.size(); ++i) {
                        ok = d[i].class_id == single[i].class_id && approx(d[i].score, single[i].score, 1e-5) &&
                             approx(d[i].box.x1, single[i].box.x1, 1e-3) && approx(d[i].box.y2, single[i].box.y2, 1e-3);
                    }
                    if (!ok) mismatches.fetch_add(1);
                }
            });
        }
        for (auto& t : threads) t.join();
        check(errors.load() == 0, "2 threads x 3 concurrent detects: no errors");
        check(mismatches.load() == 0, "concurrent results identical to single-thread baseline");
    }

    std::cout << "\n==============================================\n";
    std::cout << "RESULT: PASS=" << g_pass << " FAIL=" << g_fail << "\n";
}

}  // namespace

int main(int argc, char** argv) {
    const std::string root = (argc > 1) ? argv[1] : ".";
    try {
        run(root);
    } catch (const std::exception& e) {
        std::cout << "UNCAUGHT EXCEPTION: " << e.what() << "\n";
        std::cout << "RESULT: PASS=" << g_pass << " FAIL=" << g_fail + 1 << "\n";
        return 1;
    }
    return g_fail == 0 ? 0 : 1;
}
