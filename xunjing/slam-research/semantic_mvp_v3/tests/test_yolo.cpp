// Host self-tests for xunjing::semantic::YoloDetector v2.0.0 (task-21).
// Covers: OIV7 601-class labels/groups/fixed colors/allowlists, zero hard-coded 80,
// real inference on real OIV7 indoor images (living room / kitchen), indoor_filter,
// custom allowlist, COCO-80 fallback family + aligned colors, loadFromMemory,
// grayscale, determinism, error paths, 416 model and concurrent detect().
//
// Run from semantic_mvp_v3 root:  ./build/test_yolo .
#include "xunjing/semantic/yolo_detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <set>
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
int g_pass = 0, g_fail = 0;
void check(bool cond, const std::string& what) {
    if (cond) { ++g_pass; std::cout << "  [PASS] " << what << "\n"; }
    else { ++g_fail; std::cout << "  [FAIL] " << what << "\n"; }
}
bool approx(double a, double b, double eps = 1e-3) { return std::fabs(a - b) <= eps; }
const Detection* findClass(const std::vector<Detection>& ds, const std::string& en, float min_score = 0.0f) {
    const Detection* best = nullptr;
    for (const auto& d : ds)
        if (en == d.label_en && d.score >= min_score && (!best || d.score > best->score)) best = &d;
    return best;
}
int countInGroup(const std::vector<Detection>& ds, const std::string& gid, float min_score = 0.0f) {
    int n = 0;
    for (const auto& d : ds) if (gid == d.group_id && d.score >= min_score) ++n;
    return n;
}
void run(const std::string& root) {
    const std::string models = root + "/models";
    const std::string oiv7_320 = models + "/yolov8n-oiv7-320.onnx";
    const std::string oiv7_416 = models + "/yolov8n-oiv7-416.onnx";
    const std::string coco_320 = root + "/../semantic_mvp/models/yolov8n-320.onnx";
    const std::string bus_path = root + "/samples/bus.jpg";
    const std::string living_path = root + "/samples/indoor/living_room_tv_couch.jpg";
    const std::string kitchen_path = root + "/samples/indoor/kitchen_cabinets_sink_fridge.jpg";

    std::cout << "\n== 1. OIV7 601-class labels / groups / fixed colors ==\n";
    {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 0;
        cfg.conf_threshold = 0.25f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        check(det.load(cfg, &err), "load OIV7-320 (num_classes auto from 605 attrs)");
        check(det.isLoaded() && det.inputSize() == 320, "loaded + inputSize=320");
        check(det.numClasses() == 601, "numClasses()==601 (not hard-coded 80)");
        check(std::string(YoloDetector::activeLabelFamily()) == "oiv7", "activeLabelFamily()==oiv7");
        check(YoloDetector::numLabels() == 601, "numLabels()==601");
        check(std::string(YoloDetector::labelEn(0)) == "Accordion", "labelEn(0)==Accordion");
        check(std::string(YoloDetector::labelEn(381)) == "Person", "labelEn(381)==Person");
        check(std::string(YoloDetector::labelZh(381)) == "人", "labelZh(381)==人");
        check(std::string(YoloDetector::labelZh(104)) == "椅子", "labelZh(104)==椅子");
        check(std::string(YoloDetector::labelZh(57)) == "瓶子", "labelZh(57)==瓶子");
        check(std::string(YoloDetector::labelZh(345)) == "马克杯", "labelZh(345)==马克杯");
        check(std::string(YoloDetector::labelZh(54)) == "书", "labelZh(54)==书");
        check(std::string(YoloDetector::labelZh(258)) == "盆栽", "labelZh(258)==盆栽");
        check(std::string(YoloDetector::labelZh(527)) == "电视", "labelZh(527)==电视");
        check(std::string(YoloDetector::labelZh(304)) == "笔记本电脑", "labelZh(304)==笔记本电脑");
        check(std::string(YoloDetector::labelZh(77)) == "橱柜", "labelZh(77)==橱柜");
        check(std::string(YoloDetector::labelZh(460)) == "水槽", "labelZh(460)==水槽");
        check(std::string(YoloDetector::labelZh(587)) == "窗户", "labelZh(587)==窗户");
        check(std::string(YoloDetector::labelZh(600)) == "西葫芦", "labelZh(600)==西葫芦");
        check(std::string(YoloDetector::groupZh(104)) == "家具 / 家居", "groupZh(104)==家具 / 家居");
        check(std::string(YoloDetector::groupZh(381)) == "人物 / 服饰", "groupZh(381)==人物 / 服饰");
        check(std::string(YoloDetector::groupZh(527)) == "电子 / 电器", "groupZh(527)==电子 / 电器");
        check(std::string(YoloDetector::groupZh(57)) == "餐具 / 容器", "groupZh(57)==餐具 / 容器");
        check(std::string(YoloDetector::groupZh(258)) == "植物 / 装饰 / 文具", "groupZh(258)==植物 / 装饰 / 文具");
        check(YoloDetector::colorArgb(381) == 0xFFEF7150u, "Person fixed color #EF7150");
        check(YoloDetector::colorArgb(104) == 0xFF7397F9u, "Chair fixed color #7397F9");
        check(YoloDetector::colorArgb(136) == 0xFF4188F7u, "Couch fixed color #4188F7");
        check(YoloDetector::colorArgb(527) == 0xFF8D55EDu, "Television fixed color #8D55ED");
        check(YoloDetector::colorArgb(304) == 0xFFEE89EAu, "Laptop fixed color #EE89EA");
        check(YoloDetector::colorArgb(57) == 0xFF49F73Eu, "Bottle fixed color #49F73E");
        check(YoloDetector::colorArgb(54) == 0xFFBEF93Bu, "Book fixed color #BEF93B");
        check(std::string(YoloDetector::colorHex(381)) == "#EF7150", "colorHex(381)==#EF7150");
        check(YoloDetector::colorArgb(9999) == 0xFFB0BEC5u, "invalid id -> default grey");
        std::set<uint32_t> uniq;
        bool all_alpha = true, all_en_zh = true;
        for (int i = 0; i < 601; ++i) {
            uniq.insert(YoloDetector::colorArgb(i));
            all_alpha = all_alpha && ((YoloDetector::colorArgb(i) >> 24) == 0xFFu);
            all_en_zh = all_en_zh && std::string(YoloDetector::labelEn(i)).size() > 0 &&
                        std::string(YoloDetector::labelZh(i)).size() > 0 &&
                        std::string(YoloDetector::groupZh(i)).size() > 0;
        }
        check(uniq.size() == 601, "all 601 classes have unique fixed ARGB colors");
        check(all_alpha, "all colors have alpha=0xFF");
        check(all_en_zh, "all 601 classes have en/zh/group labels");
        check(YoloDetector::coco80LabelsEn().size() == 80, "coco80 label tables kept");
        check(YoloDetector::oiv7LabelsEn().size() == 601 && YoloDetector::oiv7LabelsZh().size() == 601, "oiv7 label vectors 601");
        check(YoloDetector::isCoreClass(104) && YoloDetector::isCoreClass(381) && YoloDetector::isCoreClass(322),
              "Chair/Person/Man in core allowlist");
        check(YoloDetector::isIndoorClass(104) && YoloDetector::isIndoorClass(600) == false, "isIndoorClass: Chair yes, Zucchini no");
        check(!YoloDetector::isCoreClass(0) && !YoloDetector::isIndoorClass(0), "Accordion not indoor/core");
        check(det.flavor() == ModelFlavor::Auto || det.flavor() == ModelFlavor::YOLOv8, "flavor resolved");
    }

    std::cout << "\n== 2. Error paths ==\n";
    {
        YoloDetector det;
        std::vector<Detection> out;
        std::string err;
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        check(!det.detect(img, out, &err) && !err.empty(), "detect before load fails with error");
        DetectorConfig cfg;
        cfg.model_path = models + "/missing-oiv7.onnx";
        check(!det.load(cfg, &err) && !det.isLoaded(), "missing model load fails");
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 9;
        check(!det.load(cfg, &err), "invalid indoor_filter rejected");
        cfg.indoor_filter = 0;
        cfg.allowed_class_ids = {9999};
        check(!det.load(cfg, &err), "invalid allowed_class_ids rejected");
        cfg.allowed_class_ids.clear();
        check(det.load(cfg, &err), "valid load works");
        cv::Mat empty;
        check(!det.detect(empty, out, &err) && !err.empty(), "empty image rejected");
        cv::Mat two(48, 48, CV_8UC2, cv::Scalar(0, 0));
        check(!det.detect(two, out, &err) && !err.empty(), "2-channel image rejected");
        cv::Mat f32(48, 48, CV_32FC3, cv::Scalar(0, 0, 0));
        check(!det.detect(f32, out, &err) && !err.empty(), "non-8U image rejected");
        // model fixed at 320 fed with wrong declared size 416 -> OpenCV shape mismatch -> clean error
        DetectorConfig bad = cfg;
        bad.input_size = 416;
        check(det.load(bad, &err), "load model while declaring wrong input_size (load itself ok)");
        check(!det.detect(img, out, &err) && !err.empty(), "input_size mismatch fails cleanly at detect");
        det.unload();
        check(!det.isLoaded() && det.inputSize() == 0 && det.numClasses() == 0, "unload resets loaded metadata");
        check(det.load(cfg, &err), "reload after unload works");
    }

    std::cout << "\n== 3. OIV7-320 real inference: bus.jpg (person classes) ==\n";
    {
        YoloDetector det;
        DetectorConfig cfg;
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 0;
        cfg.conf_threshold = 0.10f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        std::string err;
        cv::Mat img = cv::imread(bus_path, cv::IMREAD_COLOR);
        check(det.load(cfg, &err), "load OIV7-320 for bus inference");
        std::vector<Detection> all;
        xunjing::semantic::DetectTimings tm;
        check(det.detect(img, all, &err, &tm), "OIV7-320 detect bus.jpg succeeds");
        std::cout << "    detections=" << all.size() << " total=" << tm.total_ms << "ms fwd=" << tm.forward_ms << "ms\n";
        for (const auto& d : all) std::cout << "      " << d.class_id << " " << d.label_en << "/" << d.label_zh
                                             << " " << d.score << " [" << d.box.x1 << "," << d.box.y1 << "," << d.box.x2 << "," << d.box.y2 << "]\n";
        check(all.size() >= 5, "OIV7-320 yields >=5 detections at conf 0.10 on bus.jpg");
        check(countInGroup(all, "person", 0.30f) >= 2, ">=2 person-group detections with score>=0.30 (Man 0.383/0.338)");
        check(findClass(all, "Man", 0.30f) != nullptr, "Man detected >=0.30");
        check(findClass(all, "Land vehicle", 0.25f) != nullptr, "Land vehicle detected >=0.25");
        check(det.numClasses() == 601, "numClasses still 601 after detect");
        bool fields_ok = true, bounds_ok = true;
        for (const auto& d : all) {
            fields_ok = fields_ok && d.color_argb == YoloDetector::colorArgb(d.class_id) &&
                        std::string(d.label_en).size() > 0 && std::string(d.label_zh).size() > 0 &&
                        std::string(d.group_id).size() > 0 && std::string(d.group_zh).size() > 0 &&
                        approx(d.nx1, d.box.x1 / img.cols, 1e-5) && approx(d.ny2, d.box.y2 / img.rows, 1e-5);
            bounds_ok = bounds_ok && d.box.x1 >= 0 && d.box.y1 >= 0 && d.box.x2 <= img.cols && d.box.y2 <= img.rows &&
                        d.nx2 > d.nx1 && d.ny2 > d.ny1 && d.score >= 0.10f && d.score <= 1.0f;
        }
        check(fields_ok, "Detection color/group/label fields populated & normalized coords consistent");
        check(bounds_ok, "all boxes in bounds, score in [conf,1]");

        // indoor_filter: default core allowlist vs all
        cfg.indoor_filter = 1;
        check(det.load(cfg, &err), "reload OIV7-320 with indoor_filter=1 (core, default)");
        std::vector<Detection> core;
        check(det.detect(img, core, &err), "core-filtered detect succeeds");
        bool only_core = true;
        for (const auto& d : core) only_core = only_core && YoloDetector::isCoreClass(d.class_id) && d.indoor;
        check(only_core && core.size() < all.size(), "core filter returns fewer boxes, all core/indoor flagged");
        check(countInGroup(core, "person", 0.30f) >= 2, "core filter keeps person classes (Man in core)");
        cfg.indoor_filter = 2;
        check(det.load(cfg, &err), "reload with indoor_filter=2 (extended)");
        std::vector<Detection> ext;
        check(det.detect(img, ext, &err) && ext.size() >= core.size() && ext.size() <= all.size(),
              "extended filter between core and all");
        // custom allowlist
        cfg.indoor_filter = 0;
        cfg.allowed_class_ids = {104};
        check(det.load(cfg, &err), "reload with custom allowed_class_ids={104 Chair}");
        cv::Mat living = cv::imread(living_path, cv::IMREAD_COLOR);
        cfg.conf_threshold = 0.15f;
        check(det.load(cfg, &err), "reload custom allowlist conf=0.15");
        std::vector<Detection> chairs;
        check(det.detect(living, chairs, &err), "custom allowlist detect on living room succeeds");
        check(!chairs.empty() && findClass(chairs, "Chair", 0.20f) != nullptr, "custom allowlist returns Chair on living room");
        bool only_chair = true;
        for (const auto& d : chairs) only_chair = only_chair && d.class_id == 104;
        check(only_chair, "custom allowlist suppresses every non-Chair class");
    }

    std::cout << "\n== 4. Indoor real images: OIV7-320 / OIV7-416 vs COCO-320 fallback ==\n";
    {
        cv::Mat living = cv::imread(living_path, cv::IMREAD_COLOR);
        cv::Mat kitchen = cv::imread(kitchen_path, cv::IMREAD_COLOR);
        check(!living.empty() && !kitchen.empty(), "real indoor sample images readable (OIV7 validation subset)");
        DetectorConfig cfg;
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 0;
        cfg.conf_threshold = 0.15f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        YoloDetector det;
        std::string err;
        check(det.load(cfg, &err), "load OIV7-320 for indoor tests");
        std::vector<Detection> lr, kt;
        check(det.detect(living, lr, &err) && det.detect(kitchen, kt, &err), "OIV7-320 detects living room + kitchen");
        check(findClass(lr, "Table", 0.25f) != nullptr && findClass(lr, "Chair", 0.20f) != nullptr,
              "living room: Table + Chair detected");
        check(findClass(kt, "Cabinetry", 0.30f) != nullptr, "kitchen: Cabinetry (new OIV7 class) detected >=0.30");
        check(findClass(kt, "Chest of drawers", 0.15f) != nullptr || findClass(kt, "Cabinetry", 0.30f) != nullptr,
              "kitchen: new indoor classes detected");

        cfg.model_path = oiv7_416;
        cfg.input_size = 416;
        cfg.conf_threshold = 0.15f;
        check(det.load(cfg, &err), "load OIV7-416");
        check(det.numClasses() == 601 && det.inputSize() == 416, "OIV7-416 metadata ok");
        std::vector<Detection> lr416, kt416;
        check(det.detect(living, lr416, &err) && det.detect(kitchen, kt416, &err), "OIV7-416 detects living room + kitchen");
        check(findClass(lr416, "Studio couch", 0.15f) != nullptr || findClass(lr416, "Couch", 0.10f) != nullptr,
              "416 living room: couch-family detected");
        check(findClass(lr416, "Curtain", 0.25f) != nullptr, "416 living room: Curtain detected");
        check(findClass(kt416, "Cabinetry", 0.30f) != nullptr, "416 kitchen: Cabinetry detected");
        check(lr416.size() >= lr.size(), "416 yields >= boxes than 320 on living room");

        // COCO-80 fallback model: family switches, old JNI label helpers still work; colors aligned.
        DetectorConfig cc;
        cc.model_path = coco_320;
        cc.input_size = 320;
        cc.indoor_filter = 0;
        cc.conf_threshold = 0.20f;
        cc.iou_threshold = 0.45f;
        cc.max_detections = 100;
        cc.num_threads = 1;
        check(det.load(cc, &err), "load COCO-80 fallback model in v3 detector");
        check(det.numClasses() == 80 && std::string(YoloDetector::activeLabelFamily()) == "coco80",
              "COCO fallback: 80 classes + coco80 family");
        check(std::string(YoloDetector::labelEn(0)) == "person" && std::string(YoloDetector::labelZh(56)) == "椅子",
              "COCO fallback labels dispatch correctly");
        std::vector<Detection> lrc, ktc, busc;
        cv::Mat bus = cv::imread(bus_path, cv::IMREAD_COLOR);
        check(det.detect(living, lrc, &err) && det.detect(kitchen, ktc, &err) && det.detect(bus, busc, &err),
              "COCO-320 detects living room / kitchen / bus");
        const Detection* tv = findClass(lrc, "tv", 0.50f);
        const Detection* couch = findClass(lrc, "couch", 0.50f);
        check(tv != nullptr && couch != nullptr, "COCO fallback: living room tv + couch at high confidence");
        check(findClass(ktc, "refrigerator", 0.60f) != nullptr && findClass(ktc, "microwave", 0.60f) != nullptr &&
              findClass(ktc, "sink", 0.30f) != nullptr, "COCO fallback: kitchen refrigerator/microwave/sink");
        // aligned colors: COCO tv == OIV7 Television color; COCO person == OIV7 Person color
        check(YoloDetector::colorArgb(62) == 0xFF8D55EDu, "COCO tv color aligned with OIV7 Television (#8D55ED)");
        check(YoloDetector::colorArgb(0) == 0xFFEF7150u, "COCO person color aligned with OIV7 Person (#EF7150)");
        check(tv && tv->color_argb == 0xFF8D55EDu && couch && std::string(couch->group_zh) == "其他",
              "COCO fallback detections carry aligned colors");
        bool coco_indoor_flag = true;
        for (const auto& d : lrc) coco_indoor_flag = coco_indoor_flag && !d.indoor;
        check(coco_indoor_flag, "COCO fallback indoor flag is false (allowlist is OIV7-specific)");
    }

    std::cout << "\n== 5. Determinism, grayscale, thresholds, loadFromMemory ==\n";
    {
        cv::Mat living = cv::imread(living_path, cv::IMREAD_COLOR);
        cv::Mat bus = cv::imread(bus_path, cv::IMREAD_COLOR);
        DetectorConfig cfg;
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 0;
        cfg.conf_threshold = 0.10f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        YoloDetector det;
        std::string err;
        check(det.load(cfg, &err), "reload for determinism/grayscale");
        std::vector<Detection> a, b;
        check(det.detect(bus, a, &err) && det.detect(bus, b, &err), "two repeated bus detects");
        bool same = a.size() == b.size();
        for (size_t i = 0; same && i < a.size(); ++i)
            same = a[i].class_id == b[i].class_id && approx(a[i].score, b[i].score, 1e-5) &&
                   approx(a[i].box.x1, b[i].box.x1, 1e-3) && approx(a[i].box.y2, b[i].box.y2, 1e-3);
        check(same, "repeat detect() deterministic");
        cv::Mat gray;
        cv::cvtColor(bus, gray, cv::COLOR_BGR2GRAY);
        std::vector<Detection> gd;
        check(det.detect(gray, gd, &err), "grayscale CV_8UC1 accepted");
        const Detection* gm = findClass(gd, "Man", 0.30f);
        const Detection* cm = findClass(a, "Man", 0.30f);
        check(gm != nullptr && cm != nullptr && YoloDetector::boxIoU(gm->box, cm->box) >= 0.85f,
              "grayscale Man box aligns with BGR (IoU>=0.85)");
        cfg.conf_threshold = 0.30f;
        check(det.load(cfg, &err), "reload conf 0.30");
        std::vector<Detection> hi;
        check(det.detect(bus, hi, &err) && hi.size() < a.size(), "higher conf reduces detections");
        bool hi_ok = true;
        for (const auto& d : hi) hi_ok = hi_ok && d.score >= 0.30f;
        check(hi_ok, "all scores >= conf 0.30");
        cfg.conf_threshold = 0.10f;
        cfg.max_detections = 2;
        check(det.load(cfg, &err), "reload max_det=2");
        std::vector<Detection> capped;
        check(det.detect(bus, capped, &err) && capped.size() == 2, "max_detections=2 caps output");
        cfg.max_detections = 100;
        cfg.conf_threshold = 0.9999f;
        check(det.load(cfg, &err), "reload conf 0.9999");
        std::vector<Detection> none;
        check(det.detect(bus, none, &err) && none.empty(), "conf 0.9999 returns success with 0 detections");

        // loadFromMemory (Android assets path)
        std::ifstream f(oiv7_320, std::ios::binary);
        std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        check(bytes.size() > 10000000, "read OIV7-320 ONNX bytes");
        YoloDetector mem;
        DetectorConfig mc;
        mc.model_path = "assets:yolov8n-oiv7-320.onnx";
        mc.input_size = 320;
        mc.indoor_filter = 1;
        mc.conf_threshold = 0.15f;
        mc.iou_threshold = 0.45f;
        mc.max_detections = 50;
        mc.num_threads = 1;
        check(mem.loadFromMemory(bytes.data(), bytes.size(), mc, &err), "loadFromMemory(OIV7-320) succeeds");
        check(mem.numClasses() == 601 && std::string(YoloDetector::activeLabelFamily()) == "oiv7", "in-memory OIV7 metadata ok");
        std::vector<Detection> md;
        check(mem.detect(living, md, &err), "detect after loadFromMemory succeeds");
        check(findClass(md, "Chair", 0.20f) != nullptr || findClass(md, "Table", 0.25f) != nullptr,
              "in-memory OIV7 core-filtered living room detects Chair/Table");
        bool mem_core = true;
        for (const auto& d : md) mem_core = mem_core && YoloDetector::isCoreClass(d.class_id);
        check(mem_core, "in-memory default indoor_filter=1 keeps only core classes");
        YoloDetector empty_det;
        check(!empty_det.loadFromMemory(nullptr, 0, mc, &err), "loadFromMemory(nullptr,0) rejected");
    }

    std::cout << "\n== 6. Concurrent detect() on shared OIV7 detector ==\n";
    {
        DetectorConfig cfg;
        cfg.model_path = oiv7_320;
        cfg.input_size = 320;
        cfg.indoor_filter = 0;
        cfg.conf_threshold = 0.10f;
        cfg.iou_threshold = 0.45f;
        cfg.max_detections = 100;
        cfg.num_threads = 1;
        YoloDetector det;
        std::string err;
        check(det.load(cfg, &err), "load OIV7-320 concurrency test");
        cv::Mat bus = cv::imread(bus_path, cv::IMREAD_COLOR);
        std::vector<Detection> single;
        check(det.detect(bus, single, &err), "single-thread baseline");
        std::atomic<int> errors{0}, mismatches{0};
        std::vector<std::thread> ts;
        for (int t = 0; t < 2; ++t) {
            ts.emplace_back([&]() {
                for (int k = 0; k < 2; ++k) {
                    std::vector<Detection> d;
                    std::string e;
                    if (!det.detect(bus, d, &e)) { errors.fetch_add(1); continue; }
                    bool ok = d.size() == single.size();
                    for (size_t i = 0; ok && i < d.size(); ++i)
                        ok = d[i].class_id == single[i].class_id && approx(d[i].score, single[i].score, 1e-5) &&
                             approx(d[i].box.x1, single[i].box.x1, 1e-3);
                    if (!ok) mismatches.fetch_add(1);
                }
            });
        }
        for (auto& t : ts) t.join();
        check(errors.load() == 0, "2 threads x 2 concurrent OIV7 detects: no errors");
        check(mismatches.load() == 0, "concurrent OIV7 results identical to baseline");
    }

    std::cout << "\n==============================================\n";
    std::cout << "RESULT: PASS=" << g_pass << " FAIL=" << g_fail << "\n";
}
}  // namespace

int main(int argc, char** argv) {
    const std::string root = (argc > 1) ? argv[1] : ".";
    try { run(root); }
    catch (const std::exception& e) {
        std::cout << "UNCAUGHT EXCEPTION: " << e.what() << "\n";
        std::cout << "RESULT: PASS=" << g_pass << " FAIL=" << g_fail + 1 << "\n";
        return 1;
    }
    return g_fail == 0 ? 0 : 1;
}
