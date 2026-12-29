// xunjing::semantic::YoloDetector v2.0.0 implementation (task-21 indoor MVP).
// Supports OIV7 601-class YOLOv8n-oiv7 (default) and COCO-80 YOLOv8n (fallback);
// num_classes is inferred from the model output tensor, not hard-coded.
//
// Original project code; bundled YOLOv8n / YOLOv8n-oiv7 ONNX weights are AGPL-3.0
// (Ultralytics) -- see models/THIRD_PARTY_LICENSES.md.

#include "xunjing/semantic/yolo_detector.hpp"
#include "xunjing/semantic/oiv7_labels.hpp"
#include "xunjing/semantic/coco80_colors.hpp"

#include <opencv2/core/utility.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <utility>

namespace xunjing {
namespace semantic {
namespace {

constexpr int kNumClasses = 80;   // COCO-80 (legacy baseline)
constexpr int kOiv7Classes = 601; // Open Images V7 (2026 Ultralytics YOLOv8n-oiv7 export)
constexpr int kYoloV8Coords = 4;   // cx, cy, w, h (no objectness)
constexpr int kYoloV5Coords = 5;   // cx, cy, w, h, objectness
constexpr float kLetterboxPadValue = 114.0f;  // Ultralytics letterbox fill (RGB grey)
constexpr char kVersion[] = "xunjing-yolo/2.0.0";

// Active label/color family for the static (id-only) accessors used by JNI.
// Set when a model is loaded/detected; defaults to COCO-80 for backward compatibility.
constexpr int kFamilyCoco80 = 1;
constexpr int kFamilyOiv7 = 2;
std::atomic<int> g_active_family{kFamilyCoco80};
constexpr uint32_t kDefaultColor = 0xFFB0BEC5u;

// COCO-80 class names in canonical order (ids 0..79).
const char* const kCoco80En[kNumClasses] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"};

// Chinese labels (UTF-8), same order. Indoor / warehouse-relevant classes were the
// priority for wording: 人/椅子/沙发/盆栽/餐桌/电视/笔记本/瓶子/杯子/书/箱子...
const char* const kCoco80Zh[kNumClasses] = {
    "人", "自行车", "汽车", "摩托车", "飞机", "公交车", "火车", "卡车", "船",
    "交通信号灯", "消防栓", "停车标志", "停车计时器", "长椅", "鸟", "猫",
    "狗", "马", "羊", "牛", "大象", "熊", "斑马", "长颈鹿", "背包",
    "雨伞", "手提包", "领带", "行李箱", "飞盘", "滑雪板", "单板滑雪板", "运动球",
    "风筝", "棒球棒", "棒球手套", "滑板", "冲浪板", "网球拍",
    "瓶子", "红酒杯", "杯子", "叉子", "刀", "勺子", "碗", "香蕉", "苹果",
    "三明治", "橙子", "西兰花", "胡萝卜", "热狗", "披萨", "甜甜圈", "蛋糕", "椅子",
    "沙发", "盆栽", "床", "餐桌", "马桶", "电视", "笔记本电脑", "鼠标",
    "遥控器", "键盘", "手机", "微波炉", "烤箱", "烤面包机", "水槽", "冰箱",
    "书", "时钟", "花瓶", "剪刀", "泰迪熊", "吹风机", "牙刷"};

inline double msSince(const std::chrono::steady_clock::time_point& t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

inline std::string compactMessage(const std::string& msg, std::size_t max_len = 600) {
    std::string out;
    out.reserve(std::min<std::size_t>(msg.size(), max_len));
    for (char c : msg) {
        if (c == '\n' || c == '\r' || c == '\t') {
            if (!out.empty() && out.back() != ' ') out.push_back(' ');
        } else if (out.size() < max_len) {
            out.push_back(c);
        }
    }
    return out;
}

inline std::string toLowerAscii(std::string s) {
    for (char& c : s) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return s;
}

// "yolov8n-320.onnx" -> 320. Falls back to 640 when no size suffix is present.
int inferInputSizeFromPath(const std::string& path) {
    const std::string lower = toLowerAscii(path);
    static const int kSizes[] = {320, 416, 640};
    for (int size : kSizes) {
        for (const char* sep : {"-", "_"}) {
            const std::string suffix = std::string(sep) + std::to_string(size) + ".onnx";
            if (lower.size() >= suffix.size() &&
                lower.compare(lower.size() - suffix.size(), suffix.size(), suffix) == 0) {
                return size;
            }
        }
    }
    return 640;
}

// Label family hint from the model file name: anything containing "oiv7" (or
// "openimages") is treated as the 601-class indoor model; everything else COCO-80.
// The actual family is re-resolved from the output tensor on the first detect().
int inferFamilyFromPath(const std::string& path) {
    const std::string lower = toLowerAscii(path);
    if (lower.find("oiv7") != std::string::npos || lower.find("openimages") != std::string::npos ||
        lower.find("open_images") != std::string::npos) {
        return kFamilyOiv7;
    }
    return kFamilyCoco80;
}

struct OutputLayout {
    int attrs = 0;
    int anchors = 0;
    bool attrs_major = true;  // true: data[c * anchors + i], false: data[i * attrs + c]
};

bool resolveOutputLayout(const cv::Mat& out, int expected_classes, OutputLayout* layout, std::string* err) {
    const int nd = out.dims;
    int attr_dim = -1;
    int anchor_dim = -1;
    bool attrs_major = true;

    // Generic YOLOv8/YOLOv5 layout: the smaller dimension is the attribute count
    // (4+nc for v8, 5+nc for v5), the larger is the anchor count (8400/3549/2100/...).
    auto looksLikeAttrs = [](int v) { return v >= 5 && v <= 2000; };
    auto looksLikeAnchors = [](int v) { return v > 100 && v > 0; };

    if (nd == 3) {
        const int b = out.size[0];
        const int a = out.size[1];
        const int c = out.size[2];
        if (b != 1) {
            *err = "model batch dimension must be 1 (got " + std::to_string(b) + ")";
            return false;
        }
        if (looksLikeAttrs(a) && looksLikeAnchors(c) && a <= c) {
            attr_dim = a;
            anchor_dim = c;
            attrs_major = true;
        } else if (looksLikeAnchors(a) && looksLikeAttrs(c) && c < a) {
            attr_dim = c;
            anchor_dim = a;
            attrs_major = false;
        } else {
            std::ostringstream oss;
            oss << "unexpected output shape [" << b << "," << a << "," << c
                << "]; expected [1,4+nc,N] (YOLOv8) or [1,N,5+nc] (YOLOv5)";
            *err = oss.str();
            return false;
        }
    } else if (nd == 2) {
        const int a = out.size[0];
        const int c = out.size[1];
        if (looksLikeAttrs(a) && looksLikeAnchors(c) && a <= c) {
            attr_dim = a;
            anchor_dim = c;
            attrs_major = true;
        } else if (looksLikeAnchors(a) && looksLikeAttrs(c) && c < a) {
            attr_dim = c;
            anchor_dim = a;
            attrs_major = false;
        } else {
            std::ostringstream oss;
            oss << "unexpected 2-D output shape [" << a << "," << c
                << "]; expected [4+nc,N] or [N,5+nc]";
            *err = oss.str();
            return false;
        }
    } else if (nd == 1) {
        const long long total = static_cast<long long>(out.total());
        if (total > 0) {
            const int cand_v8 = kYoloV8Coords + expected_classes;
            const int cand_v5 = kYoloV5Coords + expected_classes;
            if (cand_v8 > 0 && total % cand_v8 == 0) {
                attr_dim = cand_v8;
                anchor_dim = static_cast<int>(total / attr_dim);
                attrs_major = true;
            } else if (cand_v5 > 0 && total % cand_v5 == 0) {
                attr_dim = cand_v5;
                anchor_dim = static_cast<int>(total / attr_dim);
                attrs_major = true;
            }
        }
    }

    if (attr_dim <= 0 || anchor_dim <= 0) {
        *err = "unsupported output tensor: expected YOLOv8 [1,4+nc,N] or YOLOv5 [1,N,5+nc]";
        return false;
    }
    layout->attrs = attr_dim;
    layout->anchors = anchor_dim;
    layout->attrs_major = attrs_major;
    return true;
}

}  // namespace

struct YoloDetector::Impl {
    mutable std::mutex mutex;
    DetectorConfig config;
    cv::dnn::Net net;
    bool loaded = false;
    int input_w = 0;
    int input_h = 0;
    ModelFlavor resolved_flavor = ModelFlavor::Auto;
    int label_family = kFamilyCoco80;   // active label/color family (kFamilyCoco80 / kFamilyOiv7)
    int expected_classes = kNumClasses; // resolved before the first detect from the model hint
    std::string last_error;
};

YoloDetector::YoloDetector() : impl_(new Impl()) {}
YoloDetector::~YoloDetector() = default;
YoloDetector::YoloDetector(YoloDetector&&) noexcept = default;
YoloDetector& YoloDetector::operator=(YoloDetector&&) noexcept = default;

const char* YoloDetector::version() { return kVersion; }

const std::vector<std::string>& YoloDetector::coco80LabelsEn() {
    static const std::vector<std::string> labels = [] {
        std::vector<std::string> v;
        v.reserve(kNumClasses);
        for (int i = 0; i < kNumClasses; ++i) v.emplace_back(kCoco80En[i]);
        return v;
    }();
    return labels;
}

const std::vector<std::string>& YoloDetector::coco80LabelsZh() {
    static const std::vector<std::string> labels = [] {
        std::vector<std::string> v;
        v.reserve(kNumClasses);
        for (int i = 0; i < kNumClasses; ++i) v.emplace_back(kCoco80Zh[i]);
        return v;
    }();
    return labels;
}

const std::vector<std::string>& YoloDetector::oiv7LabelsEn() {
    static const std::vector<std::string> labels = [] {
        std::vector<std::string> v;
        v.reserve(oiv7::kNumClasses);
        for (int i = 0; i < oiv7::kNumClasses; ++i) v.emplace_back(oiv7::kEn[i]);
        return v;
    }();
    return labels;
}

const std::vector<std::string>& YoloDetector::oiv7LabelsZh() {
    static const std::vector<std::string> labels = [] {
        std::vector<std::string> v;
        v.reserve(oiv7::kNumClasses);
        for (int i = 0; i < oiv7::kNumClasses; ++i) v.emplace_back(oiv7::kZh[i]);
        return v;
    }();
    return labels;
}

int YoloDetector::numLabels() {
    return g_active_family.load() == kFamilyOiv7 ? oiv7::kNumClasses : kNumClasses;
}

const char* YoloDetector::activeLabelFamily() {
    return g_active_family.load() == kFamilyOiv7 ? "oiv7" : "coco80";
}

const char* YoloDetector::labelEn(int class_id) {
    if (g_active_family.load() == kFamilyOiv7) {
        if (class_id < 0 || class_id >= oiv7::kNumClasses) return "";
        return oiv7::kEn[class_id];
    }
    if (class_id < 0 || class_id >= kNumClasses) return "";
    return kCoco80En[class_id];
}

const char* YoloDetector::labelZh(int class_id) {
    if (g_active_family.load() == kFamilyOiv7) {
        if (class_id < 0 || class_id >= oiv7::kNumClasses) return "";
        return oiv7::kZh[class_id];
    }
    if (class_id < 0 || class_id >= kNumClasses) return "";
    return kCoco80Zh[class_id];
}

const char* YoloDetector::groupId(int class_id) {
    if (g_active_family.load() == kFamilyOiv7) {
        if (class_id < 0 || class_id >= oiv7::kNumClasses) return "";
        return oiv7::kGroupId[class_id];
    }
    return (class_id >= 0 && class_id < kNumClasses) ? "other" : "";
}

const char* YoloDetector::groupZh(int class_id) {
    if (g_active_family.load() == kFamilyOiv7) {
        if (class_id < 0 || class_id >= oiv7::kNumClasses) return "";
        return oiv7::kGroupZh[class_id];
    }
    return (class_id >= 0 && class_id < kNumClasses) ? "其他" : "";
}

uint32_t YoloDetector::colorArgb(int class_id) {
    if (g_active_family.load() == kFamilyOiv7) {
        if (class_id < 0 || class_id >= oiv7::kNumClasses) return kDefaultColor;
        return oiv7::kColors[class_id];
    }
    if (class_id < 0 || class_id >= kNumClasses) return kDefaultColor;
    return coco80colors::kColors[class_id];
}

const char* YoloDetector::colorHex(int class_id) {
    thread_local char buf[8];
    std::snprintf(buf, sizeof(buf), "#%06X", colorArgb(class_id) & 0x00FFFFFFu);
    return buf;
}

bool YoloDetector::isIndoorClass(int class_id) {
    if (g_active_family.load() != kFamilyOiv7) return false;
    if (class_id < 0 || class_id >= oiv7::kNumClasses) return false;
    return oiv7::kCoreMask[class_id] != 0 || oiv7::kExtendedMask[class_id] != 0;
}

bool YoloDetector::isCoreClass(int class_id) {
    if (g_active_family.load() != kFamilyOiv7) return false;
    if (class_id < 0 || class_id >= oiv7::kNumClasses) return false;
    return oiv7::kCoreMask[class_id] != 0;
}

int YoloDetector::family() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->loaded ? impl_->label_family : 0;
}

const char* YoloDetector::labelEnFor(int class_id) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->loaded) return "";
    if (impl_->label_family == kFamilyOiv7) {
        return (class_id >= 0 && class_id < oiv7::kNumClasses) ? oiv7::kEn[class_id] : "";
    }
    if (impl_->label_family == kFamilyCoco80) {
        return (class_id >= 0 && class_id < kNumClasses) ? kCoco80En[class_id] : "";
    }
    return "";
}

const char* YoloDetector::labelZhFor(int class_id) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->loaded) return "";
    if (impl_->label_family == kFamilyOiv7) {
        return (class_id >= 0 && class_id < oiv7::kNumClasses) ? oiv7::kZh[class_id] : "";
    }
    if (impl_->label_family == kFamilyCoco80) {
        return (class_id >= 0 && class_id < kNumClasses) ? kCoco80Zh[class_id] : "";
    }
    return "";
}

const char* YoloDetector::groupZhFor(int class_id) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->loaded) return "";
    if (impl_->label_family == kFamilyOiv7) {
        return (class_id >= 0 && class_id < oiv7::kNumClasses) ? oiv7::kGroupZh[class_id] : "";
    }
    if (impl_->label_family == kFamilyCoco80) return (class_id >= 0 && class_id < kNumClasses) ? "其他" : "";
    return "";
}

uint32_t YoloDetector::colorArgbFor(int class_id) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->loaded) return kDefaultColor;
    if (impl_->label_family == kFamilyOiv7) {
        return (class_id >= 0 && class_id < oiv7::kNumClasses) ? oiv7::kColors[class_id] : kDefaultColor;
    }
    if (impl_->label_family == kFamilyCoco80) {
        return (class_id >= 0 && class_id < kNumClasses) ? coco80colors::kColors[class_id] : kDefaultColor;
    }
    return kDefaultColor;
}

float YoloDetector::boxIoU(const BBox& a, const BBox& b) {
    const float ix1 = std::max(a.x1, b.x1);
    const float iy1 = std::max(a.y1, b.y1);
    const float ix2 = std::min(a.x2, b.x2);
    const float iy2 = std::min(a.y2, b.y2);
    const float iw = std::max(0.0f, ix2 - ix1);
    const float ih = std::max(0.0f, iy2 - iy1);
    const float inter = iw * ih;
    if (inter <= 0.0f) return 0.0f;
    const float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    const float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    const float uni = area_a + area_b - inter;
    return uni > 0.0f ? inter / uni : 0.0f;
}

void YoloDetector::applyClassAwareNMS(std::vector<Detection>& detections, float iou_threshold,
                                      int max_detections) {
    if (detections.empty() || max_detections <= 0) {
        detections.clear();
        return;
    }
    std::stable_sort(detections.begin(), detections.end(),
                     [](const Detection& a, const Detection& b) { return a.score > b.score; });
    std::vector<char> suppressed(detections.size(), 0);
    std::vector<Detection> kept;
    kept.reserve(std::min<std::size_t>(detections.size(), static_cast<std::size_t>(max_detections)));
    for (std::size_t i = 0; i < detections.size(); ++i) {
        if (suppressed[i]) continue;
        kept.push_back(detections[i]);
        if (static_cast<int>(kept.size()) >= max_detections) break;
        for (std::size_t j = i + 1; j < detections.size(); ++j) {
            if (suppressed[j]) continue;
            if (detections[j].class_id != detections[i].class_id) continue;  // class-aware
            if (boxIoU(detections[i].box, detections[j].box) > iou_threshold) suppressed[j] = 1;
        }
    }
    detections.swap(kept);
}

bool YoloDetector::load(const DetectorConfig& config, std::string* error) {
    return loadImpl(nullptr, 0, config, error);
}

bool YoloDetector::loadFromMemory(const void* onnx_data, std::size_t size, const DetectorConfig& config,
                                  std::string* error) {
    return loadImpl(onnx_data, size, config, error);
}

bool YoloDetector::loadImpl(const void* onnx_data, std::size_t size, const DetectorConfig& config,
                            std::string* error) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->loaded = false;
    impl_->net = cv::dnn::Net();
    impl_->input_w = impl_->input_h = 0;
    impl_->resolved_flavor = ModelFlavor::Auto;
    impl_->label_family = inferFamilyFromPath(config.model_path);
    impl_->expected_classes = (impl_->label_family == kFamilyOiv7) ? oiv7::kNumClasses : kNumClasses;

    auto fail = [&](const std::string& msg) {
        const std::string m = compactMessage(msg);
        impl_->last_error = m;
        if (error != nullptr) *error = m;
        if (config.verbose) std::cerr << "[yolo_detector] load failed: " << m << std::endl;
        return false;
    };

    const bool from_memory = (onnx_data != nullptr);
    if (from_memory) {
        if (size == 0) return fail("ONNX buffer is empty");
    } else {
        if (config.model_path.empty()) return fail("model_path is empty");
        std::ifstream f(config.model_path, std::ios::binary);
        if (!f.good()) return fail("cannot open model file: " + config.model_path);
    }
    int input_size = config.input_size;
    if (input_size == 0) input_size = config.model_path.empty() ? 640 : inferInputSizeFromPath(config.model_path);
    if (input_size < 64 || input_size > 1280 || (input_size % 32) != 0) {
        return fail("invalid input_size " + std::to_string(input_size) + " (expected 320/416/640, multiple of 32)");
    }
    if (!(config.conf_threshold >= 0.0f && config.conf_threshold <= 1.0f)) {
        return fail("conf_threshold must be in [0, 1]");
    }
    if (!(config.iou_threshold > 0.0f && config.iou_threshold <= 1.0f)) {
        return fail("iou_threshold must be in (0, 1]");
    }
    if (config.max_detections < 0 || config.max_detections > 3000) {
        return fail("max_detections must be in [0, 3000]");
    }
    if (config.flavor != ModelFlavor::Auto && config.flavor != ModelFlavor::YOLOv8 &&
        config.flavor != ModelFlavor::YOLOv5) {
        return fail("invalid model flavor");
    }
    if (config.indoor_filter < 0 || config.indoor_filter > 3) {
        return fail("indoor_filter must be 0 (all), 1 (core), 2 (extended) or 3 (OIV7-only new indoor classes)");
    }
    for (int id : config.allowed_class_ids) {
        if (id < 0 || id >= 700) return fail("allowed_class_ids contains an invalid class id");
    }

    try {
        if (config.num_threads > 0) cv::setNumThreads(config.num_threads);
        std::vector<uchar> buffer;
        if (from_memory) {
            const uchar* begin = static_cast<const uchar*>(onnx_data);
            buffer.assign(begin, begin + size);
        } else {
            std::ifstream f(config.model_path, std::ios::binary | std::ios::ate);
            if (!f) return fail("cannot open model file: " + config.model_path);
            const std::streamoff len = f.tellg();
            if (len <= 0) return fail("model file is empty: " + config.model_path);
            f.seekg(0, std::ios::beg);
            buffer.resize(static_cast<std::size_t>(len));
            if (!f.read(reinterpret_cast<char*>(buffer.data()), len)) {
                return fail("failed to read model file: " + config.model_path);
            }
        }
        // Buffer overload: OpenCV >= 4.5. Avoids constructing an OpenCV path String
        // and allows Android assets to be passed directly as bytes.
        impl_->net = cv::dnn::readNetFromONNX(buffer);
        impl_->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        impl_->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const cv::Exception& e) {
        return fail(std::string("OpenCV could not load ONNX model (YOLOv8 exports need OpenCV 4.8+; this host build uses 4.10): ") +
                    e.what());
    } catch (const std::exception& e) {
        return fail(std::string("failed to load ONNX model: ") + e.what());
    } catch (...) {
        return fail("failed to load ONNX model: unknown exception");
    }

    impl_->config = config;
    impl_->config.input_size = input_size;
    impl_->input_w = input_size;
    impl_->input_h = input_size;
    impl_->resolved_flavor = config.flavor;
    g_active_family.store(impl_->label_family);
    impl_->loaded = true;
    impl_->last_error.clear();
    if (error != nullptr) error->clear();
    if (config.verbose) {
        std::cerr << "[yolo_detector] loaded " << (from_memory ? "<memory buffer>" : config.model_path)
                  << " input=" << input_size << " conf=" << config.conf_threshold
                  << " iou=" << config.iou_threshold << " family="
                  << (impl_->label_family == kFamilyOiv7 ? "oiv7(601)" : "coco80(80)")
                  << " indoor_filter=" << config.indoor_filter << std::endl;
    }
    return true;
}

void YoloDetector::unload() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->loaded = false;
    impl_->net = cv::dnn::Net();
    impl_->input_w = impl_->input_h = 0;
    impl_->resolved_flavor = ModelFlavor::Auto;
    impl_->label_family = kFamilyCoco80;
    impl_->expected_classes = kNumClasses;
    g_active_family.store(kFamilyCoco80);
}

bool YoloDetector::isLoaded() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->loaded;
}

int YoloDetector::inputSize() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->loaded ? impl_->input_w : 0;
}

int YoloDetector::numClasses() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->loaded ? impl_->expected_classes : 0;
}

ModelFlavor YoloDetector::flavor() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->loaded ? impl_->resolved_flavor : ModelFlavor::Auto;
}

DetectorConfig YoloDetector::config() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    return impl_->config;
}

bool YoloDetector::detect(const cv::Mat& image, std::vector<Detection>& detections,
                          std::string* error, DetectTimings* timings) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    detections.clear();
    if (error != nullptr) error->clear();
    if (timings != nullptr) *timings = DetectTimings();

    const auto t_start = std::chrono::steady_clock::now();
    auto fail = [&](const std::string& msg) {
        const std::string m = compactMessage(msg);
        detections.clear();
        if (error != nullptr) *error = m;
        if (timings != nullptr) timings->total_ms = msSince(t_start);
        return false;
    };

    if (!impl_->loaded) return fail("detector is not loaded; call load() first");
    if (image.empty()) return fail("image is empty");
    if (image.depth() != CV_8U) return fail("image must be 8-bit (CV_8U); convert to BGR/gray first");

    cv::Mat bgr;
    try {
        if (image.channels() == 1) {
            cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
        } else if (image.channels() == 3) {
            bgr = image;
        } else if (image.channels() == 4) {
            cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
        } else {
            return fail("unsupported channel count " + std::to_string(image.channels()) +
                        " (expected 1, 3 or 4)");
        }

        const int src_w = bgr.cols;
        const int src_h = bgr.rows;
        const int size = impl_->input_w;  // square exports only
        const float gain = std::min(static_cast<float>(size) / static_cast<float>(src_w),
                                    static_cast<float>(size) / static_cast<float>(src_h));
        int new_w = static_cast<int>(std::lround(static_cast<float>(src_w) * gain));
        int new_h = static_cast<int>(std::lround(static_cast<float>(src_h) * gain));
        new_w = std::max(1, std::min(new_w, size));
        new_h = std::max(1, std::min(new_h, size));
        // Ultralytics pads with round(dh/2 - 0.1) so odd padding leans top/left.
        int pad_left = static_cast<int>(std::lround((size - new_w) * 0.5f - 0.1f));
        int pad_top = static_cast<int>(std::lround((size - new_h) * 0.5f - 0.1f));
        pad_left = std::max(0, std::min(pad_left, size - new_w));
        pad_top = std::max(0, std::min(pad_top, size - new_h));

        cv::Mat resized;
        cv::resize(bgr, resized, cv::Size(new_w, new_h), 0.0, 0.0, cv::INTER_LINEAR);
        cv::Mat canvas(size, size, CV_8UC3, cv::Scalar(kLetterboxPadValue, kLetterboxPadValue, kLetterboxPadValue));
        resized.copyTo(canvas(cv::Rect(pad_left, pad_top, new_w, new_h)));

        cv::Mat blob;
        // BGR -> RGB (swapRB), scale 1/255, no mean subtraction, NCHW float32.
        cv::dnn::blobFromImage(canvas, blob, 1.0 / 255.0, cv::Size(size, size), cv::Scalar(), true, false,
                               CV_32F);
        if (timings != nullptr) timings->preprocess_ms = msSince(t_start);

        const auto t_forward = std::chrono::steady_clock::now();
        cv::Mat out;
        impl_->net.setInput(blob);
        out = impl_->net.forward();
        if (timings != nullptr) timings->forward_ms = msSince(t_forward);

        const auto t_post = std::chrono::steady_clock::now();
        if (out.empty()) return fail("network returned an empty output tensor");
        if (out.type() != CV_32F) {
            return fail("network output is not float32 (CV_32F); export the ONNX in fp32");
        }
        OutputLayout layout;
        std::string layout_err;
        if (!resolveOutputLayout(out, impl_->expected_classes, &layout, &layout_err)) return fail(layout_err);

        ModelFlavor flavor;
        if (layout.attrs == kYoloV5Coords + kNumClasses) {
            // 85 attributes = YOLOv5 COCO-80 (has objectness); YOLOv8 COCO-80 is 84.
            flavor = ModelFlavor::YOLOv5;
        } else if (impl_->config.flavor == ModelFlavor::YOLOv5) {
            flavor = ModelFlavor::YOLOv5;
        } else {
            flavor = ModelFlavor::YOLOv8;
        }
        if (impl_->config.flavor != ModelFlavor::Auto && impl_->config.flavor != flavor) {
            return fail("configured flavor does not match model output attribute count " +
                        std::to_string(layout.attrs));
        }
        const int coord_count = (flavor == ModelFlavor::YOLOv8) ? kYoloV8Coords : kYoloV5Coords;
        const int num_classes = layout.attrs - coord_count;
        if (num_classes <= 0 || num_classes > 1996) {
            return fail("invalid class count " + std::to_string(num_classes) +
                        " from output attributes " + std::to_string(layout.attrs));
        }
        int family = 0;  // 0 = generic (no embedded labels/colors)
        if (num_classes == oiv7::kNumClasses) family = kFamilyOiv7;
        else if (num_classes == kNumClasses) family = kFamilyCoco80;
        impl_->label_family = family;
        impl_->expected_classes = num_classes;
        impl_->resolved_flavor = flavor;
        g_active_family.store(family == kFamilyOiv7 ? kFamilyOiv7 : kFamilyCoco80);

        cv::Mat contiguous = out.isContinuous() ? out : out.clone();
        const float* data = contiguous.ptr<float>(0);
        const int attrs = layout.attrs;
        const int anchors = layout.anchors;
        const bool attrs_major = layout.attrs_major;
        const bool is_v8 = (flavor == ModelFlavor::YOLOv8);
        const int class_offset = is_v8 ? kYoloV8Coords : kYoloV5Coords;

        auto at = [&](int c, int i) -> float {
            return attrs_major ? data[static_cast<std::size_t>(c) * anchors + i]
                               : data[static_cast<std::size_t>(i) * attrs + c];
        };

        const float conf_thr = impl_->config.conf_threshold;
        std::vector<Detection> candidates;
        candidates.reserve(256);
        for (int i = 0; i < anchors; ++i) {
            const float cx = at(0, i);
            const float cy = at(1, i);
            const float bw = at(2, i);
            const float bh = at(3, i);
            if (!(bw > 0.0f) || !(bh > 0.0f)) continue;

            float best_score = -1.0f;
            int best_class = -1;
            for (int c = 0; c < num_classes; ++c) {
                const float s = at(class_offset + c, i);
                if (s > best_score) {
                    best_score = s;
                    best_class = c;
                }
            }
            if (!is_v8) best_score *= at(4, i);  // YOLOv5 objectness * class score
            if (!(best_score >= conf_thr)) continue;  // also filters NaN
            if (best_class < 0) continue;

            // Optional allowlist / indoor filtering.
            if (!impl_->config.allowed_class_ids.empty()) {
                if (std::find(impl_->config.allowed_class_ids.begin(), impl_->config.allowed_class_ids.end(),
                              best_class) == impl_->config.allowed_class_ids.end()) {
                    continue;
                }
            } else if (family == kFamilyOiv7) {
                if (impl_->config.indoor_filter == 1 && oiv7::kCoreMask[best_class] == 0) continue;
                if (impl_->config.indoor_filter == 2 && oiv7::kExtendedMask[best_class] == 0) continue;
                if (impl_->config.indoor_filter == 3 && oiv7::kNewOnlyMask[best_class] == 0) continue;
            }

            float x1 = (cx - 0.5f * bw - static_cast<float>(pad_left)) / gain;
            float y1 = (cy - 0.5f * bh - static_cast<float>(pad_top)) / gain;
            float x2 = (cx + 0.5f * bw - static_cast<float>(pad_left)) / gain;
            float y2 = (cy + 0.5f * bh - static_cast<float>(pad_top)) / gain;
            if (!(x2 > 0.0f) || !(y2 > 0.0f) || !(x1 < static_cast<float>(src_w)) ||
                !(y1 < static_cast<float>(src_h))) {
                continue;
            }
            x1 = std::max(0.0f, std::min(x1, static_cast<float>(src_w)));
            y1 = std::max(0.0f, std::min(y1, static_cast<float>(src_h)));
            x2 = std::max(0.0f, std::min(x2, static_cast<float>(src_w)));
            y2 = std::max(0.0f, std::min(y2, static_cast<float>(src_h)));
            if ((x2 - x1) < 0.5f || (y2 - y1) < 0.5f) continue;

            Detection d;
            d.box.x1 = x1;
            d.box.y1 = y1;
            d.box.x2 = x2;
            d.box.y2 = y2;
            d.nx1 = x1 / static_cast<float>(src_w);
            d.ny1 = y1 / static_cast<float>(src_h);
            d.nx2 = x2 / static_cast<float>(src_w);
            d.ny2 = y2 / static_cast<float>(src_h);
            d.score = std::max(0.0f, std::min(best_score, 1.0f));
            d.class_id = best_class;
            if (family == kFamilyOiv7) {
                d.label_en = oiv7::kEn[best_class];
                d.label_zh = oiv7::kZh[best_class];
                d.group_id = oiv7::kGroupId[best_class];
                d.group_zh = oiv7::kGroupZh[best_class];
                d.color_argb = oiv7::kColors[best_class];
                d.indoor = (oiv7::kCoreMask[best_class] != 0 || oiv7::kExtendedMask[best_class] != 0);
            } else if (family == kFamilyCoco80) {
                d.label_en = kCoco80En[best_class];
                d.label_zh = kCoco80Zh[best_class];
                d.group_id = "other";
                d.group_zh = "其他";
                d.color_argb = coco80colors::kColors[best_class];
                d.indoor = false;
            }  // generic model: labels empty, default color
            candidates.push_back(d);
        }

        applyClassAwareNMS(candidates, impl_->config.iou_threshold, impl_->config.max_detections);
        detections.swap(candidates);
        if (timings != nullptr) {
            timings->postprocess_ms = msSince(t_post);
            timings->total_ms = msSince(t_start);
        }
        return true;
    } catch (const cv::Exception& e) {
        return fail(std::string("OpenCV exception during detect: ") + e.what());
    } catch (const std::exception& e) {
        return fail(std::string("detect failed: ") + e.what());
    } catch (...) {
        return fail("detect failed: unknown exception");
    }
}

std::vector<Detection> YoloDetector::detect(const cv::Mat& image) {
    std::vector<Detection> out;
    detect(image, out, nullptr, nullptr);
    return out;
}

}  // namespace semantic
}  // namespace xunjing
