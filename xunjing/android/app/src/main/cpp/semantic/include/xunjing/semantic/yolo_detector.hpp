// xunjing::semantic::YoloDetector v2.0.0 -- indoor-biased YOLO detector on OpenCV DNN.
//
// v3 change (task-21): supports BOTH
//   * Open Images V7 YOLOv8n-oiv7 (601 classes, output [1, 605, N]) -- indoor default; and
//   * the old COCO-80 YOLOv8n (80 classes, [1, 84, N]) -- fallback / baseline.
// num_classes is inferred from the model output tensor (attrs = 4 + num_classes for
// YOLOv8, 5 + num_classes for YOLOv5); it is no longer hard-coded to 80.
//
// New in v3:
//   * Detection gains fixed semantic color + group: color_argb, group_id, group_zh, indoor.
//   * Static label/color/group accessors dispatch on the active label family (601 OIV7
//     or 80 COCO-80), set when a model is loaded/detected. This keeps the existing
//     Android JNI helpers nativeLabelEn(id)/nativeLabelZh(id) working unchanged after
//     swapping the model + source; add nativeColorArgb(id)/nativeGroupZh(id) for colors.
//   * DetectorConfig::indoor_filter (default 1 = OIV7 core allowlist ~103 classes) and
//     allowed_class_ids let the app suppress out-of-scope OIV7 classes. For COCO-80
//     models indoor_filter is ignored. Set indoor_filter=0 to evaluate all 601 classes.
//
// Colors: every class_id has one fixed, unique color (601 unique for OIV7; COCO-80
// fallback colors aligned to the equivalent OIV7 semantic class). Authoritative data:
// labels/class_colors.json and labels_oiv7_601_zh.json.
//
// Thread-safety: public methods lock an internal mutex. For parallel inference use one
// YoloDetector per thread. Errors are returned as false + error string, never thrown
// on bad input. loadFromMemory() accepts asset bytes (OpenCV >= 4.5 buffer overload).
//
// License: detector code original project code; YOLOv8n / YOLOv8n-oiv7 weights are
// AGPL-3.0 (Ultralytics) -- see models/THIRD_PARTY_LICENSES.md.

#ifndef XUNJING_SEMANTIC_YOLO_DETECTOR_HPP
#define XUNJING_SEMANTIC_YOLO_DETECTOR_HPP

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace xunjing {
namespace semantic {

struct BBox {
    float x1 = 0.f;
    float y1 = 0.f;
    float x2 = 0.f;
    float y2 = 0.f;
};

struct Detection {
    BBox box;                                            ///< pixels in original image, clipped to [0,W]x[0,H]
    float nx1 = 0.f, ny1 = 0.f, nx2 = 0.f, ny2 = 0.f;   ///< same box normalized to [0,1]
    float score = 0.f;                                   ///< 0..1 confidence
    int class_id = -1;                                   ///< 0..600 (OIV7) or 0..79 (COCO-80)
    const char* label_en = "";                           ///< ASCII English label (static storage)
    const char* label_zh = "";                           ///< UTF-8 Chinese label (static storage)
    const char* group_id = "";                           ///< semantic group id: person/furniture/electronics/...
    const char* group_zh = "";                           ///< UTF-8 Chinese group name for legend
    uint32_t color_argb = 0xFFB0BEC5u;                  ///< fixed per-class color 0xAARRGGBB (same in 2D/3D/legend)
    bool indoor = false;                                 ///< true if class is in OIV7 core/extended indoor allowlist

    float width() const { return box.x2 - box.x1; }
    float height() const { return box.y2 - box.y1; }
    float cx() const { return 0.5f * (box.x1 + box.x2); }
    float cy() const { return 0.5f * (box.y1 + box.y2); }
};

struct DetectTimings {
    double preprocess_ms = 0.0;
    double forward_ms = 0.0;
    double postprocess_ms = 0.0;
    double total_ms = 0.0;
};

enum class ModelFlavor {
    Auto = 0,
    YOLOv8 = 1,
    YOLOv5 = 2,
};

struct DetectorConfig {
    std::string model_path;        ///< path to ONNX (detection, no NMS); optional when using loadFromMemory (used as size/family hint)
    int input_size = 0;            ///< 320 / 416 / 640; 0 = auto from file name (`-320/-416/-640.onnx`), else 640
    ModelFlavor flavor = ModelFlavor::Auto;
    float conf_threshold = 0.25f;  ///< OIV7 recommendation: 0.35 for app default (higher precision); 0.001 for AP eval
    float iou_threshold = 0.45f;   ///< class-aware NMS IoU; use 0.7 for AP eval
    int max_detections = 100;      ///< max boxes after NMS; mobile 30-50
    int num_threads = 1;           ///< >0 -> cv::setNumThreads (OpenCV global); keep 1 on phone while VO runs
    bool verbose = false;

    /// OIV7 indoor filtering: 0 = all 601 classes; 1 = core allowlist (~107 classes, DEFAULT for indoor MVP);
    /// 2 = extended allowlist (~192 classes); 3 = OIV7-only new indoor classes (cabinet/shelf, desk, box,
    /// door, window, lamp, pillow, curtain, towel, picture frame, mirror, stairs, fireplace, whiteboard,
    /// candle, bathtub/shower) -- use as auxiliary allowlist in the COCO-primary hybrid.
    /// Ignored for COCO-80 models (indoor_filter only applies to 601-class).
    int indoor_filter = 1;
    /// Optional custom allowlist (OIV7 class ids). Non-empty overrides indoor_filter.
    std::vector<int> allowed_class_ids;
};

class YoloDetector {
public:
    YoloDetector();
    ~YoloDetector();

    YoloDetector(const YoloDetector&) = delete;
    YoloDetector& operator=(const YoloDetector&) = delete;
    YoloDetector(YoloDetector&&) noexcept;
    YoloDetector& operator=(YoloDetector&&) noexcept;

    bool load(const DetectorConfig& config, std::string* error = nullptr);
    bool loadFromMemory(const void* onnx_data, std::size_t size, const DetectorConfig& config,
                        std::string* error = nullptr);
    void unload();

    bool isLoaded() const;
    int inputSize() const;          ///< 0 when not loaded
    int numClasses() const;         ///< 601 (OIV7) or 80 (COCO-80), resolved from model/hint
    ModelFlavor flavor() const;
    DetectorConfig config() const;

    bool detect(const cv::Mat& image, std::vector<Detection>& detections,
                std::string* error = nullptr, DetectTimings* timings = nullptr);
    std::vector<Detection> detect(const cv::Mat& image);

    static void applyClassAwareNMS(std::vector<Detection>& detections, float iou_threshold,
                                   int max_detections);
    static float boxIoU(const BBox& a, const BBox& b);

    // ---- labels / colors / groups for the ACTIVE label family (set on load/detect) ----
    static const char* labelEn(int class_id);
    static const char* labelZh(int class_id);
    static const char* groupId(int class_id);
    static const char* groupZh(int class_id);
    static uint32_t colorArgb(int class_id);      ///< 0xAARRGGBB fixed by class_id (lookup by class_id!)
    static const char* colorHex(int class_id);    ///< "#RRGGBB" (thread-local buffer; copy immediately)
    static bool isIndoorClass(int class_id);      ///< OIV7: in core or extended allowlist
    static bool isCoreClass(int class_id);
    static int numLabels();                        ///< active family label count (601 / 80 / 0)
    static const char* activeLabelFamily();        ///< "oiv7" | "coco80" | "generic"

    // Handle/instance-scoped lookup (safe when TWO detectors of different families are alive,
    // e.g. COCO primary + OIV7 auxiliary hybrid; JNI should expose these using the handle).
    const char* labelEnFor(int class_id) const;    ///< label in THIS detector's family
    const char* labelZhFor(int class_id) const;
    const char* groupZhFor(int class_id) const;
    uint32_t colorArgbFor(int class_id) const;     ///< fixed color in THIS detector's family
    int family() const;                            ///< 1=coco80, 2=oiv7, 0=not loaded/generic

    // Explicit COCO-80 tables (used by fallback model / v1 compatibility).
    static const std::vector<std::string>& coco80LabelsEn();
    static const std::vector<std::string>& coco80LabelsZh();
    static const std::vector<std::string>& oiv7LabelsEn();
    static const std::vector<std::string>& oiv7LabelsZh();

    static const char* version();  ///< "xunjing-yolo/2.0.0"

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    bool loadImpl(const void* onnx_data, std::size_t size, const DetectorConfig& config, std::string* error);
};

}  // namespace semantic
}  // namespace xunjing

#endif  // XUNJING_SEMANTIC_YOLO_DETECTOR_HPP
