// xunjing::semantic::YoloDetector -- lightweight COCO-80 YOLO detector on OpenCV DNN.
//
// Pure C++17 + OpenCV (core/imgproc/dnn). No PyTorch, no ONNX Runtime, no external
// JSON dependency. Designed to be copied into the Android NDK app together with
// src/yolo_detector.cpp and models/yolov8n-{320,416,640}.onnx.
//
// Supported model outputs (single output tensor, batch = 1):
//   * YOLOv8 / YOLO11 detect head: [1, 84, N]  (4 box + 80 class scores, no objectness)
//   * YOLOv5 detect head:          [1, N, 85]  (4 box + 1 objectness + 80 class scores)
// Anchor-major [1, N, 84] / 2-D squeezed outputs are auto-detected as well.
//
// Letterbox: aspect-preserving resize + centered padding (RGB, value 114, /255),
// exactly the Ultralytics inference convention. The model must be exported at the
// matching fixed input size (models/yolov8n-320.onnx -> 320, ...-416 -> 416, ...-640 -> 640).
// input_size = 0 auto-detects the size from a \"-320/-416/-640.onnx\" file suffix,
// otherwise falls back to 640. Pass the size explicitly when in doubt.
//
// Thread-safety: all public methods lock an internal mutex, so one detector object
// may be shared by several threads; calls are serialized. For real parallel
// inference create one YoloDetector per thread (each from the same .onnx bytes).
//
// License: this detector code is original MIT-style project code; the bundled
// YOLOv8n weights/ONNX are derived from Ultralytics and are AGPL-3.0 (see models/).

#ifndef XUNJING_SEMANTIC_YOLO_DETECTOR_HPP
#define XUNJING_SEMANTIC_YOLO_DETECTOR_HPP

#include <opencv2/core.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace xunjing {
namespace semantic {

/// Axis-aligned box in pixel coordinates of the original image: [x1, x2) x [y1, y2).
struct BBox {
    float x1 = 0.f;
    float y1 = 0.f;
    float x2 = 0.f;
    float y2 = 0.f;
};

/// One detected COCO object.
struct Detection {
    BBox box;                                            ///< pixels in the original image, clipped to [0,W]x[0,H]
    float nx1 = 0.f, ny1 = 0.f, nx2 = 0.f, ny2 = 0.f;   ///< same box normalized to [0,1]
    float score = 0.f;                                   ///< 0..1 confidence (YOLOv5: objectness * class score)
    int class_id = -1;                                   ///< 0..79 COCO-80 class id
    const char* label_en = "";                           ///< ASCII English label (static storage)
    const char* label_zh = "";                           ///< UTF-8 Chinese label (static storage)

    float width() const { return box.x2 - box.x1; }
    float height() const { return box.y2 - box.y1; }
    float cx() const { return 0.5f * (box.x1 + box.x2); }
    float cy() const { return 0.5f * (box.y1 + box.y2); }
};

/// Optional per-stage timing breakdown of a single detect() call (milliseconds).
struct DetectTimings {
    double preprocess_ms = 0.0;   ///< channel conversion + letterbox + blobFromImage
    double forward_ms = 0.0;      ///< OpenCV DNN net.forward()
    double postprocess_ms = 0.0;  ///< decode + class-aware NMS + result assembly
    double total_ms = 0.0;        ///< wall time of the whole detect() call
};

/// Which decode head to use. Auto picks YOLOv8 for 84 attributes, YOLOv5 for 85.
enum class ModelFlavor {
    Auto = 0,
    YOLOv8 = 1,
    YOLOv5 = 2,
};

struct DetectorConfig {
    std::string model_path;        ///< path to a COCO-80 detection ONNX exported without NMS
    int input_size = 0;            ///< letterbox size: 320 / 416 / 640; 0 = auto from file name, else 640
    ModelFlavor flavor = ModelFlavor::Auto;
    float conf_threshold = 0.25f;  ///< keep candidates with score >= conf_threshold
    float iou_threshold = 0.45f;   ///< class-aware NMS IoU threshold (strictly greater is suppressed)
    int max_detections = 100;      ///< max boxes returned after NMS (0 -> 0 boxes)
    int num_threads = 1;           ///< >0 -> cv::setNumThreads(num_threads) (OpenCV global); use 1 for phone-like load
    bool verbose = false;          ///< print diagnostics to stderr (helpful on host)
};

class YoloDetector {
public:
    YoloDetector();
    ~YoloDetector();

    YoloDetector(const YoloDetector&) = delete;
    YoloDetector& operator=(const YoloDetector&) = delete;
    YoloDetector(YoloDetector&&) noexcept;
    YoloDetector& operator=(YoloDetector&&) noexcept;

    /// Load an ONNX model and apply the configuration. Returns true on success;
    /// on failure the detector stays unloaded and an error is written to *error.
    bool load(const DetectorConfig& config, std::string* error = nullptr);

    /// Load ONNX model bytes already in memory (e.g. read from Android assets via
    /// AAssetManager). `config.model_path` is optional here and only used as a hint
    /// for auto input-size detection / diagnostics; prefer setting config.input_size
    /// explicitly. Uses OpenCV's readNetFromONNX(buffer) overload (OpenCV >= 4.5).
    bool loadFromMemory(const void* onnx_data, std::size_t size, const DetectorConfig& config,
                        std::string* error = nullptr);

    /// Release the network. Safe to call repeatedly.
    void unload();

    bool isLoaded() const;
    int inputSize() const;          ///< 0 when not loaded
    int numClasses() const;         ///< 80 when loaded
    ModelFlavor flavor() const;     ///< Resolved flavor (YOLOv8/YOLOv5), or Auto when not loaded
    DetectorConfig config() const;  ///< copy of the active config

    /// Run detection on an 8-bit BGR image, grayscale image (CV_8UC1, converted to BGR),
    /// or BGRA image. Output boxes are in the coordinate frame of the passed image.
    /// Returns true on success (including zero detections). On failure returns false,
    /// clears `detections`, and (if non-null) fills *error. Never throws on bad input.
    bool detect(const cv::Mat& image, std::vector<Detection>& detections,
                std::string* error = nullptr, DetectTimings* timings = nullptr);

    /// Convenience wrapper: empty vector on error (use the overload above for the reason).
    std::vector<Detection> detect(const cv::Mat& image);

    /// Class-aware greedy NMS in place, sorted by descending score. Public for tests/tools.
    static void applyClassAwareNMS(std::vector<Detection>& detections, float iou_threshold,
                                   int max_detections);

    /// IoU of two pixel-space boxes.
    static float boxIoU(const BBox& a, const BBox& b);

    /// COCO-80 label tables, index == class_id. UTF-8 Chinese labels.
    static const std::vector<std::string>& coco80LabelsEn();
    static const std::vector<std::string>& coco80LabelsZh();
    static const char* labelEn(int class_id);
    static const char* labelZh(int class_id);

    static const char* version();  ///< "xunjing-yolo/1.0.0"

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;

    bool loadImpl(const void* onnx_data, std::size_t size, const DetectorConfig& config, std::string* error);
};

}  // namespace semantic
}  // namespace xunjing

#endif  // XUNJING_SEMANTIC_YOLO_DETECTOR_HPP
