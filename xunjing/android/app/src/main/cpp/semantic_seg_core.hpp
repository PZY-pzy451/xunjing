// v27 semantic segmentation core (shared by Android JNI + host validation CLI).
// Two frozen models, separate class spaces, never mixed:
//   * home24  : DeepLabV3-MobileNetV3-Large fine-tuned on real COCO val2017 home-indoor 24 classes
//               + background(24); 25 channel probs; input RGB 320x240; EXPERIMENTAL / mid-low
//               host mIoU_target24 0.1623 (not a precision claim).
//   * warehouse7: UNet small on Isaac synthetic warehouse; 7 classes; same input/output shape;
//               synthetic-domain only (host mIoU 0.938 on held-out Isaac frames, not real domain).
// Outputs are at inference grid 320x240: ids[76800] + conf[76800]; mean_probs per class.
//
// v27: optional inference backend (same preprocessing/postprocessing/math as the original
// OpenCV DNN CPU path):
//   backend 0 = CPU      : OpenCV DNN CPU (default, unchanged)
//   backend 1 = NNAPI    : ONNX Runtime 1.19.2 + Android NNAPI EP; on any failure falls back
//                          automatically to ORT CPU, then OpenCV CPU
//   backend 2 = ORT_CPU  : ONNX Runtime CPU; on failure falls back to OpenCV CPU
// actual backend values: "nnapi", "ort_cpu", "ort_cpu_fallback", "opencv_cpu",
// "opencv_cpu_fallback".  "nnapi" only means the ORT session with NNAPI EP ran successfully;
// NNAPI itself may schedule GPU/NPU/CPU through the vendor driver (not proof a GPU was used).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace xunjing {
namespace semantic {

struct SegStats {
  bool ok = false;
  std::string error;
  int classes = 0;
  int in_w = 320, in_h = 240;
  int src_w = 0, src_h = 0;
  double mean_conf = 0.0;
  double total_ms = 0.0, load_ms = 0.0, pre_ms = 0.0, fwd_ms = 0.0, post_ms = 0.0;
  bool cached = false;
  std::vector<float> mean_probs;
  // v27 inference backend reporting (requested is the caller's value 0/1/2; actual is a tag)
  int backend_requested = 0;
  std::string backend_actual = "opencv_cpu";
  std::string fallback_reason;  // non-empty when a higher-priority backend failed and a fallback ran
};

// RGB bytes w*h*3 (source image, any size) -> 320x240 class ids + per-pixel max-prob confidence.
// num_classes selects/validates the model output (25 = home24+bg, 7 = warehouse7). Loads/caches
// the ONNX by (modelPath, num_classes, backend); single-mutex serialization (max 2 threads).
// backend (v27, default 0): 0=OpenCV CPU, 1=NNAPI(->ORT CPU->OpenCV CPU fallback),
// 2=ORT CPU(->OpenCV CPU fallback).  Old 7-argument callers keep backend=0 behaviour.
bool runSegment(const std::string& model_path,
                const uint8_t* rgb, int w, int h, int num_classes,
                std::vector<uint8_t>* out_ids,
                std::vector<float>* out_conf,
                SegStats* stats,
                int backend = 0);

const char* versionString();

}  // namespace semantic
}  // namespace xunjing
