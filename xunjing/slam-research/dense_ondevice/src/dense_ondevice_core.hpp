#pragma once
// Xunjing on-device dense reconstruction core (task-29 / v5).
// Pure C++17 + OpenCV 4.10 core/imgcodecs/imgproc/dnn (no calib3d/filesystem
// dependency; POSIX mkdir) so the same code runs on host Linux and Android NDK.
//
// One call: load v4 dense_keyframes.json + map.json + keyframes -> MiDaS v2.1
// small ONNX inference -> per-frame RANSAC linear depth-to-VO alignment ->
// dynamic ROI -> TSDF fusion -> table-free Marching Cubes -> dense.xmesh,
// dense_mesh.ply, dense_points.ply, dense_meta.json, depth_alignment.json.

#include <string>

namespace xunjing {
namespace dense_ondevice {

struct Options {
  int max_dim = 128;       // <=0 -> default 128
  bool preview = false;    // host only: render 4 z-buffer preview PNGs
  bool write_obj = false;  // optional OBJ export (host/testing)
  int max_frames = 0;      // 0 = all keyframes; >0 = limit (debug / low-memory)
  std::string asset_id;    // optional override of ondevice_<map_id>
  std::string name;        // optional display name
  // v24 readability/consistency options (defaults = v24 new path; all can be
  // disabled to reproduce the v23 legacy path byte-for-byte except metadata).
  bool mv = true;             // multi-view depth/photo consistency mask (auto fallback if coverage low)
  float mv_coverage_min = 0.50f;
  bool bilateral = true;      // edge-aware depth-domain bilateral filter
  bool planes = true;         // normal/RANSAC plane detection + ray snap to planes
  int max_planes = 5;
  float plane_thr_rel = 0.03f;   // plane inlier band relative to median scene depth
  float plane_disp_rel = 0.14f;  // max ray-snap displacement relative to median scene depth
  bool prune = true;          // connected-component floater pruning on the mesh
  int prune_min_tris = 50;    // drop components with fewer triangles
  // v27: depth inference backend for MiDaS/DA only. 0=OpenCV CPU (default,
  // original path), 1=ONNX Runtime NNAPI EP, 2=ONNX Runtime CPU.  NNAPI/ORT
  // failures fall back to ORT CPU then OpenCV CPU; actual backend is reported.
  int infer_backend = 0;
};

struct Result {
  bool ok = false;
  std::string error;
  std::string output_dir;
  std::string id;
  int keyframes = 0;
  int used_frames = 0;
  int depth_ms = 0;
  int align_ms = 0;
  int tsdf_ms = 0;
  int mc_ms = 0;
  int export_ms = 0;
  int total_ms = 0;
  int vertices = 0;
  int triangles = 0;
  int points = 0;
  double voxel_size = 0.0;
  int grid_nx = 0, grid_ny = 0, grid_nz = 0;
  double bounds_min[3] = {0, 0, 0};
  double bounds_max[3] = {0, 0, 0};
  // v27: requested/actual depth inference backend (actual is what really ran).
  int requested_backend = 0;
  std::string requested_backend_name = "cpu";
  std::string actual_backend = "opencv_cpu";
  bool backend_fallback = false;
  std::string backend_note;
  std::string depth_model_name;
  int depth_input = 0;
};

const char* versionString();

// Synchronous, self-contained reconstruction. Never throws; on error returns
// ok=false and fills error (also writes outDir/progress.txt stage=error ... when
// the directory could be created). Thread-safe with respect to other calls
// using different output directories (all state is local; OpenCV threading is
// fixed to 1 inside the model runner). Repeat calls overwrite outputs.
Result reconstruct(const std::string& model_path, const std::string& dataset_dir,
                   const std::string& out_dir, const Options& options);

}  // namespace dense_ondevice
}  // namespace xunjing
