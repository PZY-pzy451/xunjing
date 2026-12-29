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
