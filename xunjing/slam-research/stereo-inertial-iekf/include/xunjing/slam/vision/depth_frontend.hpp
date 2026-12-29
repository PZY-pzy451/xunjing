#pragma once
//
// Xunjing stereo-inertial research pipeline -- depth / disparity point-cloud
// front-end.
//
// This header is deliberately independent of any image-matching library.  It
// consumes either
//   * a dense disparity image (pixels; NaN / <= 0 means invalid), or
//   * a dense depth image (metres; NaN / <= 0 means invalid),
// applies the validity / range / border / speckle filters, back-projects the
// pixels with the pinhole + baseline model into the camera optical frame
// (x right, y down, z forward) and optionally voxel-down-samples the cloud.
//
// The real SGBM image matcher lives in vision/sgbm_stereo.hpp and only produces
// the disparity image consumed here.  The synthetic closed-loop validator in
// tools/replay_synthetic feeds a simulated stereo disparity image (ray-cast
// depth + disparity noise + invalid pixels + coherent outlier patches) through
// exactly the same code path, so the geometric front-end is exercised for real
// even though no EuRoC image is used.
//
// Conventions
// -----------
//   * Stereo rectified pair: z = fx * baseline / disparity, u = fx*x/z + cx,
//     v = fy*y/z + cy.  Dispersion / depth are camera-z quantities.
//   * Baseline is the rectified horizontal camera-camera baseline in metres.
//   * Back-projected points are in the camera optical frame.
//
// Filters (in order)
// ------------------
//   1. invalid disparity/depth (non-finite or <= 0)
//   2. disparity range [min_disparity, max_disparity]
//   3. depth range   [min_depth, max_depth]
//   4. border band removal (border pixels on each side)
//   5. speckle / depth-discontinuity removal: a pixel is dropped when any
//      4-neighbour valid pixel differs in depth by more than
//      speckle_diff_threshold.  This removes isolated invalid matches and the
//      one-pixel halo around depth edges.  Set threshold <= 0 to disable.
//   6. voxel grid sampling (mean of the points in each camera-frame voxel);
//      set voxel_size <= 0 to disable.
//
// All functions are deterministic and allocation-light; nothing here uses
// random numbers or ground truth.
//

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "xunjing/slam/types.hpp"

namespace xunjing::slam::vision {

// Pinhole + stereo baseline camera model used by the depth front-end.
struct StereoCameraModel {
  int width = 80;
  int height = 60;
  double fx = 55.0;
  double fy = 55.0;
  double cx = 39.5;
  double cy = 29.5;
  double baseline = 0.12;  // metres (rectified)

  double focal_baseline() const { return fx * baseline; }

  bool valid() const {
    return width > 0 && height > 0 && std::isfinite(fx) && std::isfinite(fy) &&
           std::isfinite(cx) && std::isfinite(cy) && std::isfinite(baseline) &&
           fx > 0.0 && fy > 0.0 && baseline > 0.0;
  }
};

struct DepthFrontendConfig {
  StereoCameraModel camera;

  double min_disparity = 0.5;   // px, inclusive
  double max_disparity = 24.0;  // px, inclusive
  double min_depth = 0.35;      // m, inclusive
  double max_depth = 8.0;       // m, inclusive

  int border = 1;                      // pixels removed on every image border
  double speckle_diff_threshold = 0.25;  // m; <= 0 disables speckle filter
  double voxel_size = 0.10;            // m; <= 0 disables voxel sampling

  bool operator==(const DepthFrontendConfig& o) const {
    return camera.width == o.camera.width && camera.height == o.camera.height &&
           camera.fx == o.camera.fx && camera.fy == o.camera.fy &&
           camera.cx == o.camera.cx && camera.cy == o.camera.cy &&
           camera.baseline == o.camera.baseline &&
           min_disparity == o.min_disparity && max_disparity == o.max_disparity &&
           min_depth == o.min_depth && max_depth == o.max_depth &&
           border == o.border &&
           speckle_diff_threshold == o.speckle_diff_threshold &&
           voxel_size == o.voxel_size;
  }
};

// Per-frame front-end counters.  They make the filter decisions auditable in
// the synthetic report (how many pixels were rejected for which reason).
struct DepthFrontendStats {
  int total_pixels = 0;
  int invalid_disparity = 0;
  int disparity_out_of_range = 0;
  int depth_filtered = 0;
  int border_removed = 0;
  int speckle_removed = 0;
  int valid_pixels = 0;         // pixels that survived all filters
  int points_before_voxel = 0;
  int points_after_voxel = 0;   // size of the returned cloud
  double min_depth_seen = std::numeric_limits<double>::infinity();
  double max_depth_seen = 0.0;

  void accumulate(const DepthFrontendStats& o) {
    total_pixels += o.total_pixels;
    invalid_disparity += o.invalid_disparity;
    disparity_out_of_range += o.disparity_out_of_range;
    depth_filtered += o.depth_filtered;
    border_removed += o.border_removed;
    speckle_removed += o.speckle_removed;
    valid_pixels += o.valid_pixels;
    points_before_voxel += o.points_before_voxel;
    points_after_voxel += o.points_after_voxel;
    min_depth_seen = std::min(min_depth_seen, o.min_depth_seen);
    max_depth_seen = std::max(max_depth_seen, o.max_depth_seen);
  }
};

// Deterministic voxel grid down-sampling.  Each occupied voxel contributes the
// arithmetic mean of the finite points inside it; voxels are emitted in
// lexicographic (x, y, z) index order so output ordering is reproducible.
// Voxels are aligned to the origin of the input frame.
inline std::vector<Vec3> voxelDownsample(const std::vector<Vec3>& points,
                                         double voxel_size) {
  if (!(voxel_size > 0.0) || points.empty()) return points;
  struct Accumulator {
    Vec3 sum = Vec3::Zero();
    int count = 0;
  };
  std::map<std::tuple<int, int, int>, Accumulator> cells;
  for (const Vec3& p : points) {
    if (!p.allFinite()) continue;
    const int ix = static_cast<int>(std::floor(p.x() / voxel_size));
    const int iy = static_cast<int>(std::floor(p.y() / voxel_size));
    const int iz = static_cast<int>(std::floor(p.z() / voxel_size));
    Accumulator& a = cells[std::make_tuple(ix, iy, iz)];
    a.sum += p;
    ++a.count;
  }
  std::vector<Vec3> out;
  out.reserve(cells.size());
  for (const auto& kv : cells) {
    out.push_back(kv.second.sum / static_cast<double>(kv.second.count));
  }
  return out;
}

class DepthFrontend {
 public:
  explicit DepthFrontend(const DepthFrontendConfig& cfg = DepthFrontendConfig())
      : cfg_(cfg) {
    validate();
  }

  const DepthFrontendConfig& config() const { return cfg_; }
  const StereoCameraModel& camera() const { return cfg_.camera; }

  // Dense disparity image, row-major (v * width + u), in pixels.
  // Invalid pixels: non-finite or <= 0.
  std::vector<Vec3> pointCloudFromDisparity(
      const std::vector<float>& disparity, DepthFrontendStats* stats = nullptr) const {
    const StereoCameraModel& cam = cfg_.camera;
    const std::size_t n = static_cast<std::size_t>(cam.width) * cam.height;
    if (disparity.size() != n) {
      throw std::invalid_argument(
          "DepthFrontend::pointCloudFromDisparity: image size does not match camera model");
    }
    DepthFrontendStats st;
    st.total_pixels = static_cast<int>(n);
    std::vector<double> depth(n, std::numeric_limits<double>::quiet_NaN());
    const double fb = cam.focal_baseline();
    for (std::size_t i = 0; i < n; ++i) {
      const double d = static_cast<double>(disparity[i]);
      if (!std::isfinite(d) || d <= 0.0) {
        ++st.invalid_disparity;
        continue;
      }
      if (d < cfg_.min_disparity || d > cfg_.max_disparity) {
        ++st.disparity_out_of_range;
        continue;
      }
      const double z = fb / d;
      if (!std::isfinite(z) || z < cfg_.min_depth || z > cfg_.max_depth) {
        ++st.depth_filtered;
        continue;
      }
      depth[i] = z;
    }
    return finishCloud(depth, st, stats);
  }

  // Dense depth image (camera z), row-major (v * width + u), in metres.
  // Invalid pixels: non-finite or <= 0.
  std::vector<Vec3> pointCloudFromDepth(const std::vector<float>& depth_m,
                                        DepthFrontendStats* stats = nullptr) const {
    const StereoCameraModel& cam = cfg_.camera;
    const std::size_t n = static_cast<std::size_t>(cam.width) * cam.height;
    if (depth_m.size() != n) {
      throw std::invalid_argument(
          "DepthFrontend::pointCloudFromDepth: image size does not match camera model");
    }
    DepthFrontendStats st;
    st.total_pixels = static_cast<int>(n);
    std::vector<double> depth(n, std::numeric_limits<double>::quiet_NaN());
    for (std::size_t i = 0; i < n; ++i) {
      const double z = static_cast<double>(depth_m[i]);
      if (!std::isfinite(z) || z <= 0.0) {
        ++st.invalid_disparity;
        continue;
      }
      if (z < cfg_.min_depth || z > cfg_.max_depth) {
        ++st.depth_filtered;
        continue;
      }
      depth[i] = z;
    }
    return finishCloud(depth, st, stats);
  }

 private:
  void validate() const {
    const StereoCameraModel& cam = cfg_.camera;
    if (!cam.valid()) {
      throw std::invalid_argument("DepthFrontend: invalid camera model");
    }
    if (!(cfg_.min_disparity > 0.0) || !(cfg_.max_disparity >= cfg_.min_disparity)) {
      throw std::invalid_argument("DepthFrontend: invalid disparity range");
    }
    if (!(cfg_.min_depth > 0.0) || !(cfg_.max_depth >= cfg_.min_depth)) {
      throw std::invalid_argument("DepthFrontend: invalid depth range");
    }
    if (cfg_.border < 0) {
      throw std::invalid_argument("DepthFrontend: border must be >= 0");
    }
  }

  // Applies border / speckle filtering, back-projects and voxel-samples.
  // `depth` is in/out: filtered entries are overwritten with NaN.
  std::vector<Vec3> finishCloud(std::vector<double>& depth, DepthFrontendStats& st,
                                DepthFrontendStats* stats_out) const {
    const StereoCameraModel& cam = cfg_.camera;
    const int w = cam.width;
    const int h = cam.height;

    // Border band.
    if (cfg_.border > 0) {
      for (int v = 0; v < h; ++v) {
        for (int u = 0; u < w; ++u) {
          if (u < cfg_.border || u >= w - cfg_.border || v < cfg_.border ||
              v >= h - cfg_.border) {
            const std::size_t i = static_cast<std::size_t>(v) * w + u;
            if (std::isfinite(depth[i])) {
              depth[i] = std::numeric_limits<double>::quiet_NaN();
              ++st.border_removed;
            }
          }
        }
      }
    }

    // Speckle / depth discontinuity filter (4-neighbourhood).
    if (cfg_.speckle_diff_threshold > 0.0) {
      const double thr = cfg_.speckle_diff_threshold;
      std::vector<std::size_t> remove;
      for (int v = 1; v < h - 1; ++v) {
        for (int u = 1; u < w - 1; ++u) {
          const std::size_t i = static_cast<std::size_t>(v) * w + u;
          if (!std::isfinite(depth[i])) continue;
          const std::size_t nb[4] = {i - 1, i + 1, i - w, i + w};
          for (std::size_t j : nb) {
            if (std::isfinite(depth[j]) && std::abs(depth[j] - depth[i]) > thr) {
              remove.push_back(i);
              break;
            }
          }
        }
      }
      for (std::size_t i : remove) {
        if (std::isfinite(depth[i])) {
          depth[i] = std::numeric_limits<double>::quiet_NaN();
          ++st.speckle_removed;
        }
      }
    }

    // Back-project surviving pixels.
    std::vector<Vec3> points;
    points.reserve(static_cast<std::size_t>(w) * h / 4 + 16);
    for (int v = 0; v < h; ++v) {
      for (int u = 0; u < w; ++u) {
        const std::size_t i = static_cast<std::size_t>(v) * w + u;
        const double z = depth[i];
        if (!std::isfinite(z)) continue;
        const double x = (static_cast<double>(u) - cam.cx) / cam.fx * z;
        const double y = (static_cast<double>(v) - cam.cy) / cam.fy * z;
        points.emplace_back(x, y, z);
        ++st.valid_pixels;
        st.min_depth_seen = std::min(st.min_depth_seen, z);
        st.max_depth_seen = std::max(st.max_depth_seen, z);
      }
    }
    st.points_before_voxel = static_cast<int>(points.size());

    std::vector<Vec3> sampled = voxelDownsample(points, cfg_.voxel_size);
    st.points_after_voxel = static_cast<int>(sampled.size());
    if (stats_out) *stats_out = st;
    return sampled;
  }

  DepthFrontendConfig cfg_;
};

}  // namespace xunjing::slam::vision
