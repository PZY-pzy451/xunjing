#pragma once
//
// Point -> plane / line structure extraction (multi-model RANSAC).
//
// Task-B layer:
//   * ransacPlanes(): sequential multi-plane RANSAC with least-squares/PCA
//     refinement, plane equation n . p + d = 0 (|n| == 1), centroid, AABB
//     extent, inlier count/ratio and RMS point-to-plane residual;
//   * ransacLines(): 3D line RANSAC (two-point hypotheses + PCA refinement)
//     producing unit direction, point on line, segment start/end, length,
//     inlier count and RMS perpendicular residual;
//   * residual points are returned by index for points not explained by the
//     accepted models.
//
// Notes:
//   * The plane normal sign is canonicalised deterministically.  If an
//     up_world vector is supplied the normal is oriented so n . up >= 0 and
//     the plane is labelled horizontal / vertical / slanted.  Without an up
//     vector the orientation label is "unknown" (the pure monocular real map
//     has no gravity information).
//   * RANSAC is deterministic for a fixed seed.
//   * Distances are in the same VO world units as the input points; for real
//     mono maps these are relative units, not metres.
//

#include <Eigen/Core>

#include <cstdint>
#include <string>
#include <vector>

#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct Plane {
  int id = 0;
  Vec3 normal = Vec3(0.0, 0.0, 1.0);  // unit normal; n . p + d = 0
  double d = 0.0;
  Vec3 centroid = Vec3::Zero();       // mean of inlier points
  Vec3 extent_min = Vec3::Zero();     // AABB of inlier points
  Vec3 extent_max = Vec3::Zero();
  int inlier_count = 0;
  double inlier_ratio = 0.0;          // inlier_count / total input points
  double rms = 0.0;                   // RMS |n . p + d| over inliers
  std::string orientation = "unknown"; // horizontal | vertical | slanted | unknown
  std::vector<int> inlier_indices;    // indices into the input point vector
};

struct Line3D {
  int id = 0;
  Vec3 point = Vec3::Zero();          // a point on the line (inlier centroid)
  Vec3 direction = Vec3(1.0, 0.0, 0.0);  // unit direction, canonical sign
  Vec3 start = Vec3::Zero();          // segment endpoint (min projection)
  Vec3 end = Vec3::Zero();            // segment endpoint (max projection)
  int inlier_count = 0;
  double length = 0.0;                // ||end - start||
  double rms = 0.0;                   // RMS perpendicular distance of inliers
  std::vector<int> inlier_indices;
};

struct RansacPlaneOptions {
  double distance_threshold = 0.05;  // |n.p + d| <= threshold (same units as points)
  int max_planes = 6;
  int min_inliers = 30;
  int max_iterations = 1200;         // hypotheses per plane
  int refine_iterations = 2;         // PCA re-fit passes per accepted plane
  std::uint64_t seed = 0x5A17C0DEull;
  bool remove_inliers = true;
  bool has_up = false;
  Vec3 up_world = Vec3::Zero();      // only for orientation labelling/sign
  double horizontal_cos = 0.90;      // |n.up| >= -> horizontal
  double vertical_cos = 0.25;        // |n.up| <= -> vertical
};

struct RansacPlaneResult {
  std::vector<Plane> planes;
  std::vector<int> residual_indices;
  std::vector<Vec3> residual_points;
  int hypotheses_tried = 0;
};

struct RansacLineOptions {
  double distance_threshold = 0.05;  // perpendicular distance to the infinite line
  int max_lines = 8;
  int min_inliers = 12;
  int max_iterations = 2500;         // hypotheses per line
  int refine_iterations = 2;
  double min_length = 0.25;          // segment extent required to accept a line
  double min_sample_distance = 0.05; // reject degenerate 2-point samples closer than this
  std::uint64_t seed = 0x11AE5EEDull;
  bool remove_inliers = true;
};

struct RansacLineResult {
  std::vector<Line3D> lines;
  std::vector<int> residual_indices;
  std::vector<Vec3> residual_points;
  int hypotheses_tried = 0;
};

// Multi-plane RANSAC.  Inlier indices refer to `points`.
RansacPlaneResult ransacPlanes(const std::vector<Vec3>& points,
                               const RansacPlaneOptions& options);

// 3D line RANSAC.  Inlier indices refer to `points`.
RansacLineResult ransacLines(const std::vector<Vec3>& points,
                             const RansacLineOptions& options);

// Convenience: fit one plane to a given subset (PCA least squares) and fill
// the Plane fields; used internally by RANSAC refinement and exposed for
// manual candidate refinement.  Returns false for < 3 points or degenerate
// (collinear) subsets.
bool fitPlanePCA(const std::vector<Vec3>& points, const std::vector<int>& indices,
                 Plane* out);

// Convenience: unit direction of a 3D line fit through the given points.
bool fitLinePCA(const std::vector<Vec3>& points, const std::vector<int>& indices,
                Vec3* centroid, Vec3* direction);

}  // namespace xunjing::spatial
