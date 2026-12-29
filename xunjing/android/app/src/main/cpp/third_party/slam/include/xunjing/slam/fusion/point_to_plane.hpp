#pragma once
//
// Xunjing stereo-inertial research pipeline -- point-to-plane registration on
// an ikd-Tree map.
//
// Given a camera-frame point cloud and the current nominal state x = (p, v, R,
// bg, ba), every point is mapped to the world frame through the known camera
// extrinsic (R_bc, t_bc, camera -> body):
//
//     b_i = R_bc * c_i + t_bc                 (body frame)
//     w_i = p + R * b_i                       (world frame)
//
// Its k nearest neighbours are queried from the ikd-Tree and a local plane is
// fitted with PCA (eigen-decomposition of the neighbourhood covariance):
//
//     q_i = centroid,  n_i = eigenvector of the smallest eigenvalue
//     r_i = n_i^T (w_i - q_i)                 point-to-plane residual
//
// The plane is accepted when the neighbourhood is large enough, the nearest
// neighbour is close enough and the smallest eigenvalue is well separated from
// the middle one (lambda_min / lambda_mid <= max_planarity).  The residual is
// then gated by |r_i| <= residual_gate before it enters the robust update.
//
// Measurement noise model
// -----------------------
// The point-to-plane residual variance is modelled from stereo depth noise:
// for a point at camera depth z, the depth noise is
//     sigma_z(z) = depth_sigma_floor + depth_sigma_quadratic * z^2
// (the quadratic coefficient is sigma_disparity / (fx * baseline)).  The
// depth error lies along the camera ray n_ray, so its projection on the plane
// normal is cos_inc * sigma_z with cos_inc = |n_i^T * ray_world|.  A constant
// map-plane uncertainty base_plane_std is added in quadrature:
//     sigma_r,i^2 = base_plane_std^2 + (cos_inc * sigma_z)^2.
// This is what lets grazing rays (floor) constrain the pose less along the
// normal than frontal hits, while still constraining the tangential sliding.
//
// Jacobian (right perturbation x_true = x (+) dx, see types.hpp)
// --------------------------------------------------------------
//   r_i(x (+) dx) = r_i(x) + n_i^T dp + (b_i x (R^T n_i))^T dtheta + O(dx^2)
//   H_i = [ n_i^T | 0 | (b_i x (R^T n_i))^T | 0 | 0 ]  (1 x 15)
// (no dependence on dv, dbg, dba at measurement time).  Verified against
// central finite differences of the retraction in tests/test_pipeline.cpp.
//
// The map is never modified by this header.
//

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "xunjing/slam/map/ikd_tree.hpp"
#include "xunjing/slam/types.hpp"

namespace xunjing::slam::fusion {

struct PointToPlaneParams {
  int knn = 16;
  int min_plane_points = 6;
  double max_neighbor_distance = 0.65;  // m, nearest map point to the query
  double max_planarity = 0.30;          // lambda_min / lambda_mid
  double min_middle_eigenvalue = 1e-4;  // m^2, rejects collinear/degenerate patches
  double residual_gate = 0.35;          // m, association gate
  double inlier_sigma_multiplier = 3.0; // |r| <= max(inlier_floor, this * sigma_r)
  double inlier_floor = 0.04;           // m
  double huber_sigma_multiplier = 2.5;  // Huber delta = this * sigma_r
  double base_plane_std = 0.03;         // m, map plane / discretisation uncertainty
  double depth_sigma_quadratic = 0.0;   // sigma_disparity_px / (fx * baseline)
  double depth_sigma_floor = 0.01;      // m
  int min_inliers = 30;

  bool operator==(const PointToPlaneParams& o) const {
    return knn == o.knn && min_plane_points == o.min_plane_points &&
           max_neighbor_distance == o.max_neighbor_distance &&
           max_planarity == o.max_planarity &&
           min_middle_eigenvalue == o.min_middle_eigenvalue &&
           residual_gate == o.residual_gate &&
           inlier_sigma_multiplier == o.inlier_sigma_multiplier &&
           inlier_floor == o.inlier_floor &&
           huber_sigma_multiplier == o.huber_sigma_multiplier &&
           base_plane_std == o.base_plane_std &&
           depth_sigma_quadratic == o.depth_sigma_quadratic &&
           depth_sigma_floor == o.depth_sigma_floor && min_inliers == o.min_inliers;
  }
};

struct PlaneFit {
  bool valid = false;
  Vec3 centroid = Vec3::Zero();
  Vec3 normal = Vec3::Zero();  // unit length, sign arbitrary
  double lambda_min = 0.0;
  double lambda_mid = 0.0;
  double lambda_max = 0.0;
  double planarity = std::numeric_limits<double>::infinity();  // lambda_min / lambda_mid
  int used_neighbors = 0;
};

// PCA plane fit from a local neighbourhood.  Deterministic; the normal sign is
// fixed so its component with the largest absolute value is positive (sign is
// irrelevant to the squared residual / normal equations).
inline bool fitPointToPlane(const std::vector<map::IKDTree::Neighbor>& neighbors,
                            const PointToPlaneParams& params, PlaneFit& out) {
  out = PlaneFit{};
  const int n = static_cast<int>(neighbors.size());
  if (n < std::max(3, params.min_plane_points)) return false;

  Vec3 centroid = Vec3::Zero();
  for (const auto& nb : neighbors) centroid += nb.point;
  centroid /= static_cast<double>(n);

  Mat3 cov = Mat3::Zero();
  for (const auto& nb : neighbors) {
    const Vec3 d = nb.point - centroid;
    cov.noalias() += d * d.transpose();
  }
  cov /= static_cast<double>(n);

  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  if (es.info() != Eigen::Success) return false;
  const Vec3 ev = es.eigenvalues();  // ascending: [lambda_min, lambda_mid, lambda_max]
  if (!ev.allFinite() || !es.eigenvectors().allFinite()) return false;
  Vec3 normal = es.eigenvectors().col(0);
  const double nn = normal.norm();
  if (!(nn > 0.0) || !std::isfinite(nn)) return false;
  normal /= nn;
  // Canonical sign for determinism.
  Eigen::Index amax = 0;
  normal.cwiseAbs().maxCoeff(&amax);
  if (normal(amax) < 0.0) normal = -normal;

  out.centroid = centroid;
  out.normal = normal;
  out.lambda_min = ev(0);
  out.lambda_mid = ev(1);
  out.lambda_max = ev(2);
  out.used_neighbors = n;
  out.planarity = ev(0) / std::max(ev(1), std::numeric_limits<double>::min());
  out.valid = std::isfinite(out.planarity) && ev(1) >= params.min_middle_eigenvalue &&
              out.planarity >= 0.0 && out.planarity <= params.max_planarity;
  return out.valid;
}

// One accepted point-to-plane correspondence at the linearisation state.
struct Correspondence {
  int point_index = -1;
  Vec3 p_cam = Vec3::Zero();      // measured point, camera optical frame
  Vec3 b_body = Vec3::Zero();     // R_bc * p_cam + t_bc
  Vec3 p_world = Vec3::Zero();    // p + R * b_body
  Vec3 q = Vec3::Zero();          // local plane centroid (world)
  Vec3 normal = Vec3::Zero();     // local plane normal (world, unit)
  double residual = 0.0;          // n^T (p_world - q)
  double sigma = 0.0;             // modelled residual std [m]
  double planarity = 0.0;
  int neighbors = 0;
  double nearest_neighbor_dist = 0.0;
};

struct ScanAssociation {
  int candidates = 0;
  int no_neighbor = 0;     // empty tree, or nearest map point farther than max_neighbor_distance
  int plane_rejected = 0;  // too few neighbours / degenerate / not planar
  int gate_rejected = 0;   // |residual| > residual_gate
  int accepted = 0;
  std::vector<Correspondence> correspondences;
};

// Transform a camera-frame point to the world frame using the extrinsic and
// the nominal state.  Exposed for reuse by the mapping code in engine.cpp.
inline Vec3 cameraToWorld(const Vec3& p_cam, const ImuState& state, const Mat3& R_bc,
                          const Vec3& t_bc) {
  return state.p + state.R * (R_bc * p_cam + t_bc);
}

// Analytic Jacobian of r(x (+) dx) = n^T (p + R (R_bc c + t_bc) - q) with
// respect to the 15-dim right-perturbation dx, evaluated at the given state.
inline Vec15 pointToPlaneJacobian(const Vec3& b_body, const Vec3& normal_world,
                                  const Mat3& R_wb) {
  Vec15 J = Vec15::Zero();
  J.segment<3>(kIdxP) = normal_world;
  J.segment<3>(kIdxTheta) = b_body.cross(R_wb.transpose() * normal_world);
  return J;
}

inline bool isInlier(const Correspondence& c, const PointToPlaneParams& params) {
  const double gate = std::max(params.inlier_floor, params.inlier_sigma_multiplier * c.sigma);
  return std::abs(c.residual) <= gate;
}

// Association at one linearisation state.  Queries the ikd-Tree (read-only),
// fits local planes, gates residuals and returns the accepted correspondences.
// Deterministic: points are processed in input order.
inline ScanAssociation associateScan(const map::IKDTree& tree,
                                     const std::vector<Vec3>& points_cam,
                                     const ImuState& state, const Mat3& R_bc,
                                     const Vec3& t_bc,
                                     const PointToPlaneParams& params) {
  ScanAssociation out;
  out.candidates = static_cast<int>(points_cam.size());
  if (tree.empty() || points_cam.empty()) return out;

  const std::size_t k = static_cast<std::size_t>(std::max(3, params.knn));
  std::vector<map::IKDTree::Neighbor> neighbors;
  neighbors.reserve(k);
  out.correspondences.reserve(points_cam.size());

  for (std::size_t i = 0; i < points_cam.size(); ++i) {
    const Vec3& pc = points_cam[i];
    if (!pc.allFinite() || !(pc.z() > 0.0)) {
      ++out.no_neighbor;
      continue;
    }
    const Vec3 b_body = R_bc * pc + t_bc;
    const Vec3 pw = state.p + state.R * b_body;
    tree.kNearest(pw, k, neighbors);
    if (neighbors.empty()) {
      ++out.no_neighbor;
      continue;
    }
    const double nearest_dist = std::sqrt(neighbors[0].dist2);
    if (!(nearest_dist <= params.max_neighbor_distance)) {
      ++out.no_neighbor;
      continue;
    }

    PlaneFit plane;
    if (!fitPointToPlane(neighbors, params, plane)) {
      ++out.plane_rejected;
      continue;
    }

    const double residual = plane.normal.dot(pw - plane.centroid);
    if (!std::isfinite(residual) || std::abs(residual) > params.residual_gate) {
      ++out.gate_rejected;
      continue;
    }

    // Ray direction in the world frame (camera optical z is the depth axis).
    const double ray_norm = pc.norm();
    const Vec3 ray_world = state.R * (R_bc * (pc / ray_norm));
    const double cos_inc = std::abs(plane.normal.dot(ray_world));
    const double z = pc.z();
    const double sigma_z =
        params.depth_sigma_floor + params.depth_sigma_quadratic * z * z;
    const double sigma_r =
        std::sqrt(params.base_plane_std * params.base_plane_std +
                  cos_inc * cos_inc * sigma_z * sigma_z);
    if (!(sigma_r > 0.0) || !std::isfinite(sigma_r)) {
      ++out.plane_rejected;
      continue;
    }

    Correspondence c;
    c.point_index = static_cast<int>(i);
    c.p_cam = pc;
    c.b_body = b_body;
    c.p_world = pw;
    c.q = plane.centroid;
    c.normal = plane.normal;
    c.residual = residual;
    c.sigma = sigma_r;
    c.planarity = plane.planarity;
    c.neighbors = plane.used_neighbors;
    c.nearest_neighbor_dist = nearest_dist;
    out.correspondences.push_back(c);
    ++out.accepted;
  }
  return out;
}

}  // namespace xunjing::slam::fusion
