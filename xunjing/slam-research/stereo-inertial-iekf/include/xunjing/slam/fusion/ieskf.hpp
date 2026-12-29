#pragma once
//
// Xunjing stereo-inertial research pipeline -- 15-dimensional error-state
// iterated EKF (IESKF) tightly coupling IMU propagation and stereo-depth
// point-to-plane measurements on an ikd-Tree map.
//
// State / convention (shared with the core headers, see types.hpp)
// ----------------------------------------------------------------
//   nominal state x = (p, v, R, bg, ba), R maps body -> world.
//   error state dx = [dp, dv, dtheta, dbg, dba] in R^15, right perturbation:
//       x_true = x_nom (+) dx,
//       p_true = p + dp,  v_true = v + dv,  R_true = R * Exp(dtheta),
//       bg_true = bg + dbg,  ba_true = ba + dba.
//
// Prediction
// ----------
//   One call to predict(s0, s1) integrates the midpoint map of the core
//   `ImuPropagator` and propagates P with its F and Q:
//       x_pred = midpoint(x, s0, s1),  P_pred = F P F^T + Q.
//   Gravity, IMU noise densities and the initial covariance are config items.
//
// Measurement update (iterated / Gauss-Newton on the manifold)
// ------------------------------------------------------------
//   Input: camera-frame point cloud (already filtered / voxel-sampled by
//   vision::DepthFrontend) and a read-only ikd-Tree map.  Each iteration k
//   linearises the point-to-plane residuals r(c_i; x_k) at
//       x_k = x_prior (+) dx_k,     dx_0 = 0,
//   with correspondences re-associated from the ikd-Tree at x_k, and solves
//   the linearised MAP / IEKF system (P0 = prior covariance, W = robust
//   diagonal weights 1/sigma_r^2 * Huber):
//
//       (P0^{-1} + H^T W H) dx_{k+1} = H^T W (H dx_k - r_k)
//       P_post = (P0^{-1} + H^T W H)^{-1}
//       x_post = x_prior (+) dx_final
//
//   The equation is the standard iterated EKF normal equation with the prior
//   re-linearised around x_k (equivalent to minimizing
//       (dx - 0)^T P0^{-1} (dx - 0) + sum_i rho(r_i(x_prior (+) dx)) ).
//   After convergence the posterior covariance is computed in information form
//   and the error-state mean is reset to zero by injecting dx into the nominal
//   state ("state injection/reset").  The next prediction starts from x_post
//   with P_post.
//
//   Robustness: correspondences are gated by |r| <= residual_gate; the update
//   uses Huber weights with delta = huber_sigma_multiplier * sigma_r; the
//   update is rejected (nominal state and P unchanged, status recorded) when
//   there are too few associated points / inliers, non-finite values appear or
//   the state correction exceeds the configured safety bounds.
//
//   This is a prototype estimator for simulation validation: it has no loop
//   closure, no sliding-window marginalisation and no line/edge features; the
//   map is a global ikd-Tree that is grown externally (engine.cpp) from the
//   posterior motion estimate.  Measurement noise uses a per-point anisotropic
//   point-to-plane variance derived from stereo depth noise (see
//   fusion/point_to_plane.hpp).
//

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "xunjing/slam/fusion/point_to_plane.hpp"
#include "xunjing/slam/imu/imu_propagation.hpp"
#include "xunjing/slam/map/ikd_tree.hpp"
#include "xunjing/slam/types.hpp"

namespace xunjing::slam::fusion {

// Optional robustness / gating extensions (task-9).  Default-constructed values
// disable everything, so existing (frozen) synthetic/Isaac experiments keep
// their exact original behaviour.
//
//   * planarity_weight_power > 0: Huber weight is multiplied by
//       (1 - planarity / plane.max_planarity)^power   (normal-confidence weight)
//   * bias_z_gate > 0: at the prior association, compute the standardized
//       weighted mean point-to-plane residual
//         z = (sum r_i / sigma_i^2) / sqrt(sum 1 / sigma_i^2)
//       which is ~N(0,1) under independent zero-mean residuals.  |z| above the
//       gate means spatially correlated / biased residuals -> reject the update
//       (status kRejectedBiasZ).  This targets the "silently drifting" failure
//       mode where individual residuals look small but their mean is biased.
//   * nis_mean_gate > 0: mean normalized innovation squared at the prior,
//         NIS_i = r_i^2 / (J_i P_prior J_i^T + sigma_i^2),
//       reject if mean_i NIS_i exceeds the gate (status kRejectedNIS).
//   * max_dp_per_update / max_dtheta_per_update > 0: stricter per-frame
//       correction caps (overriding the IESKFConfig limits).
struct RobustGatingParams {
  bool enabled = false;
  double planarity_weight_power = 0.0;
  double bias_z_gate = 0.0;
  int bias_z_min_attempts = 0;  // skip bias_z gate during the first N update attempts (initial convergence)
  double nis_mean_gate = 0.0;
  double max_dp_per_update = 0.0;
  double max_dtheta_per_update = 0.0;
};

struct IESKFConfig {
  // Process model.
  ImuNoiseParams imu_noise;  // filter noise densities (may be inflated vs. truth)
  Vec3 gravity = Vec3(0.0, 0.0, -kStandardGravity);

  // Camera extrinsic: camera optical frame -> body (IMU) frame:
  //   p_body = R_bc * p_cam + t_bc.
  Mat3 R_bc = Mat3::Identity();
  Vec3 t_bc = Vec3::Zero();

  // Initial error-state covariance standard deviations (diagonal prior).
  double init_pos_std = 0.25;   // m
  double init_vel_std = 0.20;   // m/s
  double init_rot_std = 0.06;   // rad
  double init_bg_std = 0.01;    // rad/s
  double init_ba_std = 0.06;    // m/s^2

  // Iterated update.
  int max_iterations = 6;
  double convergence_eps = 2e-4;  // ||dx_{k+1} - dx_k||_2
  double max_position_correction = 0.80;  // m; reject larger jumps
  double max_rotation_correction = 0.35;  // rad; reject larger jumps

  // Association, local plane fitting and robust weights.
  PointToPlaneParams plane;

  // Optional gating hardening (default disabled -> original behaviour).
  RobustGatingParams robust;
};

enum class UpdateStatus {
  kOk = 0,
  kNotInitialized,
  kTooFewAssociated,
  kTooFewInliers,
  kCorrectionTooLarge,
  kNonFinite,
  kRejectedBiasZ,
  kRejectedNIS,
};

inline const char* updateStatusName(UpdateStatus s) {
  switch (s) {
    case UpdateStatus::kOk:
      return "ok";
    case UpdateStatus::kNotInitialized:
      return "not_initialized";
    case UpdateStatus::kTooFewAssociated:
      return "too_few_associated";
    case UpdateStatus::kTooFewInliers:
      return "too_few_inliers";
    case UpdateStatus::kCorrectionTooLarge:
      return "correction_too_large";
    case UpdateStatus::kNonFinite:
      return "non_finite";
    case UpdateStatus::kRejectedBiasZ:
      return "rejected_bias_z";
    case UpdateStatus::kRejectedNIS:
      return "rejected_nis";
    default:
      return "unknown";
  }
}

struct UpdateResult {
  bool success = false;
  UpdateStatus status = UpdateStatus::kNotInitialized;
  int iterations = 0;
  int candidate_points = 0;   // points in the input camera cloud
  int associated = 0;         // correspondences at the final association
  int inliers = 0;            // correspondences passing the inlier criterion
  int no_neighbor = 0;        // final association: empty tree / nearest map point too far
  int plane_rejected = 0;     // final association: too few neighbours / degenerate / not planar
  int gate_rejected = 0;      // final association: |residual| > residual_gate
  double inlier_ratio = 0.0;       // inliers / candidate_points
  double association_ratio = 0.0;  // associated / candidate_points
  double inlier_ratio_associated = 0.0;  // inliers / associated
  double mean_abs_residual_inlier = 0.0;  // m
  double rmse_residual_inlier = 0.0;      // m
  double correction_norm = 0.0;
  double dp_norm = 0.0;
  double dtheta_norm = 0.0;
  // Diagnostics at the prior linearisation (iteration 1), always computed:
  double prior_bias_z = 0.0;      // standardized weighted mean residual
  double prior_nis_mean = 0.0;    // mean normalized innovation squared
  double prior_mean_abs_residual = 0.0;
  bool prior_diagnostics_valid = false;
  int accepted_after_iteration = 0;  // iteration at which convergence was declared
  Vec15 dx = Vec15::Zero();
};

struct IESKFStats {
  std::uint64_t imu_steps = 0;
  std::uint64_t update_attempts = 0;
  std::uint64_t update_successes = 0;
  std::uint64_t update_failures = 0;
  std::uint64_t total_candidates = 0;
  std::uint64_t total_associated = 0;
  std::uint64_t total_inliers = 0;
  std::uint64_t total_iterations = 0;
  std::uint64_t residual_inlier_count = 0;
  double sum_abs_residual_inlier = 0.0;
  double sum_sq_residual_inlier = 0.0;
  std::uint64_t failed_associated_lt_min = 0;
  std::uint64_t failed_inliers_lt_min = 0;
  std::uint64_t failed_correction_large = 0;
  std::uint64_t failed_non_finite = 0;
  std::uint64_t failed_bias_z = 0;
  std::uint64_t failed_nis = 0;
  std::uint64_t prior_diag_attempts = 0;
  double sum_abs_prior_bias_z = 0.0;
  double sum_prior_nis_mean = 0.0;
};

class IESKF {
 public:
  explicit IESKF(const IESKFConfig& cfg = IESKFConfig())
      : cfg_(cfg), propagator_(cfg.imu_noise, cfg.gravity) {
    if (!cfg_.R_bc.allFinite() || !cfg_.t_bc.allFinite()) {
      throw std::invalid_argument("IESKF: non-finite camera extrinsic");
    }
    if (!cfg_.gravity.allFinite()) {
      throw std::invalid_argument("IESKF: non-finite gravity");
    }
    if (cfg_.max_iterations < 1) {
      throw std::invalid_argument("IESKF: max_iterations must be >= 1");
    }
  }

  const IESKFConfig& config() const { return cfg_; }
  bool initialized() const { return initialized_; }

  // 15x15 diagonal prior from the init_*_std config values.
  Mat15 defaultPriorCovariance() const {
    Mat15 P = Mat15::Zero();
    const Mat3 I = Mat3::Identity();
    P.block<3, 3>(kIdxP, kIdxP) = (cfg_.init_pos_std * cfg_.init_pos_std) * I;
    P.block<3, 3>(kIdxV, kIdxV) = (cfg_.init_vel_std * cfg_.init_vel_std) * I;
    P.block<3, 3>(kIdxTheta, kIdxTheta) = (cfg_.init_rot_std * cfg_.init_rot_std) * I;
    P.block<3, 3>(kIdxBg, kIdxBg) = (cfg_.init_bg_std * cfg_.init_bg_std) * I;
    P.block<3, 3>(kIdxBa, kIdxBa) = (cfg_.init_ba_std * cfg_.init_ba_std) * I;
    return P;
  }

  // Sets the nominal state and the prior covariance; error-state mean is zero.
  void initialize(const ImuState& x0) { initialize(x0, defaultPriorCovariance()); }

  void initialize(const ImuState& x0, const Mat15& P0) {
    if (!imu::isFinite(x0)) {
      throw std::invalid_argument("IESKF::initialize: non-finite state");
    }
    if (!P0.allFinite()) {
      throw std::invalid_argument("IESKF::initialize: non-finite covariance");
    }
    state_ = x0;
    P_ = 0.5 * (P0 + P0.transpose());
    initialized_ = true;
    stats_ = IESKFStats{};
  }

  // One IMU midpoint propagation step (nominal state + covariance).
  void predict(const ImuSample& s0, const ImuSample& s1) {
    if (!initialized_) throw std::logic_error("IESKF::predict called before initialize");
    const imu::ImuPropagationResult r = propagator_.propagate(state_, P_, s0, s1);
    state_ = r.state;
    P_ = 0.5 * (r.P + r.P.transpose());
    ++stats_.imu_steps;
  }

  // Tightly coupled iterated update against the ikd-Tree map.
  // `points_cam` are camera-frame points from the depth front-end;
  // `tree` is read-only for the duration of the call.
  UpdateResult update(const std::vector<Vec3>& points_cam, const map::IKDTree& tree);

  const ImuState& state() const { return state_; }
  const Mat15& covariance() const { return P_; }
  const IESKFStats& stats() const { return stats_; }

 private:
  IESKFConfig cfg_;
  imu::ImuPropagator propagator_;
  ImuState state_;
  Mat15 P_ = Mat15::Identity();
  bool initialized_ = false;
  IESKFStats stats_;
};

// ---------------------------------------------------------------------------
// Implementation
// ---------------------------------------------------------------------------

inline UpdateResult IESKF::update(const std::vector<Vec3>& points_cam,
                                  const map::IKDTree& tree) {
  UpdateResult res;
  res.candidate_points = static_cast<int>(points_cam.size());
  ++stats_.update_attempts;
  stats_.total_candidates += static_cast<std::uint64_t>(points_cam.size());

  auto record_association = [&](const ScanAssociation& a) {
    res.associated = a.accepted;
    res.no_neighbor = a.no_neighbor;
    res.plane_rejected = a.plane_rejected;
    res.gate_rejected = a.gate_rejected;
    res.association_ratio =
        res.candidate_points > 0
            ? static_cast<double>(a.accepted) / static_cast<double>(res.candidate_points)
            : 0.0;
    // Inlier statistics from the final association.
    int inl = 0;
    double sum_abs = 0.0;
    double sum_sq = 0.0;
    for (const auto& c : a.correspondences) {
      if (!isInlier(c, cfg_.plane)) continue;
      ++inl;
      sum_abs += std::abs(c.residual);
      sum_sq += c.residual * c.residual;
    }
    res.inliers = inl;
    res.inlier_ratio =
        res.candidate_points > 0
            ? static_cast<double>(inl) / static_cast<double>(res.candidate_points)
            : 0.0;
    res.inlier_ratio_associated =
        res.associated > 0 ? static_cast<double>(inl) / static_cast<double>(res.associated)
                           : 0.0;
    res.mean_abs_residual_inlier = inl > 0 ? sum_abs / inl : 0.0;
    res.rmse_residual_inlier = inl > 0 ? std::sqrt(sum_sq / inl) : 0.0;
    stats_.total_associated += static_cast<std::uint64_t>(a.accepted);
    stats_.total_inliers += static_cast<std::uint64_t>(inl);
    stats_.residual_inlier_count += static_cast<std::uint64_t>(inl);
    stats_.sum_abs_residual_inlier += sum_abs;
    stats_.sum_sq_residual_inlier += sum_sq;
  };

  auto fail = [&](UpdateStatus status) {
    res.success = false;
    res.status = status;
    ++stats_.update_failures;
    if (status == UpdateStatus::kTooFewAssociated) ++stats_.failed_associated_lt_min;
    if (status == UpdateStatus::kTooFewInliers) ++stats_.failed_inliers_lt_min;
    if (status == UpdateStatus::kCorrectionTooLarge) ++stats_.failed_correction_large;
    if (status == UpdateStatus::kNonFinite) ++stats_.failed_non_finite;
    if (status == UpdateStatus::kRejectedBiasZ) ++stats_.failed_bias_z;
    if (status == UpdateStatus::kRejectedNIS) ++stats_.failed_nis;
    return res;
  };

  // Normal-confidence weight: down-weight correspondences whose local PCA
  // plane is close to the planarity acceptance limit (task-9 gating).
  auto planarity_conf = [&](const Correspondence& c) -> double {
    if (!cfg_.robust.enabled || cfg_.robust.planarity_weight_power <= 0.0) return 1.0;
    const double m = std::max(1e-9, cfg_.plane.max_planarity);
    const double q = 1.0 - c.planarity / m;
    if (!(q > 0.0)) return 0.0;
    return std::pow(q, cfg_.robust.planarity_weight_power);
  };

  if (!initialized_) {
    return fail(UpdateStatus::kNotInitialized);
  }
  if (points_cam.empty() || tree.empty()) {
    ++stats_.failed_associated_lt_min;
    return fail(UpdateStatus::kTooFewAssociated);
  }

  const ImuState x_prior = state_;
  const Mat15 P_prior = P_;

  // Prior information matrix P_prior^{-1}.
  Mat15 P_prior_inv;
  {
    Eigen::LLT<Mat15> llt(P_prior);
    if (llt.info() != Eigen::Success) return fail(UpdateStatus::kNonFinite);
    P_prior_inv = llt.solve(Mat15::Identity());
    P_prior_inv = 0.5 * (P_prior_inv + P_prior_inv.transpose());
    if (!P_prior_inv.allFinite()) return fail(UpdateStatus::kNonFinite);
  }

  const std::size_t min_inliers =
      static_cast<std::size_t>(std::max(1, cfg_.plane.min_inliers));

  Vec15 dx = Vec15::Zero();
  ScanAssociation last_assoc;
  int iter_used = 0;
  bool solved_once = false;
  UpdateStatus failure = UpdateStatus::kOk;

  for (int it = 1; it <= cfg_.max_iterations; ++it) {
    iter_used = it;
    const ImuState x_k = imu::applyErrorState(x_prior, ImuError::fromVector(dx));
    last_assoc = associateScan(tree, points_cam, x_k, cfg_.R_bc, cfg_.t_bc, cfg_.plane);
    if (last_assoc.correspondences.size() < min_inliers) {
      failure = UpdateStatus::kTooFewAssociated;
      break;
    }

    // Prior-consistency diagnostics & gating (iteration 1 = x_prior, dx = 0).
    if (it == 1) {
      double sum_wr = 0.0, sum_w = 0.0, sum_abs = 0.0;
      double nis_sum = 0.0;
      int nis_n = 0;
      for (const auto& c : last_assoc.correspondences) {
        const double inv_var = 1.0 / (c.sigma * c.sigma);
        sum_wr += c.residual * inv_var;
        sum_w += inv_var;
        sum_abs += std::abs(c.residual);
        const Vec15 J = pointToPlaneJacobian(c.b_body, c.normal, x_prior.R);
        const double S = (J.transpose() * P_prior * J)(0, 0) + c.sigma * c.sigma;
        if (S > 0.0 && std::isfinite(S)) {
          nis_sum += c.residual * c.residual / S;
          ++nis_n;
        }
      }
      const double ncorr = static_cast<double>(last_assoc.correspondences.size());
      // Standardized weighted mean residual: ~N(0,1) under independent
      // zero-mean residuals; large |z| => spatially correlated bias.
      res.prior_bias_z = sum_w > 0.0 ? (sum_wr / std::sqrt(sum_w)) : 0.0;
      res.prior_nis_mean = nis_n > 0 ? nis_sum / static_cast<double>(nis_n) : 0.0;
      res.prior_mean_abs_residual = ncorr > 0.0 ? sum_abs / ncorr : 0.0;
      res.prior_diagnostics_valid = true;
      ++stats_.prior_diag_attempts;
      stats_.sum_abs_prior_bias_z += std::abs(res.prior_bias_z);
      stats_.sum_prior_nis_mean += res.prior_nis_mean;
      if (cfg_.robust.enabled) {
        if (cfg_.robust.bias_z_gate > 0.0 &&
            static_cast<int>(stats_.update_attempts) > cfg_.robust.bias_z_min_attempts &&
            std::abs(res.prior_bias_z) > cfg_.robust.bias_z_gate) {
          failure = UpdateStatus::kRejectedBiasZ;
          break;
        }
        if (cfg_.robust.nis_mean_gate > 0.0 &&
            res.prior_nis_mean > cfg_.robust.nis_mean_gate) {
          failure = UpdateStatus::kRejectedNIS;
          break;
        }
      }
    }

    Mat15 HtWH = Mat15::Zero();
    Vec15 HtWr = Vec15::Zero();
    for (const auto& c : last_assoc.correspondences) {
      const Vec15 J = pointToPlaneJacobian(c.b_body, c.normal, x_k.R);
      const double a = std::abs(c.residual);
      const double delta = cfg_.plane.huber_sigma_multiplier * c.sigma;
      const double huber = (delta > 0.0 && a > delta) ? (delta / a) : 1.0;
      const double w = huber * planarity_conf(c) / (c.sigma * c.sigma);
      HtWH.noalias() += w * (J * J.transpose());
      HtWr.noalias() += (w * c.residual) * J;
    }

    Mat15 A = P_prior_inv + HtWH;
    A = 0.5 * (A + A.transpose());
    const Vec15 rhs = HtWH * dx - HtWr;  // H^T W (H dx_k - r_k)
    Eigen::LDLT<Mat15> ldlt(A);
    if (ldlt.info() != Eigen::Success) {
      failure = UpdateStatus::kNonFinite;
      break;
    }
    const Vec15 dx_new = ldlt.solve(rhs);
    if (!dx_new.allFinite()) {
      failure = UpdateStatus::kNonFinite;
      break;
    }
    const double step = (dx_new - dx).norm();
    dx = dx_new;
    solved_once = true;
    if (step < cfg_.convergence_eps) break;
  }

  stats_.total_iterations += static_cast<std::uint64_t>(iter_used);
  res.iterations = iter_used;

  if (failure == UpdateStatus::kOk && !solved_once) {
    failure = UpdateStatus::kTooFewAssociated;
  }
  if (failure != UpdateStatus::kOk) {
    // Best-effort statistics from the last association (if any).
    if (last_assoc.candidates > 0) record_association(last_assoc);
    res.accepted_after_iteration = iter_used;
    return fail(failure);
  }

  const ImuState x_post = imu::applyErrorState(x_prior, ImuError::fromVector(dx));
  res.dx = dx;
  res.correction_norm = dx.norm();
  res.dp_norm = dx.segment<3>(kIdxP).norm();
  res.dtheta_norm = dx.segment<3>(kIdxTheta).norm();
  res.accepted_after_iteration = iter_used;

  // Final association at the injected state: inlier statistics and the
  // information matrix used for the posterior covariance.
  const ScanAssociation final_assoc =
      associateScan(tree, points_cam, x_post, cfg_.R_bc, cfg_.t_bc, cfg_.plane);
  record_association(final_assoc);

  if (final_assoc.correspondences.size() < min_inliers || res.inliers < static_cast<int>(min_inliers)) {
    return fail(UpdateStatus::kTooFewInliers);
  }
  if (!imu::isFinite(x_post) || !std::isfinite(res.correction_norm)) {
    return fail(UpdateStatus::kNonFinite);
  }
  const double dp_limit = (cfg_.robust.enabled && cfg_.robust.max_dp_per_update > 0.0)
                              ? cfg_.robust.max_dp_per_update
                              : cfg_.max_position_correction;
  const double dtheta_limit =
      (cfg_.robust.enabled && cfg_.robust.max_dtheta_per_update > 0.0)
          ? cfg_.robust.max_dtheta_per_update
          : cfg_.max_rotation_correction;
  if (res.dp_norm > dp_limit || res.dtheta_norm > dtheta_limit) {
    return fail(UpdateStatus::kCorrectionTooLarge);
  }

  Mat15 HtWH = Mat15::Zero();
  for (const auto& c : final_assoc.correspondences) {
    const Vec15 J = pointToPlaneJacobian(c.b_body, c.normal, x_post.R);
    const double a = std::abs(c.residual);
    const double delta = cfg_.plane.huber_sigma_multiplier * c.sigma;
    const double huber = (delta > 0.0 && a > delta) ? (delta / a) : 1.0;
    const double w = huber * planarity_conf(c) / (c.sigma * c.sigma);
    HtWH.noalias() += w * (J * J.transpose());
  }
  Mat15 A = P_prior_inv + HtWH;
  A = 0.5 * (A + A.transpose());
  Eigen::LDLT<Mat15> ldlt(A);
  if (ldlt.info() != Eigen::Success) return fail(UpdateStatus::kNonFinite);
  Mat15 P_post = ldlt.solve(Mat15::Identity());
  P_post = 0.5 * (P_post + P_post.transpose());
  if (!P_post.allFinite()) return fail(UpdateStatus::kNonFinite);

  // State injection / reset: x <- x_prior (+) dx, error mean becomes zero.
  state_ = x_post;
  P_ = P_post;
  res.success = true;
  res.status = UpdateStatus::kOk;
  ++stats_.update_successes;
  return res;
}

}  // namespace xunjing::slam::fusion
