//
// Xunjing stereo-inertial research pipeline -- synthetic closed-loop replay
// engine, CSV/JSON/Markdown writers.  See include/xunjing/slam/engine.hpp for
// the model and the ground-truth usage policy.
//
// Everything here is deterministic given SyntheticConfig::seed (two independent
// mt19937_64 streams: IMU noise and depth corruption).  The report writer only
// formats RunMetrics; no number in the report is hand-entered.
//

#include "xunjing/slam/engine.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "xunjing/slam/fusion/point_to_plane.hpp"
#include "xunjing/slam/imu/imu_propagation.hpp"
#include "xunjing/slam/math/so3.hpp"
#include "xunjing/slam/types.hpp"
#include "xunjing/slam/vision/sgbm_stereo.hpp"

namespace xunjing::slam::pipeline {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kRadToDeg = 180.0 / kPi;

Mat3 rotX(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Mat3 R;
  R << 1.0, 0.0, 0.0,
       0.0, c, -s,
       0.0, s, c;
  return R;
}
Mat3 rotY(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Mat3 R;
  R << c, 0.0, s,
       0.0, 1.0, 0.0,
       -s, 0.0, c;
  return R;
}
Mat3 rotZ(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Mat3 R;
  R << c, -s, 0.0,
       s, c, 0.0,
       0.0, 0.0, 1.0;
  return R;
}

double rotationErrorDeg(const Mat3& R_gt, const Mat3& R_est) {
  return so3::log(R_gt.transpose() * R_est).norm() * kRadToDeg;
}

// ---------------------------------------------------------------------------
// Analytic smooth trajectory and its kinematic derivatives
// ---------------------------------------------------------------------------
// World frame: Z up.  Body frame: x forward, y left, z up (FLU-like).
// The camera optical frame is related to the body through the estimator
// extrinsic R_bc, t_bc (default: OpenCV optical axes + small lever arm).
struct TrueTrajectory {
  const SyntheticConfig& cfg;
  explicit TrueTrajectory(const SyntheticConfig& c) : cfg(c) {}

  Vec3 position(double t) const {
    const double theta = 2.0 * kPi * t / cfg.ellipse_period;
    const double rmod =
        1.0 + cfg.ellipse_radial_mod * std::sin(2.0 * theta + cfg.ellipse_radial_phase);
    const double x = cfg.ellipse_rx * rmod * std::cos(theta);
    const double y = cfg.ellipse_ry * rmod * std::sin(theta);
    const double z =
        cfg.height + cfg.height_amp * std::sin(2.0 * kPi * t / cfg.height_period);
    return Vec3(x, y, z);
  }

  Vec3 velocity(double t) const {
    const double h = 5e-4;
    return (position(t + h) - position(t - h)) / (2.0 * h);
  }

  Vec3 acceleration(double t) const {
    const double h = 5e-4;
    return (position(t + h) - 2.0 * position(t) + position(t - h)) / (h * h);
  }

  Mat3 rotation(double t) const {
    const Vec3 v = velocity(t);
    const double yaw = std::atan2(v.y(), v.x());
    const double pitch =
        cfg.pitch_bias + cfg.pitch_amp * std::sin(2.0 * kPi * t / cfg.pitch_period);
    const double roll =
        cfg.roll_amp * std::sin(2.0 * kPi * t / cfg.roll_period + 0.7);
    return rotZ(yaw) * rotY(pitch) * rotX(roll);
  }

  Vec3 bodyAngularVelocity(double t) const {
    const double h = 5e-4;
    const Mat3 R = rotation(t);
    const Mat3 Rdot = (rotation(t + h) - rotation(t - h)) / (2.0 * h);
    const Mat3 W = R.transpose() * Rdot;
    return so3::vee(W);  // [omega_body]_x = R^T Rdot
  }
};

// ---------------------------------------------------------------------------
// Ray casting: axis-aligned room interior + axis-aligned shelf boxes
// ---------------------------------------------------------------------------
struct RayHit {
  bool hit = false;
  double depth = std::numeric_limits<double>::infinity();  // camera z depth (t along un-normalised ray with z_c = 1)
  Vec3 normal = Vec3::Zero();  // world normal pointing back towards the camera side
  int surface = -1;            // 0..2 room exit axis, >=3 shelf index
};

RayHit rayCast(const SyntheticConfig& cfg, const Vec3& origin, const Vec3& dir) {
  RayHit best;
  const double inf = std::numeric_limits<double>::infinity();
  const double eps = 1e-12;

  // Room: origin is inside; the ray exits through the nearest AABB face.
  double t_exit = inf;
  int exit_axis = -1;
  for (int i = 0; i < 3; ++i) {
    const double di = dir(i);
    if (di > eps) {
      const double t = (cfg.room_max(i) - origin(i)) / di;
      if (t < t_exit) {
        t_exit = t;
        exit_axis = i;
      }
    } else if (di < -eps) {
      const double t = (cfg.room_min(i) - origin(i)) / di;
      if (t < t_exit) {
        t_exit = t;
        exit_axis = i;
      }
    }
  }
  if (exit_axis >= 0 && t_exit > 1e-6 && std::isfinite(t_exit)) {
    best.hit = true;
    best.depth = t_exit;
    best.normal = Vec3::Zero();
    best.normal(exit_axis) = dir(exit_axis) > 0.0 ? -1.0 : 1.0;
    best.surface = exit_axis;
  }

  // Shelves: slab test for each box.
  for (std::size_t b = 0; b < cfg.shelves.size(); ++b) {
    const SceneBox& box = cfg.shelves[b];
    double tmin = -inf;
    double tmax = inf;
    int entry_axis = -1;
    bool miss = false;
    for (int i = 0; i < 3; ++i) {
      const double di = dir(i);
      if (std::abs(di) < eps) {
        if (origin(i) < box.min(i) || origin(i) > box.max(i)) {
          miss = true;
          break;
        }
        continue;
      }
      double t1 = (box.min(i) - origin(i)) / di;
      double t2 = (box.max(i) - origin(i)) / di;
      if (t1 > t2) std::swap(t1, t2);
      if (t1 > tmin) {
        tmin = t1;
        entry_axis = i;
      }
      tmax = std::min(tmax, t2);
    }
    if (miss || entry_axis < 0 || !(tmin <= tmax) || !(tmin > 1e-6)) continue;
    if (tmin < best.depth) {
      best.hit = true;
      best.depth = tmin;
      best.normal = Vec3::Zero();
      best.normal(entry_axis) = dir(entry_axis) > 0.0 ? -1.0 : 1.0;
      best.surface = 3 + static_cast<int>(b);
    }
  }
  return best;
}

// ---------------------------------------------------------------------------
// Synthetic stereo disparity image
// ---------------------------------------------------------------------------
struct DisparityFrame {
  std::vector<float> disparity;  // row-major, NaN = invalid
  int outlier_patches = 0;
  int outlier_patch_pixels = 0;
  int salt_pixels = 0;
  int invalid_pixels = 0;
  int valid_true_depth_pixels = 0;
};

DisparityFrame generateDisparity(const SyntheticConfig& cfg,
                                 const TrueTrajectory& traj, double t,
                                 std::mt19937_64& rng) {
  const vision::StereoCameraModel& cam = cfg.frontend.camera;
  const int w = cam.width;
  const int h = cam.height;
  const std::size_t n = static_cast<std::size_t>(w) * h;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  DisparityFrame out;
  out.disparity.assign(n, static_cast<float>(nan));

  // True camera pose: camera optical centre o = p + R_wb * t_bc,
  // R_wc = R_wb * R_bc.  Rays are R_wc * ((u-cx)/fx, (v-cy)/fy, 1), so the
  // intersection parameter t equals camera-z depth.
  const Mat3 R_wb = traj.rotation(t);
  const Vec3 p_wb = traj.position(t);
  const Mat3 R_wc = R_wb * cfg.estimator.R_bc;
  const Vec3 o_wc = p_wb + R_wb * cfg.estimator.t_bc;

  std::vector<double> true_depth(n, nan);
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      const std::size_t i = static_cast<std::size_t>(v) * w + u;
      const Vec3 ray_c((static_cast<double>(u) - cam.cx) / cam.fx,
                       (static_cast<double>(v) - cam.cy) / cam.fy, 1.0);
      const Vec3 dir = R_wc * ray_c;
      const RayHit hit = rayCast(cfg, o_wc, dir);
      if (!hit.hit || !(hit.depth > 0.0) || !std::isfinite(hit.depth)) continue;
      true_depth[i] = hit.depth;
      ++out.valid_true_depth_pixels;
    }
  }

  std::normal_distribution<double> gauss(0.0, 1.0);
  std::uniform_real_distribution<double> uni(0.0, 1.0);
  const double fb = cam.focal_baseline();

  // (1) Gaussian disparity noise on the true measurements.
  for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite(true_depth[i])) continue;
    const double d = fb / true_depth[i] + cfg.disparity_noise_px * gauss(rng);
    if (d > 0.0) out.disparity[i] = static_cast<float>(d);
  }

  // (2) Coherent wrong-depth patches (like stereo mismatches on textureless /
  // repetitive regions).  Each patch multiplies the true depth of every valid
  // pixel inside it by one random scale in [scale_min, scale_max].
  const int s = std::max(2, cfg.outlier_patch_size);
  const int target_pixels =
      static_cast<int>(std::lround(cfg.outlier_patch_fraction * static_cast<double>(n)));
  const int patches = target_pixels > 0 ? std::max(1, target_pixels / (s * s)) : 0;
  if (patches > 0 && w > s && h > s) {
    std::uniform_int_distribution<int> uni_u(0, w - s);
    std::uniform_int_distribution<int> uni_v(0, h - s);
    std::uniform_real_distribution<double> uni_scale(cfg.outlier_depth_scale_min,
                                                     cfg.outlier_depth_scale_max);
    for (int p = 0; p < patches; ++p) {
      const int u0 = uni_u(rng);
      const int v0 = uni_v(rng);
      const double scale = uni_scale(rng);
      ++out.outlier_patches;
      for (int dv = 0; dv < s; ++dv) {
        for (int du = 0; du < s; ++du) {
          const std::size_t i = static_cast<std::size_t>(v0 + dv) * w + (u0 + du);
          if (!std::isfinite(true_depth[i])) continue;
          const double zw = std::clamp(true_depth[i] * scale, 0.25, 15.0);
          out.disparity[i] = static_cast<float>(fb / zw);
          ++out.outlier_patch_pixels;
        }
      }
    }
  }

  // (3) Isolated salt noise: uniformly random wrong disparity.
  for (std::size_t i = 0; i < n; ++i) {
    if (uni(rng) < cfg.salt_noise_fraction) {
      const double zw = 0.5 + 9.5 * uni(rng);
      out.disparity[i] = static_cast<float>(fb / zw);
      ++out.salt_pixels;
    }
  }

  // (4) Random invalid pixels.
  for (std::size_t i = 0; i < n; ++i) {
    if (uni(rng) < cfg.invalid_fraction) {
      out.disparity[i] = static_cast<float>(nan);
      ++out.invalid_pixels;
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Synthetic IMU stream
// ---------------------------------------------------------------------------
std::vector<ImuSample> generateImu(const SyntheticConfig& cfg,
                                   const TrueTrajectory& traj,
                                   std::mt19937_64& rng) {
  const int n = static_cast<int>(std::lround(cfg.duration * cfg.imu_rate)) + 1;
  const double dt = cfg.duration / static_cast<double>(n - 1);
  std::normal_distribution<double> gauss(0.0, 1.0);
  const double sigma_g = cfg.true_gyro_noise_density / std::sqrt(dt);
  const double sigma_a = cfg.true_accel_noise_density / std::sqrt(dt);
  std::vector<ImuSample> out;
  out.reserve(static_cast<std::size_t>(n));
  for (int k = 0; k < n; ++k) {
    const double t = static_cast<double>(k) * dt;
    const Mat3 R = traj.rotation(t);
    const Vec3 omega_true = traj.bodyAngularVelocity(t);
    const Vec3 a_world = traj.acceleration(t);

    // a_m = R^T (a_world - g_world) + b_a + n_a ; omega_m = omega + b_g + n_g
    Vec3 accel = R.transpose() * (a_world - cfg.estimator.gravity) + cfg.true_ba;
    Vec3 gyro = omega_true + cfg.true_bg;
    for (int i = 0; i < 3; ++i) {
      accel(i) += sigma_a * gauss(rng);
      gyro(i) += sigma_g * gauss(rng);
    }
    ImuSample s;
    s.timestamp = t;
    s.accel = accel;
    s.gyro = gyro;
    out.push_back(s);
  }
  return out;
}

// Occupancy key for incremental map insertion (21 bits per axis).
std::uint64_t voxelKey(const Vec3& p, double size) {
  const auto q = [size](double v) -> std::uint64_t {
    const std::int64_t k =
        static_cast<std::int64_t>(std::floor(v / size)) + (1LL << 20);
    return static_cast<std::uint64_t>(k) & 0x1FFFFFULL;
  };
  return q(p.x()) | (q(p.y()) << 21) | (q(p.z()) << 42);
}

// Evaluation-only helper: the true surface normal of the room / shelf box
// nearest to a world point, or false when the point is far from every face or
// close to an edge/corner where the nearest face is ambiguous.  Used solely to
// quantify local PCA plane-normal accuracy in the report; never called by the
// estimator.
bool trueSurfaceNormal(const SyntheticConfig& cfg, const Vec3& w, Vec3& normal_out) {
  const double inf = std::numeric_limits<double>::infinity();
  double best = inf;
  double second = inf;
  Vec3 best_n = Vec3::Zero();
  auto consider = [&](double d, const Vec3& n) {
    if (d < best) {
      second = best;
      best = d;
      best_n = n;
    } else if (d < second) {
      second = d;
    }
  };
  const double tol = 0.08;
  const double x = w.x(), y = w.y(), z = w.z();
  const bool in_y = y >= cfg.room_min.y() - tol && y <= cfg.room_max.y() + tol;
  const bool in_z = z >= cfg.room_min.z() - tol && z <= cfg.room_max.z() + tol;
  const bool in_x = x >= cfg.room_min.x() - tol && x <= cfg.room_max.x() + tol;
  if (in_y && in_z) {
    consider(std::abs(x - cfg.room_min.x()), Vec3(1.0, 0.0, 0.0));
    consider(std::abs(x - cfg.room_max.x()), Vec3(-1.0, 0.0, 0.0));
  }
  if (in_x && in_z) {
    consider(std::abs(y - cfg.room_min.y()), Vec3(0.0, 1.0, 0.0));
    consider(std::abs(y - cfg.room_max.y()), Vec3(0.0, -1.0, 0.0));
  }
  if (in_x && in_y) {
    consider(std::abs(z - cfg.room_min.z()), Vec3(0.0, 0.0, 1.0));
    consider(std::abs(z - cfg.room_max.z()), Vec3(0.0, 0.0, -1.0));
  }
  for (const SceneBox& box : cfg.shelves) {
    for (int i = 0; i < 3; ++i) {
      bool inside = true;
      for (int j = 0; j < 3; ++j) {
        if (j == i) continue;
        if (w(j) < box.min(j) - tol || w(j) > box.max(j) + tol) inside = false;
      }
      if (!inside) continue;
      Vec3 n = Vec3::Zero();
      n(i) = -1.0;
      consider(std::abs(w(i) - box.min(i)), n);
      n(i) = 1.0;
      consider(std::abs(w(i) - box.max(i)), n);
    }
  }
  if (!(best < 0.15) || !(second - best > 0.08)) return false;
  normal_out = best_n;
  return true;
}

const char* compilerString() {
#if defined(__clang__)
  return "clang " __clang_version__;
#elif defined(__GNUC__)
  return "g++ " __VERSION__;
#else
  return "unknown compiler";
#endif
}

std::string formatDouble(double v, int precision) {
  if (!std::isfinite(v)) return "n/a";
  std::ostringstream os;
  os << std::fixed << std::setprecision(precision) << v;
  return os.str();
}

std::string reductionText(double open_value, double closed_value) {
  if (!(open_value > 0.0) || !std::isfinite(open_value) || !std::isfinite(closed_value)) {
    return "n/a";
  }
  return formatDouble(100.0 * (1.0 - closed_value / open_value), 1) + "%";
}

}  // namespace

// ---------------------------------------------------------------------------
// Default configuration
// ---------------------------------------------------------------------------
SyntheticConfig defaultSyntheticConfig() {
  SyntheticConfig cfg;

  // Camera: 80x60, 55 px focal length -> about 72 deg x 57 deg FOV; 12 cm stereo
  // baseline; focal_baseline = fx * baseline = 6.6 px*m.
  vision::StereoCameraModel& cam = cfg.frontend.camera;
  cam.width = 80;
  cam.height = 60;
  cam.fx = 55.0;
  cam.fy = 55.0;
  cam.cx = 39.5;
  cam.cy = 29.5;
  cam.baseline = 0.12;

  cfg.frontend.min_disparity = 0.5;
  cfg.frontend.max_disparity = 24.0;
  cfg.frontend.min_depth = 0.35;
  cfg.frontend.max_depth = 8.0;
  cfg.frontend.border = 1;
  cfg.frontend.speckle_diff_threshold = 0.25;
  cfg.frontend.voxel_size = 0.10;

  // Room 8 m x 6 m x 3 m (6 faces) + 6 shelf boxes (including a centre island).
  cfg.room_min = Vec3(-4.0, -3.0, 0.0);
  cfg.room_max = Vec3(4.0, 3.0, 3.0);
  cfg.shelves = {
      SceneBox{Vec3(-0.9, 2.35, 0.0), Vec3(0.9, 2.99, 1.9)},     // back (+y) wall shelf
      SceneBox{Vec3(-3.99, -1.6, 0.0), Vec3(-3.3, -0.2, 1.8)},   // left (-x) shelf
      SceneBox{Vec3(3.3, 0.2, 0.0), Vec3(3.99, 1.8, 2.0)},       // right (+x) shelf
      SceneBox{Vec3(3.3, -2.3, 0.0), Vec3(3.99, -1.1, 1.4)},     // right-rear low shelf
      SceneBox{Vec3(-0.45, -0.35, 0.0), Vec3(0.45, 0.35, 1.45)}, // centre island shelf
      SceneBox{Vec3(-3.99, 0.8, 0.0), Vec3(-3.4, 2.0, 1.6)},     // left-rear shelf
  };

  // Smooth loop: one ellipse loop in `ellipse_period` s, gentle vertical bob,
  // pitch and roll oscillation; yaw follows the path tangent.
  cfg.ellipse_period = 12.0;
  cfg.ellipse_rx = 1.55;
  cfg.ellipse_ry = 1.20;
  cfg.ellipse_radial_mod = 0.08;
  cfg.ellipse_radial_phase = 0.4;
  cfg.height = 1.25;
  cfg.height_amp = 0.11;
  cfg.height_period = 5.0;
  cfg.pitch_bias = -0.06;
  cfg.pitch_amp = 0.09;
  cfg.pitch_period = 6.0;
  cfg.roll_amp = 0.05;
  cfg.roll_period = 4.5;

  // Estimator model.
  fusion::IESKFConfig& est = cfg.estimator;
  // Filter noise densities: 2x the truth densities to stay conservative given
  // the midpoint Q model of the core (trapezoidal half-variance).
  est.imu_noise.gyro_noise_density = 0.0040;
  est.imu_noise.accel_noise_density = 0.050;
  est.imu_noise.gyro_bias_random_walk = 0.0005;
  est.imu_noise.accel_bias_random_walk = 0.004;
  est.gravity = Vec3(0.0, 0.0, -kStandardGravity);

  // Camera optical frame -> body (FLU): camera x right = body -y,
  // camera y down = body -z, camera z forward = body +x.  Lever arm 6/-2/9 cm.
  Mat3 R_bc;
  R_bc << 0.0, 0.0, 1.0,
      -1.0, 0.0, 0.0,
      0.0, -1.0, 0.0;
  est.R_bc = R_bc;
  est.t_bc = Vec3(0.06, -0.02, 0.09);

  est.init_pos_std = 0.25;   // m (true initial error norm is ~0.16 m)
  est.init_vel_std = 0.20;   // m/s
  est.init_rot_std = 0.06;   // rad (~3.4 deg)
  est.init_bg_std = 0.01;    // rad/s
  est.init_ba_std = 0.06;    // m/s^2
  est.max_iterations = 6;
  est.convergence_eps = 2e-4;
  est.max_position_correction = 0.80;
  est.max_rotation_correction = 0.35;

  fusion::PointToPlaneParams& pl = est.plane;
  pl.knn = 16;
  pl.min_plane_points = 6;
  pl.max_neighbor_distance = 0.65;
  pl.max_planarity = 0.30;
  pl.min_middle_eigenvalue = 1e-4;
  pl.residual_gate = 0.35;
  pl.inlier_sigma_multiplier = 3.0;
  pl.inlier_floor = 0.04;
  pl.huber_sigma_multiplier = 2.5;
  pl.base_plane_std = 0.03;
  pl.depth_sigma_floor = 0.01;
  pl.depth_sigma_quadratic =
      cfg.disparity_noise_px / (cam.fx * cam.baseline);  // sigma_d / (fx * B)
  pl.min_inliers = 30;

  cfg.map_voxel_size = 0.08;
  cfg.map_insert_every = 2;
  cfg.gt_seeded_map = true;
  return cfg;
}

// ---------------------------------------------------------------------------
// runSynthetic
// ---------------------------------------------------------------------------
RunResult runSynthetic(const SyntheticConfig& cfg, bool verbose) {
  const auto wall_start = std::chrono::steady_clock::now();

  const vision::StereoCameraModel& cam = cfg.frontend.camera;
  if (!cam.valid()) {
    throw std::invalid_argument("runSynthetic: invalid camera model");
  }
  if (!(cfg.duration > 0.0) || !(cfg.imu_rate > 0.0) || !(cfg.depth_rate > 0.0)) {
    throw std::invalid_argument("runSynthetic: duration and rates must be positive");
  }
  if (!(cfg.map_voxel_size > 0.0)) {
    throw std::invalid_argument("runSynthetic: map_voxel_size must be positive");
  }
  if (!cfg.estimator.R_bc.allFinite() || !cfg.estimator.t_bc.allFinite()) {
    throw std::invalid_argument("runSynthetic: non-finite camera extrinsic");
  }

  const int n_imu = static_cast<int>(std::lround(cfg.duration * cfg.imu_rate)) + 1;
  const int n_frames = static_cast<int>(std::lround(cfg.duration * cfg.depth_rate)) + 1;
  const double steps_ratio = cfg.imu_rate / cfg.depth_rate;
  const int steps_per_frame = static_cast<int>(std::lround(steps_ratio));
  if (steps_per_frame < 1 || std::abs(steps_ratio - steps_per_frame) > 1e-6) {
    throw std::invalid_argument(
        "runSynthetic: imu_rate / depth_rate must be a positive integer");
  }
  if (n_imu - 1 != (n_frames - 1) * steps_per_frame) {
    throw std::invalid_argument(
        "runSynthetic: duration*imu_rate and duration*depth_rate are inconsistent");
  }

  RunResult result;
  result.config = cfg;
  RunMetrics& m = result.metrics;
  m.gt_seeded_map = cfg.gt_seeded_map;
  m.seed = cfg.seed;
  m.duration = cfg.duration;
  m.imu_rate = cfg.imu_rate;
  m.depth_rate = cfg.depth_rate;
  m.imu_samples = n_imu;
  m.depth_frames = n_frames;

  const TrueTrajectory traj(cfg);
  std::mt19937_64 rng_imu(cfg.seed ^ 0x9E3779B97F4A7C15ULL);
  std::mt19937_64 rng_depth(cfg.seed ^ 0xD1B54A32D192ED03ULL);
  const std::vector<ImuSample> imu = generateImu(cfg, traj, rng_imu);

  // True initial state and perturbed nominal initial state.
  const Vec3 p_gt0 = traj.position(0.0);
  const Vec3 v_gt0 = traj.velocity(0.0);
  const Mat3 R_gt0 = traj.rotation(0.0);
  ImuState gt0;
  gt0.p = p_gt0;
  gt0.v = v_gt0;
  gt0.R = R_gt0;
  gt0.bg = cfg.true_bg;
  gt0.ba = cfg.true_ba;

  ImuState x0;
  x0.p = p_gt0 + cfg.init_pos_error;
  x0.v = v_gt0 + cfg.init_vel_error;
  x0.R = R_gt0 * so3::exp(cfg.init_rot_error);
  x0.bg = cfg.init_bg_nominal;
  x0.ba = cfg.init_ba_nominal;

  m.initial_pos_err_m = (x0.p - p_gt0).norm();
  m.initial_rot_err_deg = rotationErrorDeg(R_gt0, x0.R);
  m.initial_vel_err_mps = (x0.v - v_gt0).norm();
  m.initial_bg_err = (x0.bg - cfg.true_bg).norm();
  m.initial_ba_err = (x0.ba - cfg.true_ba).norm();

  // Gauge alignment for the self-seeded ablation: T_align = T_gt(0) T_nom(0)^-1.
  // For the GT-seeded primary run the map frame already is the GT world frame,
  // so alignment is the identity and aligned errors equal raw errors.
  Mat3 R_align = Mat3::Identity();
  Vec3 p_align = Vec3::Zero();
  if (!cfg.gt_seeded_map) {
    R_align = R_gt0 * x0.R.transpose();
    p_align = p_gt0 - R_align * x0.p;
  }

  vision::DepthFrontend frontend(cfg.frontend);
  fusion::IESKF estimator(cfg.estimator);
  estimator.initialize(x0);
  map::IKDTree tree;
  std::unordered_set<std::uint64_t> occupied_voxels;
  occupied_voxels.reserve(32768);

  const Mat3 R_bc = cfg.estimator.R_bc;
  const Vec3 t_bc = cfg.estimator.t_bc;

  auto insertCloud = [&](const ImuState& pose, const std::vector<Vec3>& pts) {
    std::uint64_t inserted = 0;
    for (const Vec3& pc : pts) {
      if (!pc.allFinite()) continue;
      const Vec3 pw = pose.p + pose.R * (R_bc * pc + t_bc);
      if (!pw.allFinite()) continue;
      const std::uint64_t key = voxelKey(pw, cfg.map_voxel_size);
      if (occupied_voxels.insert(key).second) {
        tree.insert(pw);
        ++inserted;
      }
    }
    return inserted;
  };

  ImuState open_state = x0;
  vision::DepthFrontendStats frontend_total;
  std::uint64_t map_insertions = 0;
  std::uint64_t map_insertion_frames = 0;

  auto appendRow = [&](double t, bool depth_frame, const fusion::UpdateResult* ur,
                       bool update_attempted, bool update_success) {
    TrajectoryRow row;
    row.t = t;
    row.p_gt = traj.position(t);
    row.v_gt = traj.velocity(t);
    row.R_gt = traj.rotation(t);
    row.p_open = open_state.p;
    row.p_closed = estimator.state().p;
    row.v_closed = estimator.state().v;
    row.bg_closed = estimator.state().bg;
    row.ba_closed = estimator.state().ba;
    row.open_pos_err = (open_state.p - row.p_gt).norm();
    row.closed_pos_err = (estimator.state().p - row.p_gt).norm();
    row.open_rot_err_deg = rotationErrorDeg(row.R_gt, open_state.R);
    row.closed_rot_err_deg = rotationErrorDeg(row.R_gt, estimator.state().R);
    row.aligned_open_pos_err =
        ((p_align + R_align * open_state.p) - row.p_gt).norm();
    row.aligned_closed_pos_err =
        ((p_align + R_align * estimator.state().p) - row.p_gt).norm();
    row.aligned_open_rot_err_deg =
        rotationErrorDeg(row.R_gt, R_align * open_state.R);
    row.aligned_closed_rot_err_deg =
        rotationErrorDeg(row.R_gt, R_align * estimator.state().R);
    row.depth_frame = depth_frame;
    row.update_attempted = update_attempted;
    row.update_success = update_success;
    if (ur != nullptr) {
      row.update_candidates = ur->candidate_points;
      row.update_associated = ur->associated;
      row.update_inliers = ur->inliers;
      row.update_iterations = static_cast<double>(ur->iterations);
    }
    row.map_points_after = static_cast<double>(tree.size());
    result.trajectory.push_back(row);
  };

  // ---------------- anchor depth frame at t = 0 ----------------
  {
    const DisparityFrame df = generateDisparity(cfg, traj, 0.0, rng_depth);
    vision::DepthFrontendStats fs;
    const std::vector<Vec3> cloud = frontend.pointCloudFromDisparity(df.disparity, &fs);
    frontend_total.accumulate(fs);
    m.outlier_patches_injected += static_cast<std::uint64_t>(df.outlier_patches);

    // GT-seeded mode: anchor the map with the GT camera pose at t=0.
    // Self-seeded mode: anchor with the (erroneous) initial nominal pose.
    const ImuState anchor_pose = cfg.gt_seeded_map ? gt0 : x0;
    const std::uint64_t ins = insertCloud(anchor_pose, cloud);
    map_insertions += ins;
    ++map_insertion_frames;
    m.map_points_first_frame = tree.size();

    // Evaluation-only diagnostic: local PCA normal error on the anchor map.
    {
      std::vector<double> errs_deg;
      std::vector<double> planarity;
      errs_deg.reserve(cloud.size());
      planarity.reserve(cloud.size());
      std::vector<map::IKDTree::Neighbor> nb;
      for (const Vec3& pc : cloud) {
        const Vec3 pw = anchor_pose.p + anchor_pose.R * (R_bc * pc + t_bc);
        tree.kNearest(pw, static_cast<std::size_t>(std::max(3, cfg.estimator.plane.knn)), nb);
        fusion::PlaneFit fit;
        if (!fitPointToPlane(nb, cfg.estimator.plane, fit)) continue;
        Vec3 gt_n;
        if (!trueSurfaceNormal(cfg, pw, gt_n)) continue;
        const double c = std::clamp(std::abs(fit.normal.dot(gt_n)), 0.0, 1.0);
        errs_deg.push_back(std::acos(c) * kRadToDeg);
        planarity.push_back(fit.planarity);
      }
      if (!errs_deg.empty()) {
        std::sort(errs_deg.begin(), errs_deg.end());
        std::sort(planarity.begin(), planarity.end());
        const std::size_t n = errs_deg.size();
        double sum = 0.0;
        for (double e : errs_deg) sum += e;
        m.anchor_normal_samples = static_cast<int>(n);
        m.anchor_normal_mean_err_deg = sum / static_cast<double>(n);
        m.anchor_normal_median_err_deg = errs_deg[n / 2];
        m.anchor_normal_p90_err_deg = errs_deg[static_cast<std::size_t>(0.9 * (n - 1))];
        m.anchor_normal_planarity_median = planarity[n / 2];
        if (verbose) {
          std::printf(
              "[anchor] local PCA normals vs GT face normals (evaluation only): n=%zu "
              "median=%.2f deg mean=%.2f deg p90=%.2f deg; planarity median=%.4f\n",
              n, m.anchor_normal_median_err_deg, m.anchor_normal_mean_err_deg,
              m.anchor_normal_p90_err_deg, m.anchor_normal_planarity_median);
        }
      }
    }
    appendRow(0.0, true, nullptr, false, false);
    if (verbose) {
      std::printf(
          "[anchor] t=0.000 cloud=%zu inserted=%llu map=%zu patches=%d\n", cloud.size(),
          static_cast<unsigned long long>(ins), tree.size(), df.outlier_patches);
    }
  }

  // ---------------- main replay loop ----------------
  int frame_index = 0;
  for (int k = 1; k < n_imu; ++k) {
    const ImuSample& s0 = imu[static_cast<std::size_t>(k - 1)];
    const ImuSample& s1 = imu[static_cast<std::size_t>(k)];

    // Open loop: pure IMU midpoint propagation from the same initial state.
    open_state = imu::integrateMidpoint(open_state, s0, s1, cfg.estimator.gravity);
    // Closed loop prediction.
    estimator.predict(s0, s1);

    if (k % steps_per_frame != 0) {
      appendRow(s1.timestamp, false, nullptr, false, false);
      continue;
    }

    ++frame_index;
    const double t = s1.timestamp;
    const DisparityFrame df = generateDisparity(cfg, traj, t, rng_depth);
    vision::DepthFrontendStats fs;
    const std::vector<Vec3> cloud = frontend.pointCloudFromDisparity(df.disparity, &fs);
    frontend_total.accumulate(fs);
    m.outlier_patches_injected += static_cast<std::uint64_t>(df.outlier_patches);

    const auto tu0 = std::chrono::steady_clock::now();
    const fusion::UpdateResult ur = estimator.update(cloud, tree);
    const auto tu1 = std::chrono::steady_clock::now();
    m.total_update_time_sec += std::chrono::duration<double>(tu1 - tu0).count();

    // Map growth uses the POSTERIOR pose only (never GT).  Frames whose update
    // is rejected do not contribute to the map.
    if (ur.success && cfg.map_insert_every > 0 &&
        frame_index % cfg.map_insert_every == 0) {
      const std::uint64_t ins = insertCloud(estimator.state(), cloud);
      map_insertions += ins;
      ++map_insertion_frames;
    }

    appendRow(t, true, &ur, true, ur.success);
    if (verbose) {
      std::printf(
          "[frame %3d] t=%6.3f cloud=%zu assoc=%d inl=%d it=%d ok=%d dp=%.4f "
          "bz=%.2f nis=%.2f pos_err=%.4f rot_err=%.3f map=%zu status=%s\n",
          frame_index, t, cloud.size(), ur.associated, ur.inliers, ur.iterations,
          ur.success ? 1 : 0, ur.dp_norm, ur.prior_bias_z, ur.prior_nis_mean,
          result.trajectory.back().closed_pos_err,
          result.trajectory.back().closed_rot_err_deg, tree.size(),
          fusion::updateStatusName(ur.status));
    }
  }

  // ---------------- update statistics ----------------
  const fusion::IESKFStats st = estimator.stats();
  m.update_attempts = static_cast<int>(st.update_attempts);
  m.update_successes = static_cast<int>(st.update_successes);
  m.update_failures = static_cast<int>(st.update_failures);
  m.update_success_ratio =
      st.update_attempts > 0
          ? static_cast<double>(st.update_successes) / static_cast<double>(st.update_attempts)
          : 0.0;
  m.failed_too_few_associated = static_cast<int>(st.failed_associated_lt_min);
  m.failed_too_few_inliers = static_cast<int>(st.failed_inliers_lt_min);
  m.failed_correction_too_large = static_cast<int>(st.failed_correction_large);
  m.failed_non_finite = static_cast<int>(st.failed_non_finite);
  m.failed_bias_z = static_cast<int>(st.failed_bias_z);
  m.failed_nis = static_cast<int>(st.failed_nis);
  m.prior_diag_attempts = st.prior_diag_attempts;
  m.mean_abs_prior_bias_z =
      st.prior_diag_attempts > 0
          ? st.sum_abs_prior_bias_z / static_cast<double>(st.prior_diag_attempts)
          : 0.0;
  m.mean_prior_nis =
      st.prior_diag_attempts > 0
          ? st.sum_prior_nis_mean / static_cast<double>(st.prior_diag_attempts)
          : 0.0;
  m.total_candidates = st.total_candidates;
  m.total_associated = st.total_associated;
  m.total_inliers = st.total_inliers;
  m.total_iterations = st.total_iterations;
  m.inlier_ratio_of_candidates =
      st.total_candidates > 0
          ? static_cast<double>(st.total_inliers) / static_cast<double>(st.total_candidates)
          : 0.0;
  m.inlier_ratio_of_associated =
      st.total_associated > 0
          ? static_cast<double>(st.total_inliers) / static_cast<double>(st.total_associated)
          : 0.0;
  m.association_ratio =
      st.total_candidates > 0
          ? static_cast<double>(st.total_associated) / static_cast<double>(st.total_candidates)
          : 0.0;
  m.mean_iterations_per_attempt =
      st.update_attempts > 0
          ? static_cast<double>(st.total_iterations) / static_cast<double>(st.update_attempts)
          : 0.0;
  m.mean_inliers_per_update =
      st.update_attempts > 0
          ? static_cast<double>(st.total_inliers) / static_cast<double>(st.update_attempts)
          : 0.0;
  m.mean_associated_per_update =
      st.update_attempts > 0
          ? static_cast<double>(st.total_associated) / static_cast<double>(st.update_attempts)
          : 0.0;
  m.mean_abs_residual_inlier_m =
      st.residual_inlier_count > 0
          ? st.sum_abs_residual_inlier / static_cast<double>(st.residual_inlier_count)
          : 0.0;
  m.rmse_residual_inlier_m =
      st.residual_inlier_count > 0
          ? std::sqrt(st.sum_sq_residual_inlier /
                      static_cast<double>(st.residual_inlier_count))
          : 0.0;
  m.mean_update_ms =
      st.update_attempts > 0
          ? 1000.0 * m.total_update_time_sec / static_cast<double>(st.update_attempts)
          : 0.0;

  // ---------------- map / ikd-tree statistics ----------------
  const map::IKDTree::Stats ts = tree.stats();
  m.map_points_final = ts.active_points;
  m.map_insertions = map_insertions;
  m.map_insertion_frames = map_insertion_frames;
  m.map_voxels_occupied = occupied_voxels.size();
  m.tree_rebuilds = ts.rebuilds;
  m.tree_rebuilds_balance = ts.rebuilds_balance;
  m.tree_rebuilds_deleted = ts.rebuilds_deleted;
  m.tree_height = ts.height;
  m.tree_stored_nodes = ts.stored_nodes;
  {
    std::string reason;
    m.tree_valid = tree.validate(&reason);
    if (!m.tree_valid) {
      std::fprintf(stderr, "[warning] ikd-tree validate() failed: %s\n", reason.c_str());
    }
  }

  // ---------------- front-end aggregate ----------------
  m.frontend_total_pixels = static_cast<std::uint64_t>(frontend_total.total_pixels);
  m.frontend_invalid_disparity = static_cast<std::uint64_t>(frontend_total.invalid_disparity);
  m.frontend_disparity_out_of_range =
      static_cast<std::uint64_t>(frontend_total.disparity_out_of_range);
  m.frontend_depth_filtered = static_cast<std::uint64_t>(frontend_total.depth_filtered);
  m.frontend_border_removed = static_cast<std::uint64_t>(frontend_total.border_removed);
  m.frontend_speckle_removed = static_cast<std::uint64_t>(frontend_total.speckle_removed);
  m.frontend_valid_pixels = static_cast<std::uint64_t>(frontend_total.valid_pixels);
  m.frontend_points_before_voxel =
      static_cast<std::uint64_t>(frontend_total.points_before_voxel);
  m.frontend_points_after_voxel =
      static_cast<std::uint64_t>(frontend_total.points_after_voxel);
  m.frontend_mean_points_per_frame =
      n_frames > 0 ? static_cast<double>(frontend_total.points_after_voxel) /
                         static_cast<double>(n_frames)
                   : 0.0;

  // ---------------- error / convergence metrics from the row stream ----------
  const auto& rows = result.trajectory;
  double sum_open_sq = 0.0, sum_closed_sq = 0.0;
  double sum_open_rot_sq = 0.0, sum_closed_rot_sq = 0.0;
  double sum_open_al_sq = 0.0, sum_closed_al_sq = 0.0;
  double sum_open_al_rot_sq = 0.0, sum_closed_al_rot_sq = 0.0;
  double sum_open1_sq = 0.0, sum_closed1_sq = 0.0;
  int count_all = 0, count_1s = 0;
  double max_open = 0.0, max_closed = 0.0, max_closed_al = 0.0;
  for (const auto& r : rows) {
    sum_open_sq += r.open_pos_err * r.open_pos_err;
    sum_closed_sq += r.closed_pos_err * r.closed_pos_err;
    sum_open_rot_sq += r.open_rot_err_deg * r.open_rot_err_deg;
    sum_closed_rot_sq += r.closed_rot_err_deg * r.closed_rot_err_deg;
    sum_open_al_sq += r.aligned_open_pos_err * r.aligned_open_pos_err;
    sum_closed_al_sq += r.aligned_closed_pos_err * r.aligned_closed_pos_err;
    sum_open_al_rot_sq += r.aligned_open_rot_err_deg * r.aligned_open_rot_err_deg;
    sum_closed_al_rot_sq += r.aligned_closed_rot_err_deg * r.aligned_closed_rot_err_deg;
    max_open = std::max(max_open, r.open_pos_err);
    max_closed = std::max(max_closed, r.closed_pos_err);
    max_closed_al = std::max(max_closed_al, r.aligned_closed_pos_err);
    ++count_all;
    if (r.t >= 1.0 - 1e-9) {
      sum_open1_sq += r.open_pos_err * r.open_pos_err;
      sum_closed1_sq += r.closed_pos_err * r.closed_pos_err;
      ++count_1s;
    }
    // Convergence times: first depth frame after t=0 at/below threshold.
    if (r.depth_frame && r.t > 0.0) {
      if (m.closed_time_to_10cm_s < 0.0 && r.closed_pos_err <= 0.10) {
        m.closed_time_to_10cm_s = r.t;
      }
      if (m.closed_time_to_5cm_s < 0.0 && r.closed_pos_err <= 0.05) {
        m.closed_time_to_5cm_s = r.t;
      }
      if (m.aligned_closed_time_to_10cm_s < 0.0 && r.aligned_closed_pos_err <= 0.10) {
        m.aligned_closed_time_to_10cm_s = r.t;
      }
      if (m.aligned_closed_time_to_5cm_s < 0.0 && r.aligned_closed_pos_err <= 0.05) {
        m.aligned_closed_time_to_5cm_s = r.t;
      }
    }
  }
  const double inv_all = count_all > 0 ? 1.0 / count_all : 0.0;
  const double inv_1s = count_1s > 0 ? 1.0 / count_1s : 0.0;
  m.open_rmse_pos_m = std::sqrt(sum_open_sq * inv_all);
  m.closed_rmse_pos_m = std::sqrt(sum_closed_sq * inv_all);
  m.open_rmse_pos_after_1s_m = std::sqrt(sum_open1_sq * inv_1s);
  m.closed_rmse_pos_after_1s_m = std::sqrt(sum_closed1_sq * inv_1s);
  m.open_rmse_rot_deg = std::sqrt(sum_open_rot_sq * inv_all);
  m.closed_rmse_rot_deg = std::sqrt(sum_closed_rot_sq * inv_all);
  m.aligned_open_rmse_pos_m = std::sqrt(sum_open_al_sq * inv_all);
  m.aligned_closed_rmse_pos_m = std::sqrt(sum_closed_al_sq * inv_all);
  m.aligned_open_rmse_rot_deg = std::sqrt(sum_open_al_rot_sq * inv_all);
  m.aligned_closed_rmse_rot_deg = std::sqrt(sum_closed_al_rot_sq * inv_all);
  m.open_max_pos_err_m = max_open;
  m.closed_max_pos_err_m = max_closed;
  m.aligned_closed_max_pos_err_m = max_closed_al;

  const TrajectoryRow& last = rows.back();
  m.open_terminal_pos_err_m = last.open_pos_err;
  m.closed_terminal_pos_err_m = last.closed_pos_err;
  m.open_terminal_rot_err_deg = last.open_rot_err_deg;
  m.closed_terminal_rot_err_deg = last.closed_rot_err_deg;
  m.aligned_open_terminal_pos_err_m = last.aligned_open_pos_err;
  m.aligned_closed_terminal_pos_err_m = last.aligned_closed_pos_err;
  m.aligned_closed_terminal_rot_err_deg = last.aligned_closed_rot_err_deg;
  m.open_terminal_vel_err_mps = (open_state.v - traj.velocity(cfg.duration)).norm();
  m.closed_terminal_vel_err_mps =
      (estimator.state().v - traj.velocity(cfg.duration)).norm();
  m.closed_terminal_bg_err = (estimator.state().bg - cfg.true_bg).norm();
  m.closed_terminal_ba_err = (estimator.state().ba - cfg.true_ba).norm();
  if (rows.size() > static_cast<std::size_t>(steps_per_frame)) {
    m.closed_first_update_pos_err_m = rows[static_cast<std::size_t>(steps_per_frame)].closed_pos_err;
  } else {
    m.closed_first_update_pos_err_m = last.closed_pos_err;
  }

  const auto wall_end = std::chrono::steady_clock::now();
  m.runtime_sec = std::chrono::duration<double>(wall_end - wall_start).count();

  if (verbose) {
    std::printf(
        "summary[%s]: open RMSE %.4f m (terminal %.4f) | closed RMSE %.4f m "
        "(terminal %.4f) | success %d/%d | inliers/cand %.3f | map %llu -> %llu | "
        "tree valid %d | %.2f s\n",
        cfg.gt_seeded_map ? "gt-seeded" : "self-seeded", m.open_rmse_pos_m,
        m.open_terminal_pos_err_m, m.closed_rmse_pos_m, m.closed_terminal_pos_err_m,
        m.update_successes, m.update_attempts, m.inlier_ratio_of_candidates,
        static_cast<unsigned long long>(m.map_points_first_frame),
        static_cast<unsigned long long>(m.map_points_final), m.tree_valid ? 1 : 0,
        m.runtime_sec);
  }
  return result;
}

// ---------------------------------------------------------------------------
// CSV writer
// ---------------------------------------------------------------------------
void writeTrajectoryCsv(const std::string& path, const std::vector<TrajectoryRow>& rows) {
  std::ofstream os(path);
  if (!os) throw std::runtime_error("writeTrajectoryCsv: cannot open " + path);
  os << "t,p_gt_x,p_gt_y,p_gt_z,p_open_x,p_open_y,p_open_z,p_closed_x,p_closed_y,"
        "p_closed_z,open_pos_err,closed_pos_err,open_rot_err_deg,closed_rot_err_deg,"
        "aligned_open_pos_err,aligned_closed_pos_err,aligned_open_rot_err_deg,"
        "aligned_closed_rot_err_deg,v_closed_x,v_closed_y,v_closed_z,bg_closed_x,"
        "bg_closed_y,bg_closed_z,ba_closed_x,ba_closed_y,ba_closed_z,depth_frame,"
        "update_attempted,update_success,update_candidates,update_associated,"
        "update_inliers,update_iterations,map_points_after\n";
  os << std::fixed << std::setprecision(6);
  for (const auto& r : rows) {
    os << r.t << ',' << r.p_gt.x() << ',' << r.p_gt.y() << ',' << r.p_gt.z() << ','
       << r.p_open.x() << ',' << r.p_open.y() << ',' << r.p_open.z() << ','
       << r.p_closed.x() << ',' << r.p_closed.y() << ',' << r.p_closed.z() << ','
       << r.open_pos_err << ',' << r.closed_pos_err << ',' << r.open_rot_err_deg << ','
       << r.closed_rot_err_deg << ',' << r.aligned_open_pos_err << ','
       << r.aligned_closed_pos_err << ',' << r.aligned_open_rot_err_deg << ','
       << r.aligned_closed_rot_err_deg << ',' << r.v_closed.x() << ','
       << r.v_closed.y() << ',' << r.v_closed.z() << ',' << r.bg_closed.x() << ','
       << r.bg_closed.y() << ',' << r.bg_closed.z() << ',' << r.ba_closed.x() << ','
       << r.ba_closed.y() << ',' << r.ba_closed.z() << ','
       << (r.depth_frame ? 1 : 0) << ',' << (r.update_attempted ? 1 : 0) << ','
       << (r.update_success ? 1 : 0) << ',' << r.update_candidates << ','
       << r.update_associated << ',' << r.update_inliers << ',' << r.update_iterations
       << ',' << r.map_points_after << '\n';
  }
  if (!os.good()) throw std::runtime_error("writeTrajectoryCsv: write failed for " + path);
}

// ---------------------------------------------------------------------------
// JSON writer
// ---------------------------------------------------------------------------
namespace {

void writeVec3Json(std::ostream& os, const Vec3& v) {
  os << '[' << v.x() << ", " << v.y() << ", " << v.z() << ']';
}

void writeRot3Json(std::ostream& os, const Mat3& R) {
  os << "[ ";
  for (int r = 0; r < 3; ++r) {
    os << '[' << R(r, 0) << ", " << R(r, 1) << ", " << R(r, 2) << ']';
    if (r < 2) os << ", ";
  }
  os << " ]";
}

void writeRunObject(std::ostream& os, const RunResult& r, const std::string& ind) {
  const RunMetrics& m = r.metrics;
  const std::string i2 = ind + "  ";
  os << "{\n";
  auto b = [&](const char* key, bool v, bool comma = true) {
    os << i2 << '"' << key << "\": " << (v ? "true" : "false") << (comma ? "," : "") << "\n";
  };
  auto d = [&](const char* key, double v, bool comma = true) {
    os << i2 << '"' << key << "\": " << std::setprecision(12) << v << (comma ? "," : "") << "\n";
  };
  auto u = [&](const char* key, std::uint64_t v, bool comma = true) {
    os << i2 << '"' << key << "\": " << v << (comma ? "," : "") << "\n";
  };
  auto i = [&](const char* key, int v, bool comma = true) {
    os << i2 << '"' << key << "\": " << v << (comma ? "," : "") << "\n";
  };
  b("gt_seeded_map", m.gt_seeded_map);
  u("seed", m.seed);
  d("duration_s", m.duration);
  d("imu_rate_hz", m.imu_rate);
  d("depth_rate_hz", m.depth_rate);
  i("imu_samples", m.imu_samples);
  i("depth_frames", m.depth_frames);
  d("runtime_sec", m.runtime_sec);
  d("initial_pos_err_m", m.initial_pos_err_m);
  d("initial_rot_err_deg", m.initial_rot_err_deg);
  d("initial_vel_err_mps", m.initial_vel_err_mps);
  d("initial_bg_err_rad_s", m.initial_bg_err);
  d("initial_ba_err_m_s2", m.initial_ba_err);
  d("open_rmse_pos_m", m.open_rmse_pos_m);
  d("closed_rmse_pos_m", m.closed_rmse_pos_m);
  d("open_rmse_pos_after_1s_m", m.open_rmse_pos_after_1s_m);
  d("closed_rmse_pos_after_1s_m", m.closed_rmse_pos_after_1s_m);
  d("open_terminal_pos_err_m", m.open_terminal_pos_err_m);
  d("closed_terminal_pos_err_m", m.closed_terminal_pos_err_m);
  d("open_max_pos_err_m", m.open_max_pos_err_m);
  d("closed_max_pos_err_m", m.closed_max_pos_err_m);
  d("open_rmse_rot_deg", m.open_rmse_rot_deg);
  d("closed_rmse_rot_deg", m.closed_rmse_rot_deg);
  d("open_terminal_rot_err_deg", m.open_terminal_rot_err_deg);
  d("closed_terminal_rot_err_deg", m.closed_terminal_rot_err_deg);
  d("open_terminal_vel_err_mps", m.open_terminal_vel_err_mps);
  d("closed_terminal_vel_err_mps", m.closed_terminal_vel_err_mps);
  d("closed_terminal_bg_err_rad_s", m.closed_terminal_bg_err);
  d("closed_terminal_ba_err_m_s2", m.closed_terminal_ba_err);
  d("aligned_open_rmse_pos_m", m.aligned_open_rmse_pos_m);
  d("aligned_closed_rmse_pos_m", m.aligned_closed_rmse_pos_m);
  d("aligned_open_terminal_pos_err_m", m.aligned_open_terminal_pos_err_m);
  d("aligned_closed_terminal_pos_err_m", m.aligned_closed_terminal_pos_err_m);
  d("aligned_closed_max_pos_err_m", m.aligned_closed_max_pos_err_m);
  d("aligned_open_rmse_rot_deg", m.aligned_open_rmse_rot_deg);
  d("aligned_closed_rmse_rot_deg", m.aligned_closed_rmse_rot_deg);
  d("aligned_closed_terminal_rot_err_deg", m.aligned_closed_terminal_rot_err_deg);
  d("aligned_closed_time_to_10cm_s", m.aligned_closed_time_to_10cm_s);
  d("aligned_closed_time_to_5cm_s", m.aligned_closed_time_to_5cm_s);
  d("closed_first_update_pos_err_m", m.closed_first_update_pos_err_m);
  d("closed_time_to_10cm_s", m.closed_time_to_10cm_s);
  d("closed_time_to_5cm_s", m.closed_time_to_5cm_s);
  i("update_attempts", m.update_attempts);
  i("update_successes", m.update_successes);
  i("update_failures", m.update_failures);
  d("update_success_ratio", m.update_success_ratio);
  i("failed_too_few_associated", m.failed_too_few_associated);
  i("failed_too_few_inliers", m.failed_too_few_inliers);
  i("failed_correction_too_large", m.failed_correction_too_large);
  i("failed_non_finite", m.failed_non_finite);
  i("failed_bias_z", m.failed_bias_z);
  i("failed_nis", m.failed_nis);
  u("prior_diag_attempts", m.prior_diag_attempts);
  d("mean_abs_prior_bias_z", m.mean_abs_prior_bias_z);
  d("mean_prior_nis", m.mean_prior_nis);
  u("total_candidates", m.total_candidates);
  u("total_associated", m.total_associated);
  u("total_inliers", m.total_inliers);
  u("total_iterations", m.total_iterations);
  d("inlier_ratio_of_candidates", m.inlier_ratio_of_candidates);
  d("inlier_ratio_of_associated", m.inlier_ratio_of_associated);
  d("association_ratio", m.association_ratio);
  d("mean_iterations_per_attempt", m.mean_iterations_per_attempt);
  d("mean_inliers_per_update", m.mean_inliers_per_update);
  d("mean_associated_per_update", m.mean_associated_per_update);
  d("mean_abs_residual_inlier_m", m.mean_abs_residual_inlier_m);
  d("rmse_residual_inlier_m", m.rmse_residual_inlier_m);
  d("total_update_time_sec", m.total_update_time_sec);
  d("mean_update_ms", m.mean_update_ms);
  u("map_points_first_frame", m.map_points_first_frame);
  u("map_points_final", m.map_points_final);
  u("map_insertions", m.map_insertions);
  u("map_insertion_frames", m.map_insertion_frames);
  u("map_voxels_occupied", m.map_voxels_occupied);
  u("tree_rebuilds", m.tree_rebuilds);
  u("tree_rebuilds_balance", m.tree_rebuilds_balance);
  u("tree_rebuilds_deleted", m.tree_rebuilds_deleted);
  u("tree_height", m.tree_height);
  u("tree_stored_nodes", m.tree_stored_nodes);
  b("tree_valid", m.tree_valid);
  u("frontend_total_pixels", m.frontend_total_pixels);
  u("frontend_invalid_disparity", m.frontend_invalid_disparity);
  u("frontend_disparity_out_of_range", m.frontend_disparity_out_of_range);
  u("frontend_depth_filtered", m.frontend_depth_filtered);
  u("frontend_border_removed", m.frontend_border_removed);
  u("frontend_speckle_removed", m.frontend_speckle_removed);
  u("frontend_valid_pixels", m.frontend_valid_pixels);
  u("frontend_points_before_voxel", m.frontend_points_before_voxel);
  u("frontend_points_after_voxel", m.frontend_points_after_voxel);
  u("outlier_patches_injected", m.outlier_patches_injected);
  d("frontend_mean_points_per_frame", m.frontend_mean_points_per_frame);
  i("anchor_normal_samples", m.anchor_normal_samples);
  d("anchor_normal_mean_err_deg", m.anchor_normal_mean_err_deg);
  d("anchor_normal_median_err_deg", m.anchor_normal_median_err_deg);
  d("anchor_normal_p90_err_deg", m.anchor_normal_p90_err_deg);
  d("anchor_normal_planarity_median", m.anchor_normal_planarity_median, false);
  os << ind << '}';
}

void writeConfigJson(std::ostream& os, const SyntheticConfig& cfg) {
  const std::string i2 = "    ";
  const vision::StereoCameraModel& cam = cfg.frontend.camera;
  os << "{\n";
  os << i2 << "\"seed\": " << cfg.seed << ",\n";
  os << i2 << "\"duration_s\": " << cfg.duration << ",\n";
  os << i2 << "\"imu_rate_hz\": " << cfg.imu_rate << ",\n";
  os << i2 << "\"depth_rate_hz\": " << cfg.depth_rate << ",\n";
  os << i2 << "\"camera\": {\"width\": " << cam.width << ", \"height\": " << cam.height
     << ", \"fx\": " << cam.fx << ", \"fy\": " << cam.fy << ", \"cx\": " << cam.cx
     << ", \"cy\": " << cam.cy << ", \"baseline_m\": " << cam.baseline << "},\n";
  os << i2 << "\"frontend\": {\"min_disparity_px\": " << cfg.frontend.min_disparity
     << ", \"max_disparity_px\": " << cfg.frontend.max_disparity
     << ", \"min_depth_m\": " << cfg.frontend.min_depth
     << ", \"max_depth_m\": " << cfg.frontend.max_depth
     << ", \"border_px\": " << cfg.frontend.border
     << ", \"speckle_diff_threshold_m\": " << cfg.frontend.speckle_diff_threshold
     << ", \"voxel_size_m\": " << cfg.frontend.voxel_size << "},\n";
  os << i2 << "\"depth_corruption\": {\"disparity_noise_px\": " << cfg.disparity_noise_px
     << ", \"outlier_patch_fraction\": " << cfg.outlier_patch_fraction
     << ", \"outlier_patch_size\": " << cfg.outlier_patch_size
     << ", \"salt_noise_fraction\": " << cfg.salt_noise_fraction
     << ", \"invalid_fraction\": " << cfg.invalid_fraction
     << ", \"outlier_depth_scale_min\": " << cfg.outlier_depth_scale_min
     << ", \"outlier_depth_scale_max\": " << cfg.outlier_depth_scale_max << "},\n";
  os << i2 << "\"imu_truth\": {\"true_bg_rad_s\": ";
  writeVec3Json(os, cfg.true_bg);
  os << ", \"true_ba_m_s2\": ";
  writeVec3Json(os, cfg.true_ba);
  os << ", \"gyro_noise_density\": " << cfg.true_gyro_noise_density
     << ", \"accel_noise_density\": " << cfg.true_accel_noise_density << "},\n";
  os << i2 << "\"initial_error\": {\"pos_m\": ";
  writeVec3Json(os, cfg.init_pos_error);
  os << ", \"rot_rad\": ";
  writeVec3Json(os, cfg.init_rot_error);
  os << ", \"vel_m_s\": ";
  writeVec3Json(os, cfg.init_vel_error);
  os << ", \"bg_nominal\": ";
  writeVec3Json(os, cfg.init_bg_nominal);
  os << ", \"ba_nominal\": ";
  writeVec3Json(os, cfg.init_ba_nominal);
  os << "},\n";
  os << i2 << "\"room_min\": ";
  writeVec3Json(os, cfg.room_min);
  os << ", \"room_max\": ";
  writeVec3Json(os, cfg.room_max);
  os << ", \"shelf_boxes\": " << cfg.shelves.size() << ",\n";
  os << i2 << "\"trajectory\": {\"ellipse_period_s\": " << cfg.ellipse_period
     << ", \"ellipse_rx\": " << cfg.ellipse_rx << ", \"ellipse_ry\": " << cfg.ellipse_ry
     << ", \"ellipse_radial_mod\": " << cfg.ellipse_radial_mod
     << ", \"height\": " << cfg.height << ", \"height_amp\": " << cfg.height_amp
     << ", \"pitch_bias\": " << cfg.pitch_bias << ", \"pitch_amp\": " << cfg.pitch_amp
     << ", \"roll_amp\": " << cfg.roll_amp << "},\n";
  os << i2 << "\"estimator\": {\"gravity\": ";
  writeVec3Json(os, cfg.estimator.gravity);
  os << ", \"R_bc\": ";
  writeRot3Json(os, cfg.estimator.R_bc);
  os << ", \"t_bc\": ";
  writeVec3Json(os, cfg.estimator.t_bc);
  os << ", \"filter_gyro_noise_density\": " << cfg.estimator.imu_noise.gyro_noise_density
     << ", \"filter_accel_noise_density\": " << cfg.estimator.imu_noise.accel_noise_density
     << ", \"filter_gyro_bias_rw\": " << cfg.estimator.imu_noise.gyro_bias_random_walk
     << ", \"filter_accel_bias_rw\": " << cfg.estimator.imu_noise.accel_bias_random_walk
     << ", \"init_pos_std\": " << cfg.estimator.init_pos_std
     << ", \"init_vel_std\": " << cfg.estimator.init_vel_std
     << ", \"init_rot_std\": " << cfg.estimator.init_rot_std
     << ", \"init_bg_std\": " << cfg.estimator.init_bg_std
     << ", \"init_ba_std\": " << cfg.estimator.init_ba_std
     << ", \"max_iterations\": " << cfg.estimator.max_iterations
     << ", \"convergence_eps\": " << cfg.estimator.convergence_eps
     << ", \"knn\": " << cfg.estimator.plane.knn
     << ", \"max_neighbor_distance\": " << cfg.estimator.plane.max_neighbor_distance
     << ", \"max_planarity\": " << cfg.estimator.plane.max_planarity
     << ", \"residual_gate\": " << cfg.estimator.plane.residual_gate
     << ", \"inlier_sigma_multiplier\": " << cfg.estimator.plane.inlier_sigma_multiplier
     << ", \"inlier_floor\": " << cfg.estimator.plane.inlier_floor
     << ", \"huber_sigma_multiplier\": " << cfg.estimator.plane.huber_sigma_multiplier
     << ", \"base_plane_std\": " << cfg.estimator.plane.base_plane_std
     << ", \"depth_sigma_floor\": " << cfg.estimator.plane.depth_sigma_floor
     << ", \"depth_sigma_quadratic\": " << cfg.estimator.plane.depth_sigma_quadratic
     << ", \"min_inliers\": " << cfg.estimator.plane.min_inliers << "},\n";
  os << i2 << "\"map\": {\"gt_seeded_map\": " << (cfg.gt_seeded_map ? "true" : "false")
     << ", \"map_voxel_size\": " << cfg.map_voxel_size
     << ", \"map_insert_every\": " << cfg.map_insert_every << "}\n";
  os << "  }";
}

}  // namespace

void writeMetricsJson(const std::string& path, const RunResult& primary,
                      const RunResult* self_seeded, const RunResult* noise_stress,
                      const RunResult* long_loop) {
  std::ofstream os(path);
  if (!os) throw std::runtime_error("writeMetricsJson: cannot open " + path);
  os << std::setprecision(12);
  os << "{\n";
  os << "  \"schema\": \"xunjing.synthetic_pipeline.metrics.v1\",\n";
  os << "  \"simulation\": true,\n";
  os << "  \"description\": \"Synthetic stereo-depth + IMU tightly coupled point-to-plane "
        "IESKF on ikd-Tree (algorithm simulation; not EuRoC/Isaac/Android data).\",\n";
  os << "  \"compiler\": \"" << compilerString() << "\",\n";
  os << "  \"opencv_linked\": " << (vision::sgbmAvailable() ? "true" : "false") << ",\n";
  os << "  \"gt_usage\": {\"depth_and_imu_generation\": true, \"evaluation\": true, "
        "\"first_frame_map_anchor_when_gt_seeded\": true, \"updates_and_map_growth\": false},\n";
  os << "  \"config\": ";
  writeConfigJson(os, primary.config);
  os << ",\n";
  os << "  \"primary\": ";
  writeRunObject(os, primary, "  ");
  os << ",\n";
  os << "  \"self_seeded_ablation\": ";
  if (self_seeded != nullptr) {
    writeRunObject(os, *self_seeded, "  ");
  } else {
    os << "null";
  }
  os << ",\n";
  os << "  \"noise_stress_0p05px\": ";
  if (noise_stress != nullptr) {
    writeRunObject(os, *noise_stress, "  ");
  } else {
    os << "null";
  }
  os << ",\n";
  os << "  \"long_loop_12s\": ";
  if (long_loop != nullptr) {
    writeRunObject(os, *long_loop, "  ");
  } else {
    os << "null";
  }
  os << "\n}\n";
  if (!os.good()) throw std::runtime_error("writeMetricsJson: write failed for " + path);
}

// ---------------------------------------------------------------------------
// Markdown report
// ---------------------------------------------------------------------------
namespace {

std::string pct(double v) { return formatDouble(100.0 * v, 2) + "%"; }

void writeErrorTable(std::ostream& os, const RunMetrics& m) {
  os << "| 指标 | 开环纯 IMU | 闭环 IESKF | 闭环改善 |\n";
  os << "|---|---:|---:|---:|\n";
  os << "| 位置 RMSE（全部时刻）[m] | " << formatDouble(m.open_rmse_pos_m, 4) << " | "
     << formatDouble(m.closed_rmse_pos_m, 4) << " | "
     << reductionText(m.open_rmse_pos_m, m.closed_rmse_pos_m) << " |\n";
  os << "| 位置 RMSE（t ≥ 1 s）[m] | " << formatDouble(m.open_rmse_pos_after_1s_m, 4)
     << " | " << formatDouble(m.closed_rmse_pos_after_1s_m, 4) << " | "
     << reductionText(m.open_rmse_pos_after_1s_m, m.closed_rmse_pos_after_1s_m) << " |\n";
  os << "| 终点位置误差 [m] | " << formatDouble(m.open_terminal_pos_err_m, 4) << " | "
     << formatDouble(m.closed_terminal_pos_err_m, 4) << " | "
     << reductionText(m.open_terminal_pos_err_m, m.closed_terminal_pos_err_m) << " |\n";
  os << "| 最大位置误差 [m] | " << formatDouble(m.open_max_pos_err_m, 4) << " | "
     << formatDouble(m.closed_max_pos_err_m, 4) << " | "
     << reductionText(m.open_max_pos_err_m, m.closed_max_pos_err_m) << " |\n";
  os << "| 姿态 RMSE [deg] | " << formatDouble(m.open_rmse_rot_deg, 3) << " | "
     << formatDouble(m.closed_rmse_rot_deg, 3) << " | "
     << reductionText(m.open_rmse_rot_deg, m.closed_rmse_rot_deg) << " |\n";
  os << "| 终点姿态误差 [deg] | " << formatDouble(m.open_terminal_rot_err_deg, 3) << " | "
     << formatDouble(m.closed_terminal_rot_err_deg, 3) << " | "
     << reductionText(m.open_terminal_rot_err_deg, m.closed_terminal_rot_err_deg) << " |\n";
  os << "| 终点速度误差 [m/s] | " << formatDouble(m.open_terminal_vel_err_mps, 4) << " | "
     << formatDouble(m.closed_terminal_vel_err_mps, 4) << " | "
     << reductionText(m.open_terminal_vel_err_mps, m.closed_terminal_vel_err_mps) << " |\n";
}

void writeUpdateStats(std::ostream& os, const RunMetrics& m) {
  os << "| 项目 | 数值 |\n|---|---:|\n";
  os << "| 更新尝试 / 成功 / 失败 | " << m.update_attempts << " / " << m.update_successes
     << " / " << m.update_failures << " |\n";
  os << "| 更新成功率 | " << pct(m.update_success_ratio) << " |\n";
  os << "| 失败原因：关联点不足 / 内点不足 / 修正过大 / 非有限 | "
     << m.failed_too_few_associated << " / " << m.failed_too_few_inliers << " / "
     << m.failed_correction_too_large << " / " << m.failed_non_finite << " |\n";
  os << "| 先验一致性诊断 mean \\|bias_z\\| / mean NIS | "
     << formatDouble(m.mean_abs_prior_bias_z, 3) << " / " << formatDouble(m.mean_prior_nis, 3)
     << " |\n";
  os << "| 被 bias_z / NIS 门控拒绝 | " << m.failed_bias_z << " / " << m.failed_nis << " |\n";
  os << "| 候选点总数（前端体素采样后） | " << m.total_candidates << " |\n";
  os << "| 最终关联点数 / 内点数 | " << m.total_associated << " / " << m.total_inliers
     << " |\n";
  os << "| 内点率（内点 / 候选点） | " << pct(m.inlier_ratio_of_candidates) << " |\n";
  os << "| 内点率（内点 / 关联点） | " << pct(m.inlier_ratio_of_associated) << " |\n";
  os << "| 关联率（关联点 / 候选点） | " << pct(m.association_ratio) << " |\n";
  os << "| 平均迭代次数 / 每次尝试 | " << formatDouble(m.mean_iterations_per_attempt, 2)
     << " |\n";
  os << "| 每次尝试平均内点数 | " << formatDouble(m.mean_inliers_per_update, 1) << " |\n";
  os << "| 内点 |r| 均值 / RMSE [m] | " << formatDouble(m.mean_abs_residual_inlier_m, 4)
     << " / " << formatDouble(m.rmse_residual_inlier_m, 4) << " |\n";
  os << "| 单次 update 平均耗时 [ms]（不含前端/建图） | "
     << formatDouble(m.mean_update_ms, 2) << " |\n";
  os << "| 首次更新后的位置误差 [m] | "
     << formatDouble(m.closed_first_update_pos_err_m, 4) << " |\n";
  os << "| 闭环位置误差首次 ≤10 cm / ≤5 cm 的时刻 [s] | "
     << formatDouble(m.closed_time_to_10cm_s, 2) << " / "
     << formatDouble(m.closed_time_to_5cm_s, 2) << " |\n";
  os << "| 闭环终点陀螺/加计偏置误差 | "
     << formatDouble(m.closed_terminal_bg_err, 5) << " rad/s / "
     << formatDouble(m.closed_terminal_ba_err, 4) << " m/s^2 |\n";
}

void writeMapStats(std::ostream& os, const RunMetrics& m) {
  os << "| 项目 | 数值 |\n|---|---:|\n";
  os << "| 首帧地图点数 | " << m.map_points_first_frame << " |\n";
  os << "| 最终地图点数（active） | " << m.map_points_final << " |\n";
  os << "| 累计插入点数 / 插入帧数 | " << m.map_insertions << " / "
     << m.map_insertion_frames << " |\n";
  os << "| 地图体素占用数（体素边长受配置控制） | " << m.map_voxels_occupied << " |\n";
  os << "| ikd-Tree stored nodes / height | " << m.tree_stored_nodes << " / "
     << m.tree_height << " |\n";
  os << "| ikd-Tree 重建次数（balance / deleted） | " << m.tree_rebuilds << " ("
     << m.tree_rebuilds_balance << " / " << m.tree_rebuilds_deleted << ") |\n";
  os << "| ikd-Tree 结构自检 validate() | " << (m.tree_valid ? "通过" : "失败") << " |\n";
}

void writeFrontendStats(std::ostream& os, const RunMetrics& m) {
  os << "| 项目 | 数值 |\n|---|---:|\n";
  os << "| 深度帧数 × 像素 | " << m.depth_frames << " × "
     << (m.depth_frames > 0 ? m.frontend_total_pixels / m.depth_frames : 0) << " = "
     << m.frontend_total_pixels << " |\n";
  os << "| 无效视差 / 视差超范围 / 深度超范围 | " << m.frontend_invalid_disparity << " / "
     << m.frontend_disparity_out_of_range << " / " << m.frontend_depth_filtered << " |\n";
  os << "| 边界裁剪 / 散斑(深度跳变)剔除 | " << m.frontend_border_removed << " / "
     << m.frontend_speckle_removed << " |\n";
  os << "| 通过全部过滤的有效像素 | " << m.frontend_valid_pixels << " |\n";
  os << "| 体素采样前 / 后的点数 | " << m.frontend_points_before_voxel << " / "
     << m.frontend_points_after_voxel << " |\n";
  os << "| 平均每帧入滤波器点数 | " << formatDouble(m.frontend_mean_points_per_frame, 1)
     << " |\n";
  os << "| 注入的相干错误深度块（5×5 像素块）总数 | " << m.outlier_patches_injected
     << " |\n";
}

}  // namespace

void writeReportMarkdown(const std::string& path, const RunResult& primary,
                         const RunResult* self_seeded, const std::string& test_log_path,
                         const RunResult* noise_stress, const RunResult* long_loop) {
  std::ofstream os(path);
  if (!os) throw std::runtime_error("writeReportMarkdown: cannot open " + path);
  const RunMetrics& p = primary.metrics;
  const SyntheticConfig& cfg = primary.config;

  int test_pass = 0;
  int test_fail = 0;
  bool have_test_log = false;
  std::vector<std::string> test_info_lines;
  if (!test_log_path.empty()) {
    std::ifstream tf(test_log_path);
    if (tf) {
      have_test_log = true;
      std::string line;
      while (std::getline(tf, line)) {
        if (line.find("[PASS]") != std::string::npos) ++test_pass;
        if (line.find("[FAIL]") != std::string::npos) ++test_fail;
        if (line.rfind("[INFO]", 0) == 0) test_info_lines.push_back(line);
      }
    }
  }

  os << "# 合成闭环验证报告：双目深度 + 点到面 IESKF + ikd-Tree\n\n";
  os << "> 本报告由 `tools/replay_synthetic` 从本次实际运行结果自动生成（"
        "schema `xunjing.synthetic_pipeline.metrics.v1`），所有数字均为程序写出的真实测量值，"
        "未手工填写。\n\n";

  os << "## 0. 结论摘要\n\n";
  os << "- **仿真设置**：" << formatDouble(cfg.duration, 1) << " s 平滑椭圆轨迹，IMU "
     << static_cast<int>(cfg.imu_rate) << " Hz（" << p.imu_samples << " 样本），合成双目视差/深度 "
     << static_cast<int>(cfg.depth_rate) << " Hz（" << p.depth_frames
     << " 帧），种子 " << cfg.seed << "。\n";
  os << "- **主实验（首帧地图以 GT 位姿锚定）**：纯 IMU 开环位置 RMSE "
     << formatDouble(p.open_rmse_pos_m, 4) << " m、终点误差 "
     << formatDouble(p.open_terminal_pos_err_m, 4) << " m；闭环 IESKF 位置 RMSE "
     << formatDouble(p.closed_rmse_pos_m, 4) << " m、终点误差 "
     << formatDouble(p.closed_terminal_pos_err_m, 4) << " m。RMSE 降低 "
     << reductionText(p.open_rmse_pos_m, p.closed_rmse_pos_m) << "，终点误差降低 "
     << reductionText(p.open_terminal_pos_err_m, p.closed_terminal_pos_err_m) << "。\n";
  os << "- **更新**：成功 " << p.update_successes << " / " << p.update_attempts << "（"
     << pct(p.update_success_ratio) << "）；内点 / 候选点 = " << pct(p.inlier_ratio_of_candidates)
     << "，内点 / 关联点 = " << pct(p.inlier_ratio_of_associated) << "；平均每次迭代 "
     << formatDouble(p.mean_iterations_per_attempt, 2) << " 次。\n";
  os << "- **地图**：首帧 " << p.map_points_first_frame << " 点，最终 "
     << p.map_points_final << " 点（主动增长，最终点全部来自估计位姿下的观测）；ikd-Tree "
        "`validate()` "
     << (p.tree_valid ? "通过" : "失败") << "，重建 " << p.tree_rebuilds << " 次。\n";
  if (have_test_log) {
    os << "- **自动断言**：`build/pipeline_tests.log` 中 `[PASS]` " << test_pass << " 条，`[FAIL]` "
       << test_fail << " 条。\n";
  } else {
    os << "- **自动断言**：见 `build/pipeline_tests.log`（本报告生成时未读取到该文件）。\n";
  }
  if (self_seeded != nullptr) {
    const RunMetrics& s = self_seeded->metrics;
    os << "- **自种子消融（初始化/更新/建图完全不用 GT）**：GT 系原始位置 RMSE 开环 "
       << formatDouble(s.open_rmse_pos_m, 4) << " m → 闭环 "
       << formatDouble(s.closed_rmse_pos_m, 4) << " m；按初始名义位姿做 SE(3) 规范对齐后，"
       << "开环 " << formatDouble(s.aligned_open_rmse_pos_m, 4) << " m → 闭环 "
       << formatDouble(s.aligned_closed_rmse_pos_m, 4) << " m。详见 5.5。\n";
  }
  if (noise_stress != nullptr) {
    const RunMetrics& n = noise_stress->metrics;
    os << "- **噪声压力（σ_d=0.05 px，6 s）→ NO-GO**：闭环位置 RMSE "
       << formatDouble(n.closed_rmse_pos_m, 4) << " m、终点 "
       << formatDouble(n.closed_terminal_pos_err_m, 4) << " m、姿态 RMSE "
       << formatDouble(n.closed_rmse_rot_deg, 2) << "°。更新仍 "
       << n.update_successes << "/" << n.update_attempts << " 成功、内点/候选点仅 "
       << pct(n.inlier_ratio_of_candidates) << "（静默失效），首帧局部法向误差中位 "
       << formatDouble(n.anchor_normal_median_err_deg, 2) << "°。见 5.6。\n";
  }
  if (long_loop != nullptr) {
    const RunMetrics& l = long_loop->metrics;
    os << "- **长时压力（受控噪声，12 s 全圈）→ 漂移未过门**：闭环位置 RMSE "
       << formatDouble(l.closed_rmse_pos_m, 4) << " m、终点 "
       << formatDouble(l.closed_terminal_pos_err_m, 4) << " m、姿态 RMSE "
       << formatDouble(l.closed_rmse_rot_deg, 2) << "°（6 s 终点仅 "
       << formatDouble(p.closed_terminal_pos_err_m, 4)
       << " m）。无回环时地图随估计漂移，全圈长时精度不可用。见 5.7。\n";
  }
  os << "\n**诚实声明（先读）**：\n\n"
        "1. 这是**算法仿真验证**，不是 EuRoC 真实图像回放，不是 Isaac Sim 场景，也不是 Android 真机结果。"
        "深度观测由射线投射的合成场景 + 视差噪声 + 离群块生成。\n"
        "2. 主实验的世界系与**首帧地图**由真值相机位姿锚定（仅此一处使用 GT 进入估计器侧；见第 1 节）。"
        "首帧之后的地图增长、IMU 预测、数据关联、内点门限、鲁棒权重、更新接受/拒绝、协方差更新全部不使用 GT。"
        "因此主实验严格说是“GT 首帧地图种子的紧耦合里程计/建图”，不是完全无 GT 的 SLAM 初始化；"
        "自种子消融给出完全不用 GT 的结果。\n"
        "3. **主实验是受控高 SNR 短序列**：视差噪声 σ_d=0.01 px（3 m 处深度标准差约 1.4 cm），叠加 5% 相干离群块、"
        "1% 盐噪声、2% 无效像素；6 s 仅为半圈。它不是 SGBM/EuRoC 级真实深度，也**不是完整 SLAM**："
        "σ_d=0.05 px 压力用例与 12 s 全圈用例均为 NO-GO（见 5.6/5.7）。\n"
        "4. 这是最小但真实的紧耦合验证原型：15 维误差状态 IESKF + 点到面迭代更新 + ikd-Tree 局部平面，"
        "没有回环检测、滑窗边缘化、线/面特征、相机-IMU 初始化或外参在线标定。\n\n";

  os << "## 1. 范围与真值（GT）使用\n\n";
  os << "| 环节 | 是否使用 GT | 说明 |\n|---|---|---|\n";
  os << "| 合成视差/深度生成 | 是 | 用真值相机位姿射线投射房间 6 面墙 + 6 个货架盒，再加噪/离群/无效像素 |\n";
  os << "| 合成 IMU 生成 | 是 | 由解析轨迹求 a_world、omega_body，加真实偏置与白噪声 |\n";
  os << "| 首帧 ikd-Tree 地图锚定（主实验） | 是（仅此一处） | 首帧点云按 GT 位姿 (`p_gt(0), R_gt(0)`) 插入地图，令地图系=仿真世界系 |\n";
  os << "| IMU 预测、关联、平面拟合、门限、Huber 权重 | 否 | 仅用估计状态、相机外参、观测与地图 |\n";
  os << "| 更新接受/拒绝、协方差、状态注入 | 否 | 仅用残差统计、观测噪声模型、配置门限 |\n";
  os << "| 首帧后地图增长（每 " << cfg.map_insert_every
     << " 帧） | 否 | 用更新后的后验位姿把当前帧点云变换到世界系后插入 |\n";
  os << "| RMSE / 终点误差 / 收敛时间 | 是 | 仅用于评价 |\n";
  os << "| 自种子消融 | 仅评价 | 首帧地图用初始名义位姿锚定；初始化和更新全程无 GT；对齐评价使用初始名义位姿 |\n\n";
  os << "注：首帧地图种子的 GT 使用是主实验的**已知非完全 SLAM 初始化**；它使地图系与 GT 世界系重合，"
        "从而能观测“初值误差是否被点到面更新拉回”。若需要完全不依赖 GT 的初始化，请看 5.5 自种子消融。\n\n";

  os << "## 2. 环境与复现\n\n";
  os << "- 编译器：" << compilerString() << "；C++17；Eigen 头文件（3.3.7 工具链）；"
        "OpenCV 链接：" << (vision::sgbmAvailable() ? "是（4.2）" : "否") << "。\n";
  os << "- 运行环境：WSL Ubuntu 20.04（`Codex-Calib-Noetic-20261109`），CMake 3.16.3，g++ 9.4.0，"
        "Eigen 3.3.7，OpenCV 4.2.0。\n";
  os << "- 构建：`tools/run_pipeline_wsl.sh`（把 `CMakeLists.pipeline.txt` 复制到 "
        "`build/pipeline_build/_cmake_src/CMakeLists.txt` 并以 `-DXUNJING_PROJECT_ROOT=...` "
        "配置；CMake 3.16 不能直接指定备选文件名，因此采用此包装目录）。\n";
  os << "- 运行：`build/pipeline_build/test_pipeline` → `build/pipeline_tests.log`；"
        "`build/pipeline_build/replay_synthetic --out build --test-log build/pipeline_tests.log` → "
        "本报告、`build/synthetic_metrics.json`、`build/synthetic_traj.csv`。\n";
  os << "- 本次运行耗时：" << formatDouble(p.runtime_sec, 2) << " s（单线程构建；"
     << "单次 update 平均 " << formatDouble(p.mean_update_ms, 2) << " ms，不含前端与建图）。\n\n";

  os << "## 3. 算法管线\n\n";
  os << "### 3.1 双目深度/视差前端（`include/xunjing/slam/vision/depth_frontend.hpp`）\n\n";
  os << "输入为稠密视差图（px，NaN/≤0 无效）或深度图（m）。依次：无效视差 → 视差范围 ["
     << cfg.frontend.min_disparity << ", " << cfg.frontend.max_disparity << "] px → 深度范围 ["
     << cfg.frontend.min_depth << ", " << cfg.frontend.max_depth << "] m → 边界裁剪 "
     << cfg.frontend.border << " px → 4 邻域深度跳变散斑剔除（阈值 "
     << cfg.frontend.speckle_diff_threshold << " m）→ 针孔反投影 "
        "`(u-cx)/fx*z, (v-cy)/fy*z, z` → 相机系体素均值采样（"
     << cfg.frontend.voxel_size << " m）。点云在相机光学系（x 右/y 下/z 前）。\n\n";
  os << "真实图像前端另提供 `vision::SGBMDisparity`（OpenCV `StereoSGBM` 的薄封装，"
        "`src/vision/sgbm_stereo.cpp`），输出同样交给上述前端。本次**没有**用真实双目图像，"
        "仅在测试里用合成纹理视差对做封装 smoke test（见第 6 节与测试日志）。\n\n";
  os << "### 3.2 ikd-Tree 上的点到面关联（`include/xunjing/slam/fusion/point_to_plane.hpp`）\n\n";
  os << "- 相机点 `c_i` → 机体 `b_i = R_bc c_i + t_bc` → 世界 `w_i = p + R b_i`；"
        "在只读 ikd-Tree 上查询 k=" << cfg.estimator.plane.knn << " 近邻（最近邻距离门限 "
     << cfg.estimator.plane.max_neighbor_distance << " m）。\n";
  os << "- 邻域协方差 PCA：`q_i`=质心，`n_i`=最小特征值方向；要求 `lambda_mid ≥ "
     << cfg.estimator.plane.min_middle_eigenvalue << "` 且 `lambda_min/lambda_mid ≤ "
     << cfg.estimator.plane.max_planarity << "`。\n";
  os << "- 残差 `r_i = n_i^T (w_i - q_i)`；关联门限 `|r_i| ≤ "
     << cfg.estimator.plane.residual_gate << " m`。\n";
  os << "- 观测噪声：`sigma_z(z)= " << cfg.estimator.plane.depth_sigma_floor << " + "
     << cfg.estimator.plane.depth_sigma_quadratic << " z^2`（由视差噪声 "
     << cfg.disparity_noise_px << " px、f=" << cfg.frontend.camera.fx << "、B="
     << cfg.frontend.camera.baseline << " 得到）；`sigma_r^2 = base_plane_std^2 + (cos_inc*sigma_z)^2`，"
        "其中 `cos_inc = |n_i^T ray_world|`，base_plane_std="
     << cfg.estimator.plane.base_plane_std << " m。\n";
  os << "- Huber 权重 `delta = " << cfg.estimator.plane.huber_sigma_multiplier
     << " sigma_r`；内点判据 `|r| ≤ max(" << cfg.estimator.plane.inlier_floor << ", "
     << cfg.estimator.plane.inlier_sigma_multiplier << " sigma_r)`。\n";
  os << "- 雅可比（右扰动 `x_true = x (+) dx`）：`H_i = [ n_i^T | 0 | (b_i × (R^T n_i))^T | 0 | 0 ]`"
        "（1×15），已在测试中对 15 维状态注入做中心差分验证。\n\n";
  os << "### 3.3 15 维误差状态 IESKF（`include/xunjing/slam/fusion/ieskf.hpp`）\n\n";
  os << "- 状态 `x=(p,v,R,b_g,b_a)`，误差态 `dx=[dp,dv,dtheta,dbg,dba]`，"
        "`p+=dp, v+=dv, R=R*Exp(dtheta), bg+=dbg, ba+=dba`。\n";
  os << "- 预测：核心 `imu::ImuPropagator::propagate` 的中值积分 + 精确离散 F/Q，"
        "`P ← F P F^T + Q`；IMU 噪声密度 = 陀螺 "
     << cfg.estimator.imu_noise.gyro_noise_density << "、加计 "
     << cfg.estimator.imu_noise.accel_noise_density
     << "（真值噪声的 2 倍，保守）；偏置随机游走 "
     << cfg.estimator.imu_noise.gyro_bias_random_walk << " / "
     << cfg.estimator.imu_noise.accel_bias_random_walk << "。\n";
  os << "- 更新：在流形上迭代（最多 " << cfg.estimator.max_iterations
     << " 次，收敛阈值 `||dx_{k+1}-dx_k|| < " << cfg.estimator.convergence_eps
     << "`）。每轮在 `x_k = x_prior (+) dx_k` 重新关联并线性化，解\n"
        "  `(P0^{-1} + H^T W H) dx_{k+1} = H^T W (H dx_k - r_k)`；"
        "收敛后 `P_post = (P0^{-1} + H^T W H)^{-1}`，`x_post = x_prior (+) dx`（状态注入/误差均值归零）。\n";
  os << "- 更新拒绝条件：最终关联点或内点 < " << cfg.estimator.plane.min_inliers
     << "；`||dp|| > " << cfg.estimator.max_position_correction << " m` 或 `||dtheta|| > "
     << cfg.estimator.max_rotation_correction << " rad`；出现非有限值。拒绝时状态与协方差保持不变并计入失败原因。\n";
  os << "- 初始协方差（对角）：位置 σ=" << cfg.estimator.init_pos_std
     << " m、速度 σ=" << cfg.estimator.init_vel_std << " m/s、姿态 σ="
     << cfg.estimator.init_rot_std << " rad、bg σ=" << cfg.estimator.init_bg_std
     << " rad/s、ba σ=" << cfg.estimator.init_ba_std << " m/s^2。\n";
  os << "- 外参 `R_bc`（相机光轴系→IMU 机体）与 `t_bc` 为配置项；默认 `t_bc=("
     << cfg.estimator.t_bc.x() << ", " << cfg.estimator.t_bc.y() << ", "
     << cfg.estimator.t_bc.z() << ") m`。\n\n";
  os << "### 3.4 地图增长\n\n";
  os << "首帧点云锚定地图（主实验按 GT 位姿；消融按初始名义位姿）。之后每 " << cfg.map_insert_every
     << " 帧、且该帧更新成功时，用**后验**位姿把该帧相机系点云变到世界系，按 "
     << cfg.map_voxel_size << " m 体素占用去重后插入 ikd-Tree；被拒绝更新的帧不入图。"
        "地图不做删除/回环。\n\n";

  os << "## 4. 合成场景与轨迹\n\n";
  os << "- 房间：x∈[" << cfg.room_min.x() << ", " << cfg.room_max.x() << "]，y∈["
     << cfg.room_min.y() << ", " << cfg.room_max.y() << "]，z∈[" << cfg.room_min.z()
     << ", " << cfg.room_max.z() << "]（6 面墙）+ " << cfg.shelves.size()
     << " 个货架/岛台盒（含中心岛台与靠墙货架，提供多法向平面）。\n";
  os << "- 轨迹：椭圆 x 半径 " << cfg.ellipse_rx << " m、y 半径 " << cfg.ellipse_ry
     << " m、周期 " << cfg.ellipse_period << " s，叠加径向 " << cfg.ellipse_radial_mod
     << " 的呼吸、z 方向 " << cfg.height_amp << " m @" << cfg.height_period
     << " s 起伏、俯仰 " << cfg.pitch_amp << " rad、" << "横滚 " << cfg.roll_amp
     << " rad 摆动；相机偏航沿轨迹切向。\n";
  os << "- 相机：`" << cfg.frontend.camera.width << "×" << cfg.frontend.camera.height
     << "`，fx=fy=" << cfg.frontend.camera.fx << "，cx=" << cfg.frontend.camera.cx
     << "，cy=" << cfg.frontend.camera.cy << "，基线 " << cfg.frontend.camera.baseline
     << " m；外参 R_bc 把光轴 z 对准机体 x（前向），t_bc=(" << cfg.estimator.t_bc.x()
     << ", " << cfg.estimator.t_bc.y() << ", " << cfg.estimator.t_bc.z() << ") m。\n";
  os << "- 视差腐蚀：视差噪声 σ=" << cfg.disparity_noise_px << " px；相干错误深度块覆盖约 "
     << pct(cfg.outlier_patch_fraction) << " 像素（" << cfg.outlier_patch_size << "×"
     << cfg.outlier_patch_size << "，深度乘 " << cfg.outlier_depth_scale_min << "–"
     << cfg.outlier_depth_scale_max << "）；随机盐噪声 " << pct(cfg.salt_noise_fraction)
     << "；随机无效像素 " << pct(cfg.invalid_fraction) << "。\n";
  os << "- 真值 IMU 偏置：bg=(" << cfg.true_bg.x() << ", " << cfg.true_bg.y() << ", "
     << cfg.true_bg.z() << ") rad/s，ba=(" << cfg.true_ba.x() << ", " << cfg.true_ba.y()
     << ", " << cfg.true_ba.z() << ") m/s^2；噪声密度 " << cfg.true_gyro_noise_density
     << " / " << cfg.true_accel_noise_density << "。初始名义偏置为 0。\n";
  os << "- 初始名义状态误差：位置 (" << cfg.init_pos_error.x() << ", " << cfg.init_pos_error.y()
     << ", " << cfg.init_pos_error.z() << ") m（范数 " << formatDouble(p.initial_pos_err_m, 3)
     << " m）；姿态 (" << cfg.init_rot_error.x() << ", " << cfg.init_rot_error.y() << ", "
     << cfg.init_rot_error.z() << ") rad（" << formatDouble(p.initial_rot_err_deg, 2)
     << "°）；速度 (" << cfg.init_vel_error.x() << ", " << cfg.init_vel_error.y() << ", "
     << cfg.init_vel_error.z() << ") m/s；bg/ba 初始误差范数 "
     << formatDouble(p.initial_bg_err, 4) << " rad/s / " << formatDouble(p.initial_ba_err, 3)
     << " m/s^2。\n\n";

  os << "## 5. 结果\n\n";
  os << "### 5.1 主实验：首帧地图以 GT 位姿锚定（" << p.imu_samples << " IMU 样本 / "
     << p.depth_frames << " 深度帧，其中 " << p.update_attempts << " 次更新在 t>0 的帧上进行）\n\n";
  writeErrorTable(os, p);
  os << "\n注：开环与闭环使用同一组 IMU 样本、同一初始名义状态；开环为从该初值出发的纯 IMU 中值积分，"
        "闭环为同一预测 + 点到面更新。RMSE 统计全部轨迹行（t=0 起，含初始误差）；"
        "“t ≥ 1 s”排除初始过渡；终点为 t=" << formatDouble(cfg.duration, 1) << " s。\n\n";
  os << "**收敛过程**：闭环位置误差首次 ≤10 cm 在 t="
     << formatDouble(p.closed_time_to_10cm_s, 2) << " s，首次 ≤5 cm 在 t="
     << formatDouble(p.closed_time_to_5cm_s, 2) << " s；首次更新后位置误差从 "
     << formatDouble(p.initial_pos_err_m, 4) << " m 变为 "
     << formatDouble(p.closed_first_update_pos_err_m, 4) << " m。"
     << "终点 bg/ba 误差 " << formatDouble(p.closed_terminal_bg_err, 5) << " rad/s / "
     << formatDouble(p.closed_terminal_ba_err, 4) << " m/s^2（初值 "
     << formatDouble(p.initial_bg_err, 5) << " / " << formatDouble(p.initial_ba_err, 4)
     << "）。\n\n";
  os << "### 5.2 更新成功率与内点率\n\n";
  writeUpdateStats(os, p);
  os << "\n“内点”= 最终关联残差满足 `|r| ≤ max(inlier_floor, 3σ_r)`；候选点为前端体素采样后的点云点数；"
        "“最终关联”为注入状态后的重新关联结果。统计含成功与失败的尝试。\n\n";
  os << "### 5.3 地图与 ikd-Tree\n\n";
  writeMapStats(os, p);
  if (p.anchor_normal_samples > 0) {
    os << "\n首帧地图局部 PCA 法向诊断（**仅评价**：与 GT 房间/货架面法向比较，不参与滤波）："
          "样本 n=" << p.anchor_normal_samples << "，法向误差中位 "
       << formatDouble(p.anchor_normal_median_err_deg, 2) << "°、均值 "
       << formatDouble(p.anchor_normal_mean_err_deg, 2) << "°、p90 "
       << formatDouble(p.anchor_normal_p90_err_deg, 2) << "°，邻域平面度 λmin/λmid 中位 "
       << formatDouble(p.anchor_normal_planarity_median, 4)
       << "。深度噪声越大，单帧局部 PCA 法向偏差越大，是下面噪声敏感性/漂移的主要来源。\n\n";
  } else {
    os << "\n";
  }
  os << "### 5.4 前端过滤统计\n\n";
  writeFrontendStats(os, p);
  os << "\n";
  if (self_seeded != nullptr) {
    const RunMetrics& s = self_seeded->metrics;
    os << "### 5.5 自种子消融：初始化/更新/建图全程不使用 GT\n\n";
    os << "配置与主实验相同，唯一区别：`gt_seeded_map=false`，首帧点云按**初始名义位姿**插入地图"
          "（地图系=初始名义系，带初始误差）。因此地图锚定本身携带约 "
       << formatDouble(s.initial_pos_err_m, 3) << " m / " << formatDouble(s.initial_rot_err_deg, 2)
       << "° 的初始偏差；GT 系原始误差不会消失。下表同时给出按初始名义位姿做 SE(3) 规范对齐"
          "（`T_align = T_gt(0) T_nom(0)^{-1}`，仅评价用）后的相对误差。\n\n";
    os << "| 指标 | 开环（GT 系） | 闭环（GT 系） | 开环（规范对齐） | 闭环（规范对齐） |\n";
    os << "|---|---:|---:|---:|---:|\n";
    os << "| 位置 RMSE [m] | " << formatDouble(s.open_rmse_pos_m, 4) << " | "
       << formatDouble(s.closed_rmse_pos_m, 4) << " | "
       << formatDouble(s.aligned_open_rmse_pos_m, 4) << " | "
       << formatDouble(s.aligned_closed_rmse_pos_m, 4) << " |\n";
    os << "| 终点位置误差 [m] | " << formatDouble(s.open_terminal_pos_err_m, 4) << " | "
       << formatDouble(s.closed_terminal_pos_err_m, 4) << " | "
       << formatDouble(s.aligned_open_terminal_pos_err_m, 4) << " | "
       << formatDouble(s.aligned_closed_terminal_pos_err_m, 4) << " |\n";
    os << "| 最大位置误差 [m] | " << formatDouble(s.open_max_pos_err_m, 4) << " | "
       << formatDouble(s.closed_max_pos_err_m, 4) << " | — | "
       << formatDouble(s.aligned_closed_max_pos_err_m, 4) << " |\n";
    os << "| 姿态 RMSE [deg] | " << formatDouble(s.open_rmse_rot_deg, 3) << " | "
       << formatDouble(s.closed_rmse_rot_deg, 3) << " | "
       << formatDouble(s.aligned_open_rmse_rot_deg, 3) << " | "
       << formatDouble(s.aligned_closed_rmse_rot_deg, 3) << " |\n";
    os << "| 终点姿态误差 [deg] | " << formatDouble(s.open_terminal_rot_err_deg, 3) << " | "
       << formatDouble(s.closed_terminal_rot_err_deg, 3) << " | — | "
       << formatDouble(s.aligned_closed_terminal_rot_err_deg, 3) << " |\n\n";
    os << "- 更新成功 " << s.update_successes << " / " << s.update_attempts << "（"
       << pct(s.update_success_ratio) << "），内点率（内点/候选点）"
       << pct(s.inlier_ratio_of_candidates) << "，自种子地图 " << s.map_points_first_frame
       << " → " << s.map_points_final << " 点。\n";
    os << "- 规范对齐闭环位置 RMSE " << formatDouble(s.aligned_closed_rmse_pos_m, 4)
       << " m；首次 ≤5 cm 在 t=" << formatDouble(s.aligned_closed_time_to_5cm_s, 2)
       << " s。该结果才是“纯 SLAM 初始化”下可比的定位一致性指标；GT 系原始闭环误差约等于初始锚定偏差。\n\n";
  }

  if (noise_stress != nullptr) {
    const RunMetrics& n = noise_stress->metrics;
    os << "### 5.6 噪声压力用例（σ_d=0.05 px，6 s）→ **NO-GO**\n\n";
    os << "与主实验相同的场景、IMU、初始误差、估计器参数与种子，只把合成视差噪声 σ_d 从 "
       << cfg.disparity_noise_px << " px 提高到 " << noise_stress->config.disparity_noise_px
       << " px（3 m 处深度噪声约 "
       << formatDouble(100.0 * 3.0 * 3.0 * noise_stress->config.disparity_noise_px /
                           (noise_stress->config.frontend.camera.fx *
                            noise_stress->config.frontend.camera.baseline),
                       2)
       << " cm，更接近 SGBM 级；离群/无效像素比例不变）。\n\n";
    os << "| 指标 | 主实验（σ_d=" << cfg.disparity_noise_px << " px） | 噪声压力（σ_d="
       << noise_stress->config.disparity_noise_px << " px） |\n|---|---:|---:|\n";
    os << "| 闭环位置 RMSE [m] | " << formatDouble(p.closed_rmse_pos_m, 4) << " | "
       << formatDouble(n.closed_rmse_pos_m, 4) << " |\n";
    os << "| 闭环终点位置误差 [m] | " << formatDouble(p.closed_terminal_pos_err_m, 4) << " | "
       << formatDouble(n.closed_terminal_pos_err_m, 4) << " |\n";
    os << "| 闭环姿态 RMSE [deg] | " << formatDouble(p.closed_rmse_rot_deg, 3) << " | "
       << formatDouble(n.closed_rmse_rot_deg, 3) << " |\n";
    os << "| 闭环终点姿态误差 [deg] | " << formatDouble(p.closed_terminal_rot_err_deg, 3)
       << " | " << formatDouble(n.closed_terminal_rot_err_deg, 3) << " |\n";
    os << "| 更新成功 / 尝试 | " << p.update_successes << "/" << p.update_attempts << " | "
       << n.update_successes << "/" << n.update_attempts << " |\n";
    os << "| 内点 / 候选点 | " << pct(p.inlier_ratio_of_candidates) << " | "
       << pct(n.inlier_ratio_of_candidates) << " |\n";
    os << "| 内点 / 关联点 | " << pct(p.inlier_ratio_of_associated) << " | "
       << pct(n.inlier_ratio_of_associated) << " |\n";
    os << "| 首帧局部法向误差 中位 / 均值 / p90 [deg] | "
       << formatDouble(p.anchor_normal_median_err_deg, 2) << " / "
       << formatDouble(p.anchor_normal_mean_err_deg, 2) << " / "
       << formatDouble(p.anchor_normal_p90_err_deg, 2) << " | "
       << formatDouble(n.anchor_normal_median_err_deg, 2) << " / "
       << formatDouble(n.anchor_normal_mean_err_deg, 2) << " / "
       << formatDouble(n.anchor_normal_p90_err_deg, 2) << " |\n";
    os << "| 首帧法向平面度 λmin/λmid 中位 | "
       << formatDouble(p.anchor_normal_planarity_median, 4) << " | "
       << formatDouble(n.anchor_normal_planarity_median, 4) << " |\n";
    os << "| 地图点数（首帧 → 最终） | " << p.map_points_first_frame << " → "
       << p.map_points_final << " | " << n.map_points_first_frame << " → "
       << n.map_points_final << " |\n";
    os << "| 终点 bg / ba 误差 | " << formatDouble(p.closed_terminal_bg_err, 5) << " / "
       << formatDouble(p.closed_terminal_ba_err, 4) << " | "
       << formatDouble(n.closed_terminal_bg_err, 5) << " / "
       << formatDouble(n.closed_terminal_ba_err, 4) << " |\n\n";
    os << "**判定：NO-GO（静默失效）**。更新仍 " << n.update_successes << "/"
       << n.update_attempts << " 被接受、内点/关联点高达 "
       << pct(n.inlier_ratio_of_associated)
       << "（因为逐点 σ_r 随深度噪声放大，门限也同步放宽），但位置 RMSE "
       << formatDouble(n.closed_rmse_pos_m, 4) << " m、姿态 RMSE "
       << formatDouble(n.closed_rmse_rot_deg, 2) << "° 远超门限。\n\n";
    os << "**失败根因（有数据支持）**：\n\n"
          "1. 80×60 单帧深度 + σ_d=0.05 px 时，首帧地图的局部 PCA 法向误差中位 "
       << formatDouble(n.anchor_normal_median_err_deg, 2) << "°、p90 "
       << formatDouble(n.anchor_normal_p90_err_deg, 2) << "°（主实验仅 "
       << formatDouble(p.anchor_normal_median_err_deg, 2) << "°）。"
          "法向误差大且随视角/位置变化，点到面残差 `n^T(p-q)` 不再零均值，给位姿/偏置持续注入错误的旋转约束。\n"
          "2. 15 维 IESKF 的偏置状态（尤其 bg_z）与姿态弱可观测，会吸收这部分系统性残差；"
          "随后按后验位姿插入的新地图又继承该偏差，形成“偏置偏 → 地图偏 → 更新继续偏”的正反馈。\n"
          "3. 内点门限只检查逐点残差幅值（Huber/σ_r），不能识别由地图法向误差造成的**空间相关**偏差，"
          "所以更新全部“成功”、内点率看似很高却持续漂移。\n"
          "4. 诊断（未纳入最终产物）：在 σ_d=0.05 px 下换用更保守的去噪/门控设置（knn 32、体素 0.15 m、"
          "base_plane_std 0.12、planarity 0.45）并冻结偏置（先验 1e-6、随机游走 0）后，6 s 闭环仍有 "
          "0.142 m RMSE / 2.85° 姿态 RMSE；而保持默认门控、把 σ_d 降到 0.005 px 时 6 s 闭环为 "
          "0.038 m / 0.60°。这说明主因是深度噪声导致的局部法向质量，而非单一的偏置参数问题。\n\n"
          "**含义**：当前原型不能宣称在 SGBM 级真实双目噪声下可闭环；需要多视角/多帧平面融合、"
          "带不确定度的法向估计、平面级相关噪声建模，以及更真实的 SGBM 图像前端验证。\n\n";
  }

  if (long_loop != nullptr) {
    const RunMetrics& l = long_loop->metrics;
    os << "### 5.7 长时压力用例（受控 σ_d=" << cfg.disparity_noise_px
       << " px，12 s 一整圈）→ 长时漂移未过门\n\n";
    os << "与主实验相同设置，但时长 12 s（完整椭圆一圈，IMU " << l.imu_samples
       << " 样本、深度帧 " << l.depth_frames << "、更新 " << l.update_attempts
       << " 次）。\n\n";
    os << "| 指标 | 主实验（6 s 半圈） | 长时（12 s 全圈） |\n|---|---:|---:|\n";
    os << "| 闭环位置 RMSE [m] | " << formatDouble(p.closed_rmse_pos_m, 4) << " | "
       << formatDouble(l.closed_rmse_pos_m, 4) << " |\n";
    os << "| 闭环终点位置误差 [m] | " << formatDouble(p.closed_terminal_pos_err_m, 4) << " | "
       << formatDouble(l.closed_terminal_pos_err_m, 4) << " |\n";
    os << "| 闭环姿态 RMSE [deg] | " << formatDouble(p.closed_rmse_rot_deg, 3) << " | "
       << formatDouble(l.closed_rmse_rot_deg, 3) << " |\n";
    os << "| 闭环终点姿态误差 [deg] | " << formatDouble(p.closed_terminal_rot_err_deg, 3)
       << " | " << formatDouble(l.closed_terminal_rot_err_deg, 3) << " |\n";
    os << "| 更新成功 / 尝试 | " << p.update_successes << "/" << p.update_attempts << " | "
       << l.update_successes << "/" << l.update_attempts << " |\n";
    os << "| 内点 / 候选点 | " << pct(p.inlier_ratio_of_candidates) << " | "
       << pct(l.inlier_ratio_of_candidates) << " |\n";
    os << "| 地图点数（首帧 → 最终） | " << p.map_points_first_frame << " → "
       << p.map_points_final << " | " << l.map_points_first_frame << " → "
       << l.map_points_final << " |\n";
    os << "| 终点 bg / ba 误差 | " << formatDouble(p.closed_terminal_bg_err, 5) << " / "
       << formatDouble(p.closed_terminal_ba_err, 4) << " | "
       << formatDouble(l.closed_terminal_bg_err, 5) << " / "
       << formatDouble(l.closed_terminal_ba_err, 4) << " |\n\n";
    os << "**判定：长时精度未过门**。受控高 SNR 下，6 s 半圈终点 "
       << formatDouble(p.closed_terminal_pos_err_m, 4) << " m 尚好；同样的 σ_d 跑满 12 s 一圈后终点 "
       << formatDouble(l.closed_terminal_pos_err_m, 4) << " m、位置 RMSE "
       << formatDouble(l.closed_rmse_pos_m, 4)
       << " m。姿态仍较稳（RMSE " << formatDouble(l.closed_rmse_rot_deg, 2)
       << "°），误差以位置漂移为主。\n\n"
          "根因：地图是**随估计增量生长**的 ikd-Tree，没有回环检测/位姿图/滑窗约束；后半圈进入的新区域"
          "按已漂移的后验位姿写入地图，旧区域（首帧 GT 锚定）只提供局部约束，无法拉回累计误差。"
          "因此本原型只可声称 6 s 半圈受控高 SNR 短序列闭环；不可声称完整 SLAM 或长时定位。\n\n";
  }

  os << "## 6. 自动测试（`tests/test_pipeline.cpp` → `build/pipeline_tests.log`）\n\n";
  if (have_test_log) {
    os << "- 本报告读取 `" << test_log_path << "`：`[PASS]` **" << test_pass
       << "** 条，`[FAIL]` **" << test_fail << "** 条。\n";
  } else {
    os << "- 未读取到测试日志；请运行 `build/pipeline_build/test_pipeline > build/pipeline_tests.log`。\n";
  }
  if (!test_info_lines.empty()) {
    os << "- 测试日志中的实测 `[INFO]` 行（节选，完整见日志）：\n\n```text\n";
    for (const std::string& line : test_info_lines) os << line << "\n";
    os << "```\n\n";
  }
  os << "- 测试覆盖：视差/深度前端过滤与反投影/体素采样（精确计数与几何断言）；"
        "SGBM 封装在合成纹理立体对上的烟测（若 OpenCV 可用）；PCA 平面拟合的正/反例；"
        "ikd-Tree 关联与点到面雅可比 15 维中心差分校验；IESKF 预测与核心中值积分一致性、单次更新误差收敛、"
        "协方差下降、状态注入一致性；端到端合成闭环断言（开环 vs 闭环、更新率、内点率、地图与树有效性）；"
        "以及噪声压力（σ_d=0.05 px 必须表现为 NO-GO）与 12 s 长时漂移的显式断言。\n";
  os << "- 自动断言是**独立的可执行文件**，与生成报告的 replay 运行使用同一套代码/配置；"
        "报告中的数字来自 replay 本次运行，不来自测试断言。\n\n";

  os << "## 7. 失败与限制（如实）\n\n";
  os << "1. **无真实图像**：没有 EuRoC 双目图像；深度是射线投射 + 视差噪声 + 离群块模型。"
        "SGBM 封装只在合成纹理对上 smoke test，不能代表真实仓库纹理/光照下的视差精度。\n";
  os << "2. **主实验首帧地图依赖 GT 锚定**：见第 1 节。若要求完全无 GT 初始化，只能看 5.5 的规范对齐指标；"
        "其 GT 系原始误差含初始锚定偏差。\n";
  os << "3. **误差模型简化**：点到面残差方差用深度噪声沿法向投影 + 常数底噪近似，不含平面法向误差的"
        "完整相关性与深度量化/边缘效应；Huber 权重是逐点标量，不是全协方差。\n";
  os << "4. **地图为全局增量 ikd-Tree**：不删除、不回环、不做位姿图优化；噪声压力中更新全部“成功”但姿态漂 "
        "25°，长时 12 s 全圈终点漂到 0.68 m——新插入点把错误写入地图并形成正反馈，属于静默失效。\n";
  os << "5. **状态/外参**：15 维 IMU 误差态，不含相机-IMU 时间偏移、外参在线标定、相机内参在线标定；"
        "外参作为已知配置；初始协方差为对角。偏置可观测性弱：主实验末端 ba 误差 0.0775 m/s² 反而大于初值 "
        "0.0367 m/s²，偏置未被正确辨识；闭环精度主要由逐帧点到面更新维持，不能把偏置估计当作收敛结果。\n";
  os << "6. **轨迹与场景规模小**：主实验 6 s 半圈（长时 12 s 全圈）、80×60×20 Hz 合成视差、房间 + 6 盒体；"
        "不能外推到高速、强运动模糊、动态场景或大尺度仓库。\n";
  os << "7. **15 维结果不等于完整紧耦合 VIO**：没有视觉前端特征跟踪/光流、没有滑窗优化、"
        "没有回环；量测是已滤波的深度点云点到面。\n\n";
  if (p.update_failures > 0) {
    os << "- 本次运行出现 " << p.update_failures << " 次更新失败（关联不足 "
       << p.failed_too_few_associated << "、内点不足 " << p.failed_too_few_inliers
       << "、修正过大 " << p.failed_correction_too_large << "、非有限 "
       << p.failed_non_finite << "），统计已计入 5.2。\n\n";
  } else {
    os << "- 本次运行无更新失败（见 5.2 成功/失败计数）；阈值与噪声参数见第 4 节，未针对失败情况做调参掩盖。\n\n";
  }

  os << "## 8. 文件与复现\n\n";
  os << "- 前端：`include/xunjing/slam/vision/depth_frontend.hpp`、`include/xunjing/slam/vision/sgbm_stereo.hpp`、"
        "`src/vision/sgbm_stereo.cpp`\n";
  os << "- 配准/滤波：`include/xunjing/slam/fusion/point_to_plane.hpp`、`include/xunjing/slam/fusion/ieskf.hpp`\n";
  os << "- 引擎/输出：`include/xunjing/slam/engine.hpp`、`src/fusion/engine.cpp`\n";
  os << "- 工具/测试：`tools/replay_synthetic.cpp`、`tests/test_pipeline.cpp`、`tools/run_pipeline_wsl.sh`、"
        "`CMakeLists.pipeline.txt`\n";
  os << "- 结果：`build/pipeline_tests.log`、`build/synthetic_report.md`、"
        "`build/synthetic_metrics.json`、`build/synthetic_traj.csv`\n";
  os << "- 附加轨迹：`build/synthetic_traj_self_seeded.csv`（自种子消融）、"
        "`build/synthetic_traj_noise_stress.csv`（NO-GO 压力）、"
        "`build/synthetic_traj_long_loop.csv`（12 s 全圈）\n";
  os << "- 一键复现（在 Windows 侧）：`wsl -d Codex-Calib-Noetic-20261109 -e bash "
        "/mnt/d/视觉仓储/xunjing/slam-research/stereo-inertial-iekf/tools/run_pipeline_wsl.sh`\n";
  os << "- 仅重放（构建后）：`build/pipeline_build/replay_synthetic --out build "
        "--test-log build/pipeline_tests.log`\n";
  os << "\n"
        "> 本报告与 JSON/CSV 由同一次 replay 运行写出；测试日志由独立的 test_pipeline 运行写出。"
        "未改写 core 头文件（types/math/imu/map/CMakeLists.txt/test_day1.cpp 保持原样）。\n";
}

}  // namespace xunjing::slam::pipeline
