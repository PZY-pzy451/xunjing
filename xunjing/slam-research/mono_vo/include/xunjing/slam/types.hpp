#pragma once
//
// Xunjing stereo-inertial research core -- shared scalar / vector / IMU types.
//
// This header deliberately contains only POD-like value types and Eigen
// aliases.  The math, IMU and map headers build on it so that the estimator
// can include one stable definition of the 15-dimensional IMU error state.
//
// Conventions used by the whole core (also documented in imu/imu_propagation.hpp):
//   * World frame is an arbitrary fixed inertial frame; gravity is expressed
//     in this frame.  Body frame is the IMU frame.
//   * IMU measurement model:
//         omega_m = omega_true + b_g + n_g
//         a_m     = R^T (a_world - g_world) + b_a + n_a
//     i.e. a_m is specific force in the body frame, NOT linear acceleration.
//     At rest with world +Z up, g_world = (0, 0, -g) and a_m = (0, 0, +g).
//   * Nominal state: (p, v, R, b_g, b_a), R maps body vectors to world.
//   * Error state order (15): [dp(3), dv(3), dtheta(3), dbg(3), dba(3)].
//     The error is the perturbation of the TRUE state relative to the NOMINAL
//     state (the IKFoM / FAST-LIO "x_true = x_nom (+) dx" convention):
//         p_true = p_nom + dp
//         v_true = v_nom + dv
//         R_true = R_nom * Exp(dtheta)
//         bg_true = bg_nom + dbg
//         ba_true = ba_nom + dba
//     With this convention a Kalman update uses
//         dx_hat = K * innovation,
//         x_nom <- x_nom (+) dx_hat.
//

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace xunjing::slam {

using Scalar = double;

// ---------------------------------------------------------------------------
// Dimensions
// ---------------------------------------------------------------------------
inline constexpr int kImuStateDim = 15;
inline constexpr int kImuNoiseDim = 12;  // [n_g(3), n_a(3), n_bg(3), n_ba(3)]

inline constexpr int kIdxP = 0;
inline constexpr int kIdxV = 3;
inline constexpr int kIdxTheta = 6;
inline constexpr int kIdxBg = 9;
inline constexpr int kIdxBa = 12;

// ---------------------------------------------------------------------------
// Eigen aliases
// ---------------------------------------------------------------------------
using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
using Vec12 = Eigen::Matrix<Scalar, 12, 1>;
using Vec15 = Eigen::Matrix<Scalar, 15, 1>;
using Mat3 = Eigen::Matrix<Scalar, 3, 3>;
using Mat12 = Eigen::Matrix<Scalar, 12, 12>;
using Mat15 = Eigen::Matrix<Scalar, 15, 15>;

// Eigen quaternion layout is (w, x, y, z); it is only a convenience alias,
// rotations inside the core are represented by 3x3 matrices.
using Quat = Eigen::Quaternion<Scalar>;

// Covariance of the 15-dimensional IMU error state.
using ImuCovariance = Mat15;

// ---------------------------------------------------------------------------
// Gravity conventions
// ---------------------------------------------------------------------------
inline constexpr Scalar kStandardGravity = 9.80665;  // m/s^2, magnitude

enum class GravityConvention {
  // World +Z points up.  g_world = (0, 0, -g).  A resting IMU reads +g on +Z.
  kZUp,
  // World +Z points down.  g_world = (0, 0, +g).  A resting IMU reads -g on +Z.
  kZDown,
};

// Returns the gravity vector in the world frame for the requested convention.
inline Vec3 gravityVector(GravityConvention convention,
                          Scalar magnitude = kStandardGravity) {
  return convention == GravityConvention::kZUp ? Vec3(0.0, 0.0, -magnitude)
                                               : Vec3(0.0, 0.0, magnitude);
}

// ---------------------------------------------------------------------------
// IMU measurements / biases / nominal state
// ---------------------------------------------------------------------------
struct ImuSample {
  // Monotonic timestamp in seconds.  dt = t1 - t0 must be >= 0.
  Scalar timestamp = 0.0;
  // Specific force [m/s^2] in the body frame (includes gravity reaction).
  Vec3 accel = Vec3::Zero();
  // Angular velocity [rad/s] in the body frame.
  Vec3 gyro = Vec3::Zero();
};

struct ImuBias {
  // Additive gyro bias [rad/s] and accelerometer bias [m/s^2].
  Vec3 gyro = Vec3::Zero();
  Vec3 accel = Vec3::Zero();
};

// Nominal IMU state.  R maps body-frame vectors into the world frame.
struct ImuState {
  Vec3 p = Vec3::Zero();       // position in world [m]
  Vec3 v = Vec3::Zero();       // velocity in world [m/s]
  Mat3 R = Mat3::Identity();   // body -> world rotation
  Vec3 bg = Vec3::Zero();      // gyro bias [rad/s]
  Vec3 ba = Vec3::Zero();      // accelerometer bias [m/s^2]
};

// 15-dimensional error-state perturbation of the nominal state, using
// x_true = x_nom (+) dx (see file header for the exact retraction).
struct ImuError {
  Vec3 dp = Vec3::Zero();
  Vec3 dv = Vec3::Zero();
  Vec3 dtheta = Vec3::Zero();
  Vec3 dbg = Vec3::Zero();
  Vec3 dba = Vec3::Zero();

  // Packed ordering: [dp, dv, dtheta, dbg, dba].
  Vec15 toVector() const {
    Vec15 out;
    out.segment<3>(kIdxP) = dp;
    out.segment<3>(kIdxV) = dv;
    out.segment<3>(kIdxTheta) = dtheta;
    out.segment<3>(kIdxBg) = dbg;
    out.segment<3>(kIdxBa) = dba;
    return out;
  }

  static ImuError fromVector(const Vec15& x) {
    ImuError out;
    out.dp = x.segment<3>(kIdxP);
    out.dv = x.segment<3>(kIdxV);
    out.dtheta = x.segment<3>(kIdxTheta);
    out.dbg = x.segment<3>(kIdxBg);
    out.dba = x.segment<3>(kIdxBa);
    return out;
  }
};

// Continuous-time IMU noise densities (all non-negative).
//
// For a sampling interval dt:
//   * per-sample gyro / accel white-noise std = density / sqrt(dt)
//   * per-step gyro / accel bias random-walk std = bias_random_walk * sqrt(dt)
//
// The midpoint propagator averages the two endpoint samples of a step, so its
// discrete process noise uses half of the usual integrated white-noise
// variance for the gyro and accelerometer channels; see
// imu/imu_propagation.hpp for the exact Q_d formula and its derivation.
//
// Units: gyro noise (rad/s)/sqrt(Hz), accel noise (m/s^2)/sqrt(Hz),
//        gyro bias random walk (rad/s)/sqrt(s), accel bias random walk
//        (m/s^2)/sqrt(s).
struct ImuNoiseParams {
  Scalar gyro_noise_density = 0.0;
  Scalar accel_noise_density = 0.0;
  Scalar gyro_bias_random_walk = 0.0;
  Scalar accel_bias_random_walk = 0.0;

  bool isZero() const {
    return gyro_noise_density == 0.0 && accel_noise_density == 0.0 &&
           gyro_bias_random_walk == 0.0 && accel_bias_random_walk == 0.0;
  }

  bool allFiniteAndNonNegative() const {
    const auto ok = [](Scalar s) { return std::isfinite(s) && s >= 0.0; };
    return ok(gyro_noise_density) && ok(accel_noise_density) &&
           ok(gyro_bias_random_walk) && ok(accel_bias_random_walk);
  }
};

}  // namespace xunjing::slam
