#pragma once
//
// IMU midpoint integration and 15-dimensional error-state covariance
// propagation for the Xunjing stereo-inertial core.
//
// Measurement model
// -----------------
//   omega_m = omega_true + b_g + n_g
//   a_m     = R^T (a_world - g_world) + b_a + n_a
//
//   * R maps body-frame vectors to the world frame.
//   * a_m is specific force measured in the body frame (so a resting IMU with
//     world +Z up reads a_m = (0, 0, +g) while g_world = (0, 0, -g)).
//   * b_g, b_a are additive biases in the IMU frame; they are part of the
//     nominal state and are corrected by subtraction.
//   * g_world is a fixed configuration vector of the propagator.  Any world
//     gravity convention is supported by passing the matching vector (see
//     gravityVector(GravityConvention, magnitude) in types.hpp).
//
// Nominal state propagation (midpoint / trapezoidal, second order)
// ----------------------------------------------------------------
// Given samples s0, s1 at t0 < t1, dt = t1 - t0, and current nominal state
// x = (p, v, R, b_g, b_a):
//
//   omega_bar = 0.5 * (s0.gyro + s1.gyro) - b_g
//   a_bar     = 0.5 * (s0.accel + s1.accel) - b_a
//   phi       = omega_bar * dt                      [body-frame rotation vector]
//   R_mid     = R * Exp(0.5 * phi)
//   R_new     = R * Exp(phi)
//   a_world   = R_mid * a_bar + g_world
//   v_new     = v + a_world * dt
//   p_new     = p + v * dt + 0.5 * a_world * dt^2
//   b_g_new   = b_g,  b_a_new = b_a                 [bias random walk is process noise]
//
// This is the classic IMU midpoint scheme: both endpoint measurements are
// averaged, the half-step rotation rotates the specific force into the world
// frame, and the resulting acceleration is applied with the trapezoidal
// velocity/position update.  It is exact for constant body rate / constant
// body specific force rotation (R) and for constant world acceleration
// (v, p), and second-order accurate otherwise.
//
// Error state and retraction
// --------------------------
//   dx = [dp, dv, dtheta, dbg, dba] in R^15  (order fixed by types.hpp)
//   x_true = x_nom (+) dx:
//       p_true = p_nom + dp,  v_true = v_nom + dv,
//       R_true = R_nom * Exp(dtheta),
//       bg_true = bg_nom + dbg,  ba_true = ba_nom + dba.
//
// The TRUE state is the physical state; the NOMINAL state is what the filter
// maintains.  This is the FAST-LIO / IKFoM right-perturbation convention.
// applyErrorState() / errorState() implement (+) and (-), and a Kalman update
// is applied with x_nom <- applyErrorState(x_nom, dx_hat).
//
// Discrete error-state transition F (exact linearization of the midpoint map)
// --------------------------------------------------------------------------
// With  R = R_nom,  a_bar = 0.5*(a0+a1) - ba,  phi = omega_bar*dt,
//       H = Exp(phi/2),  R_mid = R * H,  A = hat(a_bar),
//       A_mid = hat(H * a_bar),  Jr = rightJacobian(phi/2):
//
//   A_v_theta = -R * A_mid * dt
//   A_v_bg    = +R_mid * A * Jr * (dt^2 / 2)
//   A_v_ba    = -R_mid * dt
//
//   F = [ I   dt*I   0.5*A_v_theta*dt   0.5*A_v_bg*dt   0.5*A_v_ba*dt ]
//       [ 0   I      A_v_theta          A_v_bg          A_v_ba       ]
//       [ 0   0      Exp(phi)^T         -Jr(phi)*dt     0            ]
//       [ 0   0      0                  I               0            ]
//       [ 0   0      0                  0               I            ]
//
// (blocks ordered [p, v, theta, bg, ba]).  Notes:
//   * The v-theta block acts on H*a_bar = Exp(phi/2)*a_bar (the half-step
//     rotated specific force), not on a_bar directly.  This follows from
//     R_mid,t = R_mid * Exp(H^T dtheta) and H * [H^T dtheta]_x * a_bar
//     = [dtheta]_x * (H * a_bar).
//   * The (theta, bg) block -Jr(phi)*dt comes from
//     Log(Exp(phi - dbg*dt)) ~= phi - Jr(phi)*dbg*dt.
//   * The (theta, theta) block Exp(phi)^T is the right-perturbation rotation
//     error transition; the bg -> v term is the second-order-in-dt half-step
//     Jacobian Jr(phi/2) contribution from the midpoint rotation.
// This F is the exact Jacobian of the discrete midpoint map above, verified
// against central finite differences in tests/test_day1.cpp.
//
// Discrete process noise Q (trapezoidal endpoint-noise model)
// -----------------------------------------------------------
// The midpoint scheme averages the two endpoint samples of each step, so the
// effective white-noise average has covariance (sigma^2 / (2*dt)) * I per
// sample and the integrated angle / velocity noise has variance 0.5*sigma^2*dt.
// With continuous-time spectral densities (see ImuNoiseParams):
//     q_g = gyro_noise_density^2,          q_a = accel_noise_density^2,
//     q_bg = gyro_bias_random_walk^2,      q_ba = accel_bias_random_walk^2,
// the nonzero 3x3 blocks of Q (world frame, ordering [p, v, theta, bg, ba]) are
//
//   Q_pp = (q_a * dt^3 / 8)  I      Q_pv = (q_a * dt^2 / 4) I
//   Q_vv = (q_a * dt / 2)    I      Q_theta,theta = (q_g * dt / 2) I
//   Q_bg,bg = (q_bg * dt)    I      Q_ba,ba = (q_ba * dt) I
//
// There are no first-order cross terms between gyro noise and bias noise:
// the gyro-noise increment rotates at the current step, while a bias random
// walk increment enters the error state at the end of the step.  This model
// is exactly the one used by the scalar-noise-free midpoint map and is
// validated against a 6000-sample nonlinear Monte Carlo in test_day1.cpp.
// NOTE: with this trapezoidal model Q_theta,theta and Q_vv are half of the
// continuous-integral values q*dt; users who need a different noise
// parameterisation can scale the densities before constructing the propagator.
//
// Covariance prediction:
//     P_new = F * P * F^T + Q        (symmetrised once for roundoff)
//
// Timestamps: dt = s1.timestamp - s0.timestamp must be >= 0.  dt == 0 is a
// no-op (state unchanged, F = I, Q = 0, P unchanged).  dt < 0, non-finite
// inputs, or negative noise densities throw std::invalid_argument.
//

#include <Eigen/Core>

#include <cmath>
#include <stdexcept>
#include <string>

#include "xunjing/slam/math/so3.hpp"
#include "xunjing/slam/types.hpp"

namespace xunjing::slam::imu {

// ---------------------------------------------------------------------------
// Manifold retraction helpers (x_true = x_nom (+) dx)
// ---------------------------------------------------------------------------

// Applies an error-state perturbation to a nominal state.
inline ImuState applyErrorState(const ImuState& nominal, const ImuError& err) {
  ImuState out = nominal;
  out.p += err.dp;
  out.v += err.dv;
  out.R = nominal.R * so3::exp(err.dtheta);
  out.bg += err.dbg;
  out.ba += err.dba;
  return out;
}

// Computes the error-state perturbation dx such that
//     true_state = nominal (+) dx.
// dtheta = Log(R_nom^T * R_true) is the right perturbation of the rotation.
inline ImuError errorState(const ImuState& true_state, const ImuState& nominal) {
  ImuError err;
  err.dp = true_state.p - nominal.p;
  err.dv = true_state.v - nominal.v;
  err.dtheta = so3::log(nominal.R.transpose() * true_state.R);
  err.dbg = true_state.bg - nominal.bg;
  err.dba = true_state.ba - nominal.ba;
  return err;
}

// Validates that the 15-vector is finite (helper for estimator-side updates).
inline bool isFinite(const ImuError& err) {
  return err.dp.allFinite() && err.dv.allFinite() && err.dtheta.allFinite() &&
         err.dbg.allFinite() && err.dba.allFinite();
}

inline bool isFinite(const ImuState& state) {
  return state.p.allFinite() && state.v.allFinite() && state.R.allFinite() &&
         state.bg.allFinite() && state.ba.allFinite();
}

namespace detail {

inline void requireFinite(bool ok, const char* what) {
  if (!ok) {
    throw std::invalid_argument(std::string("xunjing::slam::imu: non-finite ") + what);
  }
}

inline void requireFiniteSample(const ImuSample& s, const char* name) {
  requireFinite(std::isfinite(s.timestamp) && s.accel.allFinite() && s.gyro.allFinite(), name);
}

inline void requireFiniteState(const ImuState& state) {
  requireFinite(isFinite(state), "ImuState");
}

}  // namespace detail

// Result of one full IMU propagation step.
struct ImuPropagationResult {
  ImuState state;   // nominal state after the step
  Mat15 F;          // discrete error-state transition (15x15)
  Mat15 Q;          // discrete process-noise covariance (15x15)
  Mat15 P;          // predicted error covariance F*P*F^T + Q
  Scalar dt = 0.0;  // step duration [s]
};

// ---------------------------------------------------------------------------
// Free-function midpoint helper
// ---------------------------------------------------------------------------

// Nominal midpoint integration (no covariance work).  dt == 0 returns state.
inline ImuState integrateMidpoint(const ImuState& state, const ImuSample& s0,
                                  const ImuSample& s1, const Vec3& gravity_world) {
  detail::requireFiniteState(state);
  detail::requireFiniteSample(s0, "s0");
  detail::requireFiniteSample(s1, "s1");
  detail::requireFinite(gravity_world.allFinite(), "gravity_world");
  const Scalar dt = s1.timestamp - s0.timestamp;
  if (!(dt >= 0.0) || !std::isfinite(dt)) {
    throw std::invalid_argument("xunjing::slam::imu: require s1.timestamp >= s0.timestamp");
  }
  if (dt == 0.0) return state;

  const Vec3 omega_bar = 0.5 * (s0.gyro + s1.gyro) - state.bg;
  const Vec3 a_bar = 0.5 * (s0.accel + s1.accel) - state.ba;
  const Vec3 phi = omega_bar * dt;
  const Mat3 R_mid = state.R * so3::exp(0.5 * phi);
  const Mat3 R_new = state.R * so3::exp(phi);
  const Vec3 a_world = R_mid * a_bar + gravity_world;

  ImuState out;
  out.p = state.p + state.v * dt + 0.5 * a_world * dt * dt;
  out.v = state.v + a_world * dt;
  out.R = R_new;
  out.bg = state.bg;
  out.ba = state.ba;
  return out;
}

// ---------------------------------------------------------------------------
// ImuPropagator
// ---------------------------------------------------------------------------

class ImuPropagator {
 public:
  // gravity_world is the gravity acceleration vector in the world frame.
  // Default is the z-up convention: g_world = (0, 0, -9.80665).
  explicit ImuPropagator(const ImuNoiseParams& noise = ImuNoiseParams(),
                         const Vec3& gravity_world = gravityVector(GravityConvention::kZUp))
      : noise_(noise), gravity_(gravity_world) {
    if (!noise_.allFiniteAndNonNegative()) {
      throw std::invalid_argument(
          "xunjing::slam::imu::ImuPropagator: noise densities must be finite and non-negative");
    }
    if (!gravity_.allFinite()) {
      throw std::invalid_argument("xunjing::slam::imu::ImuPropagator: gravity must be finite");
    }
  }

  // Convenience factory for the two standard world-Z conventions.
  static ImuPropagator fromGravityConvention(GravityConvention convention,
                                             const ImuNoiseParams& noise = ImuNoiseParams(),
                                             Scalar gravity_magnitude = kStandardGravity) {
    return ImuPropagator(noise, gravityVector(convention, gravity_magnitude));
  }

  const ImuNoiseParams& noise() const { return noise_; }
  const Vec3& gravity() const { return gravity_; }

  // Nominal midpoint integration only.
  ImuState integrate(const ImuState& state, const ImuSample& s0,
                     const ImuSample& s1) const {
    return integrateMidpoint(state, s0, s1, gravity_);
  }

  // Discrete error-state transition F (exact Jacobian of the midpoint map).
  Mat15 computeF(const ImuState& state, const ImuSample& s0,
                 const ImuSample& s1) const {
    detail::requireFiniteState(state);
    detail::requireFiniteSample(s0, "s0");
    detail::requireFiniteSample(s1, "s1");
    const Scalar dt = s1.timestamp - s0.timestamp;
    if (!(dt >= 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument("xunjing::slam::imu::computeF: require dt >= 0");
    }
    Mat15 F = Mat15::Identity();
    if (dt == 0.0) return F;

    const Vec3 omega_bar = 0.5 * (s0.gyro + s1.gyro) - state.bg;
    const Vec3 a_bar = 0.5 * (s0.accel + s1.accel) - state.ba;
    const Vec3 phi = omega_bar * dt;
    const Mat3 H = so3::exp(0.5 * phi);
    const Mat3 R_mid = state.R * H;
    const Mat3 A = so3::hat(a_bar);
    const Mat3 A_mid = so3::hat(H * a_bar);
    const Mat3 Jr_half = so3::rightJacobian(0.5 * phi);

    const Mat3 A_v_theta = -state.R * A_mid * dt;
    // Expanding R_true_mid = R_mid * Exp(Exp(-phi/2) dtheta - Jr(phi/2) dbg dt/2)
    // gives a +R_mid * A * Jr(phi/2) * (dt^2/2) contribution to dv (see header).
    const Mat3 A_v_bg = R_mid * A * Jr_half * (0.5 * dt * dt);
    const Mat3 A_v_ba = -R_mid * dt;

    F.block<3, 3>(kIdxP, kIdxV) = dt * Mat3::Identity();
    F.block<3, 3>(kIdxP, kIdxTheta) = 0.5 * dt * A_v_theta;
    F.block<3, 3>(kIdxP, kIdxBg) = 0.5 * dt * A_v_bg;
    F.block<3, 3>(kIdxP, kIdxBa) = 0.5 * dt * A_v_ba;
    F.block<3, 3>(kIdxV, kIdxTheta) = A_v_theta;
    F.block<3, 3>(kIdxV, kIdxBg) = A_v_bg;
    F.block<3, 3>(kIdxV, kIdxBa) = A_v_ba;
    F.block<3, 3>(kIdxTheta, kIdxTheta) = so3::exp(phi).transpose();  // Exp(-phi)
    // Exp(phi - dbg*dt) ~= Exp(phi) * Exp(-Jr(phi) * dbg * dt).
    F.block<3, 3>(kIdxTheta, kIdxBg) = -so3::rightJacobian(phi) * dt;
    return F;
  }

  // Discrete process-noise covariance Q for one step of duration dt.
  Mat15 computeQ(Scalar dt) const {
    if (!(dt >= 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument("xunjing::slam::imu::computeQ: require finite dt >= 0");
    }
    Mat15 Q = Mat15::Zero();
    if (dt == 0.0) return Q;

    const Scalar q_g = noise_.gyro_noise_density * noise_.gyro_noise_density;
    const Scalar q_a = noise_.accel_noise_density * noise_.accel_noise_density;
    const Scalar q_bg = noise_.gyro_bias_random_walk * noise_.gyro_bias_random_walk;
    const Scalar q_ba = noise_.accel_bias_random_walk * noise_.accel_bias_random_walk;
    const Scalar dt2 = dt * dt;
    const Scalar dt3 = dt2 * dt;
    const Mat3 I = Mat3::Identity();

    // Position / velocity white-noise block (trapezoidal midpoint averaging).
    Q.block<3, 3>(kIdxP, kIdxP) = (q_a * dt3 / 8.0) * I;
    Q.block<3, 3>(kIdxP, kIdxV) = (q_a * dt2 / 4.0) * I;
    Q.block<3, 3>(kIdxV, kIdxP) = (q_a * dt2 / 4.0) * I;
    Q.block<3, 3>(kIdxV, kIdxV) = (q_a * dt / 2.0) * I;
    // Attitude white noise (averaged endpoint gyro samples).
    Q.block<3, 3>(kIdxTheta, kIdxTheta) = (q_g * dt / 2.0) * I;
    // Bias random walks.
    Q.block<3, 3>(kIdxBg, kIdxBg) = (q_bg * dt) * I;
    Q.block<3, 3>(kIdxBa, kIdxBa) = (q_ba * dt) * I;
    return Q;
  }

  // One full midpoint propagation: nominal state, F, Q and P_new = F P F^T + Q.
  ImuPropagationResult propagate(const ImuState& state, const Mat15& P,
                                 const ImuSample& s0, const ImuSample& s1) const {
    detail::requireFiniteState(state);
    detail::requireFiniteSample(s0, "s0");
    detail::requireFiniteSample(s1, "s1");
    detail::requireFinite(P.allFinite(), "P");
    const Scalar dt = s1.timestamp - s0.timestamp;
    if (!(dt >= 0.0) || !std::isfinite(dt)) {
      throw std::invalid_argument("xunjing::slam::imu::propagate: require s1.timestamp >= s0.timestamp");
    }

    ImuPropagationResult out;
    out.dt = dt;
    if (dt == 0.0) {
      out.state = state;
      out.F = Mat15::Identity();
      out.Q = Mat15::Zero();
      out.P = P;
      return out;
    }

    out.state = integrateMidpoint(state, s0, s1, gravity_);
    out.F = computeF(state, s0, s1);
    out.Q = computeQ(dt);
    out.P = out.F * P * out.F.transpose() + out.Q;
    out.P = 0.5 * (out.P + out.P.transpose());  // remove roundoff asymmetry
    return out;
  }

 private:
  ImuNoiseParams noise_;
  Vec3 gravity_;
};

}  // namespace xunjing::slam::imu
