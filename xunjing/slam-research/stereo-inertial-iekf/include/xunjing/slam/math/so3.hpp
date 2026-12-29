#pragma once
//
// SO(3) Lie-group utilities for the Xunjing stereo-inertial core.
//
// Rotation convention
// -------------------
//   * A rotation matrix R maps body-frame vectors into the world frame.
//   * hat(phi) is the skew-symmetric matrix with hat(phi) * v == phi x v.
//   * Exp(phi) = exp(hat(phi)) is Rodrigues' formula, Log is its inverse
//     mapping a rotation matrix to an axis-angle vector with |phi| in [0, pi].
//
// Jacobian convention (Forster et al., "On-Manifold Preintegration", 2017)
// ------------------------------------------------------------------------
//   * Right Jacobian Jr(phi):
//         Exp(phi + dphi) ~= Exp(phi) * Exp(Jr(phi) * dphi)
//         d/ds Log(Exp(phi)^T * Exp(phi + s*dphi)) |_{s=0} = Jr(phi) * dphi
//   * Left Jacobian Jl(phi):
//         Exp(phi + dphi) ~= Exp(Jl(phi) * dphi) * Exp(phi)
//         Jl(phi) = Exp(phi) * Jr(phi)
//   * Right Jacobian inverse:
//         Log(Exp(phi) * Exp(d)) ~= phi + Jr^{-1}(phi) * d   (small d)
//
// Small-angle branches (theta < 1e-2 rad) use Taylor series so that the
// implementation is smooth and cancellation-free at phi = 0.  For
// theta within 1e-5 of pi, Log switches to the dominant eigenvector of
// (R + R^T)/2, which stays well conditioned exactly where the
// vee(R - R^T) formula degenerates.
//
// All functions are header-only and allocation-free; they assume valid
// rotation matrices where a rotation matrix is expected.
//

#include <Eigen/Core>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "xunjing/slam/types.hpp"

namespace xunjing::slam::so3 {

inline constexpr Scalar kPi = 3.141592653589793238462643383279502884;

// ---------------------------------------------------------------------------
// hat / vee
// ---------------------------------------------------------------------------

// Skew-symmetric matrix [phi]_x such that hat(phi) * v == phi.cross(v).
inline Mat3 hat(const Vec3& phi) {
  const Scalar x = phi(0);
  const Scalar y = phi(1);
  const Scalar z = phi(2);
  Mat3 m;
  m << 0.0, -z, y,
       z, 0.0, -x,
       -y, x, 0.0;
  return m;
}

// Alias for callers that prefer the "skew" name.
inline Mat3 skew(const Vec3& phi) { return hat(phi); }

// Inverse of hat on the skew-symmetric part: vee(A) = 0.5 * (A - A^T)^vee.
inline Vec3 vee(const Mat3& A) {
  return Vec3(0.5 * (A(2, 1) - A(1, 2)),
              0.5 * (A(0, 2) - A(2, 0)),
              0.5 * (A(1, 0) - A(0, 1)));
}

// ---------------------------------------------------------------------------
// Exponential map (Rodrigues)
// ---------------------------------------------------------------------------

inline Mat3 exp(const Vec3& phi) {
  const Scalar theta2 = phi.squaredNorm();
  const Scalar theta = std::sqrt(theta2);
  const Mat3 W = hat(phi);
  Scalar A;  // sin(theta) / theta
  Scalar B;  // (1 - cos(theta)) / theta^2
  if (theta < 1e-2) {
    const Scalar t4 = theta2 * theta2;
    const Scalar t6 = t4 * theta2;
    const Scalar t8 = t4 * t4;
    A = 1.0 - theta2 / 6.0 + t4 / 120.0 - t6 / 5040.0 + t8 / 362880.0;
    B = 0.5 - theta2 / 24.0 + t4 / 720.0 - t6 / 40320.0 + t8 / 3628800.0;
  } else {
    A = std::sin(theta) / theta;
    B = (1.0 - std::cos(theta)) / theta2;
  }
  return Mat3::Identity() + A * W + B * (W * W);
}

// ---------------------------------------------------------------------------
// Logarithm map
// ---------------------------------------------------------------------------
//
// Returns phi with |phi| in [0, pi] such that Exp(phi) == R (up to roundoff).
// At exactly pi the sign of the axis is ambiguous; Exp(Log(R)) == R holds for
// either sign.  Near pi, the sign is chosen continuously from vee(R - R^T).
inline Vec3 log(const Mat3& R) {
  const Scalar c = std::clamp(0.5 * (R.trace() - 1.0), Scalar(-1.0), Scalar(1.0));
  const Vec3 w = 0.5 * vee(R - R.transpose());  // sin(theta) * axis
  const Scalar s = w.norm();
  const Scalar theta = std::atan2(s, c);        // in [0, pi], accurate near 0 and pi

  if (theta < 1e-6) {
    // theta / sin(theta) series; w = sin(theta) * axis, so phi = w * theta/sin(theta).
    const Scalar t2 = theta * theta;
    const Scalar scale =
        1.0 + t2 / 6.0 + 7.0 * t2 * t2 / 360.0 + 31.0 * t2 * t2 * t2 / 15120.0;
    return w * scale;
  }

  if (theta < kPi - 1e-5) {
    // phi = theta * axis = w * theta / sin(theta); s == sin(theta) here.
    return w * (theta / s);
  }

  // Near theta = pi: the antisymmetric part is tiny, so recover the axis from
  // the symmetric matrix B = (R + R^T)/4 + I/2 = cos^2(theta/2) I
  //                                        + sin^2(theta/2) axis axis^T.
  // Its largest column is dominated by axis * axis_k where k is the largest
  // diagonal entry (|axis_k| >= 1/sqrt(3)), hence normalization is stable.
  const Mat3 B = 0.25 * (R + R.transpose()) + 0.5 * Mat3::Identity();
  int k = 0;
  if (B(1, 1) > B(k, k)) k = 1;
  if (B(2, 2) > B(k, k)) k = 2;
  Vec3 axis = B.col(k);
  const Scalar axis_norm = axis.norm();
  if (!(axis_norm > 0.0)) {
    // Defensive fallback; for a valid rotation axis_norm >= sin^2(theta/2)/sqrt(3).
    return Vec3::Zero();
  }
  axis /= axis_norm;
  if (axis.dot(w) < 0.0) axis = -axis;
  return theta * axis;
}

// ---------------------------------------------------------------------------
// Right Jacobian and its inverse
// ---------------------------------------------------------------------------
//
// Jr(phi) = I - A [phi]_x + B [phi]_x^2
//   A = (1 - cos(theta)) / theta^2
//   B = (theta - sin(theta)) / theta^3
inline Mat3 rightJacobian(const Vec3& phi) {
  const Scalar theta2 = phi.squaredNorm();
  const Scalar theta = std::sqrt(theta2);
  const Mat3 W = hat(phi);
  Scalar A;
  Scalar B;
  if (theta < 1e-2) {
    const Scalar t4 = theta2 * theta2;
    const Scalar t6 = t4 * theta2;
    A = 0.5 - theta2 / 24.0 + t4 / 720.0 - t6 / 40320.0;
    B = 1.0 / 6.0 - theta2 / 120.0 + t4 / 5040.0 - t6 / 362880.0;
  } else {
    A = (1.0 - std::cos(theta)) / theta2;
    B = (theta - std::sin(theta)) / (theta2 * theta);
  }
  return Mat3::Identity() - A * W + B * (W * W);
}

// Jr^{-1}(phi) = I + 0.5 [phi]_x + C [phi]_x^2
//   C = (1 - (theta/2) cot(theta/2)) / theta^2
// The cotangent form is well behaved for theta up to and including pi and is
// Taylor-expanded below 1e-2 rad.
inline Mat3 rightJacobianInverse(const Vec3& phi) {
  const Scalar theta2 = phi.squaredNorm();
  const Scalar theta = std::sqrt(theta2);
  const Mat3 W = hat(phi);
  Scalar C;
  if (theta < 1e-2) {
    const Scalar t4 = theta2 * theta2;
    const Scalar t6 = t4 * theta2;
    C = 1.0 / 12.0 + theta2 / 720.0 + t4 / 30240.0 + t6 / 1209600.0;
  } else {
    C = (1.0 - 0.5 * theta / std::tan(0.5 * theta)) / theta2;
  }
  return Mat3::Identity() + 0.5 * W + C * (W * W);
}

// ---------------------------------------------------------------------------
// Left Jacobian and its inverse
// ---------------------------------------------------------------------------
//
// Jl(phi) = I + A [phi]_x + B [phi]_x^2 = Exp(phi) * Jr(phi)
// Jl^{-1}(phi) = I - 0.5 [phi]_x + C [phi]_x^2 = Jr^{-1}(phi) * Exp(phi)^T
inline Mat3 leftJacobian(const Vec3& phi) {
  const Scalar theta2 = phi.squaredNorm();
  const Scalar theta = std::sqrt(theta2);
  const Mat3 W = hat(phi);
  Scalar A;
  Scalar B;
  if (theta < 1e-2) {
    const Scalar t4 = theta2 * theta2;
    const Scalar t6 = t4 * theta2;
    A = 0.5 - theta2 / 24.0 + t4 / 720.0 - t6 / 40320.0;
    B = 1.0 / 6.0 - theta2 / 120.0 + t4 / 5040.0 - t6 / 362880.0;
  } else {
    A = (1.0 - std::cos(theta)) / theta2;
    B = (theta - std::sin(theta)) / (theta2 * theta);
  }
  return Mat3::Identity() + A * W + B * (W * W);
}

inline Mat3 leftJacobianInverse(const Vec3& phi) {
  const Scalar theta2 = phi.squaredNorm();
  const Scalar theta = std::sqrt(theta2);
  const Mat3 W = hat(phi);
  Scalar C;
  if (theta < 1e-2) {
    const Scalar t4 = theta2 * theta2;
    const Scalar t6 = t4 * theta2;
    C = 1.0 / 12.0 + theta2 / 720.0 + t4 / 30240.0 + t6 / 1209600.0;
  } else {
    C = (1.0 - 0.5 * theta / std::tan(0.5 * theta)) / theta2;
  }
  return Mat3::Identity() - 0.5 * W + C * (W * W);
}

// ---------------------------------------------------------------------------
// Projection / validation / quaternion interop
// ---------------------------------------------------------------------------

// Nearest rotation matrix (Frobenius norm) via SVD: U diag(1, 1, det(UV^T)) V^T.
inline Mat3 projectToSO3(const Mat3& M) {
  Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat3 U = svd.matrixU();
  const Mat3 V = svd.matrixV();
  Mat3 R = U * V.transpose();
  if (R.determinant() < 0.0) {
    U.col(2) *= -1.0;
    R = U * V.transpose();
  }
  return R;
}

inline bool isRotation(const Mat3& R, Scalar tolerance = 1e-9) {
  if (!R.allFinite()) return false;
  const Scalar ortho = (R.transpose() * R - Mat3::Identity()).cwiseAbs().maxCoeff();
  return ortho <= tolerance && std::abs(R.determinant() - 1.0) <= 10.0 * tolerance;
}

// Unit quaternion with Eigen's (w, x, y, z) layout.
inline Quat quatFromRotation(const Mat3& R) {
  Quat q(R);
  q.normalize();
  return q;
}

inline Mat3 rotationFromQuaternion(const Quat& q) {
  const Scalar n = q.norm();
  if (!(n > 0.0) || !std::isfinite(n)) {
    throw std::invalid_argument("rotationFromQuaternion: quaternion must be finite and non-zero");
  }
  return Quat(q.coeffs() / n).toRotationMatrix();
}

}  // namespace xunjing::slam::so3
