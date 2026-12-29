// Day-1 unit tests for the Xunjing stereo-inertial research core.
//
// Scope: SO(3) math, IMU midpoint integration + 15-dim error-state F/Q/P,
// and the incremental ikd-Tree.  This is NOT a SLAM pipeline test.
//
// The test binary is self-contained: no data files, no external test
// framework.  Every check is actually evaluated; the final summary prints
// the real PASS/FAIL counts and main() returns non-zero on any failure.
//

#include "xunjing/slam/imu/imu_propagation.hpp"
#include "xunjing/slam/map/ikd_tree.hpp"
#include "xunjing/slam/math/so3.hpp"
#include "xunjing/slam/types.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace xunjing::slam;
using namespace xunjing::slam::so3;
using namespace xunjing::slam::imu;

namespace {

// ---------------------------------------------------------------------------
// Tiny test harness
// ---------------------------------------------------------------------------

int g_checks = 0;
int g_passed = 0;
int g_failed = 0;
std::vector<std::string> g_failures;

void section(const std::string& title) {
  std::cout << "\n--- " << title << " ---\n";
}

bool check(bool ok, const std::string& name) {
  ++g_checks;
  if (ok) {
    ++g_passed;
    std::cout << "[PASS] " << name << "\n";
  } else {
    ++g_failed;
    g_failures.push_back(name);
    std::cout << "[FAIL] " << name << "\n";
  }
  return ok;
}

std::string sci(double v, int precision = 3) {
  std::ostringstream os;
  os << std::scientific << std::setprecision(precision) << v;
  return os.str();
}

template <typename ExceptionT, typename Fn>
bool checkThrows(Fn&& fn, const std::string& name) {
  try {
    fn();
  } catch (const ExceptionT&) {
    return check(true, name);
  } catch (const std::exception& e) {
    return check(false, name + " [wrong exception: " + e.what() + "]");
  } catch (...) {
    return check(false, name + " [wrong exception type]");
  }
  return check(false, name + " [no exception thrown]");
}

std::mt19937_64 makeRng(std::uint64_t seed) { return std::mt19937_64(seed); }

Vec3 randomVector(std::mt19937_64& rng, double sigma = 1.0) {
  std::normal_distribution<double> nd(0.0, sigma);
  return Vec3(nd(rng), nd(rng), nd(rng));
}

Vec3 randomUnit(std::mt19937_64& rng) {
  for (int attempt = 0; attempt < 100; ++attempt) {
    const Vec3 v = randomVector(rng, 1.0);
    const double n = v.norm();
    if (n > 1e-6) return v / n;
  }
  return Vec3(1.0, 0.0, 0.0);
}

Mat3 randomRotation(std::mt19937_64& rng, double max_angle = kPi) {
  return so3::exp(randomUnit(rng) * (std::uniform_real_distribution<double>(0.0, max_angle)(rng)));
}

template <typename DerivedA, typename DerivedB>
double matrixMaxAbsDiff(const Eigen::MatrixBase<DerivedA>& a,
                        const Eigen::MatrixBase<DerivedB>& b) {
  return (a - b).cwiseAbs().maxCoeff();
}

double symmetricMatrixAbsDiff(const Mat15& a) {
  return (a - a.transpose()).cwiseAbs().maxCoeff();
}

// Minimum eigenvalue of a symmetric matrix (used for PSD checks).
double minEigenvalue(const Mat15& a) {
  Eigen::SelfAdjointEigenSolver<Mat15> es(0.5 * (a + a.transpose()));
  return es.eigenvalues().minCoeff();
}

// ===========================================================================
// SO(3)
// ===========================================================================

void test_so3_hat_vee() {
  section("SO3: hat / vee");
  std::mt19937_64 rng = makeRng(0x5031ull);

  double max_vee_err = 0.0;
  double max_cross_err = 0.0;
  double max_skew_err = 0.0;
  double max_skew_alias_err = 0.0;
  for (int i = 0; i < 32; ++i) {
    const Vec3 a = randomVector(rng, 2.0);
    const Vec3 b = randomVector(rng, 2.0);
    const Mat3 H = so3::hat(a);
    max_vee_err = std::max(max_vee_err, (so3::vee(H) - a).cwiseAbs().maxCoeff());
    max_cross_err = std::max(max_cross_err, (H * b - a.cross(b)).norm());
    max_skew_err = std::max(max_skew_err, (H + H.transpose()).cwiseAbs().maxCoeff());
    max_skew_alias_err = std::max(max_skew_alias_err, matrixMaxAbsDiff(H, so3::skew(a)));
  }
  check(max_vee_err < 1e-15, "hat/vee round-trip exact for 32 random vectors (max " +
                                 sci(max_vee_err) + ")");
  check(max_cross_err < 1e-15, "hat(a)*b == a x b for 32 random pairs (max " +
                                   sci(max_cross_err) + ")");
  check(max_skew_err == 0.0, "hat(a) is exactly skew-symmetric (max " + sci(max_skew_err) + ")");
  check(max_skew_alias_err == 0.0, "skew() aliases hat() exactly");

  const Vec3 v(1.5, -2.5, 3.5);
  check((so3::vee(so3::hat(v)) - v).norm() == 0.0, "vee(hat(v)) exact for a fixed vector");
  Mat3 symmetric;
  symmetric << 2.0, 3.0, 4.0, 3.0, 5.0, 6.0, 4.0, 6.0, 7.0;
  check(so3::vee(symmetric).norm() == 0.0, "vee() discards the symmetric part");
  check((so3::hat(-v) + so3::hat(v)).cwiseAbs().maxCoeff() == 0.0, "hat is linear: hat(-v) = -hat(v)");
}

void test_so3_exp() {
  section("SO3: Exp (Rodrigues)");
  std::mt19937_64 rng = makeRng(0x5032ull);

  // Representative rotation-vector magnitudes: from zero, through tiny angles
  // and the Taylor/direct boundary, up to pi and beyond (Exp is 2*pi periodic).
  const std::vector<double> angles = {0.0,      1e-12,  1e-9,   1e-6,   1e-4,
                                      1e-2,     0.1,    0.7,    1.5,    2.4,
                                      kPi - 1e-2, kPi,  4.2};
  std::vector<Vec3> phis;
  phis.push_back(Vec3::Zero());
  for (std::size_t i = 1; i < angles.size(); ++i) phis.push_back(randomUnit(rng) * angles[i]);

  double max_ortho_err = 0.0;
  double max_det_err = 0.0;
  double max_oracle_err = 0.0;
  double max_transpose_err = 0.0;
  for (const Vec3& phi : phis) {
    const Mat3 R = so3::exp(phi);
    max_ortho_err = std::max(max_ortho_err, (R.transpose() * R - Mat3::Identity()).cwiseAbs().maxCoeff());
    max_det_err = std::max(max_det_err, std::abs(R.determinant() - 1.0));
    max_transpose_err = std::max(max_transpose_err, matrixMaxAbsDiff(so3::exp(-phi), R.transpose()));

    const double theta = phi.norm();
    Mat3 oracle;
    if (theta < 1e-12) {
      oracle = Mat3::Identity();
    } else {
      oracle = Eigen::AngleAxisd(theta, phi / theta).toRotationMatrix();
    }
    max_oracle_err = std::max(max_oracle_err, matrixMaxAbsDiff(R, oracle));
  }
  check(max_ortho_err < 2e-14, "Exp(phi) orthogonal for angles 0..4.2 rad (max " + sci(max_ortho_err) + ")");
  check(max_det_err < 2e-14, "det(Exp(phi)) == 1 (max |det-1| " + sci(max_det_err) + ")");
  check(max_oracle_err < 2e-14, "Exp matches independent Eigen AngleAxis oracle (max " + sci(max_oracle_err) + ")");
  check(max_transpose_err < 2e-14, "Exp(-phi) == Exp(phi)^T (max " + sci(max_transpose_err) + ")");
  check(matrixMaxAbsDiff(so3::exp(Vec3::Zero()), Mat3::Identity()) == 0.0, "Exp(0) == I exactly");

  // Small-angle branch must be smooth: exp(1e-9 * u) ~= I + hat(1e-9 * u).
  const Vec3 tiny = randomUnit(rng) * 1e-9;
  const double linearization_err =
      matrixMaxAbsDiff(so3::exp(tiny), Mat3::Identity() + so3::hat(tiny));
  check(linearization_err < 1e-16, "Exp small-angle branch matches I + hat(phi) (err " + sci(linearization_err) + ")");

  // Exp(2*pi*u) == I: full turn returns to identity.
  const Vec3 full_turn = randomUnit(rng) * (2.0 * kPi);
  check(matrixMaxAbsDiff(so3::exp(full_turn), Mat3::Identity()) < 1e-13,
        "Exp(2*pi*u) == I (err " + sci(matrixMaxAbsDiff(so3::exp(full_turn), Mat3::Identity())) + ")");
}

void test_so3_log() {
  section("SO3: Log and Exp/Log round-trips");
  std::mt19937_64 rng = makeRng(0x5033ull);

  check(so3::log(Mat3::Identity()).norm() == 0.0, "log(I) == 0 exactly");

  // Exp(Log(R)) == R for angles from tiny to pi and beyond; tolerance is
  // tighter away from pi and relaxed only within the near-pi eigenvector branch.
  const std::vector<double> angles = {0.0,       1e-12,   1e-9,    1e-6,   1e-4,
                                      1e-2,      0.1,     0.5,     1.0,    2.0,
                                      2.8,       kPi - 1e-2, kPi - 1e-4, kPi - 1e-6,
                                      kPi - 1e-8, kPi,    4.2};
  double max_normal_rt = 0.0;
  double max_near_pi_rt = 0.0;
  bool all_principal = true;
  for (const double angle : angles) {
    const Vec3 u = randomUnit(rng);
    const Mat3 R = so3::exp(u * angle);
    const Vec3 l = so3::log(R);
    const double rt = matrixMaxAbsDiff(so3::exp(l), R);
    if (angle >= kPi - 1e-2) {
      max_near_pi_rt = std::max(max_near_pi_rt, rt);
    } else {
      max_normal_rt = std::max(max_normal_rt, rt);
    }
    all_principal = all_principal && (l.norm() <= kPi + 1e-12);
  }
  check(max_normal_rt < 2e-12, "Exp(Log(Exp(phi))) == Exp(phi), |phi| <= pi-1e-2 (max " +
                                   sci(max_normal_rt) + ")");
  check(max_near_pi_rt < 2e-7, "Exp(Log(Exp(phi))) == Exp(phi), pi-1e-2 < |phi| <= pi (max " +
                                   sci(max_near_pi_rt) + ")");
  check(all_principal, "Log always returns a principal vector with |phi| <= pi");

  // In the non-singular range Log(Exp(phi)) must recover phi itself.
  double max_inverse_err = 0.0;
  const std::vector<double> regular_angles = {0.0, 1e-12, 1e-9, 1e-6, 1e-4, 1e-2,
                                              0.1, 0.5, 1.0, 2.0, 2.8, kPi - 1e-2};
  for (const double angle : regular_angles) {
    const Vec3 phi = randomUnit(rng) * angle;
    const Vec3 back = so3::log(so3::exp(phi));
    max_inverse_err = std::max(max_inverse_err, (back - phi).cwiseAbs().maxCoeff());
  }
  check(max_inverse_err < 2e-12, "Log(Exp(phi)) == phi for |phi| <= pi-1e-2 (max " +
                                    sci(max_inverse_err) + ")");

  // Near-pi recovery: the sign of the axis must be stable and match phi.
  double max_near_pi_axis_err = 0.0;
  for (const double angle : {kPi - 1e-4, kPi - 1e-6, kPi - 1e-8}) {
    const Vec3 u = randomUnit(rng);
    const Vec3 back = so3::log(so3::exp(u * angle));
    max_near_pi_axis_err = std::max(max_near_pi_axis_err, (back - u * angle).cwiseAbs().maxCoeff());
  }
  check(max_near_pi_axis_err < 1e-6, "Log recovers axis and angle near pi (pi-1e-4..pi-1e-8, max " +
                                         sci(max_near_pi_axis_err) + ")");

  // Exactly pi: axis sign is ambiguous, but the magnitude and Exp(Log(R)) must be right.
  const Vec3 u_pi = randomUnit(rng);
  const Vec3 l_pi = so3::log(so3::exp(u_pi * kPi));
  check(std::abs(l_pi.norm() - kPi) < 1e-12 &&
            matrixMaxAbsDiff(so3::exp(l_pi), so3::exp(u_pi * kPi)) < 1e-12,
        "Log at exactly pi: |phi| == pi and Exp(Log(R)) == R (|phi|=" + sci(l_pi.norm(), 6) + ")");

  // Beyond pi: Log returns the wrapped principal vector (angle 2*pi - 4.2).
  const Vec3 u_big = randomUnit(rng);
  const Vec3 l_big = so3::log(so3::exp(u_big * 4.2));
  check(std::abs(l_big.norm() - (2.0 * kPi - 4.2)) < 1e-12 && l_big.dot(u_big) < 0.0,
        "Log wraps |phi|=4.2 rad to the principal vector (|phi|=" + sci(l_big.norm(), 6) + ")");

  // Independent Eigen AngleAxis oracle for generic rotations.
  double max_oracle_err = 0.0;
  for (int i = 0; i < 32; ++i) {
    const Mat3 R = randomRotation(rng, 2.9);
    const Eigen::AngleAxisd aa(R);
    const Vec3 oracle = aa.angle() * aa.axis();
    max_oracle_err = std::max(max_oracle_err, (so3::log(R) - oracle).cwiseAbs().maxCoeff());
  }
  check(max_oracle_err < 2e-12, "Log matches Eigen AngleAxis oracle for 32 random rotations (max " +
                                    sci(max_oracle_err) + ")");
}

// Central finite difference on the rotation manifold for the right Jacobian:
//   Jr(phi) e_i = d/ds Log(Exp(phi)^T Exp(phi + s e_i)) |_{s=0}.
Mat3 rightJacobianFiniteDifference(const Vec3& phi, double eps) {
  const Mat3 R0 = so3::exp(phi);
  Mat3 J;
  for (int i = 0; i < 3; ++i) {
    Vec3 e = Vec3::Zero();
    e(i) = eps;
    const Vec3 plus = so3::log(R0.transpose() * so3::exp(phi + e));
    const Vec3 minus = so3::log(R0.transpose() * so3::exp(phi - e));
    J.col(i) = (plus - minus) / (2.0 * eps);
  }
  return J;
}

// Left-perturbation finite difference: Exp(Jl(phi) e_i) ~= Exp(phi + e_i) Exp(-phi).
Mat3 leftJacobianFiniteDifference(const Vec3& phi, double eps) {
  const Mat3 R0_inv = so3::exp(phi).transpose();
  Mat3 J;
  for (int i = 0; i < 3; ++i) {
    Vec3 e = Vec3::Zero();
    e(i) = eps;
    const Vec3 plus = so3::log(so3::exp(phi + e) * R0_inv);
    const Vec3 minus = so3::log(so3::exp(phi - e) * R0_inv);
    J.col(i) = (plus - minus) / (2.0 * eps);
  }
  return J;
}

void test_so3_jacobians() {
  section("SO3: right/left Jacobians and inverses");
  std::mt19937_64 rng = makeRng(0x5034ull);

  const std::vector<double> angles = {0.0, 1e-9, 1e-4, 0.1, 0.6, 1.5, 2.5, kPi - 1e-2};
  std::vector<Vec3> phis;
  phis.push_back(Vec3::Zero());
  for (std::size_t i = 1; i < angles.size(); ++i) phis.push_back(randomUnit(rng) * angles[i]);

  const double eps = 1e-6;
  double max_jr_fd_err = 0.0;
  double max_jl_fd_err = 0.0;
  for (const Vec3& phi : phis) {
    const Mat3 J_fd = rightJacobianFiniteDifference(phi, eps);
    max_jr_fd_err = std::max(max_jr_fd_err, matrixMaxAbsDiff(J_fd, so3::rightJacobian(phi)));
  }
  check(max_jr_fd_err < 2e-6,
        "rightJacobian == manifold central finite difference, 8 angles incl. 0 and 2.5 (max " +
            sci(max_jr_fd_err) + ", eps=1e-6)");
  for (const Vec3& phi : phis) {
    const Mat3 J_fd = leftJacobianFiniteDifference(phi, eps);
    max_jl_fd_err = std::max(max_jl_fd_err, matrixMaxAbsDiff(J_fd, so3::leftJacobian(phi)));
  }
  check(max_jl_fd_err < 2e-6,
        "leftJacobian == left-perturbation central finite difference (max " + sci(max_jl_fd_err) +
            ")");

  // BCH identity: Log(Exp(phi) Exp(d)) ~= phi + Jr^{-1}(phi) d.
  double max_bch_err = 0.0;
  for (const double angle : {0.0, 0.3, 1.0, 2.5, kPi - 0.05}) {
    const Vec3 u = (angle == 0.0) ? Vec3(1.0, 0.0, 0.0) : randomUnit(rng);
    const Vec3 phi = u * angle;
    const Vec3 d = randomUnit(rng) * 1e-5;
    const Vec3 bch = so3::log(so3::exp(phi) * so3::exp(d));
    const Vec3 approx = phi + so3::rightJacobianInverse(phi) * d;
    max_bch_err = std::max(max_bch_err, (bch - approx).cwiseAbs().maxCoeff());
  }
  check(max_bch_err < 5e-9,
        "BCH: Log(Exp(phi)Exp(d)) == phi + Jr^{-1}(phi) d to O(|d|^2) (max " + sci(max_bch_err) + ")");

  // Direct finite-difference validation of Jr^{-1}: it is the derivative of Log
  // applied on the right: d/ds Log(Exp(phi) Exp(s*e_i)) = Jr^{-1}(phi) e_i.
  double max_jrinv_fd_err = 0.0;
  for (const Vec3& phi : phis) {
    const Mat3 R0 = so3::exp(phi);
    Mat3 J_fd;
    for (int i = 0; i < 3; ++i) {
      Vec3 e = Vec3::Zero();
      e(i) = eps;
      const Vec3 plus = so3::log(R0 * so3::exp(e));
      const Vec3 minus = so3::log(R0 * so3::exp(-e));
      J_fd.col(i) = (plus - minus) / (2.0 * eps);
    }
    max_jrinv_fd_err = std::max(max_jrinv_fd_err, matrixMaxAbsDiff(J_fd, so3::rightJacobianInverse(phi)));
  }
  check(max_jrinv_fd_err < 2e-6,
        "rightJacobianInverse == finite difference of Log(Exp(phi)Exp(d)) (max " +
            sci(max_jrinv_fd_err) + ")");

  // Inverse identities across the whole angle range including exactly pi.
  const std::vector<double> inv_angles = {0.0,      1e-9,   1e-4,   0.1,    1.0,
                                          2.0,      3.0,    kPi - 1e-3, kPi - 1e-8, kPi};
  double max_jr_inv_err = 0.0;
  for (const double angle : inv_angles) {
    const Vec3 u = (angle == 0.0) ? Vec3(0.0, 0.0, 1.0) : randomUnit(rng);
    const Vec3 phi = u * angle;
    const Mat3 prod = so3::rightJacobian(phi) * so3::rightJacobianInverse(phi);
    max_jr_inv_err = std::max(max_jr_inv_err, matrixMaxAbsDiff(prod, Mat3::Identity()));
  }
  check(max_jr_inv_err < 1e-12,
        "Jr(phi) * Jr^{-1}(phi) == I for 0..pi including exactly pi (max " + sci(max_jr_inv_err) + ")");

  double max_left_relation_err = 0.0;
  double max_jl_inv_err = 0.0;
  for (const Vec3& phi : phis) {
    max_left_relation_err = std::max(
        max_left_relation_err,
        matrixMaxAbsDiff(so3::leftJacobian(phi), so3::exp(phi) * so3::rightJacobian(phi)));
    max_jl_inv_err = std::max(
        max_jl_inv_err,
        matrixMaxAbsDiff(so3::leftJacobian(phi) * so3::leftJacobianInverse(phi), Mat3::Identity()));
  }
  check(max_left_relation_err < 1e-15,
        "Jl(phi) == Exp(phi) * Jr(phi) (max " + sci(max_left_relation_err) + ")");
  check(max_jl_inv_err < 1e-12, "Jl(phi) * Jl^{-1}(phi) == I (max " + sci(max_jl_inv_err) + ")");

  // Small-angle Taylor branches: continuity to O(phi) and no NaNs at phi = 0.
  const Vec3 tiny = randomUnit(rng) * 1e-9;
  const Mat3 jr_small = so3::rightJacobian(tiny);
  const Mat3 jrinv_small = so3::rightJacobianInverse(tiny);
  const double jr_small_err =
      matrixMaxAbsDiff(jr_small, Mat3::Identity() - 0.5 * so3::hat(tiny));
  const double jrinv_small_err =
      matrixMaxAbsDiff(jrinv_small, Mat3::Identity() + 0.5 * so3::hat(tiny));
  check(jr_small_err < 1e-16 && jrinv_small_err < 1e-16,
        "small-angle Jacobian branches: Jr ~= I-0.5*hat, Jr^{-1} ~= I+0.5*hat (errs " +
            sci(jr_small_err) + ", " + sci(jrinv_small_err) + ")");
  check(matrixMaxAbsDiff(so3::rightJacobian(Vec3::Zero()), Mat3::Identity()) == 0.0 &&
            matrixMaxAbsDiff(so3::rightJacobianInverse(Vec3::Zero()), Mat3::Identity()) == 0.0,
        "Jr(0) == Jr^{-1}(0) == I exactly");
}

void test_so3_projection_and_quaternion() {
  section("SO3: SVD projection and quaternion interop");
  std::mt19937_64 rng = makeRng(0x5035ull);

  check(so3::isRotation(Mat3::Identity()), "isRotation(I) is true");
  Mat3 scaled = 1.5 * Mat3::Identity();
  check(!so3::isRotation(scaled), "isRotation(1.5*I) is false");
  Mat3 reflection = Mat3::Identity();
  reflection(2, 2) = -1.0;
  check(!so3::isRotation(reflection), "isRotation(reflection, det=-1) is false");

  double max_valid_err = 0.0;
  double max_project_err = 0.0;
  double max_project_ortho = 0.0;
  for (int i = 0; i < 32; ++i) {
    const Mat3 R = randomRotation(rng);
    max_valid_err = std::max(max_valid_err, so3::isRotation(R, 1e-12) ? 0.0 : 1.0);
    const Mat3 P = so3::projectToSO3(R);
    max_project_err = std::max(max_project_err, matrixMaxAbsDiff(P, R));
    max_project_ortho = std::max(max_project_ortho, (P.transpose() * P - Mat3::Identity()).cwiseAbs().maxCoeff());
  }
  check(max_valid_err == 0.0, "isRotation accepts 32 random Exp rotations");
  check(max_project_err < 1e-14, "projectToSO3 leaves valid rotations unchanged (max " + sci(max_project_err) + ")");
  check(max_project_ortho < 1e-14, "projectToSO3 output is orthonormal (max " + sci(max_project_ortho) + ")");

  // Nearest-rotation projection of a small perturbation: must return a valid
  // rotation closer to the original than the perturbed matrix.
  double max_perturbed_project_dist = 0.0;
  for (int i = 0; i < 16; ++i) {
    const Mat3 R = randomRotation(rng);
    const Mat3 noisy = R + 1e-3 * randomVector(rng).replicate<1, 3>();  // full 3x3 perturbation
    const Mat3 P = so3::projectToSO3(noisy);
    max_perturbed_project_dist = std::max(max_perturbed_project_dist, matrixMaxAbsDiff(P, R));
    if (!so3::isRotation(P, 1e-12)) max_perturbed_project_dist = std::numeric_limits<double>::infinity();
  }
  check(max_perturbed_project_dist < 5e-3,
        "projectToSO3 returns valid rotation near perturbed inputs (max dist " +
            sci(max_perturbed_project_dist) + ")");

  double max_quat_err = 0.0;
  double max_quat_norm_err = 0.0;
  for (int i = 0; i < 32; ++i) {
    const Mat3 R = randomRotation(rng, kPi - 1e-4);
    const Quat q = so3::quatFromRotation(R);
    max_quat_norm_err = std::max(max_quat_norm_err, std::abs(q.norm() - 1.0));
    max_quat_err = std::max(max_quat_err, matrixMaxAbsDiff(so3::rotationFromQuaternion(q), R));
  }
  check(max_quat_norm_err < 1e-15, "quatFromRotation returns unit quaternions (max " + sci(max_quat_norm_err) + ")");
  check(max_quat_err < 2e-14, "rotationFromQuaternion(quatFromRotation(R)) == R (max " + sci(max_quat_err) + ")");
  const Quat q2(0.0, 1.0, 0.0, 0.0);  // 180 deg about x
  check(matrixMaxAbsDiff(so3::rotationFromQuaternion(q2),
                         (Mat3() << 1, 0, 0, 0, -1, 0, 0, 0, -1).finished()) < 1e-15,
        "quaternion (w,x,y,z) layout: 180 deg about x matches diag(1,-1,-1)");
  checkThrows<std::invalid_argument>(
      []() { (void)so3::rotationFromQuaternion(Quat(0.0, 0.0, 0.0, 0.0)); },
      "rotationFromQuaternion rejects the zero quaternion");
}

// ===========================================================================
// IMU propagation
// ===========================================================================

ImuState randomImuState(std::mt19937_64& rng) {
  ImuState s;
  s.p = randomVector(rng, 1.0);
  s.v = randomVector(rng, 0.5);
  s.R = randomRotation(rng, 2.5);
  s.bg = randomVector(rng, 0.02);
  s.ba = randomVector(rng, 0.1);
  return s;
}

void fillRandomImuSamples(std::mt19937_64& rng, double t0, double dt, ImuSample& s0,
                          ImuSample& s1, double gyro_scale = 0.8, double accel_scale = 4.0) {
  s0.timestamp = t0;
  s1.timestamp = t0 + dt;
  s0.gyro = randomVector(rng, gyro_scale);
  s1.gyro = randomVector(rng, gyro_scale);
  s0.accel = randomVector(rng, accel_scale) + Vec3(0.0, 0.0, 9.8);
  s1.accel = randomVector(rng, accel_scale) + Vec3(0.0, 0.0, 9.8);
}

// Exact solution for constant body-frame angular rate omega and constant
// body-frame specific force f over [0, T] with fixed world gravity g:
//   R(T) = R0 Exp(omega T)
//   v(T) = v0 + g T + R0 * T * Jl(omega T) * f
//   p(T) = p0 + v0 T + 0.5 g T^2 + R0 * G(omega T) * f
//   G(phi) = T^2 * (0.5 I + B [phi]_x + C [phi]_x^2)
//   B = (theta - sin theta)/theta^3, C = (0.5 - (1-cos theta)/theta^2)/theta^2.
ImuState exactConstantBodyMotion(const ImuState& x0, const Vec3& omega_true,
                                 const Vec3& f_true, const Vec3& gravity, double T) {
  const Vec3 phi = omega_true * T;
  const double theta = phi.norm();
  const double theta2 = theta * theta;
  const Mat3 W = so3::hat(phi);
  double B, C;
  if (theta < 1e-4) {
    B = 1.0 / 6.0 - theta2 / 120.0 + theta2 * theta2 / 5040.0;
    C = 1.0 / 24.0 - theta2 / 720.0 + theta2 * theta2 / 40320.0;
  } else {
    B = (theta - std::sin(theta)) / (theta2 * theta);
    C = (0.5 - (1.0 - std::cos(theta)) / theta2) / theta2;
  }
  const Mat3 G = T * T * (0.5 * Mat3::Identity() + B * W + C * (W * W));
  const Mat3 Jl = so3::leftJacobian(phi);

  ImuState out = x0;
  out.R = x0.R * so3::exp(phi);
  out.v = x0.v + gravity * T + x0.R * (T * Jl * f_true);
  out.p = x0.p + x0.v * T + 0.5 * gravity * T * T + x0.R * (G * f_true);
  return out;
}

void test_imu_types_and_retraction() {
  section("IMU: types, error-state retraction, gravity convention");
  std::mt19937_64 rng = makeRng(0x1A01ull);

  ImuError e;
  e.dp = Vec3(0.1, -0.2, 0.3);
  e.dv = Vec3(-0.4, 0.5, -0.6);
  e.dtheta = Vec3(0.7, -0.8, 0.9);
  e.dbg = Vec3(0.01, -0.02, 0.03);
  e.dba = Vec3(-0.04, 0.05, -0.06);
  const Vec15 packed = e.toVector();
  check((packed.segment<3>(kIdxP) - e.dp).norm() == 0.0 &&
            (packed.segment<3>(kIdxV) - e.dv).norm() == 0.0 &&
            (packed.segment<3>(kIdxTheta) - e.dtheta).norm() == 0.0 &&
            (packed.segment<3>(kIdxBg) - e.dbg).norm() == 0.0 &&
            (packed.segment<3>(kIdxBa) - e.dba).norm() == 0.0,
        "ImuError packed order is [dp, dv, dtheta, dbg, dba]");
  check((ImuError::fromVector(packed).toVector() - packed).norm() == 0.0,
        "ImuError::toVector/fromVector round-trip exact");

  const Vec3 g_up = gravityVector(GravityConvention::kZUp);
  const Vec3 g_down = gravityVector(GravityConvention::kZDown);
  check((g_up - Vec3(0.0, 0.0, -kStandardGravity)).norm() == 0.0 &&
            (g_down - Vec3(0.0, 0.0, kStandardGravity)).norm() == 0.0,
        "gravityVector: kZUp -> (0,0,-g), kZDown -> (0,0,+g)");
  check((gravityVector(GravityConvention::kZUp, 9.81) - Vec3(0.0, 0.0, -9.81)).norm() == 0.0,
        "gravityVector honours a custom gravity magnitude");

  // x_true = x_nom (+) dx must round-trip through errorState(x_true, x_nom).
  double max_retract_err = 0.0;
  for (int i = 0; i < 32; ++i) {
    const ImuState nom = randomImuState(rng);
    ImuError d;
    d.dp = randomVector(rng, 0.5);
    d.dv = randomVector(rng, 0.5);
    d.dtheta = randomUnit(rng) * (0.05 + 2.5 * std::uniform_real_distribution<double>(0.0, 1.0)(rng));
    d.dbg = randomVector(rng, 0.05);
    d.dba = randomVector(rng, 0.2);
    const ImuState truth = imu::applyErrorState(nom, d);
    const ImuError back = imu::errorState(truth, nom);
    max_retract_err = std::max(max_retract_err, (back.toVector() - d.toVector()).cwiseAbs().maxCoeff());
    if (!imu::isFinite(truth) || !imu::isFinite(back)) max_retract_err = 1e99;
  }
  check(max_retract_err < 5e-12,
        "applyErrorState/errorState round-trip for 32 random states, |dtheta| up to ~2.5 rad (max " +
            sci(max_retract_err) + ")");
  const ImuState base = randomImuState(rng);
  check(imu::errorState(base, base).toVector().norm() == 0.0,
        "errorState(x, x) is exactly zero");
}

void test_imu_nominal_midpoint() {
  section("IMU: midpoint nominal integration");
  std::mt19937_64 rng = makeRng(0x1A02ull);

  // ---- Stationary IMU, both gravity conventions, with non-zero biases ------
  for (const GravityConvention conv : {GravityConvention::kZUp, GravityConvention::kZDown}) {
    const Vec3 g = gravityVector(conv, 9.81);
    ImuState x;
    x.p = randomVector(rng, 1.0);
    x.v = Vec3::Zero();
    x.R = randomRotation(rng, 2.5);
    x.bg = randomVector(rng, 0.03);
    x.ba = randomVector(rng, 0.2);
    const ImuState x0 = x;
    // At rest: specific force in body = R^T (0 - g), measured = that + ba.
    const Vec3 accel_true = x.R.transpose() * (-g) + x.ba;
    const Vec3 gyro_true = x.bg;
    ImuSample s0, s1;
    s0.timestamp = 10.0;
    s1.timestamp = 10.0 + 0.005;
    s0.accel = s1.accel = accel_true;
    s0.gyro = s1.gyro = gyro_true;
    const ImuPropagator prop(ImuNoiseParams(), g);
    for (int k = 0; k < 400; ++k) {
      s0.timestamp = 10.0 + k * 0.005;
      s1.timestamp = s0.timestamp + 0.005;
      x = prop.integrate(x, s0, s1);
    }
    const double perr = (x.p - x0.p).norm();
    const double verr = x.v.norm();
    const double rerr = matrixMaxAbsDiff(x.R, x0.R);
    check(perr < 1e-12 && verr < 1e-13 && rerr < 1e-13,
          std::string("stationary hold for 2 s, ") +
              (conv == GravityConvention::kZUp ? "z-up" : "z-down") +
              " gravity + biases (|dp|=" + sci(perr) + ", |v|=" + sci(verr) + ", |dR|=" + sci(rerr) +
              ")");
  }

  // ---- Constant body rate: R must be exact and linear state untouched ------
  {
    const Vec3 omega_true(0.7, -0.4, 0.9);
    ImuState x = randomImuState(rng);
    x.bg = randomVector(rng, 0.05);
    x.ba = Vec3::Zero();  // zero specific force: pure rotation, no gravity
    const ImuState x0 = x;
    ImuSample s0, s1;
    s0.timestamp = 3.0;
    s1.timestamp = 3.0 + 0.01;
    s0.accel = s1.accel = Vec3::Zero();
    s0.gyro = s1.gyro = x.bg + omega_true;
    const ImuPropagator prop(ImuNoiseParams(), Vec3::Zero());
    for (int k = 0; k < 50; ++k) {
      s0.timestamp = 3.0 + k * 0.01;
      s1.timestamp = s0.timestamp + 0.01;
      x = prop.integrate(x, s0, s1);
    }
    ImuState expected_rot = x0;
    expected_rot.R = x0.R * so3::exp(omega_true * 0.5);
    expected_rot.p = x0.p + x0.v * 0.5;
    const double rot_err = matrixMaxAbsDiff(x.R, expected_rot.R);
    const double p_err = (x.p - expected_rot.p).norm();
    const double v_err = (x.v - x0.v).norm();
    check(rot_err < 1e-12 && p_err < 1e-14 && v_err < 1e-14,
          "constant body rate: R == R0 Exp(omega*T), p == p0 + v0*T over 50 steps (|dR|=" +
              sci(rot_err) + ", |dp|=" + sci(p_err) + ", |dv|=" + sci(v_err) + ")");
  }

  // ---- Constant world acceleration, no rotation ----------------------------
  {
    const Vec3 g = gravityVector(GravityConvention::kZUp);
    const Vec3 a_world(0.8, -0.5, 0.3);
    ImuState x = randomImuState(rng);
    x.bg = randomVector(rng, 0.02);
    x.ba = randomVector(rng, 0.1);
    const ImuState x0 = x;
    const Vec3 accel_body = x.R.transpose() * (a_world - g) + x.ba;
    ImuSample s0, s1;
    s0.accel = s1.accel = accel_body;
    s0.gyro = s1.gyro = x.bg;
    const double dt = 0.005;
    const int N = 100;
    const double T = dt * N;
    const ImuPropagator prop(ImuNoiseParams(), g);
    for (int k = 0; k < N; ++k) {
      s0.timestamp = 1.0 + k * dt;
      s1.timestamp = s0.timestamp + dt;
      x = prop.integrate(x, s0, s1);
    }
    const double perr = (x.p - (x0.p + x0.v * T + 0.5 * a_world * T * T)).norm();
    const double verr = (x.v - (x0.v + a_world * T)).norm();
    const double rerr = matrixMaxAbsDiff(x.R, x0.R);
    check(perr < 1e-12 && verr < 1e-12 && rerr < 1e-13,
          "constant world acceleration + gravity: exact p/v over 100 steps (|dp|=" + sci(perr) +
              ", |dv|=" + sci(verr) + ")");
  }

  // ---- Bias convention: adding a constant bias to measurements+bias state
  //      must be indistinguishable from the unbiased trajectory ---------------
  {
    const Vec3 g = gravityVector(GravityConvention::kZUp);
    ImuState x0 = randomImuState(rng);
    const ImuBias bias{randomVector(rng, 0.03), randomVector(rng, 0.2)};
    ImuState unbiased = x0;
    unbiased.bg = Vec3::Zero();
    unbiased.ba = Vec3::Zero();
    ImuState biased = unbiased;
    biased.bg = bias.gyro;
    biased.ba = bias.accel;
    ImuSample u0, u1, b0, b1;
    u0.timestamp = 0.0;
    u1.timestamp = 0.005;
    u0.gyro = Vec3(0.3, -0.2, 0.4);
    u1.gyro = Vec3(0.25, -0.15, 0.45);
    u0.accel = Vec3(0.5, -0.3, 9.9);
    u1.accel = Vec3(0.6, -0.25, 9.85);
    b0 = u0;
    b1 = u1;
    b0.gyro += bias.gyro;
    b1.gyro += bias.gyro;
    b0.accel += bias.accel;
    b1.accel += bias.accel;
    const ImuPropagator prop(ImuNoiseParams(), g);
    for (int k = 0; k < 50; ++k) {
      const double t = 0.005 * k;
      u0.timestamp = b0.timestamp = t;
      u1.timestamp = b1.timestamp = t + 0.005;
      unbiased = prop.integrate(unbiased, u0, u1);
      biased = prop.integrate(biased, b0, b1);
    }
    const ImuError diff = imu::errorState(biased, unbiased);
    // The bias *states* intentionally differ by the injected bias; the
    // trajectory (p, v, R) must be identical.
    const double traj_diff = std::max({diff.dp.cwiseAbs().maxCoeff(),
                                       diff.dv.cwiseAbs().maxCoeff(),
                                       diff.dtheta.cwiseAbs().maxCoeff()});
    check(traj_diff < 1e-12 && (diff.dbg - bias.gyro).norm() == 0.0 &&
              (diff.dba - bias.accel).norm() == 0.0,
          "bias convention: (a_m - ba, omega_m - bg) makes biased/unbiased trajectories identical (traj diff " +
              sci(traj_diff) + ")");

    // Subtracting the bias with the wrong sign must change the trajectory.
    ImuState wrong = x0;
    wrong.bg = Vec3::Zero();
    wrong.ba = Vec3::Zero();
    for (int k = 0; k < 50; ++k) {
      const double t = 0.005 * k;
      u0.timestamp = b0.timestamp = t;
      u1.timestamp = b1.timestamp = t + 0.005;
      wrong = prop.integrate(wrong, b0, b1);
    }
    check((wrong.p - unbiased.p).norm() > 1e-3,
          "bias convention: omitting bias correction changes the trajectory (|dp|=" +
              sci((wrong.p - unbiased.p).norm()) + ")");
  }

  // ---- Midpoint is second-order accurate against the exact constant-body
  //      motion solution (R exact, v error O(T^3), p error faster) -----------
  {
    const Vec3 g = gravityVector(GravityConvention::kZUp);
    const Vec3 omega_true(0.8, -0.5, 0.6);
    const Vec3 f_true(0.7, -0.3, 1.1);
    ImuState x0 = randomImuState(rng);
    x0.bg = Vec3::Zero();
    x0.ba = Vec3::Zero();
    const ImuPropagator prop(ImuNoiseParams(), g);
    const std::vector<double> Ts = {0.2, 0.1, 0.05, 0.025};
    std::vector<double> v_errors, p_errors;
    for (const double T : Ts) {
      ImuSample s0, s1;
      s0.timestamp = 0.0;
      s1.timestamp = T;
      s0.gyro = s1.gyro = omega_true;
      s0.accel = s1.accel = f_true;
      const ImuState out = prop.integrate(x0, s0, s1);
      const ImuState exact = exactConstantBodyMotion(x0, omega_true, f_true, g, T);
      v_errors.push_back((out.v - exact.v).norm());
      p_errors.push_back((out.p - exact.p).norm());
      if (T == Ts.back()) {
        check(matrixMaxAbsDiff(out.R, exact.R) < 1e-13,
              "midpoint rotation is exact for constant body rate (|dR|=" +
                  sci(matrixMaxAbsDiff(out.R, exact.R)) + ")");
      }
    }
    bool monotone_v = true, monotone_p = true;
    double v_ratio_max = 0.0, p_ratio_max = 0.0;
    for (std::size_t i = 1; i < Ts.size(); ++i) {
      const double vr = v_errors[i] / v_errors[i - 1];
      const double pr = p_errors[i] / p_errors[i - 1];
      v_ratio_max = std::max(v_ratio_max, vr);
      p_ratio_max = std::max(p_ratio_max, pr);
      monotone_v = monotone_v && (vr < 0.16);
      monotone_p = monotone_p && (pr < 0.16);
    }
    check(monotone_v && v_errors.back() < 5e-6,
          "midpoint velocity error is O(T^3) vs exact constant-body solution (T=0.2: " +
              sci(v_errors.front()) + ", T=0.025: " + sci(v_errors.back()) + ", max ratio " +
              sci(v_ratio_max) + ")");
    check(monotone_p && p_errors.back() < 2e-6,
          "midpoint position error is O(T^3) vs exact solution (T=0.2: " +
              sci(p_errors.front()) + ", T=0.025: " + sci(p_errors.back()) + ", max ratio " +
              sci(p_ratio_max) + ")");
  }

  // ---- Timestamp edge cases and input validation ---------------------------
  {
    ImuState x = randomImuState(rng);
    ImuSample s0, s1;
    s0.timestamp = 2.0;
    s1.timestamp = 2.0;
    s0.gyro = s1.gyro = Vec3(0.1, 0.2, 0.3);
    s0.accel = s1.accel = Vec3(0.0, 0.0, 9.8);
    const ImuPropagator prop(ImuNoiseParams(), gravityVector(GravityConvention::kZUp));
    const ImuState same = prop.integrate(x, s0, s1);
    check(same.p == x.p && same.v == x.v && same.R == x.R && same.bg == x.bg && same.ba == x.ba,
          "dt == 0 is an exact no-op for the nominal state");
    const Mat15 P0 = Mat15::Identity();
    const auto r0 = prop.propagate(x, P0, s0, s1);
    check(r0.F.isApprox(Mat15::Identity(), 0.0) && r0.Q.isZero(0.0) && r0.P == P0,
          "dt == 0 propagation: F=I, Q=0, P unchanged");
    s1.timestamp = 1.999;
    checkThrows<std::invalid_argument>([&]() { (void)prop.integrate(x, s0, s1); },
                                       "negative dt is rejected by integrate()");
    checkThrows<std::invalid_argument>([&]() { (void)prop.computeF(x, s0, s1); },
                                       "negative dt is rejected by computeF()");
    checkThrows<std::invalid_argument>([&]() { (void)prop.propagate(x, P0, s0, s1); },
                                       "negative dt is rejected by propagate()");
    checkThrows<std::invalid_argument>([&]() { (void)prop.computeQ(-0.001); },
                                       "negative dt is rejected by computeQ()");
    ImuSample bad = s0;
    bad.accel(1) = std::numeric_limits<double>::quiet_NaN();
    checkThrows<std::invalid_argument>([&]() { (void)prop.integrate(x, bad, s0); },
                                       "non-finite measurement is rejected");
    ImuNoiseParams bad_noise;
    bad_noise.gyro_noise_density = -1.0;
    checkThrows<std::invalid_argument>([&]() { (void)ImuPropagator(bad_noise); },
                                       "negative noise density is rejected by the constructor");
    checkThrows<std::invalid_argument>(
        []() { (void)ImuPropagator(ImuNoiseParams(), Vec3(0.0, 0.0, std::nan(""))); },
        "non-finite gravity is rejected by the constructor");
  }
}

void test_imu_finite_difference_F() {
  section("IMU: 15x15 error-state F vs central finite differences");
  std::mt19937_64 rng = makeRng(0x1A03ull);
  const ImuPropagator prop(ImuNoiseParams(), gravityVector(GravityConvention::kZUp));

  struct Case {
    double dt;
    double gyro_scale;
    double accel_scale;
    std::string label;
  };
  const std::vector<Case> cases = {
      {0.005, 0.6, 3.0, "dt=5ms"},
      {0.02, 1.0, 5.0, "dt=20ms"},
      {0.1, 2.0, 8.0, "dt=100ms"},
      {0.02, 6.0, 12.0, "dt=20ms, fast rotation (~0.12 rad/step)"},
      {0.05, 0.0, 4.0, "dt=50ms, zero angular rate"},
  };
  double worst_all = 0.0;
  for (const Case& c : cases) {
    ImuState x0 = randomImuState(rng);
    ImuSample s0, s1;
    fillRandomImuSamples(rng, 7.5, c.dt, s0, s1, c.gyro_scale, c.accel_scale);
    const ImuState nominal_out = prop.integrate(x0, s0, s1);
    const Mat15 F_analytic = prop.computeF(x0, s0, s1);

    const double eps = 1e-6;
    Mat15 F_fd;
    for (int i = 0; i < kImuStateDim; ++i) {
      Vec15 e = Vec15::Zero();
      e(i) = eps;
      const ImuState xp = imu::applyErrorState(x0, ImuError::fromVector(e));
      const ImuState xm = imu::applyErrorState(x0, ImuError::fromVector(-e));
      const ImuError ep = imu::errorState(prop.integrate(xp, s0, s1), nominal_out);
      const ImuError em = imu::errorState(prop.integrate(xm, s0, s1), nominal_out);
      F_fd.col(i) = (ep.toVector() - em.toVector()) / (2.0 * eps);
    }
    const double err = matrixMaxAbsDiff(F_analytic, F_fd);
    worst_all = std::max(worst_all, err);
    check(err < 1e-6, "F == discrete midpoint Jacobian for " + c.label + " (max abs err " +
                          sci(err) + ")");

    // Structural blocks that must be exact / zero by derivation.
    const double structure_err = std::max(
        {matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxP, kIdxP), Mat3::Identity()),
         matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxV, kIdxV), Mat3::Identity()),
         matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxBg, kIdxBg), Mat3::Identity()),
         matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxBa, kIdxBa), Mat3::Identity()),
         matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxTheta, kIdxTheta), so3::exp(0.5 * (s0.gyro + s1.gyro) * c.dt - x0.bg * c.dt).transpose())});
    check(structure_err < 1e-12, "F block structure exact for " + c.label + " (max " +
                                     sci(structure_err) + ")");
    if (c.label == "dt=20ms") {
      const Vec3 phi = (0.5 * (s0.gyro + s1.gyro) - x0.bg) * c.dt;
      check(matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxP, kIdxV), c.dt * Mat3::Identity()) < 1e-15 &&
                matrixMaxAbsDiff(F_analytic.block<3, 3>(kIdxTheta, kIdxBg),
                                 -so3::rightJacobian(phi) * c.dt) < 1e-15,
            "F has closed-form blocks: F[p,v]=dt*I and F[theta,bg]=-Jr(phi)*dt");
    }
  }
  check(worst_all < 1e-6, "all 15 columns of F agree with finite differences across 5 cases (worst " +
                              sci(worst_all) + ")");

  // F reported by propagate() must equal computeF().
  ImuState x0 = randomImuState(rng);
  ImuSample s0, s1;
  fillRandomImuSamples(rng, 0.0, 0.01, s0, s1);
  const Mat15 P0 = Mat15::Identity() * 0.01;
  const auto res = prop.propagate(x0, P0, s0, s1);
  check(matrixMaxAbsDiff(res.F, prop.computeF(x0, s0, s1)) == 0.0,
        "propagate().F equals computeF() exactly");
  check((res.state.p - prop.integrate(x0, s0, s1).p).norm() == 0.0 &&
            matrixMaxAbsDiff(res.state.R, prop.integrate(x0, s0, s1).R) == 0.0,
        "propagate().state equals integrate() exactly");
}

void test_imu_Q_and_P() {
  section("IMU: discrete Q model and P = F P F^T + Q");
  std::mt19937_64 rng = makeRng(0x1A04ull);

  ImuNoiseParams noise;
  noise.gyro_noise_density = 0.012;
  noise.accel_noise_density = 0.15;
  noise.gyro_bias_random_walk = 0.0008;
  noise.accel_bias_random_walk = 0.007;
  const ImuPropagator prop(noise, gravityVector(GravityConvention::kZUp));

  for (const double dt : {0.005, 0.02}) {
    const Mat15 Q = prop.computeQ(dt);
    const double qg = noise.gyro_noise_density * noise.gyro_noise_density;
    const double qa = noise.accel_noise_density * noise.accel_noise_density;
    const double qbg = noise.gyro_bias_random_walk * noise.gyro_bias_random_walk;
    const double qba = noise.accel_bias_random_walk * noise.accel_bias_random_walk;
    Mat15 expected = Mat15::Zero();
    const Mat3 I = Mat3::Identity();
    expected.block<3, 3>(kIdxP, kIdxP) = (qa * dt * dt * dt / 8.0) * I;
    expected.block<3, 3>(kIdxP, kIdxV) = (qa * dt * dt / 4.0) * I;
    expected.block<3, 3>(kIdxV, kIdxP) = (qa * dt * dt / 4.0) * I;
    expected.block<3, 3>(kIdxV, kIdxV) = (qa * dt / 2.0) * I;
    expected.block<3, 3>(kIdxTheta, kIdxTheta) = (qg * dt / 2.0) * I;
    expected.block<3, 3>(kIdxBg, kIdxBg) = (qbg * dt) * I;
    expected.block<3, 3>(kIdxBa, kIdxBa) = (qba * dt) * I;
    const double qerr = matrixMaxAbsDiff(Q, expected);
    check(qerr < 1e-15, "computeQ formula for dt=" + std::to_string(dt) + " s (max diff " + sci(qerr) + ")");
    check(symmetricMatrixAbsDiff(Q) == 0.0, "Q is exactly symmetric (dt=" + std::to_string(dt) + ")");
    check(minEigenvalue(Q) >= -1e-18, "Q is PSD to roundoff (dt=" + std::to_string(dt) + ", min eig " +
                                          sci(minEigenvalue(Q)) + ")");
  }

  // Zero noise gives exactly zero Q and zero extra covariance.
  {
    const ImuPropagator clean(ImuNoiseParams(), gravityVector(GravityConvention::kZUp));
    check(clean.computeQ(0.01).isZero(0.0), "zero noise densities -> Q == 0");
    const ImuState x = randomImuState(rng);
    ImuSample s0, s1;
    fillRandomImuSamples(rng, 1.0, 0.01, s0, s1);
    Mat15 P0 = Mat15::Zero();
    for (int i = 0; i < kImuStateDim; ++i) P0(i, i) = 0.01 + 0.02 * i;
    const auto res = clean.propagate(x, P0, s0, s1);
    const Mat15 expected = res.F * P0 * res.F.transpose();
    check(matrixMaxAbsDiff(res.P, expected) < 1e-13 * (1.0 + expected.cwiseAbs().maxCoeff()),
          "zero-noise P_new == F P F^T (max diff " + sci(matrixMaxAbsDiff(res.P, expected)) + ")");
  }

  // P0 = 0 gives exactly Q (up to roundoff).
  {
    const ImuState x = randomImuState(rng);
    ImuSample s0, s1;
    fillRandomImuSamples(rng, 1.0, 0.01, s0, s1);
    const Mat15 Q = prop.computeQ(0.01);
    const auto res = prop.propagate(x, Mat15::Zero(), s0, s1);
    check(matrixMaxAbsDiff(res.P, Q) < 1e-14, "P0 == 0 -> P_new == Q (max diff " +
                                                  sci(matrixMaxAbsDiff(res.P, Q)) + ")");
  }

  // General random SPD P0: P_new == F P0 F^T + Q; symmetric; PSD.
  double max_identity_err = 0.0;
  double min_eig_all = std::numeric_limits<double>::infinity();
  double max_asym = 0.0;
  for (int trial = 0; trial < 8; ++trial) {
    Mat15 A;
    for (int r = 0; r < kImuStateDim; ++r)
      for (int c = 0; c < kImuStateDim; ++c) A(r, c) = randomVector(rng, 1.0)(0);
    const Mat15 P0 = (A * A.transpose()) / static_cast<double>(kImuStateDim) * 0.01 + Mat15::Identity() * 1e-6;
    const ImuState x = randomImuState(rng);
    ImuSample s0, s1;
    fillRandomImuSamples(rng, 4.0 + trial, 0.01, s0, s1);
    const auto res = prop.propagate(x, P0, s0, s1);
    const Mat15 expected = res.F * P0 * res.F.transpose() + res.Q;
    max_identity_err = std::max(max_identity_err, matrixMaxAbsDiff(res.P, expected));
    max_asym = std::max(max_asym, symmetricMatrixAbsDiff(res.P));
    min_eig_all = std::min(min_eig_all, minEigenvalue(res.P));
    if (!(res.P.allFinite())) min_eig_all = -1e9;
  }
  check(max_identity_err < 1e-12 * 100.0, "P_new == F P0 F^T + Q for 8 random SPD priors (max diff " +
                                                sci(max_identity_err) + ")");
  check(max_asym < 1e-15, "predicted P is symmetric to roundoff (max asym " + sci(max_asym) + ")");
  check(min_eig_all > -1e-12, "predicted P is PSD across random priors (min eig " + sci(min_eig_all) + ")");
}

void test_imu_monte_carlo_covariance() {
  section("IMU: nonlinear Monte Carlo covariance vs F/Q/P");

  ImuNoiseParams noise;
  noise.gyro_noise_density = 0.01;       // rad/s/sqrt(Hz)
  noise.accel_noise_density = 0.10;      // m/s^2/sqrt(Hz)
  noise.gyro_bias_random_walk = 0.0005;  // rad/s/sqrt(s)
  noise.accel_bias_random_walk = 0.005;  // m/s^2/sqrt(s)
  const ImuPropagator prop(noise, gravityVector(GravityConvention::kZUp));

  constexpr int kSamples = 6000;
  constexpr int kSteps = 20;
  constexpr double kDt = 0.005;

  // Prior error distribution (std per axis) at t=0.
  const double p_std = 0.003;
  const double v_std = 0.004;
  const double th_std = 0.0015;
  const double bg_std = 0.0003;
  const double ba_std = 0.003;
  Mat15 P0 = Mat15::Zero();
  P0.diagonal() << p_std * p_std, p_std * p_std, p_std * p_std, v_std * v_std, v_std * v_std,
      v_std * v_std, th_std * th_std, th_std * th_std, th_std * th_std, bg_std * bg_std,
      bg_std * bg_std, bg_std * bg_std, ba_std * ba_std, ba_std * ba_std, ba_std * ba_std;

  // Nominal start state (deliberately non-trivial orientation/velocity).
  ImuState nominal0;
  nominal0.p = Vec3(0.2, -0.3, 0.1);
  nominal0.v = Vec3(0.1, -0.05, 0.02);
  nominal0.R = so3::exp(Vec3(0.2, -0.1, 0.3));
  nominal0.bg = Vec3::Zero();
  nominal0.ba = Vec3::Zero();

  // Smooth true body motion: constant rate and constant body specific force.
  const Vec3 omega_true(0.7, -0.5, 0.9);
  const Vec3 f_true(0.6, -0.4, 1.5);

  std::mt19937_64 rng = makeRng(0xD1A1ull);
  std::normal_distribution<double> nd(0.0, 1.0);
  const double gyro_sample_std = noise.gyro_noise_density / std::sqrt(kDt);
  const double accel_sample_std = noise.accel_noise_density / std::sqrt(kDt);
  const double bg_step_std = noise.gyro_bias_random_walk * std::sqrt(kDt);
  const double ba_step_std = noise.accel_bias_random_walk * std::sqrt(kDt);
  const Eigen::LLT<Mat15> llt(P0);
  const Mat15 sqrtP0 = llt.matrixL();

  Vec15 sum_e = Vec15::Zero();
  Mat15 sum_ee = Mat15::Zero();
  Mat15 sum_P = Mat15::Zero();
  for (int sample = 0; sample < kSamples; ++sample) {
    Vec15 z0;
    for (int i = 0; i < kImuStateDim; ++i) z0(i) = nd(rng);
    const Vec15 delta0 = sqrtP0 * z0;
    ImuState x_true = imu::applyErrorState(nominal0, ImuError::fromVector(delta0));
    ImuState x_nom = nominal0;
    Mat15 P = P0;
    Vec3 bg_true = x_true.bg;
    Vec3 ba_true = x_true.ba;

    for (int k = 0; k < kSteps; ++k) {
      const double t = k * kDt;
      ImuSample s0_true, s1_true;
      s0_true.timestamp = t;
      s1_true.timestamp = t + kDt;
      s0_true.gyro = s1_true.gyro = omega_true + bg_true;
      s0_true.accel = s1_true.accel = f_true + ba_true;

      ImuSample s0 = s0_true;
      ImuSample s1 = s1_true;
      for (int a = 0; a < 3; ++a) {
        s0.gyro(a) += nd(rng) * gyro_sample_std;
        s1.gyro(a) += nd(rng) * gyro_sample_std;
        s0.accel(a) += nd(rng) * accel_sample_std;
        s1.accel(a) += nd(rng) * accel_sample_std;
      }

      const ImuState x_true_next = prop.integrate(x_true, s0_true, s1_true);
      const auto step = prop.propagate(x_nom, P, s0, s1);
      x_nom = step.state;
      P = step.P;

      // Bias random walk after the step (the step's samples use the bias at
      // its start, exactly matching the linearised F/Q derivation).
      for (int a = 0; a < 3; ++a) {
        bg_true(a) += nd(rng) * bg_step_std;
        ba_true(a) += nd(rng) * ba_step_std;
      }
      x_true = x_true_next;
      x_true.bg = bg_true;
      x_true.ba = ba_true;
    }

    const Vec15 e = imu::errorState(x_true, x_nom).toVector();
    sum_e += e;
    sum_ee.noalias() += e * e.transpose();
    sum_P += P;
  }

  const Vec15 mean = sum_e / static_cast<double>(kSamples);
  Mat15 empirical = sum_ee / static_cast<double>(kSamples) - mean * mean.transpose();
  empirical = 0.5 * (empirical + empirical.transpose());
  const Mat15 predicted = sum_P / static_cast<double>(kSamples);

  struct Block {
    const char* name;
    int idx;
  };
  const std::vector<Block> blocks = {{"position", kIdxP},
                                     {"velocity", kIdxV},
                                     {"attitude", kIdxTheta},
                                     {"gyro bias", kIdxBg},
                                     {"accel bias", kIdxBa}};
  std::cout << "[INFO] Monte Carlo N=" << kSamples << ", steps=" << kSteps << ", dt=" << kDt
            << " s (T=" << (kSteps * kDt) << " s)\n";
  double worst_rel = 0.0;
  for (const Block& b : blocks) {
    const Mat3 emp_blk = empirical.block<3, 3>(b.idx, b.idx);
    const Mat3 pred_blk = predicted.block<3, 3>(b.idx, b.idx);
    const double emp_rms = std::sqrt(std::max(0.0, emp_blk.trace() / 3.0));
    const double pred_rms = std::sqrt(std::max(0.0, pred_blk.trace() / 3.0));
    const double rel = std::abs(emp_rms - pred_rms) / std::max(pred_rms, 1e-30);
    worst_rel = std::max(worst_rel, rel);
    std::cout << "[INFO]   " << std::setw(10) << std::left << b.name << " RMS std: predicted "
              << sci(pred_rms) << "  empirical " << sci(emp_rms) << "  rel.err "
              << std::fixed << std::setprecision(2) << (100.0 * rel) << "%\n"
              << std::right << std::defaultfloat;
    check(rel < 0.15, std::string("Monte Carlo ") + b.name + " covariance matches prediction (rel.err " +
                          sci(rel, 2) + ")");
  }
  const double trace_pred = predicted.trace();
  const double trace_emp = empirical.trace();
  const double trace_rel = std::abs(trace_emp - trace_pred) / trace_pred;
  check(trace_rel < 0.12, "Monte Carlo total covariance trace matches prediction (emp " +
                              sci(trace_emp) + ", pred " + sci(trace_pred) + ", rel " + sci(trace_rel) + ")");
  check(minEigenvalue(empirical) > -1e-14, "empirical covariance is PSD (min eig " + sci(minEigenvalue(empirical)) + ")");
  check(worst_rel < 0.15, "all five covariance blocks within 15% of the nonlinear Monte Carlo (worst " +
                              sci(worst_rel) + ")");

  // The p-v cross covariance is a non-trivial check of the coupled F/Q
  // propagation (midpoint position/velocity noise coupling).
  const double pv_emp = empirical(kIdxP, kIdxV);
  const double pv_pred = predicted(kIdxP, kIdxV);
  const double pv_rel = std::abs(pv_emp - pv_pred) / std::max(std::abs(pv_pred), 1e-30);
  check(pv_emp > 0.0 && pv_rel < 0.25,
        "Monte Carlo p-v cross covariance has the predicted sign/magnitude (emp " + sci(pv_emp) +
            ", pred " + sci(pv_pred) + ", rel " + sci(pv_rel) + ")");
}

// ===========================================================================
// ikd-Tree
// ===========================================================================

using MapTree = xunjing::slam::map::IKDTree;
using MapNeighbor = xunjing::slam::map::IKDTreeNeighbor;

std::vector<MapNeighbor> bruteKNearest(const std::map<MapTree::Id, Vec3>& active,
                                       const Vec3& query, std::size_t k) {
  std::vector<MapNeighbor> out;
  out.reserve(active.size());
  for (const auto& kv : active) {
    MapNeighbor n;
    n.id = kv.first;
    n.point = kv.second;
    n.dist2 = (kv.second - query).squaredNorm();
    out.push_back(n);
  }
  std::sort(out.begin(), out.end(), [](const MapNeighbor& a, const MapNeighbor& b) {
    if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
    return a.id < b.id;
  });
  if (out.size() > k) out.resize(k);
  return out;
}

bool neighborsMatch(const std::vector<MapNeighbor>& got, const std::vector<MapNeighbor>& want,
                    double& max_dist_err, std::string& detail) {
  if (got.size() != want.size()) {
    detail = "size mismatch: got " + std::to_string(got.size()) + ", want " +
             std::to_string(want.size());
    return false;
  }
  for (std::size_t i = 0; i < got.size(); ++i) {
    if (got[i].id != want[i].id) {
      detail = "id mismatch at rank " + std::to_string(i) + ": got " + std::to_string(got[i].id) +
               ", want " + std::to_string(want[i].id);
      return false;
    }
    const double tol = 1e-9 * std::max(1.0, std::abs(want[i].dist2));
    const double derr = std::abs(got[i].dist2 - want[i].dist2);
    max_dist_err = std::max(max_dist_err, derr);
    if (!(derr <= tol)) {
      detail = "distance mismatch at rank " + std::to_string(i) + ": got " +
               std::to_string(got[i].dist2) + ", want " + std::to_string(want[i].dist2);
      return false;
    }
    if ((got[i].point - want[i].point).norm() > 1e-12) {
      detail = "point mismatch at rank " + std::to_string(i);
      return false;
    }
  }
  return true;
}

struct KnnTally {
  int queries = 0;
  int failed = 0;
  double max_dist_err = 0.0;
  std::string first_failure;
};

void runKnnComparison(const MapTree& tree, const std::map<MapTree::Id, Vec3>& active,
                      const std::vector<Vec3>& queries, const std::vector<std::size_t>& ks,
                      KnnTally& tally) {
  for (std::size_t qi = 0; qi < queries.size(); ++qi) {
    const std::size_t k = ks[qi % ks.size()];
    const auto got = tree.kNearest(queries[qi], k);
    const auto want = bruteKNearest(active, queries[qi], k);
    std::string detail;
    ++tally.queries;
    if (!neighborsMatch(got, want, tally.max_dist_err, detail)) {
      if (tally.failed == 0) {
        tally.first_failure = "query " + std::to_string(qi) + " k=" + std::to_string(k) + ": " +
                              detail + " query=(" + std::to_string(queries[qi](0)) + "," +
                              std::to_string(queries[qi](1)) + "," + std::to_string(queries[qi](2)) +
                              ")";
      }
      ++tally.failed;
    }
  }
}

std::string tallyMessage(const std::string& what, const KnnTally& t) {
  std::ostringstream os;
  os << what << ": " << (t.queries - t.failed) << "/" << t.queries
     << " queries matched brute force (max |dd^2|=" << sci(t.max_dist_err) << ")";
  if (!t.first_failure.empty()) os << " first failure: " << t.first_failure;
  return os.str();
}

std::vector<Vec3> randomQuerySet(std::mt19937_64& rng, std::size_t n, double range,
                                 const std::vector<Vec3>& extra) {
  std::uniform_real_distribution<double> u(-range, range);
  std::vector<Vec3> queries;
  queries.reserve(n + extra.size());
  for (std::size_t i = 0; i < n; ++i) queries.emplace_back(u(rng), u(rng), u(rng));
  for (const Vec3& p : extra) queries.push_back(p);
  return queries;
}

bool sameExact(const Vec3& a, const Vec3& b) {
  return a(0) == b(0) && a(1) == b(1) && a(2) == b(2);
}

bool insideClosedBox(const Vec3& p, const Vec3& low, const Vec3& high) {
  return (p.array() >= low.array()).all() && (p.array() <= high.array()).all();
}

void test_ikd_tree_empty_basics() {
  section("ikd-Tree: empty semantics, validation, known queries, ties, duplicates");
  std::string why;

  MapTree empty;
  check(empty.empty() && empty.size() == 0 && empty.height() == 0,
        "empty tree: size=0, empty(), height=0");
  check(!empty.eraseById(1) && empty.erase(Vec3::Zero()) == 0 &&
            empty.eraseBox(Vec3(-1, -1, -1), Vec3(1, 1, 1)) == 0,
        "empty tree: all erase variants are no-ops");
  check(empty.kNearest(Vec3::Zero(), 0).empty() && empty.kNearest(Vec3::Zero(), 5).empty(),
        "empty tree: kNearest returns empty for k=0 and k>0");
  const auto es = empty.stats();
  check(es.active_points == 0 && es.stored_nodes == 0 && es.deleted_points == 0 && es.height == 0 &&
            es.rebuilds == 0 && es.insertions == 0 && es.erasures == 0,
        "empty tree stats are all zero");
  check(empty.validate(&why), "empty tree passes validate()");

  // Invalid options must be rejected at construction.
  auto bad = MapTree::Options();
  bad.alpha = 0.5;
  checkThrows<std::invalid_argument>([&]() { MapTree t(bad); }, "options: alpha=0.5 rejected");
  bad = MapTree::Options();
  bad.alpha = 1.0;
  checkThrows<std::invalid_argument>([&]() { MapTree t(bad); }, "options: alpha=1.0 rejected");
  bad = MapTree::Options();
  bad.alpha = std::numeric_limits<double>::quiet_NaN();
  checkThrows<std::invalid_argument>([&]() { MapTree t(bad); }, "options: NaN alpha rejected");
  bad = MapTree::Options();
  bad.deleted_rebuild_ratio = -0.1;
  checkThrows<std::invalid_argument>([&]() { MapTree t(bad); }, "options: negative deleted ratio rejected");
  bad = MapTree::Options();
  bad.deleted_rebuild_ratio = 1.01;
  checkThrows<std::invalid_argument>([&]() { MapTree t(bad); }, "options: deleted ratio > 1 rejected");

  // Invalid point/range inputs must be rejected and leave the tree untouched.
  checkThrows<std::invalid_argument>(
      [&]() { MapTree t; t.insert(Vec3(std::nan(""), 0.0, 0.0)); }, "insert(NaN) rejected");
  checkThrows<std::invalid_argument>(
      [&]() { (void)empty.kNearest(Vec3(0.0, std::numeric_limits<double>::infinity(), 0.0), 1); },
      "kNearest(inf query) rejected");
  checkThrows<std::invalid_argument>(
      [&]() {
        MapTree t;
        t.insert(Vec3::Zero());
        (void)t.erase(Vec3(std::nan(""), 0.0, 0.0));
      },
      "erase(NaN) rejected");
  checkThrows<std::invalid_argument>(
      [&]() {
        MapTree t;
        t.eraseBox(Vec3(1, 0, 0), Vec3(0, 1, 1));
      },
      "eraseBox(low > high) rejected");
  checkThrows<std::invalid_argument>(
      [&]() {
        MapTree t;
        t.eraseBox(Vec3(std::nan(""), 0, 0), Vec3(1, 1, 1));
      },
      "eraseBox(NaN) rejected");

  // Known point set + exact brute-force comparison.
  const std::vector<Vec3> pts = {
      Vec3(0, 0, 0),     Vec3(1, 0, 0),    Vec3(-1, 0, 0), Vec3(0, 2, 0), Vec3(0, -2, 0),
      Vec3(0, 0, 3),     Vec3(0, 0, -3),   Vec3(2, 2, 2),  Vec3(-2, -2, -2)};
  MapTree tree;
  std::map<MapTree::Id, Vec3> active;
  for (const Vec3& p : pts) {
    const auto id = tree.insert(p);
    active[id] = p;
  }
  check(tree.size() == pts.size() && tree.stats().stored_nodes == pts.size() &&
            tree.stats().deleted_points == 0 && tree.stats().insertions == pts.size(),
        "insert 9 points: size/stored/insertions consistent");
  check(tree.validate(&why), "tree with 9 known points passes validate()");

  std::vector<Vec3> known_queries = {Vec3(0.1, 0, 0), Vec3(0, 0, 0), Vec3(5, 5, 5),
                                     Vec3(0, 2, 0),   Vec3(-1.5, 0.5, 0.2)};
  KnnTally known_tally;
  runKnnComparison(tree, active, known_queries, {1, 2, 3, 5, 9, 50}, known_tally);
  check(known_tally.failed == 0, tallyMessage("known 9-point tree", known_tally));

  const auto q3 = tree.kNearest(Vec3(0.1, 0, 0), 3);
  check(q3.size() == 3 && q3[0].id == 1 && q3[1].id == 2 && q3[2].id == 3,
        "query near origin returns the 3 nearest ids in exact order");
  std::vector<MapNeighbor> out_param;
  const std::size_t n_out = tree.kNearest(Vec3::Zero(), 4, out_param);
  check(n_out == 4 && out_param.size() == 4 && out_param[0].id == 1,
        "kNearest(query, k, out) overload fills and returns count");
  check(tree.kNearest(Vec3::Zero(), 0).empty(), "kNearest(k=0) returns empty on non-empty tree");
  check(tree.kNearest(Vec3::Zero(), 100).size() == 9, "kNearest(k > size) caps at size()");

  // Batch insert overload.
  MapTree batch;
  const auto batch_ids = batch.insert(pts);
  check(batch_ids.size() == pts.size() && batch.size() == pts.size() && batch.validate(&why),
        "batch insert(points) inserts all points and returns ids");
  check(batch.kNearest(Vec3(0.1, 0, 0), 3).size() == 3,
        "batch-inserted tree answers kNearest identically");

  // Deterministic ties: all six axis points are at squared distance 1 from
  // the origin; (dist2, id) tie-break must return the smallest ids.
  MapTree tie_tree;
  const std::vector<Vec3> tie_pts = {Vec3(1, 0, 0),  Vec3(-1, 0, 0), Vec3(0, 1, 0),
                                     Vec3(0, -1, 0), Vec3(0, 0, 1),  Vec3(0, 0, -1),
                                     Vec3(2, 0, 0),  Vec3(0, 0, 0)};
  for (const Vec3& p : tie_pts) tie_tree.insert(p);
  const auto t3 = tie_tree.kNearest(Vec3::Zero(), 3);
  const auto t6 = tie_tree.kNearest(Vec3::Zero(), 6);
  const auto t8 = tie_tree.kNearest(Vec3::Zero(), 8);
  // id 8 is the origin itself (dist2=0); ids 1..6 tie at dist2=1 (smallest ids
  // win); id 7 is at dist2=4.
  bool tie_ok = t3.size() == 3 && t3[0].id == 8 && t3[1].id == 1 && t3[2].id == 2 &&
                t6.size() == 6 && t6[0].id == 8 && t6[5].id == 5 && t8.size() == 8 &&
                t8[0].id == 8 && t8[1].id == 1 && t8[7].id == 7;
  for (std::size_t i = 1; i < t6.size(); ++i) {
    tie_ok = tie_ok && std::abs(t6[i].dist2 - 1.0) < 1e-15;
  }
  check(tie_ok, "equal-distance ties are resolved by (dist2, id) and boundary boxes are not pruned away");
  check(tie_tree.validate(&why), "tie-tree passes validate()");

  // Duplicate coordinates: erase(point) removes every live copy, ids are unique.
  MapTree dup_tree;
  const Vec3 dup_p(0.25, -0.5, 0.75);
  std::vector<MapTree::Id> dup_ids;
  for (int i = 0; i < 4; ++i) dup_ids.push_back(dup_tree.insert(dup_p));
  const auto other_id = dup_tree.insert(Vec3(3, 3, 3));
  auto dn = dup_tree.kNearest(dup_p, 5);
  check(dn.size() == 5 && dn[0].id == dup_ids[0] && dn[3].id == dup_ids[3] && dn[4].id == other_id,
        "duplicate coordinates are stored as distinct ids and all returned");
  const std::size_t removed_dup = dup_tree.erase(dup_p);
  const auto dn_after = dup_tree.kNearest(dup_p, 5);
  check(removed_dup == 4 && dup_tree.size() == 1 && dup_tree.contains(other_id) &&
            !dup_tree.contains(dup_ids[0]) && dn_after.size() == 1 && dn_after[0].id == other_id,
        "erase(point) lazily removes all 4 duplicates and leaves other points intact");
  check(dup_tree.erase(dup_p) == 0, "erase(point) on absent coordinates returns 0");
  check(dup_tree.validate(&why), "duplicate tree passes validate() after erase");

  // eraseById semantics: false for unknown ids and for already-erased ids.
  MapTree id_tree;
  const auto id1 = id_tree.insert(Vec3(1, 2, 3));
  const auto id2 = id_tree.insert(Vec3(4, 5, 6));
  check(!id_tree.eraseById(999999), "eraseById(unknown) returns false");
  check(id_tree.eraseById(id1) && !id_tree.eraseById(id1) && id_tree.contains(id2) &&
            !id_tree.contains(id1),
        "eraseById removes once and returns false on repeat");
  check(id_tree.validate(&why), "id_tree passes validate() after eraseById");
  check(id_tree.eraseById(id2) && id_tree.empty() && id_tree.validate(&why),
        "erasing the last node empties the tree cleanly");

  // Move construction: source is reset, destination owns the data.
  MapTree moved_from;
  for (int i = 0; i < 30; ++i) moved_from.insert(Vec3(i, -i, 2 * i));
  MapTree moved_to(std::move(moved_from));
  check(moved_from.empty() && moved_from.size() == 0 && moved_to.size() == 30 &&
            moved_to.validate(&why),
        "move construction transfers ownership; moved-from tree is empty and destination valid");
}

void test_ikd_tree_random_knn() {
  section("ikd-Tree: random incremental insertion + brute-force kNN");
  std::mt19937_64 rng = makeRng(0x1B02ull);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  MapTree tree;
  std::map<MapTree::Id, Vec3> active;
  std::vector<Vec3> all_pts;
  all_pts.reserve(1500);
  for (int i = 0; i < 1500; ++i) {
    const Vec3 p(u(rng), u(rng), u(rng));
    const auto id = tree.insert(p);
    active.emplace(id, p);
    all_pts.push_back(p);
  }
  std::string why;
  const auto st = tree.stats();
  check(st.active_points == 1500 && st.stored_nodes == 1500 && st.deleted_points == 0 &&
            st.insertions == 1500 && st.erasures == 0,
        "1500 random inserts: all counters consistent");
  check(st.rebuilds_balance > 0, "random incremental inserts trigger alpha-balance rebuilds (" +
                                     std::to_string(st.rebuilds_balance) + " times)");
  const std::size_t hbound =
      2 * static_cast<std::size_t>(std::ceil(std::log2(1500.0 + 1.0))) + 2;
  check(st.height <= hbound, "height after 1500 random inserts is O(log n): " +
                                 std::to_string(st.height) + " <= " + std::to_string(hbound));
  check(tree.validate(&why), "random 1500-point tree passes validate()");

  // Mixed queries: random volume, exact data points, far-away queries.
  std::vector<Vec3> queries = randomQuerySet(rng, 230, 12.0, {});
  for (int i = 0; i < 40; ++i) queries.push_back(all_pts[(i * 37) % all_pts.size()]);
  queries.push_back(Vec3(40, 40, 40));
  queries.push_back(Vec3(-50, 20, -30));
  queries.push_back(Vec3(0, 0, 0));
  const std::vector<std::size_t> ks = {1, 2, 3, 5, 8, 13, 21, 34, 55, 100, 300, 1500, 2000};
  KnnTally tally;
  runKnnComparison(tree, active, queries, ks, tally);
  check(tally.failed == 0, tallyMessage("random 1500-point kNN vs brute force", tally));
  check(tally.max_dist_err < 1e-12, "squared-distance agreement with brute force within 1e-12 (worst " +
                                        sci(tally.max_dist_err) + ")");
  check(tree.validate(&why), "random tree still valid after 273 queries");

  // Output ordering contract.
  bool sorted_ok = true;
  for (int i = 0; i < 20; ++i) {
    const Vec3 q(u(rng), u(rng), u(rng));
    const auto nb = tree.kNearest(q, 25);
    for (std::size_t j = 1; j < nb.size(); ++j) {
      sorted_ok = sorted_ok && (nb[j - 1].dist2 < nb[j].dist2 ||
                                (nb[j - 1].dist2 == nb[j].dist2 && nb[j - 1].id < nb[j].id));
    }
  }
  check(sorted_ok, "kNearest output is sorted ascending by (dist2, id)");
}

void test_ikd_tree_delete_by_id() {
  section("ikd-Tree: lazy deletion by id, tombstone-aware kNN, alpha/deleted rebuilds");
  std::mt19937_64 rng = makeRng(0x1B03ull);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  constexpr int N = 1200;
  MapTree tree;
  std::map<MapTree::Id, Vec3> active;
  std::vector<MapTree::Id> ids;
  ids.reserve(N);
  std::vector<Vec3> pts;
  pts.reserve(N);
  for (int i = 0; i < N; ++i) {
    const Vec3 p(u(rng), u(rng), u(rng));
    const auto id = tree.insert(p);
    active.emplace(id, p);
    ids.push_back(id);
    pts.push_back(p);
  }
  std::shuffle(ids.begin(), ids.end(), rng);
  constexpr int kDelete = 420;
  bool all_erased = true;
  for (int i = 0; i < kDelete; ++i) {
    const auto id = ids[static_cast<std::size_t>(i)];
    if (!tree.eraseById(id)) all_erased = false;
    if (active.erase(id) != 1) all_erased = false;
  }
  check(all_erased, "eraseById returned true for all 420 selected live ids");
  const auto st = tree.stats();
  check(tree.size() == N - kDelete && tree.size() == active.size() && st.erasures == kDelete,
        "after 420 lazy deletes: size()/active-map/erasure counter agree (" +
            std::to_string(tree.size()) + " live)");
  check(st.stored_nodes == tree.size() + st.deleted_points,
        "stored_nodes == active_points + deleted_points (" + std::to_string(st.stored_nodes) +
            " = " + std::to_string(tree.size()) + " + " + std::to_string(st.deleted_points) + ")");
  check(st.rebuilds_deleted > 0,
        "tombstone-ratio rebuilds fired during eraseById (" + std::to_string(st.rebuilds_deleted) +
            " deleted-reason, " + std::to_string(st.rebuilds_balance) + " balance-reason)");
  check(st.height <= 2 * static_cast<std::size_t>(std::ceil(std::log2(static_cast<double>(N) + 1.0))) + 2,
        "height stays O(log n) after deletions: " + std::to_string(st.height));
  std::string why;
  check(tree.validate(&why), "tree with tombstones passes validate(): " + why);

  // Repeat deletion on tombstones / unknown ids must not change anything.
  bool repeat_ok = true;
  for (int i = 0; i < 40; ++i) {
    if (tree.eraseById(ids[static_cast<std::size_t>(i)])) repeat_ok = false;
    if (tree.eraseById(900000 + i)) repeat_ok = false;
  }
  check(repeat_ok && tree.size() == active.size() && tree.stats().erasures == kDelete,
        "erasing tombstones / unknown ids again returns false and does not alter size or counters");

  // A query that returns more than the number of live points must cap at live count
  // and never include tombstones.
  std::vector<Vec3> queries = randomQuerySet(rng, 130, 12.0, {});
  for (int i = 0; i < 20; ++i) queries.push_back(pts[static_cast<std::size_t>(i * 53 % N)]);
  const std::vector<std::size_t> ks = {1, 3, 7, 15, 40, 100, 400, 780, 900, 5000};
  KnnTally tally;
  runKnnComparison(tree, active, queries, ks, tally);
  check(tally.failed == 0, tallyMessage("tombstone-aware kNN vs brute force (150 queries)", tally));
  check(tree.validate(&why), "tree still valid after tombstone queries");

  // Delete everything remaining by id; the tree must become empty and reusable.
  std::vector<MapTree::Id> remaining;
  for (const auto& kv : active) remaining.push_back(kv.first);
  bool erase_all_ok = true;
  for (const auto id : remaining) erase_all_ok = erase_all_ok && tree.eraseById(id);
  check(erase_all_ok && tree.empty() && tree.size() == 0 && tree.kNearest(Vec3::Zero(), 5).empty(),
        "erasing all remaining ids empties the tree; kNearest returns empty");
  check(tree.validate(&why), "fully erased tree passes validate()");
  const auto new_id = tree.insert(Vec3(7, 8, 9));
  check(new_id > ids.back() && tree.size() == 1 && tree.validate(&why),
        "tree is reusable after full erase and ids remain monotonic");
}

void test_ikd_tree_bulk_erase() {
  section("ikd-Tree: erase(point), eraseBox, boundaries and reuse");
  std::mt19937_64 rng = makeRng(0x1B04ull);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  std::string why;

  // ---- erase(point) over unique random points -----------------------------
  {
    constexpr int N = 500;
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    std::vector<MapTree::Id> ids;
    std::vector<Vec3> pts;
    for (int i = 0; i < N; ++i) {
      const Vec3 p(u(rng), u(rng), u(rng));
      const auto id = tree.insert(p);
      active.emplace(id, p);
      ids.push_back(id);
      pts.push_back(p);
    }
    std::vector<int> order(N);
    std::iota(order.begin(), order.end(), 0);
    std::shuffle(order.begin(), order.end(), rng);
    bool unique_erase_ok = true;
    for (int i = 0; i < 60; ++i) {
      const int idx = order[static_cast<std::size_t>(i)];
      const std::size_t removed = tree.erase(pts[static_cast<std::size_t>(idx)]);
      if (removed != 1) unique_erase_ok = false;
      active.erase(ids[static_cast<std::size_t>(idx)]);
    }
    check(unique_erase_ok && tree.size() == N - 60 && tree.size() == active.size(),
          "erase(point) returned 1 for each of 60 unique points; active count matches");
    check(tree.erase(pts[static_cast<std::size_t>(order[0])]) == 0,
          "erase(point) on an already-erased point returns 0");
    check(tree.validate(&why), "tree passes validate() after coordinate erasures: " + why);
    KnnTally tally;
    std::vector<Vec3> queries = randomQuerySet(rng, 70, 12.0, {});
    runKnnComparison(tree, active, queries, {1, 2, 5, 11, 30, 100, 440, 600}, tally);
    check(tally.failed == 0, tallyMessage("kNN after erase(point) vs brute force", tally));
  }

  // ---- eraseBox on a random cloud -----------------------------------------
  {
    constexpr int N = 800;
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    for (int i = 0; i < N; ++i) {
      const Vec3 p(u(rng), u(rng), u(rng));
      const auto id = tree.insert(p);
      active.emplace(id, p);
    }
    const Vec3 low(-3.0, -2.0, -1.0);
    const Vec3 high(2.0, 4.0, 1.0);
    std::size_t expected_removed = 0;
    for (auto it = active.begin(); it != active.end();) {
      if (insideClosedBox(it->second, low, high)) {
        it = active.erase(it);
        ++expected_removed;
      } else {
        ++it;
      }
    }
    const std::size_t removed = tree.eraseBox(low, high);
    check(expected_removed > 0 && removed == expected_removed && tree.size() == active.size(),
          "eraseBox removed exactly the brute-force in-box points (" + std::to_string(removed) +
              " of " + std::to_string(N) + ")");
    check(tree.eraseBox(low, high) == 0, "eraseBox of an already empty region returns 0");
    check(tree.validate(&why), "tree passes validate() after eraseBox: " + why);
    KnnTally tally;
    std::vector<Vec3> queries = randomQuerySet(rng, 90, 12.0, {low, high});
    runKnnComparison(tree, active, queries, {1, 3, 9, 27, 70, 200, 500, 900}, tally);
    check(tally.failed == 0, tallyMessage("kNN after eraseBox vs brute force", tally));
  }

  // ---- Closed boundary semantics ------------------------------------------
  {
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    const std::vector<Vec3> pts = {Vec3(-1, 0, 0), Vec3(1, 0, 0),  Vec3(0, -1, 0),
                                   Vec3(0, 1, 0),  Vec3(0, 0, -1), Vec3(0, 0, 1),
                                   Vec3(2, 0, 0),  Vec3(-2, 0, 0), Vec3(0, 0, 0)};
    for (const Vec3& p : pts) active[tree.insert(p)] = p;
    const std::size_t removed = tree.eraseBox(Vec3(-1, -1, -1), Vec3(1, 1, 1));
    check(removed == 7 && tree.size() == 2 && tree.contains(7) && tree.contains(8) &&
              !tree.contains(1) && !tree.contains(9),
          "eraseBox is inclusive on all six faces: 7 boundary/interior points removed, ±2 kept");
  }

  // ---- Box covering everything, then reuse --------------------------------
  {
    MapTree tree;
    for (int i = 0; i < 120; ++i) tree.insert(Vec3(u(rng), u(rng), u(rng)));
    const std::size_t n = tree.eraseBox(Vec3(-1e6, -1e6, -1e6), Vec3(1e6, 1e6, 1e6));
    check(n == 120 && tree.empty() && tree.kNearest(Vec3::Zero(), 3).empty() && tree.validate(&why),
          "eraseBox covering the whole cloud removes all 120 points and resets the root");
    tree.insert(Vec3(1, 1, 1));
    tree.insert(Vec3(2, 2, 2));
    check(tree.size() == 2 && tree.kNearest(Vec3(1, 1, 1), 1)[0].id == 121 && tree.validate(&why),
          "insert after full eraseBox works and ids remain monotonic");
  }
}

void test_ikd_tree_alpha_balance() {
  section("ikd-Tree: alpha balancing under adversarial sorted insertion");
  std::mt19937_64 rng = makeRng(0x1B05ull);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::string why;

  // Monotone x insertion is an adversarial input for naive kd-trees: every new
  // point goes down the right spine.  Alpha rebuilds must keep the tree shallow.
  {
    constexpr int N = 3000;
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    std::size_t height_checks_max = 0;
    for (int i = 0; i < N; ++i) {
      const Vec3 p(0.01 * i, 0.0, 0.0);
      const auto id = tree.insert(p);
      active.emplace(id, p);
      if (i % 100 == 0) height_checks_max = std::max(height_checks_max, tree.height());
    }
    const auto st = tree.stats();
    const std::size_t hbound =
        2 * static_cast<std::size_t>(std::ceil(std::log2(static_cast<double>(N) + 1.0))) + 2;
    check(st.active_points == N && tree.size() == N && st.stored_nodes == N && st.deleted_points == 0,
          "3000 monotone-x inserts stored without loss");
    check(st.rebuilds_balance > 0 && st.rebuilds_balance == st.rebuilds,
          "monotone-x insertion triggers alpha-balance rebuilds (" +
              std::to_string(st.rebuilds_balance) + " rebuilds)");
    check(st.height <= hbound && height_checks_max <= hbound + 2,
          "alpha rebuilds keep height logarithmic: final " + std::to_string(st.height) +
              ", sampled max " + std::to_string(height_checks_max) + ", bound " +
              std::to_string(hbound));
    check(tree.validate(&why), "sorted-insert tree passes validate() (incl. alpha invariant): " + why);

    // Query correctness on the collinear cloud (queries with off-line offsets).
    std::vector<Vec3> queries;
    for (int i = 0; i < 50; ++i) {
      queries.emplace_back(30.0 * u(rng), 4.0 * (u(rng) - 0.5), 4.0 * (u(rng) - 0.5));
    }
    queries.push_back(Vec3(0.0, 0.0, 0.0));
    queries.push_back(Vec3(29.99, 0.0, 0.0));
    queries.push_back(Vec3(100.0, 0.0, 0.0));
    KnnTally tally;
    runKnnComparison(tree, active, queries, {1, 4, 10, 25, 100, 1000, 2000, 4000}, tally);
    check(tally.failed == 0, tallyMessage("sorted-insert tree kNN vs brute force", tally));
    check(tree.validate(&why), "sorted-insert tree valid after queries");
  }

  // Descending insertion is the symmetric adversarial case.
  {
    constexpr int N = 1500;
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    for (int i = 0; i < N; ++i) {
      const Vec3 p(-0.02 * i, 0.3 * std::sin(0.1 * i), 0.2 * std::cos(0.1 * i));
      active[tree.insert(p)] = p;
    }
    const auto st = tree.stats();
    const std::size_t hbound =
        2 * static_cast<std::size_t>(std::ceil(std::log2(static_cast<double>(N) + 1.0))) + 2;
    check(st.rebuilds_balance > 0 && st.height <= hbound && tree.validate(&why),
          "descending insertion also balanced: height " + std::to_string(st.height) + " <= " +
              std::to_string(hbound) + ", " + std::to_string(st.rebuilds_balance) + " rebuilds");
    KnnTally tally;
    std::vector<Vec3> queries;
    for (int i = 0; i < 24; ++i) queries.emplace_back(-30.0 * u(rng), 4.0 * (u(rng) - 0.5), 4.0 * (u(rng) - 0.5));
    runKnnComparison(tree, active, queries, {1, 5, 17, 60, 300, 1800}, tally);
    check(tally.failed == 0, tallyMessage("descending-insert tree kNN vs brute force", tally));
  }

  // enable_rebuild=false disables all automatic rebuilds; queries still work.
  {
    MapTree::Options opts;
    opts.enable_rebuild = false;
    MapTree tree(opts);
    std::map<MapTree::Id, Vec3> active;
    for (int i = 0; i < 200; ++i) {
      const Vec3 p(0.01 * i, 0.0, 0.0);
      active[tree.insert(p)] = p;
    }
    const auto st = tree.stats();
    check(st.rebuilds == 0 && tree.size() == 200 && tree.validate(&why),
          "enable_rebuild=false: no automatic rebuilds, structure still valid");
    KnnTally tally;
    std::vector<Vec3> queries = randomQuerySet(rng, 20, 2.0, {});
    queries.push_back(Vec3(1.0, 0.0, 0.0));
    runKnnComparison(tree, active, queries, {1, 3, 7, 20, 100}, tally);
    check(tally.failed == 0, tallyMessage("unbalanced tree (rebuild disabled) kNN vs brute force", tally));
  }
}

void test_ikd_tree_lazy_rebuild() {
  section("ikd-Tree: lazy tombstones, manual rebuild compaction, custom rebuild ratio");
  std::mt19937_64 rng = makeRng(0x1B06ull);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  std::string why;

  // With deleted_rebuild_ratio = 1.0 tombstones never trigger cleanup.  This
  // isolates lazy deletion from alpha-balance rebuilds and lets us verify
  // exact stored/deleted counters and manual compaction.
  {
    MapTree::Options opts;
    opts.alpha = 0.75;
    opts.deleted_rebuild_ratio = 1.0;
    MapTree tree(opts);
    std::map<MapTree::Id, Vec3> active;
    std::vector<MapTree::Id> ids;
    for (int i = 0; i < 400; ++i) {
      const Vec3 p(u(rng), u(rng), u(rng));
      const auto id = tree.insert(p);
      active.emplace(id, p);
      ids.push_back(id);
    }
    const auto st0 = tree.stats();
    std::shuffle(ids.begin(), ids.end(), rng);
    bool erase_ok = true;
    for (int i = 0; i < 120; ++i) {
      erase_ok = erase_ok && tree.eraseById(ids[static_cast<std::size_t>(i)]);
      active.erase(ids[static_cast<std::size_t>(i)]);
    }
    const auto st1 = tree.stats();
    check(erase_ok && tree.size() == 280 && active.size() == 280,
          "ratio=1.0: 120 lazy deletes leave 280 live points");
    check(st1.stored_nodes == 400 && st1.deleted_points == 120 && st1.rebuilds == st0.rebuilds,
          "ratio=1.0: tombstones stay physically stored (stored=400, deleted=120) and no auto rebuild fires");
    check(tree.validate(&why), "lazy-tombstone tree (ratio=1.0) passes validate(): " + why);

    KnnTally tally1;
    std::vector<Vec3> queries = randomQuerySet(rng, 70, 12.0, {});
    runKnnComparison(tree, active, queries, {1, 2, 5, 13, 40, 120, 280, 400}, tally1);
    check(tally1.failed == 0, tallyMessage("kNN with 120 tombstones (before compaction)", tally1));
    check(tree.kNearest(Vec3::Zero(), 500).size() == 280,
          "kNearest caps at live size (280) even though 400 physical nodes remain");

    // Manual compaction rebuilds from live points only.
    tree.rebuild();
    const auto st2 = tree.stats();
    bool ids_preserved = true;
    for (const auto& kv : active) ids_preserved = ids_preserved && tree.contains(kv.first);
    check(st2.active_points == 280 && st2.stored_nodes == 280 && st2.deleted_points == 0 &&
              st2.rebuilds_manual == 1 && st2.rebuilds == st1.rebuilds + 1,
          "rebuild(): drops 120 tombstones, stored==live==280, manual rebuild counted");
    check(ids_preserved && tree.validate(&why),
          "rebuild() preserves all live ids and passes validate(): " + why);
    KnnTally tally2;
    runKnnComparison(tree, active, queries, {1, 2, 5, 13, 40, 120, 280, 400}, tally2);
    check(tally2.failed == 0, tallyMessage("kNN after manual compaction", tally2));
    // Tree remains fully functional after compaction.
    const auto new_id = tree.insert(Vec3(0, 0, 0));
    check(tree.size() == 281 && tree.kNearest(Vec3(0, 0, 0), 1)[0].id == new_id &&
              tree.validate(&why),
          "tree accepts new inserts after rebuild() with monotonic id");
  }

  // Default deletion ratio cleans tombstones incrementally; counters must stay
  // consistent and a manual rebuild must still be a valid no-loss compaction.
  {
    MapTree tree;
    std::map<MapTree::Id, Vec3> active;
    std::vector<MapTree::Id> ids;
    for (int i = 0; i < 600; ++i) {
      const Vec3 p(u(rng), u(rng), u(rng));
      const auto id = tree.insert(p);
      active.emplace(id, p);
      ids.push_back(id);
    }
    std::shuffle(ids.begin(), ids.end(), rng);
    for (int i = 0; i < 150; ++i) {
      tree.eraseById(ids[static_cast<std::size_t>(i)]);
      active.erase(ids[static_cast<std::size_t>(i)]);
    }
    const auto st = tree.stats();
    check(st.rebuilds_deleted > 0 && st.stored_nodes == st.active_points + st.deleted_points &&
              tree.size() == 450 && st.active_points == 450,
          "default ratio: deletions launch tombstone-cleanup rebuilds (" +
              std::to_string(st.rebuilds_deleted) + "), counters consistent");
    check(tree.validate(&why), "default-ratio tree passes validate() after mixed deletions: " + why);
    const auto live_before = tree.size();
    const std::size_t stored_before = st.stored_nodes;
    tree.rebuild();
    const auto st2 = tree.stats();
    check(tree.size() == live_before && st2.stored_nodes == live_before && st2.deleted_points == 0 &&
              st2.rebuilds_manual == 1 && stored_before >= live_before,
          "manual rebuild after incremental cleanup is lossless and removes remaining tombstones");
    check(tree.validate(&why), "tree valid after second manual rebuild");
  }
}

void test_ikd_tree_random_differential() {
  section("ikd-Tree: randomized differential test against brute force (mixed ops)");
  std::mt19937_64 rng = makeRng(0x1B07ull);
  std::uniform_real_distribution<double> coord(-6.0, 6.0);
  std::uniform_int_distribution<int> pct(0, 99);

  MapTree::Options opts;
  opts.alpha = 0.78;              // non-default alpha
  opts.deleted_rebuild_ratio = 0.35;  // non-default tombstone ratio
  MapTree tree(opts);
  std::map<MapTree::Id, Vec3> active;

  int failures = 0;
  std::string first_failure;
  auto record_failure = [&](const std::string& msg) {
    if (failures == 0) first_failure = msg;
    ++failures;
  };

  int inserts = 0;
  int erase_id_ops = 0;
  int erase_pt_ops = 0;
  int erase_box_ops = 0;
  int query_ops = 0;
  std::size_t removed_total = 0;
  const std::vector<std::size_t> ks = {0, 1, 2, 3, 7, 15, 40, 200};
  std::string why;

  auto pick_active_point = [&]() -> Vec3 {
    if (active.empty()) return Vec3::Zero();
    auto it = active.begin();
    std::advance(it, static_cast<std::ptrdiff_t>(rng() % active.size()));
    return it->second;
  };

  constexpr int kOps = 1600;
  for (int op = 0; op < kOps; ++op) {
    const int r = pct(rng);
    if (r < 55) {
      Vec3 p;
      if (!active.empty() && pct(rng) < 12) {
        p = pick_active_point();  // duplicate coordinates exercise lazy multiset semantics
      } else {
        p = Vec3(coord(rng), coord(rng), coord(rng));
      }
      const auto id = tree.insert(p);
      if (!active.emplace(id, p).second) record_failure("duplicate id from insert at op " + std::to_string(op));
      ++inserts;
    } else if (r < 77) {
      MapTree::Id target = 1000000 + static_cast<MapTree::Id>(op);
      if (!active.empty() && pct(rng) < 80) {
        auto it = active.begin();
        std::advance(it, static_cast<std::ptrdiff_t>(rng() % active.size()));
        target = it->first;
      }
      const bool expected = active.erase(target) == 1;
      const bool got = tree.eraseById(target);
      if (expected != got) record_failure("eraseById mismatch at op " + std::to_string(op));
      if (expected) ++removed_total;
      ++erase_id_ops;
    } else if (r < 87) {
      Vec3 p;
      if (!active.empty() && pct(rng) < 75) {
        p = pick_active_point();
      } else {
        p = Vec3(coord(rng), coord(rng), coord(rng));
      }
      std::size_t expected = 0;
      for (auto it = active.begin(); it != active.end();) {
        if (sameExact(it->second, p)) {
          it = active.erase(it);
          ++expected;
        } else {
          ++it;
        }
      }
      const std::size_t got = tree.erase(p);
      if (got != expected) record_failure("erase(point) mismatch at op " + std::to_string(op));
      removed_total += expected;
      ++erase_pt_ops;
    } else if (r < 96) {
      const Vec3 center(coord(rng), coord(rng), coord(rng));
      Vec3 half;
      for (int a = 0; a < 3; ++a) half(a) = 0.5 + 2.5 * (static_cast<double>(rng() % 1000) / 1000.0);
      const Vec3 low = center - half;
      const Vec3 high = center + half;
      std::size_t expected = 0;
      for (auto it = active.begin(); it != active.end();) {
        if (insideClosedBox(it->second, low, high)) {
          it = active.erase(it);
          ++expected;
        } else {
          ++it;
        }
      }
      const std::size_t got = tree.eraseBox(low, high);
      if (got != expected) record_failure("eraseBox mismatch at op " + std::to_string(op));
      removed_total += expected;
      ++erase_box_ops;
    }

    // Interleave queries frequently, also after deletions, to exercise
    // tombstone skipping and box pruning against the brute-force set.
    if ((op % 5 == 0) || r >= 96) {
      const Vec3 q(coord(rng) * 1.5, coord(rng) * 1.5, coord(rng) * 1.5);
      const std::size_t k = ks[static_cast<std::size_t>(rng()) % ks.size()];
      const auto got = tree.kNearest(q, k);
      const auto want = bruteKNearest(active, q, k);
      double derr = 0.0;
      std::string detail;
      if (!neighborsMatch(got, want, derr, detail)) {
        record_failure("kNN mismatch at op " + std::to_string(op) + " k=" + std::to_string(k) +
                       ": " + detail);
      }
      ++query_ops;
    }

    if ((op + 1) % 100 == 0) {
      if (!tree.validate(&why)) record_failure("validate failed at op " + std::to_string(op) + ": " + why);
      if (tree.size() != active.size()) {
        record_failure("size mismatch at op " + std::to_string(op) + ": tree " +
                       std::to_string(tree.size()) + " vs map " + std::to_string(active.size()));
      }
    }
  }

  check(failures == 0, "random differential test: " + std::to_string(kOps) + " mixed ops, " +
                           std::to_string(inserts) + " inserts, " + std::to_string(erase_id_ops) +
                           " eraseById, " + std::to_string(erase_pt_ops) + " erase(point), " +
                           std::to_string(erase_box_ops) + " eraseBox, " + std::to_string(query_ops) +
                           " kNN comparisons, 0 failures" +
                           (failures == 0 ? "" : " [first: " + first_failure + "]"));
  check(tree.size() == active.size(), "final tree.size() equals brute-force active count (" +
                                          std::to_string(tree.size()) + ")");
  const auto st = tree.stats();
  check(st.insertions == static_cast<std::uint64_t>(inserts) &&
            st.erasures == static_cast<std::uint64_t>(removed_total),
        "insertion/erasure counters equal brute-force operation totals (" +
            std::to_string(st.insertions) + " inserts, " + std::to_string(st.erasures) + " erased)");
  check(st.stored_nodes == st.active_points + st.deleted_points && st.active_points == active.size(),
        "counter invariant stored == active + deleted holds after random ops (stored " +
            std::to_string(st.stored_nodes) + ", active " + std::to_string(st.active_points) +
            ", deleted " + std::to_string(st.deleted_points) + ")");
  check(tree.validate(&why), "random differential tree passes validate(): " + why);
  check(st.rebuilds > 0 && (st.rebuilds_balance > 0 || st.rebuilds_deleted > 0),
        "random ops exercised rebuilds (balance " + std::to_string(st.rebuilds_balance) +
            ", deleted " + std::to_string(st.rebuilds_deleted) + ", manual " +
            std::to_string(st.rebuilds_manual) + ")");
  std::cout << "[INFO] differential stats: active=" << st.active_points
            << " stored=" << st.stored_nodes << " deleted=" << st.deleted_points
            << " height=" << st.height << " rebuilds=" << st.rebuilds
            << " (balance=" << st.rebuilds_balance << ", deleted=" << st.rebuilds_deleted << ")\n";

  // Final exhaustive query sweep on the resulting mixed/tombstoned tree.
  std::vector<Vec3> final_queries = randomQuerySet(rng, 160, 14.0, {Vec3(0, 0, 0)});
  KnnTally final_tally;
  runKnnComparison(tree, active, final_queries, {1, 2, 4, 9, 20, 60, 180, 600, 5000}, final_tally);
  check(final_tally.failed == 0, tallyMessage("final sweep after mixed ops", final_tally));
}

}  // namespace

int main() {
  std::cout << "Xunjing stereo-inertial core -- Day-1 unit tests\n";
  std::cout << "Compiler: " << __VERSION__ << "\n";
  std::cout << "C++ standard macro: " << __cplusplus << "\n";
  std::cout << "Eigen: " << EIGEN_WORLD_VERSION << "." << EIGEN_MAJOR_VERSION << "."
            << EIGEN_MINOR_VERSION << "\n";

  test_so3_hat_vee();
  test_so3_exp();
  test_so3_log();
  test_so3_jacobians();
  test_so3_projection_and_quaternion();

  test_imu_types_and_retraction();
  test_imu_nominal_midpoint();
  test_imu_finite_difference_F();
  test_imu_Q_and_P();
  test_imu_monte_carlo_covariance();

  test_ikd_tree_empty_basics();
  test_ikd_tree_random_knn();
  test_ikd_tree_delete_by_id();
  test_ikd_tree_bulk_erase();
  test_ikd_tree_alpha_balance();
  test_ikd_tree_lazy_rebuild();
  test_ikd_tree_random_differential();

  std::cout << "\n==================== DAY1 CORE TEST SUMMARY ====================\n";
  std::cout << "TOTAL CHECKS: " << g_checks << "\n";
  std::cout << "PASS: " << g_passed << "\n";
  std::cout << "FAIL: " << g_failed << "\n";
  if (!g_failures.empty()) {
    std::cout << "Failed checks:\n";
    for (const std::string& name : g_failures) std::cout << "  - " << name << "\n";
  }
  std::cout << (g_failed == 0 ? "RESULT: PASS\n" : "RESULT: FAIL\n");
  return g_failed == 0 ? 0 : 1;
}
