//
// test_pipeline.cpp -- automated assertions for the Xunjing stereo-inertial
// research pipeline prototype:
//   * vision::DepthFrontend  (disparity/depth filters, back-projection, voxel)
//   * vision::SGBMDisparity  (OpenCV SGBM wrapper, synthetic texture smoke test)
//   * fusion::fitPointToPlane / associateScan / pointToPlaneJacobian
//   * fusion::IESKF          (predict == core midpoint, update, injection, P)
//   * pipeline::runSynthetic (end-to-end open loop vs closed loop + self-seeded)
//
// Output convention: one "[PASS] <name>" / "[FAIL] <name>" line per assertion,
// optional "[INFO]" lines, and a final "SUMMARY: N passed, M failed" line.
// Exit code 0 iff no failures.  build/pipeline_tests.log is the redirected
// stdout of this binary.
//

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "xunjing/slam/engine.hpp"
#include "xunjing/slam/fusion/ieskf.hpp"
#include "xunjing/slam/fusion/point_to_plane.hpp"
#include "xunjing/slam/imu/imu_propagation.hpp"
#include "xunjing/slam/map/ikd_tree.hpp"
#include "xunjing/slam/math/so3.hpp"
#include "xunjing/slam/vision/depth_frontend.hpp"
#include "xunjing/slam/vision/sgbm_stereo.hpp"

using namespace xunjing::slam;
using namespace xunjing::slam::fusion;
using namespace xunjing::slam::vision;
using namespace xunjing::slam::pipeline;

namespace {

int g_pass = 0;
int g_fail = 0;

void report(bool ok, const std::string& name, const std::string& detail = "") {
  std::cout << (ok ? "[PASS] " : "[FAIL] ") << name;
  if (!detail.empty()) std::cout << " -- " << detail;
  std::cout << "\n";
  if (ok) {
    ++g_pass;
  } else {
    ++g_fail;
  }
}

void info(const std::string& text) { std::cout << "[INFO] " << text << "\n"; }

std::string num(double v, int precision = 5) {
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(precision);
  os << v;
  return os.str();
}

std::string vec(const Vec3& v, int precision = 4) {
  return "(" + num(v.x(), precision) + ", " + num(v.y(), precision) + ", " +
         num(v.z(), precision) + ")";
}

// ---------------------------------------------------------------------------
// T1: depth / disparity front-end
// ---------------------------------------------------------------------------
void testDepthFrontend() {
  StereoCameraModel cam8;
  cam8.width = 8;
  cam8.height = 6;
  cam8.fx = 10.0;
  cam8.fy = 10.0;
  cam8.cx = 3.5;
  cam8.cy = 2.5;
  cam8.baseline = 0.1;  // fx*B = 1.0

  DepthFrontendConfig base;
  base.camera = cam8;
  base.min_disparity = 0.1;
  base.max_disparity = 30.0;
  base.min_depth = 0.5;
  base.max_depth = 4.0;
  base.border = 1;
  base.speckle_diff_threshold = 0.0;
  base.voxel_size = 0.0;

  // (a) Border crop + back-projection of a uniform depth image.
  {
    DepthFrontend fe(base);
    std::vector<float> depth(48, 2.0f);
    DepthFrontendStats st;
    const std::vector<Vec3> pts = fe.pointCloudFromDepth(depth, &st);
    report(pts.size() == 24 && st.valid_pixels == 24,
           "frontend/depth: border=1 keeps 6x4=24 of 48 pixels",
           "points=" + std::to_string(pts.size()) + " valid=" + std::to_string(st.valid_pixels));
    report(st.border_removed == 24 && st.total_pixels == 48,
           "frontend/depth: border_removed=24, total=48",
           "border_removed=" + std::to_string(st.border_removed));
    bool found_center = false;
    for (const Vec3& p : pts) {
      if ((p - Vec3(0.1, 0.1, 2.0)).norm() < 1e-6) found_center = true;
    }
    report(found_center, "frontend/depth: back-projection (u=4,v=3,z=2) -> (0.1,0.1,2.0)",
           "fx=10,cx=3.5,fy=10,cy=2.5");
    bool all_z2 = true;
    for (const Vec3& p : pts) all_z2 = all_z2 && std::abs(p.z() - 2.0) < 1e-6;
    report(all_z2, "frontend/depth: all points keep z=2.0");
  }

  // (b) Invalid (NaN / zero), depth-range filters.
  {
    DepthFrontendConfig c = base;
    c.border = 0;
    DepthFrontend fe(c);
    std::vector<float> depth(48, 2.0f);
    auto idx = [](int u, int v) { return static_cast<std::size_t>(v) * 8 + u; };
    depth[idx(2, 3)] = std::numeric_limits<float>::quiet_NaN();
    depth[idx(0, 0)] = 0.0f;
    depth[idx(4, 3)] = 0.2f;  // below min_depth 0.5
    depth[idx(3, 3)] = 6.0f;  // above max_depth 4.0
    DepthFrontendStats st;
    const std::vector<Vec3> pts = fe.pointCloudFromDepth(depth, &st);
    report(st.invalid_disparity == 2, "frontend/depth: NaN and <=0 are invalid",
           "invalid_disparity=" + std::to_string(st.invalid_disparity));
    report(st.depth_filtered == 2, "frontend/depth: depth range filters 0.2 and 6.0 m",
           "depth_filtered=" + std::to_string(st.depth_filtered));
    report(pts.size() == 44 && st.valid_pixels == 44,
           "frontend/depth: 48 - 2 invalid - 2 out-of-range = 44 points",
           "points=" + std::to_string(pts.size()));
  }

  // (c) Speckle / depth-discontinuity filter (4-neighbourhood): a single 1.0 m
  // spike at (4,3) removes itself and its 4 orthogonal neighbours (5 pixels).
  // Diagonal neighbours only see 2.0 m neighbours, so they stay.
  {
    DepthFrontendConfig c = base;
    c.border = 0;
    c.speckle_diff_threshold = 0.25;
    DepthFrontend fe(c);
    std::vector<float> depth(48, 2.0f);
    depth[3 * 8 + 4] = 1.0f;
    DepthFrontendStats st;
    const std::vector<Vec3> pts = fe.pointCloudFromDepth(depth, &st);
    report(st.speckle_removed == 5 && pts.size() == 43 && st.valid_pixels == 43,
           "frontend/depth: 1 m depth spike removes itself + 4-neighbours (5 pixels)",
           "speckle_removed=" + std::to_string(st.speckle_removed) +
               " points=" + std::to_string(pts.size()));
  }

  // (d) Disparity path: 80x60, fx=55, baseline=0.12 (fx*B=6.6), d=3.3 -> z=2.0.
  {
    DepthFrontendConfig c = defaultSyntheticConfig().frontend;
    c.speckle_diff_threshold = 0.0;
    c.voxel_size = 0.0;
    c.border = 1;
    DepthFrontend fe(c);
    std::vector<float> disp(80 * 60, 3.3f);
    disp[0] = 0.0f;       // invalid, on the border
    disp[30 * 80 + 40] = 30.0f;  // > max_disparity 24
    disp[30 * 80 + 41] = 20.0f;  // z=0.33 < min_depth 0.35
    DepthFrontendStats st;
    const std::vector<Vec3> pts = fe.pointCloudFromDisparity(disp, &st);
    report(st.invalid_disparity == 1 && st.disparity_out_of_range == 1 &&
               st.depth_filtered == 1,
           "frontend/disparity: invalid / out-of-range / depth-filtered counts 1/1/1",
           "invalid=" + std::to_string(st.invalid_disparity) +
               " range=" + std::to_string(st.disparity_out_of_range) +
               " depth=" + std::to_string(st.depth_filtered));
    report(st.border_removed == 275 && pts.size() == 4522 && st.valid_pixels == 4522,
           "frontend/disparity: d=3.3 -> z=2.0; 4522 valid pixels after border/range",
           "border_removed=" + std::to_string(st.border_removed) +
               " points=" + std::to_string(pts.size()));
    bool z_ok = true;
    for (const Vec3& p : pts) z_ok = z_ok && std::abs(p.z() - 2.0) < 1e-5;
    report(z_ok, "frontend/disparity: z=fx*B/d=6.6/3.3=2.0 for all points");
  }

  // (e) Voxel sampling: mean of points in a voxel; deterministic ordering.
  {
    const std::vector<Vec3> in = {Vec3(0.01, 0.01, 0.01), Vec3(0.09, 0.09, 0.09),
                                  Vec3(0.05, 0.05, 0.05), Vec3(-0.01, 0.0, 0.0),
                                  Vec3(0.5, 0.5, 0.5)};
    const std::vector<Vec3> out = voxelDownsample(in, 0.10);
    const bool ok = out.size() == 3 &&
                    (out[0] - Vec3(-0.01, 0.0, 0.0)).norm() < 1e-12 &&
                    (out[1] - Vec3(0.05, 0.05, 0.05)).norm() < 1e-12 &&
                    (out[2] - Vec3(0.5, 0.5, 0.5)).norm() < 1e-12;
    report(ok, "frontend/voxel: 3 points in one 0.1 m voxel -> mean (0.05,0.05,0.05), 3 voxels total",
           "out.size=" + std::to_string(out.size()));
  }

  // (f) Wrong image size must throw.
  {
    DepthFrontend fe(base);
    bool threw = false;
    try {
      std::vector<float> bad(5, 1.0f);
      fe.pointCloudFromDepth(bad);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    report(threw, "frontend: wrong depth image size throws std::invalid_argument");
  }
}

// ---------------------------------------------------------------------------
// T2: SGBM wrapper smoke test on a synthetic textured stereo pair
// ---------------------------------------------------------------------------
void testSgbm() {
#ifdef XUNJING_HAVE_OPENCV
  const int W = 320;
  const int H = 240;
  const double fx = 160.0;
  const double baseline = 0.12;
  const double z_plane = 1.5;
  const double d_true = fx * baseline / z_plane;  // 12.8 px

  auto texture = [](double x, double y) {
    double v = 0.5;
    v += 0.19 * std::sin(0.173 * x + 0.097 * y);
    v += 0.17 * std::sin(-0.113 * x + 0.211 * y + 0.7);
    v += 0.12 * std::sin(0.283 * x - 0.071 * y + 2.0);
    v += 0.10 * std::sin(0.061 * x + 0.157 * y + 4.0);
    v += 0.08 * std::sin(0.331 * x + 0.243 * y + 1.3);
    return v;
  };
  auto toByte = [](double v) {
    const long q = std::lround(255.0 * std::clamp(v, 0.0, 1.0));
    return static_cast<unsigned char>(std::clamp<long>(q, 0, 255));
  };

  // Right(u,v) = texture(u + d, v) => the same world point appears at u_L = u_R + d.
  std::vector<unsigned char> left(static_cast<std::size_t>(W) * H);
  std::vector<unsigned char> right(static_cast<std::size_t>(W) * H);
  for (int v = 0; v < H; ++v) {
    for (int u = 0; u < W; ++u) {
      left[static_cast<std::size_t>(v) * W + u] = toByte(texture(u, v));
      right[static_cast<std::size_t>(v) * W + u] = toByte(texture(u + d_true, v));
    }
  }

  SGBMConfig sc;
  sc.min_disparity = 0;
  sc.num_disparities = 32;
  sc.block_size = 5;
  sc.uniqueness_ratio = 10;
  sc.speckle_window_size = 100;
  sc.speckle_range = 2;
  SGBMDisparity sgbm(sc);
  const std::vector<float> disp = sgbm.compute(left, right, W, H);

  report(disp.size() == static_cast<std::size_t>(W) * H,
         "sgbm: compute returns width*height disparity floats");
  std::vector<float> central;
  central.reserve(200 * 160);
  for (int v = 40; v < H - 40; ++v) {
    for (int u = 40; u < W - 40; ++u) {
      const float d = disp[static_cast<std::size_t>(v) * W + u];
      if (std::isfinite(d) && d > 0.5f) central.push_back(d);
    }
  }
  const double central_pixels = 160.0 * 240.0;
  const double valid_fraction = static_cast<double>(central.size()) / central_pixels;
  double median = 0.0;
  int within_1p5 = 0;
  if (!central.empty()) {
    std::vector<float> sorted = central;
    std::sort(sorted.begin(), sorted.end());
    median = sorted[sorted.size() / 2];
    for (float d : central) {
      if (std::abs(static_cast<double>(d) - d_true) <= 1.5) ++within_1p5;
    }
  }
  const double within_fraction =
      central.empty() ? 0.0 : static_cast<double>(within_1p5) / central.size();
  info("sgbm smoke: expected d=" + num(d_true, 2) + " px, median=" + num(median, 3) +
       " px, valid=" + num(valid_fraction, 3) + ", within 1.5 px=" + num(within_fraction, 3) +
       " (synthetic textured 320x240 plane at z=1.5 m; NOT real imagery)");
  report(valid_fraction > 0.5, "sgbm: >50% central pixels got valid disparity",
         "valid=" + num(valid_fraction, 3));
  report(std::abs(median - d_true) <= 1.0,
         "sgbm: central median disparity within 1 px of 12.8 px",
         "median=" + num(median, 3));
  report(within_fraction > 0.5, "sgbm: >50% valid pixels within 1.5 px of ground truth",
         "fraction=" + num(within_fraction, 3));

  // Feed the SGBM disparity through the shared geometric front-end.
  DepthFrontendConfig fc;
  fc.camera.width = W;
  fc.camera.height = H;
  fc.camera.fx = fx;
  fc.camera.fy = fx;
  fc.camera.cx = (W - 1) * 0.5;
  fc.camera.cy = (H - 1) * 0.5;
  fc.camera.baseline = baseline;
  fc.min_disparity = 0.5;
  fc.max_disparity = 24.0;
  fc.min_depth = 0.35;
  fc.max_depth = 8.0;
  fc.border = 8;
  fc.speckle_diff_threshold = 0.35;
  fc.voxel_size = 0.15;
  DepthFrontend fe(fc);
  DepthFrontendStats st;
  const std::vector<Vec3> pts = fe.pointCloudFromDisparity(disp, &st);
  double med_z = 0.0;
  if (!pts.empty()) {
    std::vector<double> zs;
    zs.reserve(pts.size());
    for (const Vec3& p : pts) zs.push_back(p.z());
    std::sort(zs.begin(), zs.end());
    med_z = zs[zs.size() / 2];
  }
  info("sgbm -> frontend: points=" + std::to_string(pts.size()) +
       " (after voxel 0.15 m), median z=" + num(med_z, 3) + " m (expected 1.5 m)");
  report(pts.size() > 150, "sgbm+frontend: SGBM disparity yields a non-trivial point cloud",
         "points=" + std::to_string(pts.size()));
  report(std::abs(med_z - z_plane) < 0.10, "sgbm+frontend: median point depth near 1.5 m",
         "median_z=" + num(med_z, 3));
#else
  info("sgbm: built without OpenCV (XUNJING_HAVE_OPENCV undefined) -- SGBM test skipped");
#endif
}

// ---------------------------------------------------------------------------
// T3: PCA plane fitting, ikd-Tree association and point-to-plane Jacobian
// ---------------------------------------------------------------------------
std::vector<Vec3> makeFrontoParallelScan(const ImuState& pose, const Mat3& R_bc,
                                         const Vec3& t_bc) {
  // World points on the plane x = 2.0; camera looks roughly along +x.
  std::vector<Vec3> scan;
  for (double y = -0.9; y <= 0.9001; y += 0.12) {
    for (double z = 0.3; z <= 1.7001; z += 0.12) {
      const Vec3 pw(2.0, y, z);
      const Vec3 pc = R_bc.transpose() * (pose.R.transpose() * (pw - pose.p) - t_bc);
      scan.push_back(pc);
    }
  }
  return scan;
}

void testPlaneAndJacobian() {
  const SyntheticConfig cfg = defaultSyntheticConfig();
  const PointToPlaneParams& params = cfg.estimator.plane;

  // (a) Noisy planar cloud -> valid plane fit.
  {
    std::mt19937_64 rng(12345);
    std::normal_distribution<double> nz(0.0, 0.01);
    std::uniform_real_distribution<double> ux(-1.0, 1.0);
    std::vector<map::IKDTree::Neighbor> nb;
    nb.reserve(80);
    for (int i = 0; i < 80; ++i) {
      map::IKDTree::Neighbor n;
      n.id = static_cast<std::uint64_t>(i + 1);
      n.point = Vec3(ux(rng), ux(rng), 1.2 + nz(rng));
      n.dist2 = (n.point - Vec3(0, 0, 1.2)).squaredNorm();
      nb.push_back(n);
    }
    PlaneFit fit;
    const bool ok = fitPointToPlane(nb, params, fit);
    const double align = std::abs(fit.normal.dot(Vec3(0, 0, 1)));
    report(ok && align > 0.999 && (fit.centroid - Vec3(0, 0, 1.2)).norm() < 0.02 &&
               fit.planarity < 0.05,
           "plane/pca: 80 noisy points on z=1.2 fit a unit normal along z",
           "valid=" + std::to_string(ok) + " |n.z|=" + num(align, 6) +
               " planarity=" + num(fit.planarity, 5) + " centroid=" + vec(fit.centroid, 4));
  }

  // (b) Too few points -> invalid.
  {
    std::vector<map::IKDTree::Neighbor> nb(3);
    for (int i = 0; i < 3; ++i) {
      nb[i].id = static_cast<std::uint64_t>(i + 1);
      nb[i].point = Vec3(i, 2 * i, 0.5);
      nb[i].dist2 = 0.0;
    }
    PlaneFit fit;
    const bool ok = fitPointToPlane(nb, params, fit);
    report(!ok, "plane/pca: fewer than min_plane_points=6 rejected");
  }

  // (c) Collinear (+ noise-free) points -> degenerate covariance -> rejected.
  {
    std::vector<map::IKDTree::Neighbor> nb;
    for (int i = 0; i < 20; ++i) {
      const double t = -1.0 + 0.1 * i;
      map::IKDTree::Neighbor n;
      n.id = static_cast<std::uint64_t>(i + 1);
      n.point = Vec3(t, 2 * t, 0.5 * t);
      n.dist2 = 0.0;
      nb.push_back(n);
    }
    PlaneFit fit;
    const bool ok = fitPointToPlane(nb, params, fit);
    report(!ok, "plane/pca: collinear 1-D points rejected (lambda_mid below threshold)",
           "lambda_mid=" + num(fit.lambda_mid, 8));
  }

  // (d) Isotropic 3-D blob -> planarity ~1 -> rejected.
  {
    std::mt19937_64 rng(777);
    std::normal_distribution<double> n01(0.0, 1.0);
    std::vector<map::IKDTree::Neighbor> nb;
    for (int i = 0; i < 80; ++i) {
      map::IKDTree::Neighbor n;
      n.id = static_cast<std::uint64_t>(i + 1);
      n.point = Vec3(n01(rng), n01(rng), n01(rng));
      n.dist2 = 0.0;
      nb.push_back(n);
    }
    PlaneFit fit;
    const bool ok = fitPointToPlane(nb, params, fit);
    report(!ok, "plane/pca: isotropic 3-D blob rejected (not planar)",
           "planarity=" + num(fit.planarity, 3) + " threshold=" + num(params.max_planarity, 2));
  }

  // (e) Jacobian of r(x (+) dx) against central finite differences.
  {
    ImuState x;
    x.p = Vec3(0.3, -0.2, 1.1);
    x.v = Vec3(0.1, 0.2, -0.05);
    x.R = so3::exp(Vec3(0.2, -0.1, 0.7));
    x.bg = Vec3(0.01, -0.02, 0.005);
    x.ba = Vec3(0.05, 0.03, -0.02);
    const Vec3 pc(0.7, -0.4, 2.6);
    const Vec3 b_body = cfg.estimator.R_bc * pc + cfg.estimator.t_bc;
    Vec3 normal(0.3, -0.5, 0.8124);
    normal.normalize();
    const Vec3 q(1.1, 0.4, 1.7);
    auto residual = [&](const ImuState& s) {
      return normal.dot(s.p + s.R * b_body - q);
    };
    const Vec15 J = pointToPlaneJacobian(b_body, normal, x.R);
    double max_err = 0.0;
    const double eps = 1e-6;
    for (int j = 0; j < kImuStateDim; ++j) {
      Vec15 vp = Vec15::Zero();
      Vec15 vm = Vec15::Zero();
      vp(j) = eps;
      vm(j) = -eps;
      const ImuState xp = imu::applyErrorState(x, ImuError::fromVector(vp));
      const ImuState xm = imu::applyErrorState(x, ImuError::fromVector(vm));
      const double numeric = (residual(xp) - residual(xm)) / (2.0 * eps);
      max_err = std::max(max_err, std::abs(numeric - J(j)));
    }
    const bool zero_blocks = J.segment<3>(kIdxV).norm() < 1e-12 &&
                             J.segment<3>(kIdxBg).norm() < 1e-12 &&
                             J.segment<3>(kIdxBa).norm() < 1e-12;
    // Also check the translation block equals the normal and rotation block is b x (R^T n).
    const bool blocks_ok =
        (J.segment<3>(kIdxP) - normal).norm() < 1e-12 &&
        (J.segment<3>(kIdxTheta) - b_body.cross(x.R.transpose() * normal)).norm() < 1e-12;
    report(max_err < 1e-5 && zero_blocks && blocks_ok,
           "plane/jacobian: analytic 15-dim point-to-plane Jacobian == central FD",
           "max_abs_err=" + std::to_string(max_err) + " eps=" + std::to_string(eps));
  }

  // (f) ikd-Tree association at the true pose and at a 5 cm x-shift.
  {
    map::IKDTree tree;
    for (double y = -0.95; y <= 0.9501; y += 0.10) {
      for (double z = 0.25; z <= 1.7501; z += 0.10) {
        tree.insert(Vec3(2.0, y + 0.013, z + 0.021));
      }
    }
    ImuState xt;
    xt.p = Vec3(0.5, 0.0, 0.5);
    xt.R = Mat3::Identity();
    const std::vector<Vec3> scan = makeFrontoParallelScan(xt, cfg.estimator.R_bc, cfg.estimator.t_bc);
    report(scan.size() == 192, "associate: scan grid has 192 camera-frame points",
           "points=" + std::to_string(scan.size()));

    // cameraToWorld must invert makeFrontoParallelScan.
    const Vec3 pw_back = cameraToWorld(scan[0], xt, cfg.estimator.R_bc, cfg.estimator.t_bc);
    report((pw_back - Vec3(2.0, -0.9, 0.3)).norm() < 1e-9,
           "associate: cameraToWorld inverts the camera-frame scan generation",
           "pw=" + vec(pw_back, 5));

    const ScanAssociation a_true =
        associateScan(tree, scan, xt, cfg.estimator.R_bc, cfg.estimator.t_bc, params);
    double max_abs = 0.0;
    double sum_sigma = 0.0;
    for (const auto& c : a_true.correspondences) {
      max_abs = std::max(max_abs, std::abs(c.residual));
      sum_sigma += c.sigma;
    }
    report(a_true.accepted >= 150 && max_abs < 1e-6,
           "associate: true pose gives >=150/192 valid planar correspondences, residual ~ 0",
           "accepted=" + std::to_string(a_true.accepted) +
               " plane_rej=" + std::to_string(a_true.plane_rejected) +
               " gate_rej=" + std::to_string(a_true.gate_rejected) +
               " max|r|=" + std::to_string(max_abs));
    const double mean_sigma =
        a_true.accepted > 0 ? sum_sigma / a_true.accepted : 0.0;
    report(mean_sigma > 0.03 && mean_sigma < 0.10,
           "associate: anisotropic sigma_r model gives mean sigma in [0.03, 0.10] m",
           "mean_sigma=" + num(mean_sigma, 4) + " m");

    ImuState xshift = xt;
    xshift.p.x() += 0.05;
    const ScanAssociation a_shift =
        associateScan(tree, scan, xshift, cfg.estimator.R_bc, cfg.estimator.t_bc, params);
    double mean_abs = 0.0;
    for (const auto& c : a_shift.correspondences) mean_abs += std::abs(c.residual);
    if (!a_shift.correspondences.empty()) {
      mean_abs /= static_cast<double>(a_shift.correspondences.size());
    }
    report(a_shift.accepted >= 150 && mean_abs > 0.04 && mean_abs < 0.06,
           "associate: +5 cm x-shift produces mean |residual| ~ 0.05 m",
           "accepted=" + std::to_string(a_shift.accepted) + " mean|r|=" + num(mean_abs, 4));
  }
}

// ---------------------------------------------------------------------------
// T4: IESKF prediction, single update, state injection, covariance update
// ---------------------------------------------------------------------------
void testIeskf() {
  const SyntheticConfig cfg = defaultSyntheticConfig();
  const ImuState x_init = [] {
    ImuState x;
    x.p = Vec3(0.4, -0.3, 1.1);
    x.v = Vec3(0.1, -0.2, 0.05);
    x.R = so3::exp(Vec3(0.1, -0.05, 0.3));
    x.bg = Vec3(0.001, -0.002, 0.0005);
    x.ba = Vec3(0.01, -0.02, 0.015);
    return x;
  }();

  // (a) One predict step: nominal state matches core integrateMidpoint.
  {
    IESKF est(cfg.estimator);
    est.initialize(x_init);
    ImuSample s0;
    s0.timestamp = 1.0;
    s0.accel = Vec3(0.2, -0.1, 9.9);
    s0.gyro = Vec3(0.05, -0.02, 0.12);
    ImuSample s1;
    s1.timestamp = 1.005;
    s1.accel = Vec3(0.25, 0.05, 9.7);
    s1.gyro = Vec3(0.04, 0.01, 0.15);
    const ImuState expected =
        imu::integrateMidpoint(x_init, s0, s1, cfg.estimator.gravity);
    est.predict(s0, s1);
    const ImuState& got = est.state();
    double diff = 0.0;
    diff = std::max(diff, (got.p - expected.p).cwiseAbs().maxCoeff());
    diff = std::max(diff, (got.v - expected.v).cwiseAbs().maxCoeff());
    diff = std::max(diff, (got.R - expected.R).cwiseAbs().maxCoeff());
    diff = std::max(diff, (got.bg - expected.bg).cwiseAbs().maxCoeff());
    diff = std::max(diff, (got.ba - expected.ba).cwiseAbs().maxCoeff());
    report(diff < 1e-12,
           "ieskf/predict: nominal state equals core integrateMidpoint (max diff < 1e-12)",
           "max_diff=" + std::to_string(diff));
    const Mat15& P = est.covariance();
    const double asym = (P - P.transpose()).cwiseAbs().maxCoeff();
    Eigen::SelfAdjointEigenSolver<Mat15> es(P);
    report(asym < 1e-12 && es.info() == Eigen::Success &&
               es.eigenvalues().minCoeff() > 0.0,
           "ieskf/predict: covariance symmetric positive definite",
           "asym=" + std::to_string(asym) +
               " min_eig=" + std::to_string(es.eigenvalues().minCoeff()));
  }

  // Build the 1-plane map + scan used for the update tests.
  map::IKDTree tree;
  for (double y = -0.95; y <= 0.9501; y += 0.10) {
    for (double z = 0.25; z <= 1.7501; z += 0.10) {
      tree.insert(Vec3(2.0, y + 0.013, z + 0.021));
    }
  }
  ImuState xt;
  xt.p = Vec3(0.5, 0.0, 0.5);
  xt.R = Mat3::Identity();
  xt.v = Vec3::Zero();
  xt.bg = Vec3::Zero();
  xt.ba = Vec3::Zero();
  const std::vector<Vec3> scan =
      makeFrontoParallelScan(xt, cfg.estimator.R_bc, cfg.estimator.t_bc);

  // (b) One tight update: x error 8 cm, yaw error 3 deg -> both shrink.
  {
    IESKF est(cfg.estimator);
    ImuState x_prior = xt;
    x_prior.p += Vec3(0.08, 0.02, -0.01);
    x_prior.R = xt.R * so3::exp(Vec3(0.0, 0.0, 0.03));
    x_prior.v = Vec3(0.05, -0.03, 0.02);
    est.initialize(x_prior);
    const Mat15 P_prior = est.covariance();
    const double trace_prior = P_prior.trace();
    const double x_err_prior = (est.state().p - xt.p).x();

    const UpdateResult r = est.update(scan, tree);
    const ImuState& xp = est.state();
    const double x_err_post = (xp.p - xt.p).x();
    const double rot_err_post =
        so3::log(xt.R.transpose() * xp.R).norm();  // rad, true = I
    const Mat15& P_post = est.covariance();
    const double trace_post = P_post.trace();
    const Mat15 asym = P_post - P_post.transpose();
    Eigen::SelfAdjointEigenSolver<Mat15> es(P_post);
    const double inject_err =
        (imu::errorState(xp, x_prior).toVector() - r.dx).cwiseAbs().maxCoeff();

    report(r.success && r.status == UpdateStatus::kOk,
           "ieskf/update: single update succeeds",
           "status=" + std::string(updateStatusName(r.status)) +
               " iterations=" + std::to_string(r.iterations) +
               " assoc=" + std::to_string(r.associated) +
               " inliers=" + std::to_string(r.inliers));
    report(std::abs(x_err_prior) > 0.07 && std::abs(x_err_post) < 0.01,
           "ieskf/update: x error 0.08 m -> < 0.01 m after one update",
           "before=" + num(x_err_prior, 4) + " after=" + num(x_err_post, 4));
    report(rot_err_post < 0.01,
           "ieskf/update: 0.03 rad yaw error -> < 0.01 rad after one update",
           "after=" + num(rot_err_post, 5) + " rad");
    report(trace_post < trace_prior && P_post(0, 0) < P_prior(0, 0),
           "ieskf/update: posterior covariance trace and P_xx shrink",
           "trace " + num(trace_prior, 5) + " -> " + num(trace_post, 5) +
               ", P_xx " + num(P_prior(0, 0), 5) + " -> " + num(P_post(0, 0), 5));
    report(asym.cwiseAbs().maxCoeff() < 1e-12 && es.info() == Eigen::Success &&
               es.eigenvalues().minCoeff() > 0.0,
           "ieskf/update: posterior covariance symmetric positive definite",
           "min_eig=" + std::to_string(es.eigenvalues().minCoeff()));
    report(inject_err < 1e-7 && r.dp_norm > 0.05 && r.dtheta_norm > 0.02,
           "ieskf/update: state injection x_post = x_prior (+) dx reproduced by errorState()",
           "max|errorState(x_post,x_prior)-dx|=" + std::to_string(inject_err) +
               " |dp|=" + num(r.dp_norm, 4) + " |dtheta|=" + num(r.dtheta_norm, 4));
    report(r.inlier_ratio_associated > 0.9,
           "ieskf/update: >90% of final associations are inliers",
           "inlier/assoc=" + num(r.inlier_ratio_associated, 3));
  }

  // (c) Empty cloud -> rejected cleanly, state and covariance untouched.
  {
    IESKF est(cfg.estimator);
    est.initialize(x_init);
    const ImuState before = est.state();
    const Mat15 P_before = est.covariance();
    const UpdateResult r = est.update({}, tree);
    const double state_diff = (est.state().p - before.p).norm() +
                              (est.state().R - before.R).cwiseAbs().maxCoeff();
    report(!r.success && r.status == UpdateStatus::kTooFewAssociated &&
               state_diff == 0.0 && (est.covariance() - P_before).cwiseAbs().maxCoeff() == 0.0,
           "ieskf/update: empty cloud rejected (too_few_associated), state/P unchanged",
           "status=" + std::string(updateStatusName(r.status)));
    report(est.stats().update_attempts == 1 && est.stats().update_failures == 1 &&
               est.stats().update_successes == 0,
           "ieskf/stats: failed attempt counted");
  }

  // (d) Cloud far away from the map -> no associations -> rejected cleanly.
  {
    IESKF est(cfg.estimator);
    est.initialize(xt);
    std::vector<Vec3> far_cloud;
    for (const Vec3& p : scan) {
      // shift world point by +30 m in y (camera points through R_bc)
      far_cloud.push_back(p + cfg.estimator.R_bc.transpose() * Vec3(0.0, 30.0, 0.0));
    }
    const UpdateResult r = est.update(far_cloud, tree);
    report(!r.success && r.status == UpdateStatus::kTooFewAssociated &&
               est.stats().update_failures == 1,
           "ieskf/update: far-away cloud (no neighbours) rejected cleanly",
           "status=" + std::string(updateStatusName(r.status)) +
               " assoc=" + std::to_string(r.associated));
  }
}

// ---------------------------------------------------------------------------
// T5: end-to-end synthetic closed loop
// ---------------------------------------------------------------------------
void testEndToEnd() {
  SyntheticConfig cfg = defaultSyntheticConfig();
  cfg.seed = 20261227;
  cfg.gt_seeded_map = true;

  const RunResult primary = runSynthetic(cfg, false);
  const RunMetrics& m = primary.metrics;
  info("e2e primary: open RMSE=" + num(m.open_rmse_pos_m, 4) + " m, closed RMSE=" +
       num(m.closed_rmse_pos_m, 4) + " m, closed terminal=" +
       num(m.closed_terminal_pos_err_m, 4) + " m, rot RMSE " +
       num(m.open_rmse_rot_deg, 3) + " -> " + num(m.closed_rmse_rot_deg, 3) +
       " deg; success " + std::to_string(m.update_successes) + "/" +
       std::to_string(m.update_attempts) + "; inlier/cand=" +
       num(m.inlier_ratio_of_candidates, 3) + "; map " +
       std::to_string(m.map_points_first_frame) + " -> " +
       std::to_string(m.map_points_final) + "; runtime=" + num(m.runtime_sec, 2) + " s");

  report(m.imu_samples == 1201 && m.depth_frames == 121 && m.update_attempts == 120,
         "e2e: 6.0 s -> 1201 IMU samples @200 Hz, 121 depth frames @20 Hz, 120 updates",
         "imu=" + std::to_string(m.imu_samples) + " depth=" + std::to_string(m.depth_frames) +
             " updates=" + std::to_string(m.update_attempts));
  report(primary.trajectory.size() == static_cast<std::size_t>(m.imu_samples),
         "e2e: trajectory has one row per IMU sample",
         "rows=" + std::to_string(primary.trajectory.size()));
  report(m.open_terminal_pos_err_m > 0.5,
         "e2e: open-loop pure IMU clearly drifts (terminal > 0.5 m)",
         "open terminal=" + num(m.open_terminal_pos_err_m, 4) + " m");
  report(m.closed_rmse_pos_m < 0.25 * m.open_rmse_pos_m,
         "e2e: closed-loop position RMSE < 25% of open-loop RMSE",
         num(m.closed_rmse_pos_m, 4) + " m vs " + num(m.open_rmse_pos_m, 4) + " m");
  report(m.closed_rmse_pos_after_1s_m < 0.08,
         "e2e: closed-loop position RMSE after 1 s < 0.08 m",
         "rmse=" + num(m.closed_rmse_pos_after_1s_m, 4) + " m");
  report(m.closed_terminal_pos_err_m < 0.08,
         "e2e: closed-loop terminal position error < 0.08 m",
         "terminal=" + num(m.closed_terminal_pos_err_m, 4) + " m");
  report(m.closed_rmse_rot_deg < 1.5 && m.closed_terminal_rot_err_deg < 1.5,
         "e2e: closed-loop attitude RMSE < 1.5 deg and terminal < 1.5 deg",
         "rmse=" + num(m.closed_rmse_rot_deg, 3) + " deg, terminal=" +
             num(m.closed_terminal_rot_err_deg, 3) + " deg");
  report(m.closed_first_update_pos_err_m < 0.08,
         "e2e: first point-to-plane update pulls initial error below 8 cm",
         "after first update=" + num(m.closed_first_update_pos_err_m, 4) + " m (initial " +
             num(m.initial_pos_err_m, 4) + " m)");
  report(m.update_success_ratio >= 0.95,
         "e2e: update success ratio >= 95%",
         std::to_string(m.update_successes) + "/" + std::to_string(m.update_attempts) +
             " = " + num(100.0 * m.update_success_ratio, 1) + "%");
  report(m.inlier_ratio_of_candidates >= 0.50 && m.inlier_ratio_of_associated >= 0.85,
         "e2e: inlier/candidate >= 50% and inlier/associated >= 85%",
         num(100.0 * m.inlier_ratio_of_candidates, 1) + "% / " +
             num(100.0 * m.inlier_ratio_of_associated, 1) + "%");
  report(m.association_ratio >= 0.60,
         "e2e: association ratio >= 60%",
         num(100.0 * m.association_ratio, 1) + "%");
  report(m.map_points_first_frame >= 150 && m.map_points_final > m.map_points_first_frame &&
             m.map_points_final >= 3000,
         "e2e: map grows from first frame to >= 3000 active points",
         std::to_string(m.map_points_first_frame) + " -> " +
             std::to_string(m.map_points_final));
  report(m.tree_valid && m.tree_rebuilds > 0,
         "e2e: ikd-Tree validate() passes and rebalancing occurred",
         "valid=" + std::to_string(m.tree_valid ? 1 : 0) + " rebuilds=" +
             std::to_string(m.tree_rebuilds) + " height=" + std::to_string(m.tree_height));
  report(m.update_failures == 0,
         "e2e primary: no update rejected in this run",
         "failures=" + std::to_string(m.update_failures));

  // CSV + JSON writers: check they produce parseable-size artefacts.
  {
    const std::string csv_path = "/tmp/xunjing_test_traj.csv";
    const std::string js_path = "/tmp/xunjing_test_metrics.json";
    writeTrajectoryCsv(csv_path, primary.trajectory);
    writeMetricsJson(js_path, primary, nullptr);
    std::ifstream cf(csv_path);
    std::string line;
    int lines = 0;
    while (std::getline(cf, line)) ++lines;
    std::ifstream jf(js_path);
    std::string js((std::istreambuf_iterator<char>(jf)), std::istreambuf_iterator<char>());
    report(lines == static_cast<int>(primary.trajectory.size()) + 1,
           "e2e: trajectory CSV has header + one row per IMU sample",
           "lines=" + std::to_string(lines));
    report(js.find("\"primary\"") != std::string::npos &&
               js.find("\"update_successes\"") != std::string::npos &&
               js.find("\"closed_rmse_pos_m\"") != std::string::npos,
           "e2e: metrics JSON contains primary run and expected metric keys",
           "bytes=" + std::to_string(js.size()));
  }

  // Self-seeded ablation (no GT in initialization / update / map growth).
  {
    SyntheticConfig sc = cfg;
    sc.gt_seeded_map = false;
    const RunResult self = runSynthetic(sc, false);
    const RunMetrics& s = self.metrics;
    info("e2e self-seeded: raw GT RMSE " + num(s.open_rmse_pos_m, 4) + " -> " +
         num(s.closed_rmse_pos_m, 4) + " m; aligned RMSE " +
         num(s.aligned_open_rmse_pos_m, 4) + " -> " +
         num(s.aligned_closed_rmse_pos_m, 4) + " m; aligned terminal " +
         num(s.aligned_closed_terminal_pos_err_m, 4) + " m; success " +
         std::to_string(s.update_successes) + "/" + std::to_string(s.update_attempts) +
         "; runtime=" + num(s.runtime_sec, 2) + " s");
    report(s.update_success_ratio >= 0.95 && s.tree_valid,
           "e2e self-seeded: update success >= 95% and ikd-tree valid",
           "success=" + num(100.0 * s.update_success_ratio, 1) + "%");
    report(s.aligned_closed_rmse_pos_m < 0.25 * s.aligned_open_rmse_pos_m,
           "e2e self-seeded: gauge-aligned closed RMSE < 25% of open RMSE",
           num(s.aligned_closed_rmse_pos_m, 4) + " m vs " +
               num(s.aligned_open_rmse_pos_m, 4) + " m");
    report(s.aligned_closed_terminal_pos_err_m < 0.08,
           "e2e self-seeded: gauge-aligned closed terminal error < 0.08 m",
           "terminal=" + num(s.aligned_closed_terminal_pos_err_m, 4) + " m");
    report(s.aligned_closed_rmse_rot_deg < 2.0,
           "e2e self-seeded: gauge-aligned closed attitude RMSE < 2 deg",
           "rmse=" + num(s.aligned_closed_rmse_rot_deg, 3) + " deg");
    report(std::abs(s.closed_rmse_pos_m - s.initial_pos_err_m) < 0.10,
           "e2e self-seeded: raw GT-frame closed RMSE stays near the initial anchor offset",
           "raw closed=" + num(s.closed_rmse_pos_m, 4) + " m vs initial offset " +
               num(s.initial_pos_err_m, 4) + " m");
  }

  // Noise-stress case (sigma_d = 0.05 px, SGBM-like): documented NO-GO.
  // Updates keep "succeeding" (residual gates scale with sigma_r) while the
  // pose drifts because single-view local PCA normals are biased (>10 deg).
  {
    SyntheticConfig nc = cfg;
    nc.disparity_noise_px = 0.05;
    nc.estimator.plane.depth_sigma_quadratic =
        nc.disparity_noise_px / (nc.frontend.camera.fx * nc.frontend.camera.baseline);
    const RunResult stress = runSynthetic(nc, false);
    const RunMetrics& n = stress.metrics;
    info("e2e noise-stress (sigma_d=0.05): closed RMSE=" + num(n.closed_rmse_pos_m, 4) +
         " m, terminal=" + num(n.closed_terminal_pos_err_m, 4) + " m, rot RMSE=" +
         num(n.closed_rmse_rot_deg, 2) + " deg; success " + std::to_string(n.update_successes) +
         "/" + std::to_string(n.update_attempts) + "; inlier/cand=" +
         num(n.inlier_ratio_of_candidates, 3) + "; anchor normal median=" +
         num(n.anchor_normal_median_err_deg, 2) + " deg; map " +
         std::to_string(n.map_points_first_frame) + " -> " +
         std::to_string(n.map_points_final));
    report(n.update_success_ratio >= 0.95,
           "e2e noise-stress: updates are still accepted (>=95%) despite divergence (silent failure)",
           std::to_string(n.update_successes) + "/" + std::to_string(n.update_attempts));
    report(n.inlier_ratio_of_candidates < 0.35,
           "e2e noise-stress: inlier/candidate drops below 35%",
           num(100.0 * n.inlier_ratio_of_candidates, 1) + "%");
    report(n.anchor_normal_median_err_deg > 8.0,
           "e2e noise-stress: root cause confirmed - anchor PCA normal median error > 8 deg",
           "median=" + num(n.anchor_normal_median_err_deg, 2) + " deg, p90=" +
               num(n.anchor_normal_p90_err_deg, 2) + " deg");
    report(n.closed_rmse_pos_m > 0.30 && n.closed_rmse_rot_deg > 10.0,
           "e2e noise-stress: NO-GO declared - position RMSE > 0.30 m and attitude RMSE > 10 deg",
           num(n.closed_rmse_pos_m, 4) + " m / " + num(n.closed_rmse_rot_deg, 2) + " deg");
    report(n.tree_valid,
           "e2e noise-stress: ikd-tree structurally valid (failure is estimator accuracy, not the tree)");
  }

  // Long-loop case (controlled sigma_d, 12 s = one full ellipse loop):
  // documented accumulated drift without loop closure.
  {
    SyntheticConfig lc = cfg;
    lc.duration = 12.0;
    const RunResult lr = runSynthetic(lc, false);
    const RunMetrics& l = lr.metrics;
    info("e2e long-loop (12 s): closed RMSE=" + num(l.closed_rmse_pos_m, 4) +
         " m, terminal=" + num(l.closed_terminal_pos_err_m, 4) + " m, rot RMSE=" +
         num(l.closed_rmse_rot_deg, 3) + " deg; success " +
         std::to_string(l.update_successes) + "/" + std::to_string(l.update_attempts) +
         "; inlier/cand=" + num(l.inlier_ratio_of_candidates, 3) + "; map " +
         std::to_string(l.map_points_first_frame) + " -> " +
         std::to_string(l.map_points_final));
    report(l.imu_samples == 2401 && l.depth_frames == 241 && l.update_attempts == 240,
           "e2e long-loop: 12 s -> 2401 IMU samples, 241 depth frames, 240 updates",
           "imu=" + std::to_string(l.imu_samples) + " depth=" + std::to_string(l.depth_frames) +
               " updates=" + std::to_string(l.update_attempts));
    report(l.closed_rmse_pos_m > 0.20 && l.closed_terminal_pos_err_m > 0.40,
           "e2e long-loop: documented drift - RMSE > 0.20 m and terminal > 0.40 m (no loop closure)",
           num(l.closed_rmse_pos_m, 4) + " m / terminal " +
               num(l.closed_terminal_pos_err_m, 4) + " m");
    report(l.closed_rmse_rot_deg < 2.0,
           "e2e long-loop: attitude stays within 2 deg RMSE (drift is mainly positional)",
           "rot RMSE=" + num(l.closed_rmse_rot_deg, 3) + " deg");
    report(l.update_success_ratio >= 0.95 && l.tree_valid,
           "e2e long-loop: updates accepted >= 95% and ikd-tree valid",
           std::to_string(l.update_successes) + "/" + std::to_string(l.update_attempts));
  }
}

}  // namespace

int main() {
  std::cout << "=== Xunjing stereo-inertial pipeline tests ===\n";
  std::cout << "compiler: g++ " << __VERSION__ << "; OpenCV linked: "
            << (sgbmAvailable() ? "yes" : "no") << "\n";

  try {
    std::cout << "\n--- T1 depth/disparity front-end ---\n";
    testDepthFrontend();
    std::cout << "\n--- T2 SGBM wrapper (synthetic texture smoke) ---\n";
    testSgbm();
    std::cout << "\n--- T3 plane fitting / association / Jacobian ---\n";
    testPlaneAndJacobian();
    std::cout << "\n--- T4 IESKF predict/update/injection ---\n";
    testIeskf();
    std::cout << "\n--- T5 end-to-end synthetic closed loop ---\n";
    testEndToEnd();
  } catch (const std::exception& e) {
    std::cout << "[FAIL] uncaught exception: " << e.what() << "\n";
    ++g_fail;
  }

  std::cout << "\nSUMMARY: " << g_pass << " passed, " << g_fail << " failed\n";
  return g_fail == 0 ? 0 : 1;
}
