#pragma once
//
// Deterministic synthetic scenes used by tests and the demo tool.
// Header-only; no I/O.
//
//  * SyntheticRoomScene: 8m x 6m x 2.8m box room (floor, ceiling, 4 walls),
//    3 free-standing 3D rails/posts, Gaussian noise and outliers.  Used to
//    verify multi-plane RANSAC, 3D line RANSAC and gravity/height anchoring.
//  * SyntheticNavScene: 8m x 6m room with a dense floor lattice, perimeter
//    walls, a partial barrier at x=0 (gap at y > 0.8) and two crates.  Used to
//    verify occupancy grid construction + A* detour/unreachable cases.
//

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct ExpectedPlane {
  std::string name;
  Vec3 normal = Vec3(0.0, 0.0, 1.0);
  double d = 0.0;
};

struct ExpectedLine {
  std::string name;
  Vec3 start = Vec3::Zero();
  Vec3 end = Vec3::Zero();
};

struct SyntheticRoomScene {
  std::vector<Vec3> points;        // all points passed to RANSAC
  std::vector<Vec3> plane_points;  // plane surfaces only
  std::vector<Vec3> rail_points;   // 3D lines off the planes
  std::vector<Vec3> outlier_points;
  std::vector<ExpectedPlane> expected_planes;
  std::vector<ExpectedLine> expected_lines;

  Vec3 gravity_up = Vec3(0.0, 0.0, 1.0);
  Vec3 camera_position = Vec3(0.6, -1.2, 1.5);
  Vec3 camera_forward = Vec3(0.3, 1.0, 0.0);
  double camera_height_m = 1.5;
  double noise_sigma = 0.012;

  // Returns a copy with every world length multiplied by `factor` (gravity
  // direction and normals unchanged).  Camera height in metres stays the same,
  // so anchor output scale_m_per_unit should become 1/factor.
  SyntheticRoomScene scaled(double factor) const;
};

struct SyntheticNavScene {
  std::vector<Vec3> points;         // floor + walls + barrier + crates
  std::vector<Vec3> floor_points;
  std::vector<Vec3> obstacle_points;
  Vec3 start_world = Vec3(-3.0, -2.0, 0.0);
  Vec3 goal_world = Vec3(3.0, 2.0, 0.0);
  Vec3 gravity_up = Vec3(0.0, 0.0, 1.0);
  Vec3 camera_position = Vec3(-3.0, -2.0, 1.5);
  Vec3 camera_forward = Vec3(1.0, 0.0, 0.0);
  double camera_height_m = 1.5;
  double cell_m = 0.25;
  // True geometry description of the partial barrier gap (for documentation).
  double barrier_gap_min_y = 0.80;
};

inline SyntheticRoomScene makeSyntheticRoomScene(std::uint64_t seed = 0x52A6E001ull) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> ux(-4.0, 4.0);
  std::uniform_real_distribution<double> uy(-3.0, 3.0);
  std::uniform_real_distribution<double> uz(0.0, 2.8);
  std::normal_distribution<double> nd(0.0, 0.012);
  std::normal_distribution<double> nd_line(0.0, 0.006);

  SyntheticRoomScene s;
  const double x0 = -4.0, x1 = 4.0, y0 = -3.0, y1 = 3.0, z0 = 0.0, z1 = 2.8;

  // Floor (z=0) and ceiling (z=2.8).
  for (int i = 0; i < 520; ++i) {
    const Vec3 p(ux(rng), uy(rng), z0 + nd(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  for (int i = 0; i < 300; ++i) {
    const Vec3 p(ux(rng), uy(rng), z1 + nd(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  // Walls x=+4, x=-4, y=+3, y=-3.
  for (int i = 0; i < 260; ++i) {
    Vec3 p(x1 + nd(rng), uy(rng), uz(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  for (int i = 0; i < 260; ++i) {
    Vec3 p(x0 + nd(rng), uy(rng), uz(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  for (int i = 0; i < 260; ++i) {
    Vec3 p(ux(rng), y1 + nd(rng), uz(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  for (int i = 0; i < 260; ++i) {
    Vec3 p(ux(rng), y0 + nd(rng), uz(rng));
    s.points.push_back(p);
    s.plane_points.push_back(p);
  }
  // Three free-standing 3D rails/posts (off the six room planes).
  for (int i = 0; i < 40; ++i) {
    const double t = -2.2 + 4.4 * static_cast<double>(i) / 39.0;
    s.rail_points.emplace_back(t + nd_line(rng), 1.6 + nd_line(rng), 1.05 + nd_line(rng));
  }
  for (int i = 0; i < 36; ++i) {
    const double t = -1.8 + 3.6 * static_cast<double>(i) / 35.0;
    s.rail_points.emplace_back(-2.4 + nd_line(rng), t + nd_line(rng), 1.15 + nd_line(rng));
  }
  for (int i = 0; i < 32; ++i) {
    const double t = 0.2 + 2.3 * static_cast<double>(i) / 31.0;
    s.rail_points.emplace_back(2.4 + nd_line(rng), -2.1 + nd_line(rng), t + nd_line(rng));
  }
  for (const Vec3& p : s.rail_points) s.points.push_back(p);

  // Outliers: uniform inside the room volume.
  std::uniform_real_distribution<double> ox(-4.5, 4.5), oy(-3.5, 3.5), oz(-0.2, 3.2);
  for (int i = 0; i < 24; ++i) {
    const Vec3 p(ox(rng), oy(rng), oz(rng));
    s.outlier_points.push_back(p);
    s.points.push_back(p);
  }

  s.expected_planes = {
      {"floor_z0", Vec3(0, 0, 1), 0.0},
      {"ceiling_z2.8", Vec3(0, 0, 1), -2.8},
      {"wall_x+4", Vec3(1, 0, 0), -4.0},
      {"wall_x-4", Vec3(1, 0, 0), 4.0},
      {"wall_y+3", Vec3(0, 1, 0), -3.0},
      {"wall_y-3", Vec3(0, 1, 0), 3.0},
  };
  s.expected_lines = {
      {"rail_x", Vec3(-2.2, 1.6, 1.05), Vec3(2.2, 1.6, 1.05)},
      {"rail_y", Vec3(-2.4, -1.8, 1.15), Vec3(-2.4, 1.8, 1.15)},
      {"post_z", Vec3(2.4, -2.1, 0.2), Vec3(2.4, -2.1, 2.5)},
  };
  s.camera_forward.normalize();
  return s;
}

inline SyntheticRoomScene SyntheticRoomScene::scaled(double factor) const {
  SyntheticRoomScene s = *this;
  for (Vec3& p : s.points) p *= factor;
  for (Vec3& p : s.plane_points) p *= factor;
  for (Vec3& p : s.rail_points) p *= factor;
  for (Vec3& p : s.outlier_points) p *= factor;
  for (ExpectedPlane& p : s.expected_planes) p.d *= factor;
  for (ExpectedLine& l : s.expected_lines) {
    l.start *= factor;
    l.end *= factor;
  }
  s.camera_position *= factor;
  s.noise_sigma *= factor;
  return s;
}

inline SyntheticNavScene makeSyntheticNavScene(std::uint64_t seed = 0x4A500022ull) {
  std::mt19937_64 rng(seed);
  std::normal_distribution<double> nd(0.0, 0.004);
  std::uniform_real_distribution<double> jit(-0.025, 0.025);
  std::uniform_real_distribution<double> depth(-0.01, 0.01);
  SyntheticNavScene s;
  s.barrier_gap_min_y = 0.80;

  auto add_floor = [&](double x, double y, double jitter_scale) {
    const Vec3 p(x + jit(rng) * jitter_scale, y + jit(rng) * jitter_scale,
                 std::max(0.0, 0.0 + nd(rng)));
    s.floor_points.push_back(p);
    s.points.push_back(p);
  };
  auto add_obstacle = [&](double x, double y, double z) {
    const Vec3 p(x + depth(rng), y + depth(rng), z + std::max(0.0, nd(rng)));
    s.obstacle_points.push_back(p);
    s.points.push_back(p);
  };

  // Dense deterministic floor lattice: every 0.12 m corner of the 8m x 6m room.
  for (int ix = 0; ix <= 66; ++ix) {
    for (int iy = 0; iy <= 50; ++iy) {
      add_floor(-4.0 + 0.12 * ix, -3.0 + 0.12 * iy, 1.0);
    }
  }

  // Perimeter walls: z from 0.30 to 1.80, spacing 0.15 along the edges.
  for (double z : {0.30, 0.80, 1.30, 1.80}) {
    for (double v = -4.0; v <= 4.0001; v += 0.15) {
      add_obstacle(v, 3.0, z);
      add_obstacle(v, -3.0, z);
    }
    for (double v = -2.85; v <= 2.8501; v += 0.15) {
      add_obstacle(4.0, v, z);
      add_obstacle(-4.0, v, z);
    }
  }

  // Partial barrier at x=0 from y=-3.0 to y=+0.78 (gap remains for y > 0.8).
  for (double z : {0.25, 0.60, 0.95, 1.30, 1.65, 1.90}) {
    for (double y = -3.0; y <= 0.7801; y += 0.07) {
      add_obstacle(0.0, y, z);
    }
  }

  // Crate A: x in [1.2, 2.2], y in [-2.2, -1.2], z in [0, 1.2] (surface samples).
  for (int i = 0; i < 90; ++i) {
    const double t = static_cast<double>(i) / 89.0;
    const double z = 0.25 + 0.95 * (0.5 + 0.5 * std::sin(37.0 * t));
    add_obstacle(1.2 + 1.0 * t, -2.2, z);
    add_obstacle(1.2 + 1.0 * t, -1.2, z);
    add_obstacle(1.2, -2.2 + 1.0 * t, z);
    add_obstacle(2.2, -2.2 + 1.0 * t, z);
  }
  // Crate B: x in [-2.8, -2.0], y in [1.2, 2.0], z in [0, 0.9].
  for (int i = 0; i < 50; ++i) {
    const double t = static_cast<double>(i) / 49.0;
    const double z = 0.25 + 0.60 * (0.5 + 0.5 * std::sin(29.0 * t + 1.0));
    add_obstacle(-2.8 + 0.8 * t, 1.2, z);
    add_obstacle(-2.8 + 0.8 * t, 2.0, z);
    add_obstacle(-2.8, 1.2 + 0.8 * t, z);
    add_obstacle(-2.0, 1.2 + 0.8 * t, z);
  }
  s.camera_forward.normalize();
  return s;
}

}  // namespace xunjing::spatial
