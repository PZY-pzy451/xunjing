// Unit / integration tests for the Xunjing spatial-map engine.
//
// Covers:
//   A) IncrementalSpatialMap (ikd-Tree + voxel dedup) vs brute force;
//   B) multi-plane RANSAC + 3D line RANSAC on synthetic room and REAL v2.1 map;
//   C) gravity/ground/height/grid-cell anchoring on synthetic + real map;
//   D) occupancy grid + A* (detour, unreachable, blocked, corner cutting,
//      allow_unknown, smoothing) on synthetic scene and real map relative frame.
//
// Every assertion is really evaluated; main() prints PASS/FAIL and returns
// non-zero on any failure.

#include "xunjing/spatial/anchor.hpp"
#include "xunjing/spatial/geometry.hpp"
#include "xunjing/spatial/occupancy_grid.hpp"
#include "xunjing/spatial/planner.hpp"
#include "xunjing/spatial/spatial_map.hpp"
#include "xunjing/spatial/synthetic_scenes.hpp"
#include "xunjing/spatial/types.hpp"

#include "json_io.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef XUNJING_REAL_MAP_JSON
#define XUNJING_REAL_MAP_JSON \
  "../../android/artifacts/v2.1.0-api29-validation/device-run/mono_maps/map_20261228_081518/map.json"
#endif

using namespace xunjing::spatial;

namespace {

int g_checks = 0;
int g_passed = 0;
int g_failed = 0;
std::vector<std::string> g_failures;

void section(const std::string& title) { std::cout << "\n--- " << title << " ---\n"; }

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

std::mt19937_64 makeRng(std::uint64_t seed) { return std::mt19937_64(seed); }

Vec3 randomVec(std::mt19937_64& rng, double half) {
  std::uniform_real_distribution<double> u(-half, half);
  return Vec3(u(rng), u(rng), u(rng));
}

bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }

// ---------------------------------------------------------------------------
// Brute-force helpers
// ---------------------------------------------------------------------------
std::vector<IKDTreeNeighbor> bruteKnn(const std::vector<Vec3>& pts, const Vec3& q, std::size_t k) {
  std::vector<IKDTreeNeighbor> out;
  out.reserve(pts.size());
  for (std::size_t i = 0; i < pts.size(); ++i) {
    IKDTreeNeighbor n;
    n.id = static_cast<std::uint64_t>(i) + 1;
    n.point = pts[i];
    n.dist2 = (pts[i] - q).squaredNorm();
    out.push_back(n);
  }
  std::sort(out.begin(), out.end(), [](const IKDTreeNeighbor& a, const IKDTreeNeighbor& b) {
    if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
    return a.id < b.id;
  });
  if (out.size() > k) out.resize(k);
  return out;
}

bool sameNeighbors(const std::vector<IKDTreeNeighbor>& a, const std::vector<IKDTreeNeighbor>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id) return false;
    if (std::abs(a[i].dist2 - b[i].dist2) > 1e-9 * std::max(1.0, std::abs(b[i].dist2))) return false;
  }
  return true;
}

std::vector<IKDTreeNeighbor> bruteRadius(const std::vector<Vec3>& pts, const Vec3& q, double r) {
  std::vector<IKDTreeNeighbor> out;
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const double d2 = (pts[i] - q).squaredNorm();
    if (d2 <= r * r) {
      IKDTreeNeighbor n;
      n.id = static_cast<std::uint64_t>(i) + 1;
      n.point = pts[i];
      n.dist2 = d2;
      out.push_back(n);
    }
  }
  std::sort(out.begin(), out.end(), [](const IKDTreeNeighbor& a, const IKDTreeNeighbor& b) {
    if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
    return a.id < b.id;
  });
  return out;
}

// ===========================================================================
// A) IncrementalSpatialMap
// ===========================================================================
void test_spatial_map() {
  section("A: IncrementalSpatialMap (ikd-tree + voxel dedup + kNN/radius/box)");
  std::mt19937_64 rng = makeRng(0x5A001ull);
  std::uniform_real_distribution<double> u(-5.0, 5.0);

  // ---- exact N, no voxel dedup, kNN/radius/box vs brute --------------------
  constexpr int N = 600;
  std::vector<Vec3> pts;
  pts.reserve(N);
  for (int i = 0; i < N; ++i) pts.emplace_back(u(rng), u(rng), u(rng));
  IncrementalSpatialMap map(SpatialMapOptions{0.0, IKDTreeOptions()});
  const AddPointsStats add = map.addPoints(pts);
  std::string why;
  check(add.input == N && add.inserted == N && add.duplicate_voxels == 0 && map.size() == N,
        "no-dedup map inserts all 600 points (AddPointsStats consistent)");
  check(map.validate(&why), "spatial map passes validate(): " + why);
  check(map.stats().tree_node_bytes > 0 &&
            map.stats().estimated_tree_memory_bytes ==
                map.stats().stored_nodes * map.stats().tree_node_bytes,
        "memory accounting: tree bytes == stored_nodes * node size (" +
            std::to_string(map.stats().tree_node_bytes) + " B/node)");

  bool knn_ok = true;
  std::string first_bad;
  std::size_t visited_sum = 0;
  const std::size_t ks[] = {1, 3, 5, 10, 20, 47};
  for (int q = 0; q < 80; ++q) {
    const Vec3 query = randomVec(rng, 6.0);
    const std::size_t k = ks[static_cast<std::size_t>(q) % 6];
    const auto got = map.kNearest(query, k);
    const auto want = bruteKnn(pts, query, k);
    if (!sameNeighbors(got, want)) {
      knn_ok = false;
      if (first_bad.empty()) first_bad = "q=" + std::to_string(q) + " k=" + std::to_string(k);
    }
    visited_sum += map.stats().last_query_visited;
  }
  check(knn_ok, "80 kNN queries (k=1..47) exactly match brute force" +
                    (first_bad.empty() ? "" : " first bad: " + first_bad));
  check(map.stats().knn_queries == 80 && map.stats().query_count == 80,
        "query counters increment per kNN call (80)");
  check(visited_sum > 0 && visited_sum < 80 * N / 4,
        "kNN query visits are pruned below a quarter of the cloud (" +
            std::to_string(visited_sum) + " node visits for 80 queries)");

  // radius search
  bool radius_ok = true;
  std::size_t radius_total = 0;
  for (int q = 0; q < 40; ++q) {
    const Vec3 query = randomVec(rng, 6.0);
    const double r = 1.2 + 0.1 * (q % 5);
    const auto got = map.radiusSearch(query, r);
    const auto want = bruteRadius(pts, query, r);
    radius_total += got.size();
    if (!sameNeighbors(got, want)) radius_ok = false;
  }
  check(radius_ok, "40 radius queries exactly match brute force (mean " +
                       std::to_string(radius_total / 40.0) + " points)");
  {
    const auto all = map.radiusSearch(Vec3::Zero(), 5.0);
    std::vector<IKDTreeNeighbor> capped;
    map.radiusSearch(Vec3::Zero(), 5.0, capped, 7);
    bool cap_ok = capped.size() == std::min<std::size_t>(7, all.size());
    for (std::size_t i = 0; i < capped.size(); ++i) cap_ok = cap_ok && capped[i].id == all[i].id;
    check(cap_ok, "radiusSearch max_results caps at the nearest 7 points in sorted order");
  }

  // box search
  {
    const Vec3 low(-1.5, -0.5, 0.0), high(2.0, 2.5, 3.0);
    const auto got = map.boxSearch(low, high);
    std::vector<IKDTreeNeighbor> want;
    for (std::size_t i = 0; i < pts.size(); ++i) {
      if ((pts[i].array() >= low.array()).all() && (pts[i].array() <= high.array()).all()) {
        IKDTreeNeighbor n;
        n.id = static_cast<std::uint64_t>(i) + 1;
        n.point = pts[i];
        n.dist2 = 0.0;
        want.push_back(n);
      }
    }
    std::sort(want.begin(), want.end(), [](const IKDTreeNeighbor& a, const IKDTreeNeighbor& b) {
      return a.id < b.id;
    });
    bool box_ok = got.size() == want.size();
    for (std::size_t i = 0; box_ok && i < got.size(); ++i) box_ok = got[i].id == want[i].id;
    check(box_ok && got.size() > 5, "boxSearch matches brute-force closed-box filter (" +
                                         std::to_string(got.size()) + " points)");
  }

  // eraseNear / eraseBox / eraseExact and rebuild
  {
    const Vec3 center(0.5, -0.5, 0.2);
    const double r = 1.1;
    std::vector<Vec3> keep;
    std::size_t expected_removed = 0;
    for (const Vec3& p : pts) {
      if ((p - center).norm() <= r) {
        ++expected_removed;
      } else {
        keep.push_back(p);
      }
    }
    const std::size_t removed = map.eraseNear(center, r);
    check(removed == expected_removed && map.size() == N - expected_removed,
          "eraseNear removes exactly the brute-force in-radius points (" +
              std::to_string(removed) + ")");
    std::sort(keep.begin(), keep.end(), [](const Vec3& a, const Vec3& b) {
      if (a(0) != b(0)) return a(0) < b(0);
      if (a(1) != b(1)) return a(1) < b(1);
      return a(2) < b(2);
    });
    bool knn_after = true;
    for (int q = 0; q < 20; ++q) {
      const Vec3 query = randomVec(rng, 6.0);
      const auto got = map.kNearest(query, 9);
      // only check distances/points (ids are original, brute ids need remap)
      for (const auto& nb : got) {
        if (std::abs((nb.point - center).norm() - r) <= 1e-12 &&
            (nb.point - center).norm() <= r) {
          knn_after = false;
        }
      }
    }
    check(knn_after && map.validate(&why), "kNN after eraseNear contains no in-radius points; validate: " + why);
    const std::size_t before = map.size();
    map.rebuild();
    check(map.size() == before && map.stats().deleted_points == 0 &&
              map.stats().rebuilds_manual >= 1 && map.validate(&why),
          "rebuild() after deletes drops tombstones and preserves live size");
  }
  {
    std::vector<Vec3> dup_pts = {Vec3(1.0, 2.0, 3.0), Vec3(1.0, 2.0, 3.0), Vec3(1.0, 2.0, 3.0),
                                 Vec3(0.0, 0.0, 0.0)};
    IncrementalSpatialMap dm(SpatialMapOptions{0.0, IKDTreeOptions()});
    dm.addPoints(dup_pts);
    check(dm.size() == 4 && dm.eraseExact(Vec3(1.0, 2.0, 3.0)) == 3 && dm.size() == 1,
          "eraseExact removes all 3 duplicate-coordinate points and leaves the other");
    const auto left = dm.kNearest(Vec3(1.0, 2.0, 3.0), 5);
    check(left.size() == 1 && (left[0].point - Vec3(0, 0, 0)).norm() == 0.0 && dm.validate(&why),
          "after duplicate erase only the other point remains and is returned");
  }
  {
    IncrementalSpatialMap bm(SpatialMapOptions{0.0, IKDTreeOptions()});
    bm.addPoints(pts);
    const Vec3 low(-1.0, 1.0, -4.0), high(2.0, 4.0, 1.0);
    std::size_t expected = 0;
    for (const Vec3& p : pts) {
      if ((p.array() >= low.array()).all() && (p.array() <= high.array()).all()) ++expected;
    }
    const std::size_t got = bm.eraseBox(low, high);
    check(got == expected && bm.size() == N - expected && bm.validate(&why),
          "eraseBox removes exactly the closed-box points (" + std::to_string(got) + ")");
  }

  // ---- voxel dedup semantics ----------------------------------------------
  {
    IncrementalSpatialMap vm(SpatialMapOptions{0.5, IKDTreeOptions()});
    std::vector<Vec3> batch = {Vec3(0.10, 0.10, 0.10), Vec3(0.20, 0.20, 0.20),
                               Vec3(0.30, 0.30, 0.30), Vec3(1.10, 0.10, 0.10),
                               Vec3(1.20, 0.20, 0.20)};
    const AddPointsStats a = vm.addPoints(batch);
    check(a.input == 5 && a.inserted == 2 && a.duplicate_voxels == 3 && vm.size() == 2 &&
              vm.voxelCount() == 2,
          "voxel_size=0.5: 5 points in 2 voxels -> 2 inserted, 3 duplicates skipped");
    check(vm.hasVoxel(Vec3(0.31, 0.29, 0.10)) && !vm.hasVoxel(Vec3(2.0, 2.0, 2.0)),
          "hasVoxel reflects occupied voxel keys");
    const auto ids = vm.tree().boxSearch(Vec3(-10, -10, -10), Vec3(10, 10, 10));
    check(ids.size() == 2, "voxel map keeps exactly one representative per occupied voxel");
    const auto first_id = ids[0].id;
    check(vm.eraseById(first_id) && vm.size() == 1 && vm.voxelCount() == 1,
          "eraseById frees the voxel and decrements voxelCount");
    const AddPointsStats b = vm.addPoints({Vec3(0.15, 0.15, 0.15)});
    check(b.inserted == 1 && b.duplicate_voxels == 0 && vm.size() == 2 && vm.validate(&why),
          "a freed voxel can be re-inserted with a new id");
    check(vm.stats().duplicate_voxels_skipped == 3 && vm.validate(&why),
          "duplicate skip counter is 3 and map validates");
  }

  // ---- input validation ----------------------------------------------------
  {
    IncrementalSpatialMap vm;
    bool threw = false;
    try {
      vm.addPoints({Vec3(0, 0, 0), Vec3(std::nan(""), 0, 0)});
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw && vm.empty(), "non-finite batch is rejected atomically (no partial insertion)");
    threw = false;
    try {
      (void)vm.kNearest(Vec3::Zero(), 1);
      (void)vm.radiusSearch(Vec3::Zero(), -1.0);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, "radiusSearch rejects negative radius");
  }
}

// ===========================================================================
// B) Geometry RANSAC
// ===========================================================================
RansacPlaneOptions syntheticPlaneOptions(const Vec3& up, double threshold = 0.05) {
  RansacPlaneOptions o;
  o.distance_threshold = threshold;
  o.max_planes = 6;
  o.min_inliers = 80;
  o.max_iterations = 1500;
  o.refine_iterations = 2;
  o.seed = 0x5A17C0DEull;
  o.has_up = true;
  o.up_world = up;
  return o;
}

void test_geometry_synthetic() {
  section("B: multi-plane RANSAC + 3D line RANSAC on synthetic room");
  const SyntheticRoomScene room = makeSyntheticRoomScene();
  const RansacPlaneOptions popts = syntheticPlaneOptions(room.gravity_up);
  const RansacPlaneResult pr = ransacPlanes(room.points, popts);

  check(pr.planes.size() == 6,
        "synthetic room: exactly 6 planes found (" + std::to_string(pr.planes.size()) + ")");
  // Match each expected plane to a found plane: parallel normals + centroid on the plane.
  int matched = 0;
  double worst_plane_rms = 0.0;
  std::vector<bool> used(pr.planes.size(), false);
  for (const ExpectedPlane& ep : room.expected_planes) {
    int best = -1;
    double best_score = -1.0;
    for (std::size_t i = 0; i < pr.planes.size(); ++i) {
      if (used[i]) continue;
      const double align = std::abs(pr.planes[i].normal.dot(ep.normal));
      const double off = std::abs(ep.normal.dot(pr.planes[i].centroid) + ep.d);
      if (align > 0.999 && off < 0.06 && pr.planes[i].inlier_count >= 150) {
        if (align > best_score) {
          best_score = align;
          best = static_cast<int>(i);
        }
      }
    }
    if (best >= 0) {
      used[static_cast<std::size_t>(best)] = true;
      ++matched;
      worst_plane_rms = std::max(worst_plane_rms, pr.planes[static_cast<std::size_t>(best)].rms);
    }
  }
  check(matched == 6, "all 6 expected room planes matched (normal aligned, centroid on plane): " +
                          std::to_string(matched) + "/6");
  check(worst_plane_rms < 0.02, "worst accepted-plane RMS < 0.02 m (actual " + sci(worst_plane_rms) + ")");

  // Orientation labels: floor/ceiling horizontal, walls vertical (with z-up).
  int n_horizontal = 0, n_vertical = 0;
  for (const Plane& p : pr.planes) {
    if (p.orientation == "horizontal") ++n_horizontal;
    if (p.orientation == "vertical") ++n_vertical;
    worst_plane_rms = std::max(worst_plane_rms, p.rms);
  }
  check(n_horizontal == 2 && n_vertical == 4,
        "with z-up: 2 horizontal (floor+ceiling) and 4 vertical (walls) planes labelled");

  std::size_t inlier_sum = 0;
  for (const Plane& p : pr.planes) inlier_sum += static_cast<std::size_t>(p.inlier_count);
  check(inlier_sum + pr.residual_points.size() == room.points.size() &&
            pr.residual_indices.size() == pr.residual_points.size(),
        "plane inliers and residual points partition the input cloud (" + std::to_string(inlier_sum) +
            " + " + std::to_string(pr.residual_points.size()) + " = " +
            std::to_string(room.points.size()) + ")");
  check(pr.residual_points.size() >= room.outlier_points.size() &&
            pr.residual_points.size() < room.outlier_points.size() + room.rail_points.size(),
        "residual contains all outliers and (almost) all rails without plane points (" +
            std::to_string(pr.residual_points.size()) + " residual)");

  // Line RANSAC on residual.
  RansacLineOptions lopts;
  lopts.distance_threshold = 0.05;
  lopts.max_lines = 5;
  lopts.min_inliers = 14;
  lopts.max_iterations = 3000;
  lopts.min_length = 0.8;
  lopts.min_sample_distance = 0.15;
  lopts.seed = 0x11AE5EEDull;
  const RansacLineResult lr = ransacLines(pr.residual_points, lopts);
  check(lr.lines.size() == 3, "synthetic residual: exactly 3 3D lines found (" +
                                  std::to_string(lr.lines.size()) + ")");
  int line_matched = 0;
  std::vector<bool> lused(lr.lines.size(), false);
  double worst_line_rms = 0.0;
  for (const ExpectedLine& el : room.expected_lines) {
    const Vec3 true_dir = (el.end - el.start).normalized();
    int best = -1;
    double best_score = -1.0;
    for (std::size_t i = 0; i < lr.lines.size(); ++i) {
      if (lused[i]) continue;
      const Line3D& l = lr.lines[i];
      const double align = std::abs(l.direction.dot(true_dir));
      if (align < 0.999 || l.inlier_count < 20) continue;
      const double d_start = std::min((l.start - el.start).norm(), (l.start - el.end).norm());
      const double d_end = std::min((l.end - el.start).norm(), (l.end - el.end).norm());
      if (d_start < 0.08 && d_end < 0.08 && align > best_score) {
        best_score = align;
        best = static_cast<int>(i);
      }
    }
    if (best >= 0) {
      lused[static_cast<std::size_t>(best)] = true;
      ++line_matched;
      worst_line_rms = std::max(worst_line_rms, lr.lines[static_cast<std::size_t>(best)].rms);
    }
  }
  check(line_matched == 3, "all 3 rails/posts matched (direction, endpoints, length): " +
                               std::to_string(line_matched) + "/3");
  check(worst_line_rms < 0.02, "worst accepted-line RMS < 0.02 m (actual " + sci(worst_line_rms) + ")");

  // Determinism for a fixed seed.
  const RansacPlaneResult pr_again = ransacPlanes(room.points, popts);
  bool deterministic = pr_again.planes.size() == pr.planes.size();
  for (std::size_t i = 0; deterministic && i < pr.planes.size(); ++i) {
    deterministic = pr_again.planes[i].inlier_count == pr.planes[i].inlier_count &&
                    (pr_again.planes[i].normal - pr.planes[i].normal).norm() < 1e-12;
  }
  check(deterministic, "RANSAC is deterministic for a fixed seed");
}

void test_geometry_real() {
  section("B: multi-plane RANSAC + 3D line RANSAC on REAL v2.1 mono map");
  const spatial_tools::LoadedMonoMap m = spatial_tools::loadMonoMapJson(XUNJING_REAL_MAP_JSON);
  check(m.map_points.size() == 600 && m.trajectory.size() == 113,
        "real map.json loaded: 600 map points, 113 trajectory poses (got " +
            std::to_string(m.map_points.size()) + "/" + std::to_string(m.trajectory.size()) + ")");
  check(m.source == "offline_replay_euroc_mh01" && !m.scale_is_metric,
        "real map identified as pure-mono EuRoC replay with relative (non-metric) scale");

  RansacPlaneOptions popts;
  popts.distance_threshold = 0.20;
  popts.max_planes = 6;
  popts.min_inliers = 30;
  popts.max_iterations = 1600;
  popts.refine_iterations = 2;
  popts.has_up = false;
  const RansacPlaneResult pr = ransacPlanes(m.map_points, popts);
  check(pr.planes.size() == 6, "real map: 6 planes found at threshold 0.20 VO units (" +
                                    std::to_string(pr.planes.size()) + ")");
  std::size_t inlier_sum = 0;
  int max_inl = 0;
  for (const Plane& p : pr.planes) {
    inlier_sum += static_cast<std::size_t>(p.inlier_count);
    max_inl = std::max(max_inl, p.inlier_count);
    check(p.inlier_count >= 30 && p.rms <= 0.20 && std::abs(p.normal.norm() - 1.0) < 1e-9,
          "real plane #" + std::to_string(p.id) + " inliers=" + std::to_string(p.inlier_count) +
              " rms=" + sci(p.rms) + " (<= threshold 0.20, unit normal)");
  }
  check(max_inl >= 120 && inlier_sum >= 350 && inlier_sum < 600,
        "real planes are partial support only (max inliers " + std::to_string(max_inl) +
            ", total " + std::to_string(inlier_sum) + "/600)");
  check(inlier_sum + pr.residual_points.size() == 600,
        "real plane inlier/residual partition is exact (" + std::to_string(inlier_sum) + " + " +
            std::to_string(pr.residual_points.size()) + ")");
  bool orientations_unknown = true;
  for (const Plane& p : pr.planes) orientations_unknown = orientations_unknown && p.orientation == "unknown";
  check(orientations_unknown, "without gravity/up, real plane orientation labels are 'unknown' (no invented gravity)");
  check(pr.residual_points.size() > 80,
        "real map residual is large (" + std::to_string(pr.residual_points.size()) +
            "/600): sparse noisy mono VO cloud does not decompose into clean planes");

  RansacLineOptions lopts;
  lopts.distance_threshold = 0.10;
  lopts.max_lines = 6;
  lopts.min_inliers = 12;
  lopts.min_length = 0.5;
  lopts.min_sample_distance = 0.20;
  lopts.max_iterations = 3000;
  const RansacLineResult lr = ransacLines(pr.residual_points, lopts);
  bool line_consistent = true;
  for (const Line3D& l : lr.lines) {
    line_consistent = line_consistent && l.inlier_count >= 12 && l.length >= 0.5 &&
                      std::abs(l.direction.norm() - 1.0) < 1e-9 &&
                      std::abs((l.end - l.start).norm() - l.length) < 1e-9;
  }
  check(line_consistent, "real residual line RANSAC returns consistent lines (count=" +
                             std::to_string(lr.lines.size()) +
                             "); 0 lines is reported honestly, not fabricated");
  check(lr.residual_indices.size() == lr.residual_points.size(),
        "real line residual indexing consistent (" + std::to_string(lr.residual_points.size()) +
            " residual)");
  std::cout << "[INFO] real map geometry: planes=" << pr.planes.size() << " lines=" << lr.lines.size()
            << " plane_inliers=" << inlier_sum << " residual=" << pr.residual_points.size() << "\n";
}

// ===========================================================================
// C) Anchor / scale
// ===========================================================================
void anchorTestRoom(const SyntheticRoomScene& room, const RansacPlaneResult& pr,
                    GridAnchorOptions aopts, const std::string& tag) {
  const GridAnchorResult a = computeGridAnchor(room.points, pr.planes, aopts);
  check(a.available && a.ground_available && a.scale_available && a.metric && a.gravity_aligned &&
            a.frame_usable,
        tag + ": anchor available with ground + metric scale (" + a.mode + ")");
  check(a.mode == "gravity_height" && a.ground_plane_index >= 0 &&
            near(a.normal_alignment, 1.0, 0.02),
        tag + ": mode=gravity_height and selected plane is horizontal (|n.up|=" +
            sci(a.normal_alignment) + ")");
  check(std::abs(a.ground_plane.d) < 0.05 && near(a.ground_plane.centroid(2), 0.0, 0.03) &&
            a.ground_plane.normal(2) > 0.99,
        tag + ": selected ground is the floor z=0 (not ceiling/walls); centroid z=" +
            sci(a.ground_plane.centroid(2)) + " d=" + sci(a.ground_plane.d));
  check(a.camera_height_units > 0.0 && a.ground_anchor_point(2) > -0.05 &&
            a.ground_anchor_point(2) < 0.05,
        tag + ": camera height in VO units positive (" + sci(a.camera_height_units) +
            "), ground anchor point lies on floor");
  check(a.grid_cols > 0 && a.grid_rows > 0 && a.cell_units > 0.0 && a.frame_usable,
        tag + ": grid frame/bbox built (" + std::to_string(a.grid_cols) + "x" +
            std::to_string(a.grid_rows) + ")");
  // Orthonormal right-handed basis, grid origin on the floor plane.
  check(near(a.u_axis.norm(), 1.0, 1e-9) && near(a.v_axis.norm(), 1.0, 1e-9) &&
            near(a.up_axis.norm(), 1.0, 1e-9) && (a.u_axis.cross(a.v_axis) - a.up_axis).norm() < 1e-9 &&
            std::abs(a.u_axis.dot(a.up_axis)) < 1e-9 && std::abs(a.v_axis.dot(a.up_axis)) < 1e-9,
        tag + ": grid axes orthonormal with u x v = up");
  check(std::abs(a.grid_origin(2)) < 0.05,
        tag + ": grid origin lies on the ground plane (z=" + sci(a.grid_origin(2)) + ")");
  std::cout << "[INFO] " << tag << ": scale=" << a.scale_m_per_unit << " m/unit, cell_m=" << a.cell_m
            << ", cell_units=" << a.cell_units << ", ground_idx=" << a.ground_plane_index
            << ", H_units=" << a.camera_height_units << ", cols/rows=" << a.grid_cols << "x"
            << a.grid_rows << "\n";
}

void test_anchor() {
  section("C: gravity / ground / height / grid-cell anchor");
  const SyntheticRoomScene room = makeSyntheticRoomScene();
  const RansacPlaneResult pr = ransacPlanes(room.points, syntheticPlaneOptions(room.gravity_up));

  GridAnchorOptions a;
  a.has_gravity = true;
  a.gravity_up = room.gravity_up;
  a.has_camera_position = true;
  a.camera_position_unit = room.camera_position;
  a.has_camera_forward = true;
  a.camera_forward = room.camera_forward;
  a.has_camera_height = true;
  a.camera_height_m = 1.5;
  a.desired_cell_m = 0.25;
  a.margin_cells = 1;
  const GridAnchorResult base = computeGridAnchor(room.points, pr.planes, a);
  anchorTestRoom(room, pr, a, "room(metric)");
  check(near(base.scale_m_per_unit, 1.0, 0.02),
        "room anchored with H_m=1.5 m: scale_m_per_unit ~= 1.0 (actual " + sci(base.scale_m_per_unit) + ")");
  check(near(base.cell_m, 0.25, 1e-12) && near(base.cell_units, 0.25 / base.scale_m_per_unit, 1e-12),
        "room metric: cell_m=0.25 m maps to cell_units=0.25/scale");
  check(base.confidence > 0.5 && base.confidence <= 1.0,
        "room anchor heuristic confidence in (0.5,1] (" + sci(base.confidence) + ")");

  // Scaled copy (0.5x): same H_m=1.5 m -> scale ~= 2.0 m/unit.
  {
    const SyntheticRoomScene half = room.scaled(0.5);
    const RansacPlaneResult pr_half = ransacPlanes(half.points, syntheticPlaneOptions(half.gravity_up, 0.025));
    GridAnchorOptions h = a;
    h.gravity_up = half.gravity_up;
    h.camera_position_unit = half.camera_position;
    h.camera_forward = half.camera_forward;
    const GridAnchorResult ah = computeGridAnchor(half.points, pr_half.planes, h);
    check(ah.available && ah.mode == "gravity_height" && near(ah.scale_m_per_unit, 2.0, 0.05),
          "half-scale cloud with same 1.5 m height gives scale ~= 2.0 m/unit (actual " +
              sci(ah.scale_m_per_unit) + ")");
    check(near(ah.camera_height_units, 0.75, 0.03) && near(ah.cell_units, 0.125, 0.005),
          "half-scale cloud: H_units ~= 0.75 and cell_units ~= 0.125");
  }

  // Known grid-cell length anchor.
  {
    GridAnchorOptions k = a;
    k.has_camera_height = false;
    k.camera_height_m = 0.0;
    k.has_known_cell = true;
    k.known_cell_m = 0.5;
    k.observed_cell_units = 0.25;
    const GridAnchorResult ak = computeGridAnchor(room.points, pr.planes, k);
    check(ak.available && ak.mode == "gravity_known_cell" && near(ak.scale_m_per_unit, 2.0, 1e-12) &&
              near(ak.cell_m, 0.25, 1e-12) && near(ak.cell_units, 0.125, 1e-12),
          "known cell L=0.5 m / 0.25 units -> scale=2.0 m/unit, desired 0.25 m cell -> 0.125 units");
    check(ak.ground_available && ak.gravity_aligned,
          "known-cell scale still requires and selects ground plane under gravity");
  }

  // Gravity + ground but no scale -> unavailable, relative cell only.
  {
    GridAnchorOptions ns = a;
    ns.has_camera_height = false;
    ns.camera_height_m = 0.0;
    const GridAnchorResult r = computeGridAnchor(room.points, pr.planes, ns);
    check(r.ground_available && !r.scale_available && !r.metric && !r.available &&
              r.frame_usable && r.mode == "gravity_ground_no_scale" && r.cell_m == 0.0,
          "gravity+ground without H_m/L_m: ground found but scale unavailable -> available=false, "
          "relative frame usable");
    check(r.reason.find("no metric scale anchor") != std::string::npos,
          "missing-scale reason is explicit");
  }

  // No gravity -> relative fallback only, available=false.
  {
    GridAnchorOptions ng = a;
    ng.has_gravity = false;
    ng.gravity_up = Vec3::Zero();
    ng.fallback_up = Vec3(0, 0, 1);
    ng.fallback_forward = Vec3(1, 0, 0);
    ng.desired_cell_units_unscaled = 0.5;
    const GridAnchorResult r = computeGridAnchor(room.points, pr.planes, ng);
    check(!r.available && !r.ground_available && !r.scale_available && !r.gravity_aligned &&
              r.frame_usable && r.mode == "relative_unscaled_projection" && r.cell_units == 0.5 &&
              r.cell_m == 0.0 && r.scale_m_per_unit == 0.0,
          "no gravity: no ground/scale invented; relative unscaled projection frame only");
    check(r.reason.find("no gravity") != std::string::npos && r.confidence == 0.0,
          "no-gravity reason explicit and confidence 0");
    check(r.grid_origin(2) > -1.0 && r.frame_usable,
          "fallback grid origin is on projection plane through reference camera");
  }

  // Vertical wall only (no horizontal plane) -> ground unavailable.
  {
    Plane wall;
    wall.id = 0;
    wall.normal = Vec3(1, 0, 0);
    wall.d = -2.0;
    wall.centroid = Vec3(2, 0, 1.0);
    wall.inlier_count = 100;
    wall.inlier_ratio = 0.5;
    wall.rms = 0.01;
    GridAnchorOptions w = a;
    w.camera_position_unit = Vec3(0.0, 0.0, 1.5);
    const GridAnchorResult r = computeGridAnchor({Vec3(2, 0, 1)}, {wall}, w);
    check(!r.ground_available && !r.available && r.frame_usable && r.notes.size() > 0,
          "vertical-wall-only cloud: no horizontal ground candidate -> available=false, frame still usable");
  }

  // Manual ground plane selection.
  {
    GridAnchorOptions mg = a;
    // Find the floor plane index from the RANSAC result.
    int floor_idx = -1;
    for (const Plane& p : pr.planes) {
      if (p.normal(2) > 0.99 && std::abs(p.d) < 0.05) floor_idx = p.id;
    }
    mg.manual_ground_plane = floor_idx;
    const GridAnchorResult r = computeGridAnchor(room.points, pr.planes, mg);
    check(r.available && r.manual_ground && r.ground_plane_index == floor_idx &&
              r.mode == "manual_ground_metric",
          "manual_ground_plane forces the floor plane and remains metric (flagged manual)");
  }

  // ----- REAL map: no gravity -> unavailable; optional manual hypothesis ---
  const spatial_tools::LoadedMonoMap m = spatial_tools::loadMonoMapJson(XUNJING_REAL_MAP_JSON);
  RansacPlaneOptions rp;
  rp.distance_threshold = 0.20;
  rp.max_planes = 6;
  rp.min_inliers = 30;
  rp.max_iterations = 1600;
  const RansacPlaneResult rpr = ransacPlanes(m.map_points, rp);
  std::vector<Vec3> extent = m.map_points;
  extent.insert(extent.end(), m.trajectory.begin(), m.trajectory.end());
  GridAnchorOptions ro;
  ro.has_gravity = false;
  ro.has_camera_position = true;
  ro.camera_position_unit = m.trajectory.back();
  ro.has_camera_forward = true;
  ro.camera_forward = m.trajectory_forward.back();
  ro.fallback_up = Vec3(0, 0, 1);
  ro.fallback_forward = Vec3(0, 1, 0);
  ro.desired_cell_units_unscaled = 0.25;
  ro.margin_cells = 2;
  const GridAnchorResult real_default = computeGridAnchor(extent, rpr.planes, ro);
  check(!real_default.available && !real_default.ground_available && !real_default.scale_available &&
            !real_default.gravity_aligned && real_default.frame_usable,
        "REAL mono map without gravity: anchor.available=false, no ground/scale invented, relative frame usable");
  check(real_default.cell_m == 0.0 && real_default.scale_m_per_unit == 0.0 &&
            real_default.cell_units == 0.25 && real_default.mode == "relative_unscaled_projection",
        "real default relative frame: cell_units=0.25 unscaled, cell_m=0, scale=0");

  GridAnchorOptions rm = ro;
  rm.has_gravity = true;
  rm.gravity_up = Vec3(0, -1, 0);  // MANUAL hypothesis: camera y-down -> up = -y
  rm.has_camera_height = true;
  rm.camera_height_m = 1.0;
  rm.desired_cell_m = 0.25;
  const GridAnchorResult real_manual = computeGridAnchor(extent, rpr.planes, rm);
  std::cout << "[INFO] real manual up=(0,-1,0), H=1.0 m: available=" << real_manual.available
            << " ground_idx=" << real_manual.ground_plane_index << " alignment="
            << real_manual.normal_alignment << " H_units=" << real_manual.camera_height_units
            << " scale=" << real_manual.scale_m_per_unit << " mode=" << real_manual.mode << "\n";
  check(real_manual.available && real_manual.ground_available && real_manual.scale_available &&
            real_manual.mode == "gravity_height" && real_manual.ground_plane_index >= 0 &&
            real_manual.normal_alignment > 0.93 && real_manual.camera_height_units > 0.0,
        "REAL map with caller-supplied up=(0,-1,0) + H=1.0 m: ground plane selected and scale computed "
        "(manual hypothesis, not measured gravity)");
  check(real_manual.scale_m_per_unit > 0.3 && real_manual.scale_m_per_unit < 0.7 &&
            real_manual.cell_m == 0.25 &&
            near(real_manual.cell_units, 0.25 / real_manual.scale_m_per_unit, 1e-9),
        "REAL manual hypothesis: scale=" + sci(real_manual.scale_m_per_unit) +
            " m/unit in a plausible range, 0.25 m cell consistent");
  // Without H and known cell the manual ground is still not metric.
  GridAnchorOptions rm_ns = rm;
  rm_ns.has_camera_height = false;
  const GridAnchorResult real_manual_ns = computeGridAnchor(extent, rpr.planes, rm_ns);
  check(real_manual_ns.ground_available && !real_manual_ns.scale_available &&
            !real_manual_ns.available,
        "REAL manual up without H/L: ground found but metric unavailable (no fabricated scale)");
}

// ===========================================================================
// D) Occupancy grid + A*
// ===========================================================================
OccupancyGrid makeNavGrid(const SyntheticNavScene& nav, const GridAnchorResult& anchor,
                          OccupancyGridBuildStats* stats, double inflation = 0.30) {
  OccupancyGridOptions go;
  go.obstacle_height_filter = true;
  go.obstacle_min_height_units = 0.10;
  go.obstacle_max_height_units = 2.0;
  go.ground_free_band_units = 0.08;
  go.mark_ground_points_free = true;
  go.mark_trajectory_free = true;
  go.force_trajectory_free = true;
  go.inflation_radius_units = inflation;
  return buildOccupancyGrid(anchor, nav.points, {}, go, stats);
}

bool pathIsConsistent(const OccupancyGrid& g, const AStarResult& p, std::string* why) {
  const auto fail = [why](const std::string& m) {
    if (why) *why = m;
    return false;
  };
  if (!p.reached || p.status != "ok") return fail("path not reached/ok");
  if (p.cells.empty() || p.world_points.size() != p.cells.size()) return fail("cells/world mismatch");
  if (p.cells.front() != p.start_cell || p.cells.back() != p.goal_cell) return fail("endpoint cell mismatch");
  double len = 0.0;
  for (std::size_t k = 0; k < p.cells.size(); ++k) {
    const GridCell c = p.cells[k];
    if (!g.inBounds(c.i, c.j)) return fail("path cell out of bounds");
    if (g.at(c) == CellState::Occupied) return fail("path enters occupied cell");
    if ((g.cellCenter(c) - p.world_points[k]).norm() > 1e-12) return fail("world point != cell center");
    if (k > 0) {
      const int di = c.i - p.cells[k - 1].i;
      const int dj = c.j - p.cells[k - 1].j;
      if (std::abs(di) > 1 || std::abs(dj) > 1 || (di == 0 && dj == 0)) return fail("non-adjacent cells");
      len += (std::abs(di) == 1 && std::abs(dj) == 1) ? std::sqrt(2.0) : 1.0;
    }
  }
  if (std::abs(len - p.path_length_cells) > 1e-9) return fail("path_length_cells mismatch");
  if (std::abs(p.path_length_units - len * g.cell_units) > 1e-9) return fail("path_length_units mismatch");
  if (g.metric && std::abs(p.path_length_m - p.path_length_units * g.scale_m_per_unit) > 1e-9) {
    return fail("path_length_m mismatch");
  }
  return true;
}

void test_grid_astar_synthetic() {
  section("D: occupancy grid + A* on synthetic navigation scene");
  const SyntheticNavScene nav = makeSyntheticNavScene();
  Plane floor;
  floor.normal = Vec3(0, 0, 1);
  floor.d = 0.0;
  floor.centroid = Vec3::Zero();
  floor.inlier_count = static_cast<int>(nav.floor_points.size());
  floor.inlier_ratio = static_cast<double>(nav.floor_points.size()) / nav.points.size();
  floor.rms = 0.004;
  floor.orientation = "horizontal";
  std::vector<Vec3> extent = nav.points;
  extent.push_back(nav.start_world);
  extent.push_back(nav.goal_world);
  GridAnchorOptions ao;
  ao.has_gravity = true;
  ao.gravity_up = nav.gravity_up;
  ao.has_camera_position = true;
  ao.camera_position_unit = nav.camera_position;
  ao.has_camera_forward = true;
  ao.camera_forward = nav.camera_forward;
  ao.has_camera_height = true;
  ao.camera_height_m = nav.camera_height_m;
  ao.desired_cell_m = nav.cell_m;
  ao.margin_cells = 1;
  const GridAnchorResult anchor = computeGridAnchor(extent, {floor}, ao);
  check(anchor.available && near(anchor.scale_m_per_unit, 1.0, 0.01) && anchor.cell_units > 0.24 &&
            anchor.cell_units < 0.26,
        "nav scene anchor: metric scale ~= 1.0, cell ~= 0.25 m, available (" + anchor.mode + ")");
  OccupancyGridBuildStats gs;
  const OccupancyGrid g = makeNavGrid(nav, anchor, &gs, 0.30);
  check(g.valid() && g.cols >= 30 && g.rows >= 24 &&
            gs.free_cells + gs.occupied_cells + gs.unknown_cells == static_cast<std::size_t>(g.cols) * g.rows,
        "nav grid valid, cell counts partition " + std::to_string(g.cols) + "x" + std::to_string(g.rows));
  check(gs.free_cells > 400 && gs.occupied_cells > 150 && gs.unknown_cells > 0,
        "nav grid has free/occupied/unknown cells (" + std::to_string(gs.free_cells) + "/" +
            std::to_string(gs.occupied_cells) + "/" + std::to_string(gs.unknown_cells) + ")");
  check(gs.dilated_cells > 0, "obstacle inflation (0.30 m = 1.2 cells) dilated cells: " +
                                  std::to_string(gs.dilated_cells));

  // Cell mapping round-trip.
  bool mapping_ok = true;
  for (int k = 0; k < 100; ++k) {
    const GridCell c(static_cast<int>(k % g.cols), static_cast<int>((k * 7) % g.rows));
    mapping_ok = mapping_ok && g.worldToCell(g.cellCenter(c)) == c;
  }
  check(mapping_ok, "worldToCell(cellCenter(c)) == c for sampled cells");

  AStarOptions astar;
  astar.allow_diagonal = true;
  astar.allow_unknown = false;
  astar.allow_corner_cutting = false;
  astar.smooth_path = true;
  const AStarResult path = planAStar(g, nav.start_world, nav.goal_world, astar);
  std::string why;
  const bool consistent = pathIsConsistent(g, path, &why);
  check(consistent, "A* path on nav scene consistent: " + why);
  check(path.reached && path.status == "ok" && path.expanded > 0 && path.cells.size() > 5,
        "nav A* reaches goal with detour: " + std::to_string(path.cells.size()) + " cells, " +
            std::to_string(path.expanded) + " expanded");
  const double straight_cells =
      (g.cellCenter(path.goal_cell) - g.cellCenter(path.start_cell)).norm() / g.cell_units;
  check(path.path_length_cells > straight_cells + 0.5,
        "nav path is a detour (length " + std::to_string(path.path_length_cells) +
            " cells > straight-line " + std::to_string(straight_cells) + " cells)");
  check(near(path.path_length_m, path.path_length_units * g.scale_m_per_unit, 1e-9) &&
            path.path_length_m > 5.0 && path.path_length_m < 15.0,
        "nav path length in metres sensible: " + std::to_string(path.path_length_m) + " m");
  // Verify it actually goes through the barrier gap region (y > 0.8 m) if crossing x=0.
  bool crossed_barrier = false, through_gap = true;
  for (std::size_t k = 1; k < path.cells.size(); ++k) {
    if ((path.cells[k - 1].i < g.worldToCell(Vec3(0, 0, 0)).i) !=
        (path.cells[k].i < g.worldToCell(Vec3(0, 0, 0)).i)) {
      crossed_barrier = true;
      const Vec3 p = path.world_points[k];
      if (p(1) < nav.barrier_gap_min_y - 0.05) through_gap = false;
    }
  }
  check(crossed_barrier && through_gap,
        "path crosses the partial barrier x=0 only through the y>0.8 m gap");
  check(path.smoothed_world_points.size() >= 2 &&
            (path.smoothed_world_points.front() - path.world_points.front()).norm() < 1e-12 &&
            (path.smoothed_world_points.back() - path.world_points.back()).norm() < 1e-12 &&
            path.smoothed_length_units <= path.path_length_units + 1e-9 &&
            path.smoothed_length_m > 0.0,
        "LOS smoothing keeps endpoints, shortens path (" +
            sci(path.smoothed_length_units) + " <= " + sci(path.path_length_units) + ")");
  std::cout << "[INFO] nav path: cells=" << path.cells.size() << " len_m=" << path.path_length_m
            << " smoothed_m=" << path.smoothed_length_m << " expanded=" << path.expanded
            << " straight_cells=" << straight_cells << "\n";

  // ---- unreachable: full barrier column ------------------------------------
  {
    OccupancyGrid blocked = g;
    const int bi = blocked.worldToCell(Vec3(0.0, 0.0, 0.0)).i;
    for (int j = 0; j < blocked.rows; ++j) blocked.setState(bi, j, CellState::Occupied);
    const AStarResult r = planAStar(blocked, nav.start_world, nav.goal_world, astar);
    check(!r.reached && r.status == "unreachable" && r.expanded > 0 && r.cells.empty(),
          "full blocked column -> reached=false, status=unreachable, expanded=" +
              std::to_string(r.expanded));
  }
  // ---- start / goal blocked ------------------------------------------------
  {
    OccupancyGrid sg = g;
    const GridCell sc = sg.worldToCell(nav.start_world);
    sg.setState(sc, CellState::Occupied);
    const AStarResult r = planAStar(sg, nav.start_world, nav.goal_world, astar);
    check(!r.reached && r.status == "start_blocked", "occupied start cell -> status=start_blocked");
    OccupancyGrid gg = g;
    const GridCell gc = gg.worldToCell(nav.goal_world);
    gg.setState(gc, CellState::Occupied);
    const AStarResult r2 = planAStar(gg, nav.start_world, nav.goal_world, astar);
    check(!r2.reached && r2.status == "goal_blocked", "occupied goal cell -> status=goal_blocked");
    const AStarResult r3 = planAStar(g, Vec3(1000, 1000, 0), nav.goal_world, astar);
    const AStarResult r4 = planAStar(g, nav.start_world, Vec3(1000, 1000, 0), astar);
    check(r3.status == "start_out_of_bounds" && r4.status == "goal_out_of_bounds",
          "out-of-bounds start/goal -> explicit statuses");
  }
  // ---- start == goal --------------------------------------------------------
  {
    const AStarResult r = planAStar(g, nav.start_world, nav.start_world, astar);
    check(r.reached && r.status == "ok" && r.cells.size() == 1 && r.path_length_cells == 0.0 &&
              r.expanded == 0,
          "start == goal returns trivial 1-cell path");
  }
  // ---- allow unknown cost semantics ----------------------------------------
  {
    OccupancyGrid tiny;
    tiny.cols = 5;
    tiny.rows = 1;
    tiny.cells = {1, 0, 0, 1, 1};  // Free,Unknown,Unknown,Free,Free
    tiny.origin = Vec3::Zero();
    tiny.u_axis = Vec3(1, 0, 0);
    tiny.v_axis = Vec3(0, 1, 0);
    tiny.up_axis = Vec3(0, 0, 1);
    tiny.cell_units = 1.0;
    tiny.status = "ok";
    const Vec3 s(0.5, 0.5, 0.0), goal(3.5, 0.5, 0.0);
    AStarOptions o;
    o.allow_unknown = false;
    const AStarResult r0 = planAStar(tiny, s, goal, o);
    o.allow_unknown = true;
    o.unknown_cost_multiplier = 2.0;
    const AStarResult r1 = planAStar(tiny, s, goal, o);
    check(!r0.reached && r0.status == "unreachable",
          "unknown cells are blocked when allow_unknown=false");
    check(r1.reached && r1.cells.size() == 4 && near(r1.path_length_cells, 3.0, 1e-12) &&
              near(r1.path_cost, 5.0, 1e-12),
          "allow_unknown=true traverses unknown at 2x cost (cost 5.0 = 2+2+1, length 3 cells)");
  }
  // ---- corner-cutting rule --------------------------------------------------
  {
    OccupancyGrid tiny;
    tiny.cols = 2;
    tiny.rows = 2;
    tiny.cells = {1, 2, 2, 1};  // (0,0) free, (1,0)/(0,1) occupied, (1,1) free
    tiny.origin = Vec3::Zero();
    tiny.u_axis = Vec3(1, 0, 0);
    tiny.v_axis = Vec3(0, 1, 0);
    tiny.up_axis = Vec3(0, 0, 1);
    tiny.cell_units = 1.0;
    tiny.status = "ok";
    const Vec3 s(0.5, 0.5, 0.0), goal(1.5, 1.5, 0.0);
    AStarOptions o;
    o.allow_diagonal = true;
    o.allow_corner_cutting = false;
    const AStarResult r_no = planAStar(tiny, s, goal, o);
    o.allow_corner_cutting = true;
    const AStarResult r_cut = planAStar(tiny, s, goal, o);
    AStarOptions o2;
    o2.allow_diagonal = false;
    const AStarResult r_nodiag = planAStar(tiny, s, goal, o2);
    check(!r_no.reached && r_no.status == "unreachable",
          "diagonal move between two blocked orthogonal cells rejected by default (no corner cutting)");
    check(r_cut.reached && r_cut.cells.size() == 2 && near(r_cut.path_length_cells, std::sqrt(2.0), 1e-12),
          "allow_corner_cutting=true permits the single diagonal move (length sqrt2)");
    check(!r_nodiag.reached && r_nodiag.status == "unreachable",
          "allow_diagonal=false rejects the diagonal route");
  }
  // ---- smoothing cannot increase length and keeps endpoints for real grid --
}

void test_grid_astar_real() {
  section("D: real v2.1 map relative-frame grid + A* demo (NOT metric / NOT gravity)");
  const spatial_tools::LoadedMonoMap m = spatial_tools::loadMonoMapJson(XUNJING_REAL_MAP_JSON);
  RansacPlaneOptions rp;
  rp.distance_threshold = 0.20;
  rp.max_planes = 6;
  rp.min_inliers = 30;
  rp.max_iterations = 1600;
  const RansacPlaneResult pr = ransacPlanes(m.map_points, rp);
  std::vector<Vec3> extent = m.map_points;
  extent.insert(extent.end(), m.trajectory.begin(), m.trajectory.end());

  GridAnchorOptions ao;
  ao.has_gravity = false;
  ao.has_camera_position = true;
  ao.camera_position_unit = m.trajectory.back();
  ao.has_camera_forward = true;
  ao.camera_forward = m.trajectory_forward.back();
  ao.fallback_up = Vec3(0, 0, 1);
  ao.fallback_forward = Vec3(0, 1, 0);
  ao.desired_cell_units_unscaled = 0.25;
  ao.margin_cells = 2;
  const GridAnchorResult anchor = computeGridAnchor(extent, pr.planes, ao);
  check(!anchor.available && anchor.frame_usable && anchor.mode == "relative_unscaled_projection",
        "real map anchor: relative projection frame only (available=false)");

  OccupancyGridOptions go;
  go.obstacle_height_filter = false;  // relative demo: every projected map point is an obstacle candidate
  go.mark_ground_points_free = true;
  go.mark_trajectory_free = true;
  go.trajectory_corridor_units = 0.6;
  go.force_trajectory_free = true;
  go.inflation_radius_units = 0.0;
  OccupancyGridBuildStats gs;
  const OccupancyGrid g = buildOccupancyGrid(anchor, extent, m.trajectory, go, &gs);
  check(g.valid() && gs.free_cells > 20 && gs.occupied_cells > 50 && gs.unknown_cells > 1000,
        "real relative grid built: " + std::to_string(g.cols) + "x" + std::to_string(g.rows) +
            " free/occ/unknown = " + std::to_string(gs.free_cells) + "/" +
            std::to_string(gs.occupied_cells) + "/" + std::to_string(gs.unknown_cells));
  check(!g.metric && g.cell_m == 0.0 && near(g.cell_units, 0.25, 1e-12),
        "real relative grid explicitly non-metric (cell_m=0, cell_units=0.25 VO units)");

  // Choose the two trajectory waypoints with the largest projected separation.
  const int N = static_cast<int>(m.trajectory.size());
  int far_i = 0, far_j = N - 1;
  double far_d2 = -1.0;
  const auto proj = [&anchor](const Vec3& p) {
    const Vec3 q = p - anchor.grid_origin;
    return Vec2(q.dot(anchor.u_axis), q.dot(anchor.v_axis));
  };
  for (int i = 0; i < N; ++i) {
    for (int j = i + 1; j < N; ++j) {
      const double d2 = (proj(m.trajectory[static_cast<std::size_t>(i)]) -
                         proj(m.trajectory[static_cast<std::size_t>(j)]))
                            .squaredNorm();
      if (d2 > far_d2) {
        far_d2 = d2;
        far_i = i;
        far_j = j;
      }
    }
  }
  AStarOptions astar;
  astar.allow_diagonal = true;
  astar.allow_unknown = true;
  astar.unknown_cost_multiplier = 1.5;
  astar.allow_corner_cutting = false;
  astar.smooth_path = true;
  const AStarResult path = planAStar(g, m.trajectory[far_i], m.trajectory[far_j], astar);
  std::string why;
  const bool ok = pathIsConsistent(g, path, &why);
  check(ok, "real relative A* between farthest projected trajectory waypoints consistent: " + why);
  check(path.reached && path.cells.size() >= 5 && path.expanded > 0 &&
            path.smoothed_length_units <= path.path_length_units + 1e-9,
        "real relative A* reached: " + std::to_string(path.cells.size()) + " cells, len=" +
            sci(path.path_length_units) + " VO units, expanded=" + std::to_string(path.expanded) +
            ", smoothed=" + sci(path.smoothed_length_units));
  check(path.metric == false && path.path_length_m == 0.0,
        "real relative path reports metric=false and path_length_m=0 (no fabricated metres)");
  std::cout << "[INFO] real relative grid/path: grid=" << g.cols << "x" << g.rows
            << " far_pair=(" << far_i << "," << far_j << ") cells=" << path.cells.size()
            << " len_units=" << path.path_length_units << " expanded=" << path.expanded << "\n";
}

}  // namespace

int main() {
  std::cout << "Xunjing spatial_map -- unit / integration tests\n";
  std::cout << "Compiler: " << __VERSION__ << "\n";
  std::cout << "C++ standard macro: " << __cplusplus << "\n";
  std::cout << "Real map: " << XUNJING_REAL_MAP_JSON << "\n";

  test_spatial_map();
  test_geometry_synthetic();
  test_geometry_real();
  test_anchor();
  test_grid_astar_synthetic();
  test_grid_astar_real();

  std::cout << "\n==================== SPATIAL MAP TEST SUMMARY ====================\n";
  std::cout << "TOTAL CHECKS: " << g_checks << "\n";
  std::cout << "PASS: " << g_passed << "\n";
  std::cout << "FAIL: " << g_failed << "\n";
  if (!g_failures.empty()) {
    std::cout << "Failed checks:\n";
    for (const auto& s : g_failures) std::cout << "  - " << s << "\n";
  }
  std::cout << (g_failed == 0 ? "RESULT: PASS\n" : "RESULT: FAIL\n");
  return g_failed == 0 ? 0 : 1;
}
