#pragma once
//
// Incremental voxel-deduplicated spatial map built on the Xunjing ikd-Tree.
//
// Implements the task-A layer:
//   * addPoints() inserts only points whose voxel has not been seen before
//     (per-frame incremental insertion with voxel de-duplication);
//   * exact kNN, radius and box queries on the underlying incremental kd-tree;
//   * lazy erase by id / exact coordinate / box / radius, and rebuild;
//   * query work counters and memory accounting for benchmarking.
//
// Voxel size is in the same VO world units as the points.  A point is mapped
// to voxel key (floor(x/v), floor(y/v), floor(z/v)).  voxel_size <= 0 disables
// de-duplication (every point is inserted and receives its own id), which is
// what the kNN benchmark uses for exact-N comparisons.
//
// Header-only, C++17, Eigen-only, no I/O, not thread-safe.
//

#include <Eigen/Core>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "xunjing/spatial/ikd_tree.hpp"
#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct SpatialMapOptions {
  // > 0: voxel de-duplication with this edge length (VO world units).
  // <= 0: de-duplication disabled (exact-N kNN benchmark mode).
  double voxel_size = 0.0;
  IKDTreeOptions tree_options;
};

struct AddPointsStats {
  std::size_t input = 0;
  std::size_t inserted = 0;
  std::size_t duplicate_voxels = 0;
  std::size_t active_after = 0;
  double elapsed_ms = 0.0;
};

struct SpatialMapStats {
  std::size_t active_points = 0;
  std::size_t stored_nodes = 0;       // includes lazy tombstones
  std::size_t deleted_points = 0;
  std::size_t voxel_count = 0;        // occupied voxels when dedup is enabled
  std::size_t height = 0;
  std::uint64_t insertions = 0;
  std::uint64_t erasures = 0;
  std::uint64_t duplicate_voxels_skipped = 0;
  std::uint64_t rebuilds = 0;
  std::uint64_t rebuilds_balance = 0;
  std::uint64_t rebuilds_deleted = 0;
  std::uint64_t rebuilds_manual = 0;
  std::size_t query_count = 0;
  std::size_t knn_queries = 0;
  std::size_t radius_queries = 0;
  std::size_t box_queries = 0;
  std::size_t last_query_visited = 0;
  std::size_t last_query_pruned = 0;
  std::size_t last_query_returned = 0;
  std::size_t tree_node_bytes = 0;
  std::size_t estimated_tree_memory_bytes = 0;
  double voxel_size = 0.0;
};

class IncrementalSpatialMap {
 public:
  using Point = Vec3;
  using Id = std::uint64_t;
  using Neighbor = IKDTreeNeighbor;

  struct VoxelKey {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;
    bool operator==(const VoxelKey& o) const { return x == o.x && y == o.y && z == o.z; }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& k) const noexcept {
      // SplitMix64-style mixing of the three integer lattice coordinates.
      std::uint64_t h = 0x9e3779b97f4a7c15ull;
      auto mix = [&h](std::uint64_t v) {
        v += 0x9e3779b97f4a7c15ull;
        v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ull;
        v = (v ^ (v >> 27)) * 0x94d049bb133111ebull;
        v ^= (v >> 31);
        h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
      };
      mix(static_cast<std::uint64_t>(k.x));
      mix(static_cast<std::uint64_t>(k.y));
      mix(static_cast<std::uint64_t>(k.z));
      return static_cast<std::size_t>(h);
    }
  };

  IncrementalSpatialMap() = default;
  explicit IncrementalSpatialMap(const SpatialMapOptions& options)
      : options_(options), tree_(options.tree_options) {
    if (!std::isfinite(options_.voxel_size)) {
      throw std::invalid_argument("xunjing::spatial::IncrementalSpatialMap: voxel_size must be finite");
    }
  }

  // Adds a batch (typically one VO frame / keyframe).  Points in an already
  // occupied voxel are skipped when voxel_size > 0.  All points are validated
  // as finite before any insertion, so a bad batch is rejected atomically.
  AddPointsStats addPoints(const std::vector<Point>& points);
  AddPointsStats addPoint(const Point& point);

  // Erase by insertion id (lazy tombstone in the tree; immediately frees the
  // occupied voxel so a later point in that voxel can be inserted).
  bool eraseById(Id id);
  // Erase all live points bitwise equal to `point` (uses an exact radius-0 query).
  std::size_t eraseExact(const Point& point);
  // Erase all live points inside the closed box [low, high].
  std::size_t eraseBox(const Point& low, const Point& high);
  // Erase all live points within Euclidean distance `radius` of `center`.
  std::size_t eraseNear(const Point& center, double radius);

  // Drop tombstones and rebalance the whole tree (O(n log n)).  Voxel keys of
  // live points are unchanged and preserved.
  void rebuild();
  void clear();

  // ---- queries (sorted output contracts match IKDTree) --------------------
  std::size_t kNearest(const Point& query, std::size_t k,
                       std::vector<Neighbor>& out) const;
  std::vector<Neighbor> kNearest(const Point& query, std::size_t k) const;
  std::size_t radiusSearch(const Point& query, double radius,
                           std::vector<Neighbor>& out,
                           std::size_t max_results = 0) const;
  std::vector<Neighbor> radiusSearch(const Point& query, double radius,
                                     std::size_t max_results = 0) const;
  std::size_t boxSearch(const Point& low, const Point& high,
                        std::vector<Neighbor>& out,
                        std::size_t max_results = 0) const;
  std::vector<Neighbor> boxSearch(const Point& low, const Point& high) const;

  std::size_t size() const { return tree_.size(); }
  bool empty() const { return tree_.empty(); }
  bool contains(Id id) const { return tree_.contains(id); }
  double voxelSize() const { return options_.voxel_size; }
  std::size_t voxelCount() const { return voxel_to_id_.size(); }

  // True if this point's voxel is currently occupied (requires voxel_size > 0).
  bool hasVoxel(const Point& point) const;

  SpatialMapStats stats() const;
  bool validate(std::string* reason = nullptr) const;

  // Escape hatches for advanced callers / benchmarks.  The map owns the tree;
  // callers must not mutate it directly.
  const IKDTree& tree() const { return tree_; }
  const SpatialMapOptions& options() const { return options_; }

 private:
  VoxelKey voxelKey(const Point& p) const;

  SpatialMapOptions options_;
  IKDTree tree_;
  std::unordered_map<VoxelKey, Id, VoxelKeyHash> voxel_to_id_;
  std::unordered_map<Id, VoxelKey> id_to_voxel_;
  std::uint64_t duplicate_skips_ = 0;

  mutable std::size_t query_count_ = 0;
  mutable std::size_t knn_queries_ = 0;
  mutable std::size_t radius_queries_ = 0;
  mutable std::size_t box_queries_ = 0;
};

// ===========================================================================
// Implementation
// ===========================================================================

inline IncrementalSpatialMap::VoxelKey IncrementalSpatialMap::voxelKey(const Point& p) const {
  const double inv = 1.0 / options_.voxel_size;
  // Clamp to int64 range defensively (finite inputs are validated by caller).
  auto cell = [inv](double v) -> std::int64_t {
    const double f = std::floor(v * inv);
    if (f > 9.0e18) return static_cast<std::int64_t>(9000000000000000000LL);
    if (f < -9.0e18) return static_cast<std::int64_t>(-9000000000000000000LL);
    return static_cast<std::int64_t>(f);
  };
  return VoxelKey{cell(p(0)), cell(p(1)), cell(p(2))};
}

inline AddPointsStats IncrementalSpatialMap::addPoint(const Point& point) {
  return addPoints(std::vector<Point>{point});
}

inline AddPointsStats IncrementalSpatialMap::addPoints(const std::vector<Point>& points) {
  const auto t0 = std::chrono::steady_clock::now();
  AddPointsStats out;
  out.input = points.size();
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (!points[i].allFinite()) {
      throw std::invalid_argument("xunjing::spatial::IncrementalSpatialMap::addPoints: non-finite point at index " +
                                  std::to_string(i));
    }
  }
  const bool dedup = options_.voxel_size > 0.0;
  for (const Point& p : points) {
    VoxelKey key;
    if (dedup) {
      key = voxelKey(p);
      if (voxel_to_id_.find(key) != voxel_to_id_.end()) {
        ++out.duplicate_voxels;
        ++duplicate_skips_;
        continue;
      }
    }
    Id id;
    try {
      id = tree_.insert(p);
    } catch (...) {
      // Keep wrapper-owned voxel maps consistent if insertion fails.  Inputs
      // were validated finite above, so this is only defensive.
      if (dedup) {
        // key was not committed yet; nothing to roll back.
      }
      throw;
    }
    if (dedup) {
      voxel_to_id_.emplace(key, id);
      id_to_voxel_.emplace(id, key);
    }
    ++out.inserted;
  }
  out.active_after = tree_.size();
  out.elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

inline bool IncrementalSpatialMap::eraseById(Id id) {
  const bool ok = tree_.eraseById(id);
  if (!ok) return false;
  if (options_.voxel_size > 0.0) {
    const auto it = id_to_voxel_.find(id);
    if (it != id_to_voxel_.end()) {
      voxel_to_id_.erase(it->second);
      id_to_voxel_.erase(it);
    }
  }
  return true;
}

inline std::size_t IncrementalSpatialMap::eraseExact(const Point& point) {
  if (!point.allFinite()) {
    throw std::invalid_argument("xunjing::spatial::IncrementalSpatialMap::eraseExact: non-finite point");
  }
  if (tree_.empty()) return 0;
  std::vector<Neighbor> hits;
  radiusSearch(point, 0.0, hits, 0);
  std::size_t removed = 0;
  for (const Neighbor& nb : hits) {
    if (nb.dist2 == 0.0 && eraseById(nb.id)) ++removed;
  }
  return removed;
}

inline std::size_t IncrementalSpatialMap::eraseBox(const Point& low, const Point& high) {
  if (tree_.empty()) return 0;
  std::vector<Neighbor> hits;
  boxSearch(low, high, hits, 0);
  std::size_t removed = 0;
  for (const Neighbor& nb : hits) {
    if (eraseById(nb.id)) ++removed;
  }
  return removed;
}

inline std::size_t IncrementalSpatialMap::eraseNear(const Point& center, double radius) {
  if (tree_.empty()) return 0;
  std::vector<Neighbor> hits;
  radiusSearch(center, radius, hits, 0);
  std::size_t removed = 0;
  for (const Neighbor& nb : hits) {
    if (eraseById(nb.id)) ++removed;
  }
  return removed;
}

inline void IncrementalSpatialMap::rebuild() {
  tree_.rebuild();
  if (options_.voxel_size > 0.0) {
    // Drop mappings for any ids that were already erased lazily.
    for (auto it = id_to_voxel_.begin(); it != id_to_voxel_.end();) {
      if (!tree_.contains(it->first)) {
        voxel_to_id_.erase(it->second);
        it = id_to_voxel_.erase(it);
      } else {
        ++it;
      }
    }
  }
}

inline void IncrementalSpatialMap::clear() {
  tree_.clear();
  voxel_to_id_.clear();
  id_to_voxel_.clear();
  duplicate_skips_ = 0;
  query_count_ = knn_queries_ = radius_queries_ = box_queries_ = 0;
}

inline std::size_t IncrementalSpatialMap::kNearest(const Point& query, std::size_t k,
                                                  std::vector<Neighbor>& out) const {
  const std::size_t n = tree_.kNearest(query, k, out);
  ++query_count_;
  ++knn_queries_;
  return n;
}

inline std::vector<IncrementalSpatialMap::Neighbor> IncrementalSpatialMap::kNearest(
    const Point& query, std::size_t k) const {
  std::vector<Neighbor> out;
  kNearest(query, k, out);
  return out;
}

inline std::size_t IncrementalSpatialMap::radiusSearch(const Point& query, double radius,
                                                       std::vector<Neighbor>& out,
                                                       std::size_t max_results) const {
  const std::size_t n = tree_.radiusSearch(query, radius, out, max_results);
  ++query_count_;
  ++radius_queries_;
  return n;
}

inline std::vector<IncrementalSpatialMap::Neighbor> IncrementalSpatialMap::radiusSearch(
    const Point& query, double radius, std::size_t max_results) const {
  std::vector<Neighbor> out;
  radiusSearch(query, radius, out, max_results);
  return out;
}

inline std::size_t IncrementalSpatialMap::boxSearch(const Point& low, const Point& high,
                                                    std::vector<Neighbor>& out,
                                                    std::size_t max_results) const {
  const std::size_t n = tree_.boxSearch(low, high, out, max_results);
  ++query_count_;
  ++box_queries_;
  return n;
}

inline std::vector<IncrementalSpatialMap::Neighbor> IncrementalSpatialMap::boxSearch(
    const Point& low, const Point& high) const {
  std::vector<Neighbor> out;
  boxSearch(low, high, out, 0);
  return out;
}

inline bool IncrementalSpatialMap::hasVoxel(const Point& point) const {
  if (!(options_.voxel_size > 0.0) || !point.allFinite()) return false;
  return voxel_to_id_.find(voxelKey(point)) != voxel_to_id_.end();
}

inline SpatialMapStats IncrementalSpatialMap::stats() const {
  const IKDTreeStats ts = tree_.stats();
  const IKDTreeQueryStats qs = tree_.lastQueryStats();
  SpatialMapStats s;
  s.active_points = ts.active_points;
  s.stored_nodes = ts.stored_nodes;
  s.deleted_points = ts.deleted_points;
  s.voxel_count = voxel_to_id_.size();
  s.height = ts.height;
  s.insertions = ts.insertions;
  s.erasures = ts.erasures;
  s.duplicate_voxels_skipped = duplicate_skips_;
  s.rebuilds = ts.rebuilds;
  s.rebuilds_balance = ts.rebuilds_balance;
  s.rebuilds_deleted = ts.rebuilds_deleted;
  s.rebuilds_manual = ts.rebuilds_manual;
  s.query_count = query_count_;
  s.knn_queries = knn_queries_;
  s.radius_queries = radius_queries_;
  s.box_queries = box_queries_;
  s.last_query_visited = qs.visited;
  s.last_query_pruned = qs.pruned;
  s.last_query_returned = qs.returned;
  s.tree_node_bytes = IKDTree::nodeMemoryBytes();
  s.estimated_tree_memory_bytes = tree_.memoryBytes();
  s.voxel_size = options_.voxel_size;
  return s;
}

inline bool IncrementalSpatialMap::validate(std::string* reason) const {
  std::string local;
  if (!tree_.validate(&local)) {
    if (reason) *reason = "tree: " + local;
    return false;
  }
  if (!(options_.voxel_size > 0.0)) {
    if (!voxel_to_id_.empty() || !id_to_voxel_.empty()) {
      if (reason) *reason = "voxel maps must be empty when de-duplication is disabled";
      return false;
    }
    return true;
  }
  if (voxel_to_id_.size() != tree_.size() || id_to_voxel_.size() != tree_.size()) {
    if (reason) *reason = "voxel map sizes do not match active point count";
    return false;
  }
  for (const auto& kv : voxel_to_id_) {
    if (!tree_.contains(kv.second)) {
      if (reason) *reason = "voxel map points to a non-live id";
      return false;
    }
    const auto it = id_to_voxel_.find(kv.second);
    if (it == id_to_voxel_.end() || !(it->second == kv.first)) {
      if (reason) *reason = "id_to_voxel / voxel_to_id mismatch";
      return false;
    }
  }
  return true;
}

}  // namespace xunjing::spatial
