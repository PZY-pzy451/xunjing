// mono_vo_ikd_index.h -- v24-C optional incremental map-point index built on the
// existing header-only ikd-Tree (third_party/slam/include/xunjing/slam/map/ikd_tree.hpp).
//
// ============================ HONEST SCOPE / 诚实边界 ============================
// * This is a standalone, header-only wrapper.  It is NOT called by
//   MonoVoEngine::process(), StreamActivity, the map loop post-processor, the
//   dense pipeline or the ESDF/nav planner.  The current production map path is
//   unchanged; this index is an optional new component ready for integration
//   once a caller adopts it (host-tested only in v24-C).
// * It provides: incremental insert (single + batch), erase-by-id, exact kNN,
//   radius search (via exact kNN + filter), stats and validate().  It uses the
//   existing ikd-Tree's lazy delete / scapegoat rebuild / exact kNN semantics.
// * Not thread-safe (same as ikd-Tree).  Map-point ids are the ikd insertion ids
//   (monotonic, not the map.json point ids); callers can maintain their own
//   external id map if needed.
// ==================================================================================
#pragma once

#include "xunjing/slam/map/ikd_tree.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace xunjing {
namespace mono_vo {

class MonoVoIkdIndex {
 public:
  using Tree = xunjing::slam::map::IKDTree;
  using Point = Tree::Point;
  using Id = Tree::Id;
  using Neighbor = Tree::Neighbor;

  explicit MonoVoIkdIndex(const xunjing::slam::map::IKDTreeOptions& opt =
                              xunjing::slam::map::IKDTreeOptions())
      : tree_(opt) {}

  /** Incremental insertion of one map point. Returns monotonic ikd id. */
  Id insert(const Point& p) { return tree_.insert(p); }

  /** Incremental insertion of a batch; all points validated before any insert. */
  std::vector<Id> insertBatch(const std::vector<Point>& pts) {
    return tree_.insert(pts);
  }

  /** Lazy deletion by ikd id. */
  bool eraseById(Id id) { return tree_.eraseById(id); }

  /** Exact k nearest (sorted by dist2, id). */
  std::vector<Neighbor> kNearest(const Point& q, std::size_t k) const {
    return tree_.kNearest(q, k);
  }

  /**
   * Radius search: all live points with squared distance <= radius^2, sorted by
   * (dist2, id).  Implemented with exact kNearest(k=size) + filter, so it is an
   * exact reference path for the host tests; for very large trees a dedicated
   * radius pruner would be faster (not needed for the small map-point sets here).
   */
  std::vector<Neighbor> radiusSearch(const Point& q, double radius) const {
    std::vector<Neighbor> out;
    if (!(radius >= 0.0) || tree_.empty()) return out;
    const double r2 = radius * radius;
    std::vector<Neighbor> all = tree_.kNearest(q, tree_.size());
    for (const auto& n : all) {
      if (n.dist2 <= r2) out.push_back(n);
    }
    return out;
  }

  std::size_t size() const { return tree_.size(); }
  bool empty() const { return tree_.empty(); }
  bool contains(Id id) const { return tree_.contains(id); }
  std::size_t height() const { return tree_.height(); }
  xunjing::slam::map::IKDTreeStats stats() const { return tree_.stats(); }
  bool validate(std::string* reason = nullptr) const { return tree_.validate(reason); }
  void rebuild() { tree_.rebuild(); }
  void clear() { tree_.clear(); }
  const Tree& tree() const { return tree_; }
  Tree& tree() { return tree_; }

 private:
  Tree tree_;
};

}  // namespace mono_vo
}  // namespace xunjing
