#pragma once
//
// Incremental kd-tree (ikd-Tree) for the Xunjing stereo-inertial research core.
//
// This is a self-contained, header-only implementation written for this
// project.  It follows the incremental-kd-tree design ideas used by
// FAST-LIO2 / ikd-Tree (Cai et al., "ikd-Tree: An Incremental K-D Tree for
// Robotic Applications", 2021), but the code and data layout here are original:
//
//   * incremental insertion with deterministic tie handling (go left only on
//     strictly smaller split coordinate, otherwise right);
//   * O(log n) lazy point deletion by id ("deleted" flag, physical nodes stay
//     in place, subtree invalid counters are updated along the parent chain);
//   * scapegoat-style alpha balancing: whenever a subtree violates
//     max(size(left), size(right)) <= alpha * size(node), it is rebuilt from
//     its ACTIVE points into a perfectly median-split subtree.  The highest
//     violating ancestor on the modified root-to-leaf path is rebuilt;
//   * lazy-deletion cleanup: a subtree whose invalid fraction exceeds
//     deleted_rebuild_ratio is rebuilt, dropping the tombstones;
//   * exact k-nearest-neighbour queries using subtree bounding boxes,
//     best-first style branch-and-bound with a bounded max-heap, skipping
//     tombstones.  Ties in squared distance are broken by smaller insertion
//     id, and subtrees whose box distance equals the current worst distance
//     are still explored so tie-breaking stays exact;
//   * bulk erase by exact coordinate, closed axis-aligned box erase by
//     coordinate pruning, manual compaction via rebuild(), and structural
//     self-validation via validate().
//
// Points are Eigen::Vector3d (double).  Node memory is recycled across
// rebuilds; active ids are monotonically increasing and are never re-used.
// The tree is NOT thread-safe.  The library performs no I/O.
//
// Complexity (expected / amortised): insert, eraseById, kNearest O(log n + k)
// to O(log n + visited); rebuild O(m log m) for a subtree of m physical nodes.
// Bulk eraseBox is O(sqrt(n) + removed + rebuild cost) in the usual kd-tree
// bound.  alpha in (0.5, 1) and 0 <= deleted_rebuild_ratio <= 1.
//

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct IKDTreeOptions {
  // Scapegoat balance factor: a subtree is rebuilt when
  //   max(size(left), size(right)) > alpha * size(node).
  // Must satisfy 0.5 < alpha < 1.0.  Larger values rebuild less often.
  double alpha = 0.75;

  // A subtree is rebuilt (dropping tombstones) when
  //   invalid_nodes > deleted_rebuild_ratio * size(node).
  // 0.0 disables deletion-triggered rebuilds; 1.0 effectively disables them
  // too (invalid can never exceed size).  Must be in [0, 1].
  double deleted_rebuild_ratio = 0.30;

  // When false, all automatic rebuilds (balance and tombstone cleanup) are
  // disabled; queries remain correct, and manual rebuild() is still available.
  bool enable_rebuild = true;
};

struct IKDTreeStats {
  std::size_t active_points = 0;  // live points (physically present - tombstones)
  std::size_t stored_nodes = 0;   // physical nodes, including tombstones
  std::size_t deleted_points = 0; // tombstones currently stored in the tree
  std::size_t height = 0;         // number of nodes on the longest root-leaf path
  std::uint64_t insertions = 0;   // successful insert() calls (points inserted)
  std::uint64_t erasures = 0;     // points lazily deleted (all erase variants)
  std::uint64_t rebuilds = 0;     // total rebuildSubtree() calls (auto + manual)
  std::uint64_t rebuilds_balance = 0; // auto rebuilds where alpha balance was violated
  std::uint64_t rebuilds_deleted = 0; // auto rebuilds where deleted ratio was violated
  std::uint64_t rebuilds_manual = 0;  // rebuild() calls
};

struct IKDTreeNeighbor {
  std::uint64_t id = 0;  // insertion id of the matched point
  Vec3 point = Vec3::Zero();
  double dist2 = 0.0;    // squared Euclidean distance to the query
};

// Per-query work counters (for query-cost analysis / benchmarks).
struct IKDTreeQueryStats {
  std::size_t visited = 0;  // nodes whose bounds were accepted and whose point was tested
  std::size_t pruned = 0;   // recursive calls rejected by bounds / tombstone pruning
  std::size_t returned = 0; // neighbors returned by the last query
};

namespace detail {

inline void requireFinitePoint(const Vec3& p, const char* what) {
  if (!p.allFinite()) {
    throw std::invalid_argument(std::string("xunjing::spatial::IKDTree: non-finite point in ") +
                                what);
  }
}

inline bool samePoint(const Vec3& a, const Vec3& b) {
  return a(0) == b(0) && a(1) == b(1) && a(2) == b(2);
}

}  // namespace detail

class IKDTree {
 public:
  using Point = Vec3;
  using Id = std::uint64_t;
  using Neighbor = IKDTreeNeighbor;
  using Stats = IKDTreeStats;
  using Options = IKDTreeOptions;

  explicit IKDTree(const IKDTreeOptions& options = IKDTreeOptions());
  ~IKDTree();

  IKDTree(const IKDTree&) = delete;
  IKDTree& operator=(const IKDTree&) = delete;
  IKDTree(IKDTree&& other) noexcept;
  IKDTree& operator=(IKDTree&& other) noexcept;

  // Inserts a point and returns its monotonically increasing id.
  // Throws std::invalid_argument for non-finite coordinates.
  Id insert(const Point& point);

  // Inserts a batch.  All points are validated before any insertion so that a
  // bad coordinate does not leave a partially applied batch.
  std::vector<Id> insert(const std::vector<Point>& points);

  // Lazily marks the point with this id as deleted.  Returns false if the id
  // is unknown or was already erased.
  bool eraseById(Id id);

  // Lazily deletes ALL live points whose coordinates are bitwise equal to
  // `point` (duplicates are all removed).  Returns the number removed.
  std::size_t erase(const Point& point);

  // Lazily deletes all live points inside the closed axis-aligned box
  // [low, high] (bounds are inclusive).  Returns the number removed.
  // Throws std::invalid_argument if low/high contain NaN or low > high.
  std::size_t eraseBox(const Point& low, const Point& high);

  // Rebuilds the whole tree from scratch using only live points, dropping all
  // tombstones.  Live ids are preserved.  O(n log n).
  void rebuild();

  // Removes all points, nodes and statistics; options and the id counter are
  // reset (the next insert gets id 1).
  void clear();

  // k nearest neighbours of `query` among live points.
  // `out` is sorted ascending by (dist2, id).  Returns out.size(); at most
  // min(k, size()) entries are returned.  k == 0 returns empty.
  // Throws std::invalid_argument for non-finite query coordinates.
  std::size_t kNearest(const Point& query, std::size_t k,
                       std::vector<Neighbor>& out) const;
  std::vector<Neighbor> kNearest(const Point& query, std::size_t k) const;

  // All live points within Euclidean distance `radius` (closed ball) of
  // `query`, sorted ascending by (dist2, id).  max_results == 0 means no cap.
  // Throws std::invalid_argument for non-finite query or negative/NaN radius.
  std::size_t radiusSearch(const Point& query, double radius,
                           std::vector<Neighbor>& out,
                           std::size_t max_results = 0) const;
  std::vector<Neighbor> radiusSearch(const Point& query, double radius,
                                     std::size_t max_results = 0) const;

  // All live points inside the closed axis-aligned box [low, high], sorted by
  // ascending id (deterministic).  max_results == 0 means no cap.
  std::size_t boxSearch(const Point& low, const Point& high,
                        std::vector<Neighbor>& out,
                        std::size_t max_results = 0) const;
  std::vector<Neighbor> boxSearch(const Point& low, const Point& high) const;

  // Work counters of the most recent kNearest / radiusSearch / boxSearch.
  const IKDTreeQueryStats& lastQueryStats() const { return last_query_stats_; }

  std::size_t size() const { return active_.size(); }
  bool empty() const { return active_.empty(); }
  bool contains(Id id) const { return active_.find(id) != active_.end(); }

  // Longest root-to-leaf path in nodes (empty tree -> 0, single node -> 1).
  std::size_t height() const;

  Stats stats() const;

  // Memory accounting helpers for benchmarks (tree nodes only; excludes the
  // active-id hash map and caller-owned point vectors).
  static std::size_t nodeMemoryBytes();
  std::size_t memoryBytes() const;

  const IKDTreeOptions& options() const { return options_; }

  // Debug/self-check used by the unit tests: verifies parent links, subtree
  // sizes and invalid counts, exact bounding boxes, split-axis ordering,
  // active-map consistency, and (when enable_rebuild is true) the alpha
  // balance and tombstone-ratio invariants.  Returns false and fills *reason
  // on the first violation.
  bool validate(std::string* reason = nullptr) const;

 private:
  struct Node {
    Point point;
    Point min_bound;
    Point max_bound;
    Id id = 0;
    Node* left = nullptr;
    Node* right = nullptr;
    Node* parent = nullptr;
    int axis = 0;
    std::size_t size = 1;     // physical nodes in this subtree (incl. tombstones)
    std::size_t invalid = 0;  // tombstones in this subtree
    bool deleted = false;

    Node(const Point& p, Id point_id)
        : point(p), min_bound(p), max_bound(p), id(point_id) {}
  };

  struct HeapCompare {
    // std::priority_queue puts the "largest" element on top; we want the worst
    // retained neighbour on top: largest dist2, then largest id.
    bool operator()(const Neighbor& a, const Neighbor& b) const {
      if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
      return a.id < b.id;
    }
  };
  using NeighborHeap = std::priority_queue<Neighbor, std::vector<Neighbor>, HeapCompare>;

  static void pullUp(Node* node);
  bool balanceExceeded(const Node* node) const;
  bool deletedExceeded(const Node* node) const;
  bool shouldRebuild(const Node* node) const;

  Node* rebuildSubtree(Node* old_root);
  Node* buildBalanced(std::vector<Node*>& nodes, std::size_t lo, std::size_t hi,
                      Node* parent);

  // Rebalances the modified root-to-deepest-node path.  `path` holds pointers
  // from root to the deepest affected node.  It is updated in place while
  // ancestors are rebuilt and is empty on return.
  void rebalancePath(std::vector<Node*>& path);
  // Scans the tree and rebuilds violating subtrees until all invariants hold.
  void rebalanceAll();

  std::size_t markPoint(Node* node, const Point& point);
  std::size_t markBox(Node* node, const Point& low, const Point& high);

  void knnRec(const Node* node, const Point& query, std::size_t k,
              NeighborHeap& heap) const;
  void radiusRec(const Node* node, const Point& query, double radius2,
                 std::size_t max_results, NeighborHeap& heap) const;
  void boxRec(const Node* node, const Point& low, const Point& high,
              std::size_t max_results, std::vector<Neighbor>& out) const;
  bool validateRec(const Node* node, const Node* expected_parent,
                   std::unordered_map<Id, const Node*>& seen, std::size_t depth,
                   std::size_t& max_depth, std::string* reason) const;

  void destroyNodes();
  void resetAfterMove();

  static double boxDistanceSquared(const Node* node, const Point& query);

  IKDTreeOptions options_;
  Node* root_ = nullptr;
  std::unordered_map<Id, Node*> active_;
  Id next_id_ = 1;

  std::uint64_t insertions_ = 0;
  std::uint64_t erasures_ = 0;
  std::uint64_t rebuilds_ = 0;
  std::uint64_t rebuilds_balance_ = 0;
  std::uint64_t rebuilds_deleted_ = 0;
  std::uint64_t rebuilds_manual_ = 0;
  mutable IKDTreeQueryStats last_query_stats_;
};

// ===========================================================================
// Implementation
// ===========================================================================

inline IKDTree::IKDTree(const IKDTreeOptions& options) : options_(options) {
  if (!std::isfinite(options_.alpha) || !(options_.alpha > 0.5) ||
      !(options_.alpha < 1.0)) {
    throw std::invalid_argument(
        "xunjing::spatial::IKDTree: alpha must satisfy 0.5 < alpha < 1.0");
  }
  if (!std::isfinite(options_.deleted_rebuild_ratio) ||
      options_.deleted_rebuild_ratio < 0.0 ||
      options_.deleted_rebuild_ratio > 1.0) {
    throw std::invalid_argument(
        "xunjing::spatial::IKDTree: deleted_rebuild_ratio must be in [0, 1]");
  }
}

inline IKDTree::~IKDTree() { destroyNodes(); }

inline IKDTree::IKDTree(IKDTree&& other) noexcept
    : options_(other.options_),
      root_(other.root_),
      active_(std::move(other.active_)),
      next_id_(other.next_id_),
      insertions_(other.insertions_),
      erasures_(other.erasures_),
      rebuilds_(other.rebuilds_),
      rebuilds_balance_(other.rebuilds_balance_),
      rebuilds_deleted_(other.rebuilds_deleted_),
      rebuilds_manual_(other.rebuilds_manual_) {
  other.resetAfterMove();
}

inline IKDTree& IKDTree::operator=(IKDTree&& other) noexcept {
  if (this != &other) {
    destroyNodes();
    active_.clear();
    options_ = other.options_;
    root_ = other.root_;
    active_ = std::move(other.active_);
    next_id_ = other.next_id_;
    insertions_ = other.insertions_;
    erasures_ = other.erasures_;
    rebuilds_ = other.rebuilds_;
    rebuilds_balance_ = other.rebuilds_balance_;
    rebuilds_deleted_ = other.rebuilds_deleted_;
    rebuilds_manual_ = other.rebuilds_manual_;
    other.resetAfterMove();
  }
  return *this;
}

inline void IKDTree::resetAfterMove() {
  root_ = nullptr;
  active_.clear();
  next_id_ = 1;
  insertions_ = erasures_ = 0;
  rebuilds_ = rebuilds_balance_ = rebuilds_deleted_ = rebuilds_manual_ = 0;
}

inline void IKDTree::destroyNodes() {
  if (!root_) return;
  std::vector<Node*> stack;
  stack.push_back(root_);
  while (!stack.empty()) {
    Node* n = stack.back();
    stack.pop_back();
    if (n->left) stack.push_back(n->left);
    if (n->right) stack.push_back(n->right);
    delete n;
  }
  root_ = nullptr;
}

inline void IKDTree::clear() {
  destroyNodes();
  active_.clear();
  next_id_ = 1;
  insertions_ = erasures_ = 0;
  rebuilds_ = rebuilds_balance_ = rebuilds_deleted_ = rebuilds_manual_ = 0;
}

inline void IKDTree::pullUp(Node* node) {
  node->size = 1;
  node->invalid = node->deleted ? 1u : 0u;
  node->min_bound = node->point;
  node->max_bound = node->point;
  if (node->left) {
    node->size += node->left->size;
    node->invalid += node->left->invalid;
    node->min_bound = node->min_bound.cwiseMin(node->left->min_bound);
    node->max_bound = node->max_bound.cwiseMax(node->left->max_bound);
  }
  if (node->right) {
    node->size += node->right->size;
    node->invalid += node->right->invalid;
    node->min_bound = node->min_bound.cwiseMin(node->right->min_bound);
    node->max_bound = node->max_bound.cwiseMax(node->right->max_bound);
  }
}

inline bool IKDTree::balanceExceeded(const Node* node) const {
  const std::size_t ls = node->left ? node->left->size : 0;
  const std::size_t rs = node->right ? node->right->size : 0;
  return static_cast<double>(std::max(ls, rs)) >
         options_.alpha * static_cast<double>(node->size) + 1e-12;
}

inline bool IKDTree::deletedExceeded(const Node* node) const {
  if (!(options_.deleted_rebuild_ratio > 0.0)) return false;
  return static_cast<double>(node->invalid) >
         options_.deleted_rebuild_ratio * static_cast<double>(node->size) + 1e-12;
}

inline bool IKDTree::shouldRebuild(const Node* node) const {
  return options_.enable_rebuild && node != nullptr &&
         (balanceExceeded(node) || deletedExceeded(node));
}

// ---------------------------------------------------------------------------
// Insertion
// ---------------------------------------------------------------------------

inline IKDTree::Id IKDTree::insert(const Point& point) {
  detail::requireFinitePoint(point, "insert");
  const Id id = next_id_++;
  Node* node = new Node(point, id);

  if (!root_) {
    node->axis = 0;
    root_ = node;
    active_.emplace(id, node);
    ++insertions_;
    return id;
  }

  std::vector<Node*> path;
  path.reserve(64);
  Node* cur = root_;
  while (true) {
    path.push_back(cur);
    const int axis = cur->axis;
    if (point(axis) < cur->point(axis)) {
      if (cur->left) {
        cur = cur->left;
      } else {
        cur->left = node;
        node->parent = cur;
        break;
      }
    } else {
      if (cur->right) {
        cur = cur->right;
      } else {
        cur->right = node;
        node->parent = cur;
        break;
      }
    }
  }
  // Children cycle axes relative to their parent; rebuilt subtrees choose the
  // widest-spread axis instead (see buildBalanced).
  node->axis = (path.back()->axis + 1) % 3;

  active_.emplace(id, node);
  ++insertions_;
  for (auto it = path.rbegin(); it != path.rend(); ++it) pullUp(*it);
  rebalancePath(path);
  return id;
}

inline std::vector<IKDTree::Id> IKDTree::insert(const std::vector<Point>& points) {
  for (const Point& p : points) detail::requireFinitePoint(p, "insert batch");
  std::vector<Id> ids;
  ids.reserve(points.size());
  for (const Point& p : points) ids.push_back(insert(p));
  return ids;
}

// ---------------------------------------------------------------------------
// Lazy deletion
// ---------------------------------------------------------------------------

inline bool IKDTree::eraseById(Id id) {
  auto it = active_.find(id);
  if (it == active_.end()) return false;
  Node* target = it->second;
  active_.erase(it);
  target->deleted = true;
  ++erasures_;

  std::vector<Node*> path;
  path.reserve(64);
  for (Node* n = target; n != nullptr; n = n->parent) path.push_back(n);
  std::reverse(path.begin(), path.end());  // root .. target
  for (auto pit = path.rbegin(); pit != path.rend(); ++pit) pullUp(*pit);
  if (options_.enable_rebuild) rebalancePath(path);
  return true;
}

inline std::size_t IKDTree::markPoint(Node* node, const Point& point) {
  if (!node) return 0;
  // Conservative prune: bounds enclose every physical point in the subtree.
  if (!(node->min_bound.array() <= point.array()).all() ||
      !(node->max_bound.array() >= point.array()).all()) {
    return 0;
  }

  std::size_t removed = 0;
  if (!node->deleted && detail::samePoint(node->point, point)) {
    node->deleted = true;
    active_.erase(node->id);
    ++removed;
  }

  const int axis = node->axis;
  if (point(axis) < node->point(axis)) {
    removed += markPoint(node->left, point);
  } else if (point(axis) > node->point(axis)) {
    removed += markPoint(node->right, point);
  } else {
    // Equal split coordinates can live on either side after a rebuilt median
    // split that broke ties on the other coordinates.
    removed += markPoint(node->left, point);
    removed += markPoint(node->right, point);
  }
  if (removed > 0) pullUp(node);
  return removed;
}

inline std::size_t IKDTree::erase(const Point& point) {
  detail::requireFinitePoint(point, "erase");
  if (!root_) return 0;
  const std::size_t removed = markPoint(root_, point);
  if (removed > 0) {
    erasures_ += removed;
    if (options_.enable_rebuild) rebalanceAll();
  }
  return removed;
}

inline std::size_t IKDTree::markBox(Node* node, const Point& low, const Point& high) {
  if (!node) return 0;
  // No intersection with [low, high] -> prune.
  if (!(node->max_bound.array() >= low.array()).all() ||
      !(node->min_bound.array() <= high.array()).all()) {
    return 0;
  }

  std::size_t removed = 0;
  if (!node->deleted &&
      (node->point.array() >= low.array()).all() &&
      (node->point.array() <= high.array()).all()) {
    node->deleted = true;
    active_.erase(node->id);
    ++removed;
  }
  removed += markBox(node->left, low, high);
  removed += markBox(node->right, low, high);
  if (removed > 0) pullUp(node);
  return removed;
}

inline std::size_t IKDTree::eraseBox(const Point& low, const Point& high) {
  if (low.array().isNaN().any() || high.array().isNaN().any()) {
    throw std::invalid_argument("xunjing::spatial::IKDTree::eraseBox: NaN bound");
  }
  if ((low.array() > high.array()).any()) {
    throw std::invalid_argument("xunjing::spatial::IKDTree::eraseBox: require low <= high");
  }
  if (!root_) return 0;
  const std::size_t removed = markBox(root_, low, high);
  if (removed > 0) {
    erasures_ += removed;
    if (options_.enable_rebuild) rebalanceAll();
  }
  return removed;
}

// ---------------------------------------------------------------------------
// Rebuild / balancing
// ---------------------------------------------------------------------------

inline IKDTree::Node* IKDTree::buildBalanced(std::vector<Node*>& nodes, std::size_t lo,
                                            std::size_t hi, Node* parent) {
  if (lo >= hi) return nullptr;

  // Split on the widest-spread axis of this subset.
  Point mn = nodes[lo]->point;
  Point mx = nodes[lo]->point;
  for (std::size_t i = lo + 1; i < hi; ++i) {
    mn = mn.cwiseMin(nodes[i]->point);
    mx = mx.cwiseMax(nodes[i]->point);
  }
  const Point extent = mx - mn;
  int axis = 0;
  if (extent(1) > extent(axis)) axis = 1;
  if (extent(2) > extent(axis)) axis = 2;

  const std::size_t mid = lo + (hi - lo) / 2;
  const int a0 = axis;
  const int a1 = (axis + 1) % 3;
  const int a2 = (axis + 2) % 3;
  const auto cmp = [a0, a1, a2](const Node* a, const Node* b) {
    if (a->point(a0) != b->point(a0)) return a->point(a0) < b->point(a0);
    if (a->point(a1) != b->point(a1)) return a->point(a1) < b->point(a1);
    if (a->point(a2) != b->point(a2)) return a->point(a2) < b->point(a2);
    return a->id < b->id;
  };
  std::nth_element(nodes.begin() + static_cast<std::ptrdiff_t>(lo),
                   nodes.begin() + static_cast<std::ptrdiff_t>(mid),
                   nodes.begin() + static_cast<std::ptrdiff_t>(hi), cmp);

  Node* node = nodes[mid];
  node->axis = axis;
  node->parent = parent;
  node->deleted = false;
  node->left = buildBalanced(nodes, lo, mid, node);
  node->right = buildBalanced(nodes, mid + 1, hi, node);
  pullUp(node);
  return node;
}

inline IKDTree::Node* IKDTree::rebuildSubtree(Node* old_root) {
  if (!old_root) return nullptr;

  std::vector<Node*> survivors;
  survivors.reserve(old_root->size >= old_root->invalid
                        ? old_root->size - old_root->invalid
                        : 0);
  std::vector<Node*> stack;
  stack.push_back(old_root);
  while (!stack.empty()) {
    Node* n = stack.back();
    stack.pop_back();
    if (n->left) stack.push_back(n->left);
    if (n->right) stack.push_back(n->right);
    if (n->deleted) {
      active_.erase(n->id);
      delete n;
    } else {
      n->left = nullptr;
      n->right = nullptr;
      n->parent = nullptr;
      n->deleted = false;
      survivors.push_back(n);
    }
  }
  if (survivors.empty()) return nullptr;

  Node* new_root = buildBalanced(survivors, 0, survivors.size(), nullptr);
  for (Node* n : survivors) active_[n->id] = n;
  return new_root;
}

inline void IKDTree::rebalancePath(std::vector<Node*>& path) {
  while (!path.empty()) {
    std::size_t target_idx = path.size();
    bool balance_bad = false;
    bool deleted_bad = false;
    for (std::size_t i = 0; i < path.size(); ++i) {
      if (!shouldRebuild(path[i])) continue;
      target_idx = i;
      balance_bad = balanceExceeded(path[i]);
      deleted_bad = deletedExceeded(path[i]);
      break;  // highest (closest to root) violating ancestor
    }
    if (target_idx == path.size()) break;

    Node* target = path[target_idx];
    Node* parent = target->parent;
    bool target_is_left = false;
    if (parent) {
      if (parent->left == target) {
        target_is_left = true;
      } else if (parent->right != target) {
        throw std::logic_error("IKDTree: broken parent/child link during rebalance");
      }
    }

    Node* new_sub = rebuildSubtree(target);
    ++rebuilds_;
    if (balance_bad) ++rebuilds_balance_;
    if (deleted_bad) ++rebuilds_deleted_;

    if (!parent) {
      root_ = new_sub;
    } else if (target_is_left) {
      parent->left = new_sub;
    } else {
      parent->right = new_sub;
    }
    if (new_sub) new_sub->parent = parent;

    // Keep only the ancestors above the rebuilt subtree, plus its new root.
    path.resize(target_idx);
    if (new_sub) path.push_back(new_sub);
    for (std::size_t i = path.size(); i-- > 0;) pullUp(path[i]);
  }
}

inline void IKDTree::rebalanceAll() {
  if (!options_.enable_rebuild) return;
  while (root_) {
    // Preorder scan: the first violating node is the highest violating
    // subtree.  Rebuilding it removes tombstones and restores median balance;
    // repeat because ancestor sizes/bounds may have changed.
    Node* target = nullptr;
    bool balance_bad = false;
    bool deleted_bad = false;
    std::vector<Node*> stack;
    stack.push_back(root_);
    while (!stack.empty()) {
      Node* n = stack.back();
      stack.pop_back();
      const bool b = balanceExceeded(n);
      const bool d = deletedExceeded(n);
      if (b || d) {
        target = n;
        balance_bad = b;
        deleted_bad = d;
        break;
      }
      if (n->right) stack.push_back(n->right);
      if (n->left) stack.push_back(n->left);
    }
    if (!target) break;

    Node* parent = target->parent;
    bool target_is_left = false;
    if (parent) {
      if (parent->left == target) {
        target_is_left = true;
      } else if (parent->right != target) {
        throw std::logic_error("IKDTree: broken parent/child link during rebalance");
      }
    }

    Node* new_sub = rebuildSubtree(target);
    ++rebuilds_;
    if (balance_bad) ++rebuilds_balance_;
    if (deleted_bad) ++rebuilds_deleted_;

    if (!parent) {
      root_ = new_sub;
    } else if (target_is_left) {
      parent->left = new_sub;
    } else {
      parent->right = new_sub;
    }
    if (new_sub) new_sub->parent = parent;
    for (Node* p = parent; p != nullptr; p = p->parent) pullUp(p);
  }
}

inline void IKDTree::rebuild() {
  ++rebuilds_;
  ++rebuilds_manual_;
  if (!root_) return;
  Node* new_root = rebuildSubtree(root_);
  root_ = new_root;
  if (root_) root_->parent = nullptr;
}

// ---------------------------------------------------------------------------
// k-nearest-neighbour query
// ---------------------------------------------------------------------------

inline double IKDTree::boxDistanceSquared(const Node* node, const Point& query) {
  double d2 = 0.0;
  for (int i = 0; i < 3; ++i) {
    double d = 0.0;
    if (query(i) < node->min_bound(i)) {
      d = node->min_bound(i) - query(i);
    } else if (query(i) > node->max_bound(i)) {
      d = query(i) - node->max_bound(i);
    }
    d2 += d * d;
  }
  return d2;
}

inline void IKDTree::knnRec(const Node* node, const Point& query, std::size_t k,
                            NeighborHeap& heap) const {
  if (!node) return;
  if (node->invalid == node->size) {
    ++last_query_stats_.pruned;
    return;
  }

  // If the heap is full, prune when the box is strictly farther than the
  // current worst neighbour.  Equality is not pruned so that the (dist2, id)
  // tie-break remains exact.
  if (heap.size() >= k && boxDistanceSquared(node, query) > heap.top().dist2) {
    ++last_query_stats_.pruned;
    return;
  }
  ++last_query_stats_.visited;

  if (!node->deleted) {
    Neighbor cand;
    cand.id = node->id;
    cand.point = node->point;
    cand.dist2 = (node->point - query).squaredNorm();
    if (heap.size() < k) {
      heap.push(cand);
    } else {
      const Neighbor& worst = heap.top();
      if (cand.dist2 < worst.dist2 ||
          (cand.dist2 == worst.dist2 && cand.id < worst.id)) {
        heap.pop();
        heap.push(cand);
      }
    }
  }

  const double inf = std::numeric_limits<double>::infinity();
  const double dl = node->left ? boxDistanceSquared(node->left, query) : inf;
  const double dr = node->right ? boxDistanceSquared(node->right, query) : inf;
  // Visit the nearer child first so the heap tightens quickly.
  if (dl <= dr) {
    if (node->left) knnRec(node->left, query, k, heap);
    if (node->right) knnRec(node->right, query, k, heap);
  } else {
    if (node->right) knnRec(node->right, query, k, heap);
    if (node->left) knnRec(node->left, query, k, heap);
  }
}

inline std::size_t IKDTree::kNearest(const Point& query, std::size_t k,
                                     std::vector<Neighbor>& out) const {
  detail::requireFinitePoint(query, "kNearest");
  out.clear();
  last_query_stats_ = IKDTreeQueryStats();
  if (k == 0 || !root_) return 0;

  const std::size_t k_eff = std::min(k, active_.size());
  if (k_eff == 0) return 0;  // only tombstones remain (e.g. deletion cleanup disabled)
  NeighborHeap heap;
  knnRec(root_, query, k_eff, heap);
  out.reserve(heap.size());
  while (!heap.empty()) {
    out.push_back(heap.top());
    heap.pop();
  }
  std::sort(out.begin(), out.end(), [](const Neighbor& a, const Neighbor& b) {
    if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
    return a.id < b.id;
  });
  last_query_stats_.returned = out.size();
  return out.size();
}

inline std::vector<IKDTree::Neighbor> IKDTree::kNearest(const Point& query,
                                                       std::size_t k) const {
  std::vector<Neighbor> out;
  kNearest(query, k, out);
  return out;
}

inline void IKDTree::radiusRec(const Node* node, const Point& query, double radius2,
                               std::size_t max_results, NeighborHeap& heap) const {
  if (!node) return;
  if (node->invalid == node->size) {
    ++last_query_stats_.pruned;
    return;
  }
  const double box_d2 = boxDistanceSquared(node, query);
  if (box_d2 > radius2) {
    ++last_query_stats_.pruned;
    return;
  }
  if (max_results > 0 && heap.size() >= max_results && box_d2 > heap.top().dist2) {
    ++last_query_stats_.pruned;
    return;
  }
  ++last_query_stats_.visited;

  if (!node->deleted) {
    Neighbor cand;
    cand.id = node->id;
    cand.point = node->point;
    cand.dist2 = (node->point - query).squaredNorm();
    if (cand.dist2 <= radius2) {
      if (max_results == 0) {
        heap.push(cand);
      } else if (heap.size() < max_results) {
        heap.push(cand);
      } else {
        const Neighbor& worst = heap.top();
        if (cand.dist2 < worst.dist2 ||
            (cand.dist2 == worst.dist2 && cand.id < worst.id)) {
          heap.pop();
          heap.push(cand);
        }
      }
    }
  }

  const double dl = node->left ? boxDistanceSquared(node->left, query)
                               : std::numeric_limits<double>::infinity();
  const double dr = node->right ? boxDistanceSquared(node->right, query)
                                : std::numeric_limits<double>::infinity();
  if (dl <= dr) {
    if (node->left) radiusRec(node->left, query, radius2, max_results, heap);
    if (node->right) radiusRec(node->right, query, radius2, max_results, heap);
  } else {
    if (node->right) radiusRec(node->right, query, radius2, max_results, heap);
    if (node->left) radiusRec(node->left, query, radius2, max_results, heap);
  }
}

inline std::size_t IKDTree::radiusSearch(const Point& query, double radius,
                                         std::vector<Neighbor>& out,
                                         std::size_t max_results) const {
  detail::requireFinitePoint(query, "radiusSearch");
  if (!std::isfinite(radius) || radius < 0.0) {
    throw std::invalid_argument("xunjing::spatial::IKDTree::radiusSearch: radius must be finite and >= 0");
  }
  out.clear();
  last_query_stats_ = IKDTreeQueryStats();
  if (!root_ || active_.empty()) return 0;
  NeighborHeap heap;
  radiusRec(root_, query, radius * radius, max_results, heap);
  out.reserve(heap.size());
  while (!heap.empty()) {
    out.push_back(heap.top());
    heap.pop();
  }
  std::sort(out.begin(), out.end(), [](const Neighbor& a, const Neighbor& b) {
    if (a.dist2 != b.dist2) return a.dist2 < b.dist2;
    return a.id < b.id;
  });
  last_query_stats_.returned = out.size();
  return out.size();
}

inline std::vector<IKDTree::Neighbor> IKDTree::radiusSearch(const Point& query,
                                                           double radius,
                                                           std::size_t max_results) const {
  std::vector<Neighbor> out;
  radiusSearch(query, radius, out, max_results);
  return out;
}

inline void IKDTree::boxRec(const Node* node, const Point& low, const Point& high,
                            std::size_t max_results, std::vector<Neighbor>& out) const {
  if (!node) return;
  if (node->invalid == node->size) {
    ++last_query_stats_.pruned;
    return;
  }
  if (!(node->max_bound.array() >= low.array()).all() ||
      !(node->min_bound.array() <= high.array()).all()) {
    ++last_query_stats_.pruned;
    return;
  }
  ++last_query_stats_.visited;
  if (!node->deleted && (node->point.array() >= low.array()).all() &&
      (node->point.array() <= high.array()).all()) {
    Neighbor cand;
    cand.id = node->id;
    cand.point = node->point;
    cand.dist2 = 0.0;
    out.push_back(cand);
  }
  boxRec(node->left, low, high, max_results, out);
  boxRec(node->right, low, high, max_results, out);
}

inline std::size_t IKDTree::boxSearch(const Point& low, const Point& high,
                                      std::vector<Neighbor>& out,
                                      std::size_t max_results) const {
  if (low.array().isNaN().any() || high.array().isNaN().any()) {
    throw std::invalid_argument("xunjing::spatial::IKDTree::boxSearch: NaN bound");
  }
  if ((low.array() > high.array()).any()) {
    throw std::invalid_argument("xunjing::spatial::IKDTree::boxSearch: require low <= high");
  }
  out.clear();
  last_query_stats_ = IKDTreeQueryStats();
  if (!root_ || active_.empty()) return 0;
  boxRec(root_, low, high, max_results, out);
  std::sort(out.begin(), out.end(), [](const Neighbor& a, const Neighbor& b) {
    return a.id < b.id;
  });
  if (max_results > 0 && out.size() > max_results) out.resize(max_results);
  last_query_stats_.returned = out.size();
  return out.size();
}

inline std::vector<IKDTree::Neighbor> IKDTree::boxSearch(const Point& low,
                                                         const Point& high) const {
  std::vector<Neighbor> out;
  boxSearch(low, high, out, 0);
  return out;
}

// ---------------------------------------------------------------------------
// Introspection / validation
// ---------------------------------------------------------------------------

inline std::size_t IKDTree::nodeMemoryBytes() { return sizeof(Node); }

inline std::size_t IKDTree::memoryBytes() const {
  return (root_ ? root_->size : 0) * sizeof(Node);
}

inline std::size_t IKDTree::height() const {
  if (!root_) return 0;
  std::size_t max_depth = 0;
  std::vector<std::pair<const Node*, std::size_t>> stack;
  stack.emplace_back(root_, 1);
  while (!stack.empty()) {
    const auto [node, depth] = stack.back();
    stack.pop_back();
    max_depth = std::max(max_depth, depth);
    if (node->left) stack.emplace_back(node->left, depth + 1);
    if (node->right) stack.emplace_back(node->right, depth + 1);
  }
  return max_depth;
}

inline IKDTreeStats IKDTree::stats() const {
  IKDTreeStats s;
  s.active_points = active_.size();
  s.stored_nodes = root_ ? root_->size : 0;
  s.deleted_points = root_ ? root_->invalid : 0;
  s.height = height();
  s.insertions = insertions_;
  s.erasures = erasures_;
  s.rebuilds = rebuilds_;
  s.rebuilds_balance = rebuilds_balance_;
  s.rebuilds_deleted = rebuilds_deleted_;
  s.rebuilds_manual = rebuilds_manual_;
  return s;
}

inline bool IKDTree::validateRec(const Node* node, const Node* expected_parent,
                                 std::unordered_map<Id, const Node*>& seen,
                                 std::size_t depth, std::size_t& max_depth,
                                 std::string* reason) const {
  if (!node) return true;
  const auto fail = [reason](const std::string& msg) {
    if (reason) *reason = msg;
    return false;
  };

  if (node->parent != expected_parent) return fail("parent link mismatch");
  if (!node->point.allFinite() || !node->min_bound.allFinite() ||
      !node->max_bound.allFinite()) {
    return fail("non-finite node data");
  }
  if (node->axis < 0 || node->axis > 2) return fail("invalid split axis");
  if (!seen.emplace(node->id, node).second) return fail("duplicate node id");
  max_depth = std::max(max_depth, depth);

  if ((node->min_bound.array() > node->max_bound.array()).any()) {
    return fail("min_bound > max_bound");
  }
  if ((node->point.array() < node->min_bound.array()).any() ||
      (node->point.array() > node->max_bound.array()).any()) {
    return fail("node point outside its subtree bounds");
  }

  std::size_t ls = 0, rs = 0, li = 0, ri = 0;
  if (node->left) {
    if (node->left->parent != node) return fail("left child parent mismatch");
    if (!(node->left->max_bound(node->axis) <= node->point(node->axis))) {
      return fail("left subtree violates split-axis ordering");
    }
    if (!validateRec(node->left, node, seen, depth + 1, max_depth, reason)) return false;
    ls = node->left->size;
    li = node->left->invalid;
  }
  if (node->right) {
    if (node->right->parent != node) return fail("right child parent mismatch");
    if (!(node->right->min_bound(node->axis) >= node->point(node->axis))) {
      return fail("right subtree violates split-axis ordering");
    }
    if (!validateRec(node->right, node, seen, depth + 1, max_depth, reason)) return false;
    rs = node->right->size;
    ri = node->right->invalid;
  }

  const std::size_t expected_size = 1 + ls + rs;
  const std::size_t expected_invalid = (node->deleted ? 1u : 0u) + li + ri;
  if (node->size != expected_size) return fail("subtree size mismatch");
  if (node->invalid != expected_invalid) return fail("subtree invalid-count mismatch");

  Point expected_min = node->point;
  Point expected_max = node->point;
  if (node->left) {
    expected_min = expected_min.cwiseMin(node->left->min_bound);
    expected_max = expected_max.cwiseMax(node->left->max_bound);
  }
  if (node->right) {
    expected_min = expected_min.cwiseMin(node->right->min_bound);
    expected_max = expected_max.cwiseMax(node->right->max_bound);
  }
  if ((expected_min.array() != node->min_bound.array()).any() ||
      (expected_max.array() != node->max_bound.array()).any()) {
    return fail("subtree bounds mismatch");
  }

  if (options_.enable_rebuild) {
    if (balanceExceeded(node)) return fail("alpha balance invariant violated");
    if (deletedExceeded(node)) return fail("deleted-ratio invariant violated");
  }
  return true;
}

inline bool IKDTree::validate(std::string* reason) const {
  std::string local;
  const auto fail = [&](const std::string& msg) {
    if (reason) *reason = msg;
    return false;
  };
  if (!root_) {
    if (!active_.empty()) return fail("non-empty active map with empty root");
    if (insertions_ < erasures_) return fail("inconsistent erased counter");
    return true;
  }
  if (root_->parent != nullptr) return fail("root has non-null parent");

  std::unordered_map<Id, const Node*> seen;
  seen.reserve(active_.size() * 2 + 1);
  std::size_t max_depth = 0;
  if (!validateRec(root_, nullptr, seen, 1, max_depth, &local)) return fail(local);
  // `seen` contains physical nodes including tombstones; active_ contains
  // only live ones.
  std::size_t live_in_tree = 0;
  for (const auto& kv : seen) {
    if (!kv.second->deleted) ++live_in_tree;
  }
  if (live_in_tree != active_.size()) return fail("active map / tree live-node count mismatch");
  for (const auto& kv : active_) {
    const auto it = seen.find(kv.first);
    if (it == seen.end()) return fail("active id missing from tree");
    if (it->second != kv.second) return fail("active map pointer mismatch");
    if (it->second->deleted) return fail("deleted node present in active map");
  }
  return true;
}

}  // namespace xunjing::spatial
