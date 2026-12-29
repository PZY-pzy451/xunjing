#include "xunjing/spatial/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <sstream>
#include <vector>

namespace xunjing::spatial {

namespace {

struct QItem {
  double f = 0.0;
  double h = 0.0;
  int idx = 0;
};

struct QCompare {
  // Min-heap by f; tie-break smaller h (deeper in search, closer to goal),
  // then smaller linear index for determinism.
  bool operator()(const QItem& a, const QItem& b) const {
    if (a.f != b.f) return a.f > b.f;
    if (a.h != b.h) return a.h > b.h;
    return a.idx > b.idx;
  }
};

}  // namespace

AStarResult planAStar(const OccupancyGrid& grid, const Vec3& start_world,
                      const Vec3& goal_world, const AStarOptions& options_in) {
  AStarResult res;
  res.start_world = start_world;
  res.goal_world = goal_world;
  res.metric = grid.metric;
  if (!grid.valid()) {
    res.status = "empty_grid";
    res.message = "grid is not valid (" + grid.status + ")";
    return res;
  }
  if (!start_world.allFinite() || !goal_world.allFinite()) {
    res.status = "invalid_input";
    res.message = "start or goal coordinates are non-finite";
    return res;
  }

  AStarOptions opts = options_in;
  if (!(opts.unknown_cost_multiplier >= 1.0)) opts.unknown_cost_multiplier = 1.0;
  if (!(opts.heuristic_weight >= 1.0)) opts.heuristic_weight = 1.0;
  if (opts.max_expansions == 0) opts.max_expansions = 1;

  const int cols = grid.cols;
  const int rows = grid.rows;
  auto index_of = [cols](int i, int j) { return j * cols + i; };
  auto cell_of = [cols](int idx) { return GridCell{idx % cols, idx / cols}; };

  res.start_cell = grid.worldToCell(start_world);
  res.goal_cell = grid.worldToCell(goal_world);
  const bool start_inside = grid.inBounds(res.start_cell.i, res.start_cell.j);
  const bool goal_inside = grid.inBounds(res.goal_cell.i, res.goal_cell.j);
  if (!start_inside) {
    res.status = "start_out_of_bounds";
    std::ostringstream os;
    os << "start cell (" << res.start_cell.i << "," << res.start_cell.j << ") outside "
       << cols << "x" << rows << " grid";
    res.message = os.str();
    return res;
  }
  if (!goal_inside) {
    res.status = "goal_out_of_bounds";
    std::ostringstream os;
    os << "goal cell (" << res.goal_cell.i << "," << res.goal_cell.j << ") outside "
       << cols << "x" << rows << " grid";
    res.message = os.str();
    return res;
  }

  auto traversable = [&grid, &opts](const GridCell& c) {
    const CellState s = grid.at(c);
    if (s == CellState::Free) return true;
    if (s == CellState::Unknown && opts.allow_unknown) return true;
    return false;
  };
  auto state_name = [&grid](const GridCell& c) {
    switch (grid.at(c)) {
      case CellState::Free: return "free";
      case CellState::Occupied: return "occupied";
      default: return "unknown";
    }
  };

  if (!traversable(res.start_cell)) {
    res.status = "start_blocked";
    res.message = "start cell (" + std::to_string(res.start_cell.i) + "," +
                  std::to_string(res.start_cell.j) + ") is " + state_name(res.start_cell) +
                  (opts.allow_unknown ? "" : " (set allow_unknown=true to plan through unknown cells)");
    return res;
  }
  if (!traversable(res.goal_cell)) {
    res.status = "goal_blocked";
    res.message = "goal cell (" + std::to_string(res.goal_cell.i) + "," +
                  std::to_string(res.goal_cell.j) + ") is " + state_name(res.goal_cell) +
                  (opts.allow_unknown ? "" : " (set allow_unknown=true to plan through unknown cells)");
    return res;
  }

  const int start_idx = index_of(res.start_cell.i, res.start_cell.j);
  const int goal_idx = index_of(res.goal_cell.i, res.goal_cell.j);
  if (start_idx == goal_idx) {
    res.reached = true;
    res.status = "ok";
    res.message = "start and goal are in the same cell";
    res.cells.push_back(res.start_cell);
    res.world_points.push_back(grid.cellCenter(res.start_cell));
    res.path_length_cells = 0.0;
    res.path_length_units = 0.0;
    res.path_length_m = 0.0;
    res.path_cost = 0.0;
    if (opts.smooth_path) {
      res.smoothed_world_points = res.world_points;
      res.smoothed_length_units = 0.0;
      res.smoothed_length_m = 0.0;
    }
    return res;
  }

  const double sqrt2 = std::sqrt(2.0);
  const double inf = std::numeric_limits<double>::infinity();
  const std::size_t total = static_cast<std::size_t>(cols) * rows;
  std::vector<double> g_score(total, inf);
  std::vector<int> parent(total, -1);
  std::vector<char> closed(total, 0);

  const int gi = res.goal_cell.i;
  const int gj = res.goal_cell.j;
  auto heuristic = [gi, gj, sqrt2, &opts](int i, int j) {
    const int dx = std::abs(i - gi);
    const int dy = std::abs(j - gj);
    const int mn = std::min(dx, dy);
    const int mx = std::max(dx, dy);
    return opts.heuristic_weight *
           (static_cast<double>(mx - mn) + sqrt2 * static_cast<double>(mn));
  };

  std::priority_queue<QItem, std::vector<QItem>, QCompare> open;
  g_score[static_cast<std::size_t>(start_idx)] = 0.0;
  open.push(QItem{heuristic(res.start_cell.i, res.start_cell.j), heuristic(res.start_cell.i, res.start_cell.j), start_idx});

  static const int kDi[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int kDj[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  bool found = false;
  bool limit_hit = false;
  while (!open.empty()) {
    const QItem cur = open.top();
    open.pop();
    if (closed[static_cast<std::size_t>(cur.idx)]) continue;
    closed[static_cast<std::size_t>(cur.idx)] = 1;
    ++res.expanded;
    if (cur.idx == goal_idx) {
      found = true;
      break;
    }
    if (res.expanded >= opts.max_expansions) {
      limit_hit = true;
      break;
    }
    const GridCell c = cell_of(cur.idx);
    for (int m = 0; m < 8; ++m) {
      const int di = kDi[m];
      const int dj = kDj[m];
      const bool diagonal = (di != 0 && dj != 0);
      if (diagonal && !opts.allow_diagonal) continue;
      const int ni = c.i + di;
      const int nj = c.j + dj;
      if (!grid.inBounds(ni, nj)) continue;
      if (!traversable(GridCell{ni, nj})) continue;
      if (diagonal && !opts.allow_corner_cutting) {
        // No squeezing diagonally between two blocked/unknown cells.
        if (!traversable(GridCell{c.i + di, c.j}) || !traversable(GridCell{c.i, c.j + dj})) continue;
      }
      const int nidx = index_of(ni, nj);
      if (closed[static_cast<std::size_t>(nidx)]) continue;
      double step = diagonal ? sqrt2 : 1.0;
      if (grid.at(ni, nj) == CellState::Unknown) step *= opts.unknown_cost_multiplier;
      const double tentative = g_score[static_cast<std::size_t>(cur.idx)] + step;
      if (tentative + 1e-12 < g_score[static_cast<std::size_t>(nidx)]) {
        g_score[static_cast<std::size_t>(nidx)] = tentative;
        parent[static_cast<std::size_t>(nidx)] = cur.idx;
        const double h = heuristic(ni, nj);
        open.push(QItem{tentative + h, h, nidx});
      }
    }
  }

  if (!found) {
    res.status = limit_hit ? "expansion_limit" : "unreachable";
    std::ostringstream os;
    if (limit_hit) {
      os << "A* stopped after " << opts.max_expansions << " expansions before reaching the goal";
    } else {
      os << "no traversable path from start cell (" << res.start_cell.i << "," << res.start_cell.j
         << ") to goal cell (" << res.goal_cell.i << "," << res.goal_cell.j << ")";
    }
    res.message = os.str();
    return res;
  }

  // Reconstruct path from goal back to start.
  std::vector<int> ids;
  for (int idx = goal_idx; idx != -1; idx = parent[static_cast<std::size_t>(idx)]) {
    ids.push_back(idx);
    if (idx == start_idx) break;
  }
  if (ids.empty() || ids.back() != start_idx) {
    res.status = "internal_error";
    res.message = "A* parent chain did not reach the start cell";
    return res;
  }
  std::reverse(ids.begin(), ids.end());
  res.reached = true;
  res.status = "ok";
  res.path_cost = g_score[static_cast<std::size_t>(goal_idx)];
  res.cells.reserve(ids.size());
  res.world_points.reserve(ids.size());
  for (int idx : ids) {
    const GridCell c = cell_of(idx);
    res.cells.push_back(c);
    res.world_points.push_back(grid.cellCenter(c));
  }
  double length_cells = 0.0;
  for (std::size_t k = 1; k < res.cells.size(); ++k) {
    const int di = std::abs(res.cells[k].i - res.cells[k - 1].i);
    const int dj = std::abs(res.cells[k].j - res.cells[k - 1].j);
    length_cells += (di == 1 && dj == 1) ? sqrt2 : 1.0;
  }
  res.path_length_cells = length_cells;
  res.path_length_units = length_cells * grid.cell_units;
  res.path_length_m = grid.unitsToMeters(res.path_length_units);
  {
    std::ostringstream os;
    os << "path found: " << res.cells.size() << " cells, " << res.expanded << " expanded, length "
       << res.path_length_cells << " cells";
    res.message = os.str();
  }

  // ---- Optional line-of-sight smoothing over traversable cells -------------
  if (opts.smooth_path) {
    auto line_clear = [&](const Vec3& a, const Vec3& b) {
      const double len = (b - a).norm();
      const int n = std::max(1, static_cast<int>(std::ceil(len / (0.2 * grid.cell_units))));
      GridCell prev;
      bool has_prev = false;
      for (int k = 0; k <= n; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(n);
        const Vec3 p = a + t * (b - a);
        GridCell c;
        if (!grid.worldToCellInside(p, &c)) return false;
        if (!traversable(c)) return false;
        if (has_prev && !opts.allow_corner_cutting) {
          const int di = c.i - prev.i;
          const int dj = c.j - prev.j;
          if (di != 0 && dj != 0) {
            if (!traversable(GridCell{prev.i + di, prev.j}) ||
                !traversable(GridCell{prev.i, prev.j + dj})) {
              return false;
            }
          }
        }
        prev = c;
        has_prev = true;
      }
      return true;
    };
    const std::vector<Vec3>& wp = res.world_points;
    std::vector<Vec3> sm;
    sm.push_back(wp.front());
    std::size_t cur = 0;
    while (cur + 1 < wp.size()) {
      std::size_t best = cur + 1;
      for (std::size_t nxt = wp.size() - 1; nxt > cur + 1; --nxt) {
        if (line_clear(wp[cur], wp[nxt])) {
          best = nxt;
          break;
        }
      }
      sm.push_back(wp[best]);
      cur = best;
    }
    double slen = 0.0;
    for (std::size_t k = 1; k < sm.size(); ++k) slen += (sm[k] - sm[k - 1]).norm();
    res.smoothed_world_points = std::move(sm);
    res.smoothed_length_units = slen;
    res.smoothed_length_m = grid.unitsToMeters(slen);
  }
  return res;
}

}  // namespace xunjing::spatial
