#include "xunjing/spatial/occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace xunjing::spatial {

GridCell OccupancyGrid::worldToCell(const Vec3& p) const {
  if (!(cell_units > 0.0)) return GridCell{0, 0};
  const Vec3 q = p - origin;
  const double fu = q.dot(u_axis) / cell_units;
  const double fv = q.dot(v_axis) / cell_units;
  GridCell c;
  c.i = static_cast<int>(std::floor(fu));
  c.j = static_cast<int>(std::floor(fv));
  return c;
}

bool OccupancyGrid::worldToCellInside(const Vec3& p, GridCell* out) const {
  if (!valid() || !(cell_units > 0.0) || !p.allFinite()) return false;
  const GridCell c = worldToCell(p);
  if (!inBounds(c.i, c.j)) return false;
  if (out) *out = c;
  return true;
}

Vec3 OccupancyGrid::cellCenter(int i, int j) const {
  return origin + (static_cast<double>(i) + 0.5) * cell_units * u_axis +
         (static_cast<double>(j) + 0.5) * cell_units * v_axis;
}

double OccupancyGrid::cellCenterDistance(int i0, int j0, int i1, int j1) const {
  return (cellCenter(i0, j0) - cellCenter(i1, j1)).norm();
}

OccupancyGridBuildStats countOccupancy(const OccupancyGrid& grid) {
  OccupancyGridBuildStats s;
  s.free_cells = s.occupied_cells = s.unknown_cells = 0;
  for (std::uint8_t v : grid.cells) {
    if (v == static_cast<std::uint8_t>(CellState::Free)) {
      ++s.free_cells;
    } else if (v == static_cast<std::uint8_t>(CellState::Occupied)) {
      ++s.occupied_cells;
    } else {
      ++s.unknown_cells;
    }
  }
  return s;
}

OccupancyGrid buildOccupancyGrid(const GridAnchorResult& anchor,
                                 const std::vector<Vec3>& points,
                                 const std::vector<Vec3>& trajectory,
                                 const OccupancyGridOptions& options,
                                 OccupancyGridBuildStats* stats_out) {
  OccupancyGrid g;
  OccupancyGridBuildStats stats;
  stats.input_points = points.size();
  g.anchor_mode = anchor.mode;
  g.gravity_aligned = anchor.gravity_aligned;
  g.metric = anchor.metric;
  g.cell_m = anchor.cell_m;
  g.scale_m_per_unit = anchor.scale_m_per_unit;

  if (!anchor.frame_usable || anchor.grid_cols <= 0 || anchor.grid_rows <= 0 ||
      !(anchor.cell_units > 0.0)) {
    g.status = "anchor has no usable grid frame: " + anchor.reason;
    if (stats_out) *stats_out = stats;
    return g;
  }

  g.cols = anchor.grid_cols;
  g.rows = anchor.grid_rows;
  g.origin = anchor.grid_origin;
  g.u_axis = anchor.u_axis;
  g.v_axis = anchor.v_axis;
  g.up_axis = anchor.up_axis;
  g.cell_units = anchor.cell_units;
  const std::size_t total = static_cast<std::size_t>(g.cols) * g.rows;
  g.cells.assign(total, static_cast<std::uint8_t>(CellState::Unknown));
  g.status = "ok";

  auto index_of = [&g](int i, int j) -> std::size_t {
    return static_cast<std::size_t>(j) * g.cols + i;
  };

  // ---- 1. Obstacle cells ---------------------------------------------------
  std::vector<int> obstacle_cells;
  for (const Vec3& p : points) {
    if (!p.allFinite()) continue;
    const double h = (p - g.origin).dot(g.up_axis);
    const bool is_obstacle =
        !options.obstacle_height_filter ||
        (h >= options.obstacle_min_height_units &&
         (options.obstacle_max_height_units <= 0.0 || h <= options.obstacle_max_height_units));
    if (!is_obstacle) continue;
    GridCell c;
    if (!g.worldToCellInside(p, &c)) {
      ++stats.points_outside_bounds;
      continue;
    }
    const std::size_t idx = index_of(c.i, c.j);
    if (g.cells[idx] != static_cast<std::uint8_t>(CellState::Occupied)) {
      g.cells[idx] = static_cast<std::uint8_t>(CellState::Occupied);
      obstacle_cells.push_back(static_cast<int>(idx));
    }
    ++stats.obstacle_points_used;
  }

  // ---- 2. Ground points -> observed Free cells -----------------------------
  if (anchor.ground_available && options.mark_ground_points_free) {
    for (const Vec3& p : points) {
      if (!p.allFinite()) continue;
      const double h = (p - g.origin).dot(g.up_axis);
      if (std::abs(h) > options.ground_free_band_units) continue;
      GridCell c;
      if (!g.worldToCellInside(p, &c)) continue;
      const std::size_t idx = index_of(c.i, c.j);
      if (g.cells[idx] == static_cast<std::uint8_t>(CellState::Unknown)) {
        g.cells[idx] = static_cast<std::uint8_t>(CellState::Free);
      }
      ++stats.ground_points_used;
    }
  }

  // ---- 3. Trajectory cells / corridor -> Free seeds ------------------------
  std::vector<char> traj_mask(total, 0);
  auto mark_free_seed = [&](int i, int j) {
    if (!g.inBounds(i, j)) return;
    const std::size_t idx = index_of(i, j);
    traj_mask[idx] = 1;
    if (g.cells[idx] == static_cast<std::uint8_t>(CellState::Unknown)) {
      g.cells[idx] = static_cast<std::uint8_t>(CellState::Free);
    }
  };
  if (options.mark_trajectory_free && !trajectory.empty()) {
    const double corridor = std::max(0.0, options.trajectory_corridor_units);
    auto mark_sample = [&](const Vec3& s) {
      GridCell own;
      if (g.worldToCellInside(s, &own)) mark_free_seed(own.i, own.j);
      if (corridor <= 0.0) return;
      const double r_cells = corridor / g.cell_units + 1.0;
      const GridCell approx = g.worldToCell(s);
      const int span = static_cast<int>(std::ceil(r_cells));
      for (int j = approx.j - span; j <= approx.j + span; ++j) {
        for (int i = approx.i - span; i <= approx.i + span; ++i) {
          if (!g.inBounds(i, j)) continue;
          if ((g.cellCenter(i, j) - s).norm() <= corridor + 0.5 * g.cell_units) {
            mark_free_seed(i, j);
          }
        }
      }
    };
    // Rasterise the polyline at <= 0.5 cell spacing so no gaps remain.
    for (std::size_t k = 0; k < trajectory.size(); ++k) {
      if (!trajectory[k].allFinite()) continue;
      if (k == 0) {
        mark_sample(trajectory[k]);
        continue;
      }
      if (!trajectory[k - 1].allFinite()) {
        mark_sample(trajectory[k]);
        continue;
      }
      const Vec3 a = trajectory[k - 1];
      const Vec3 b = trajectory[k];
      const double len = (b - a).norm();
      const int n = std::max(1, static_cast<int>(std::ceil(len / (0.5 * g.cell_units))));
      for (int step = 0; step <= n; ++step) {
        const double t = static_cast<double>(step) / static_cast<double>(n);
        mark_sample(a + t * (b - a));
      }
    }
  }

  // ---- 4. Obstacle inflation ----------------------------------------------
  if (options.inflation_radius_units > 0.0) {
    const std::vector<int> seeds = obstacle_cells;
    const double radius = options.inflation_radius_units;
    const int span = static_cast<int>(std::ceil(radius / g.cell_units)) + 1;
    for (int idx : seeds) {
      const int j0 = idx / g.cols;
      const int i0 = idx % g.cols;
      for (int j = j0 - span; j <= j0 + span; ++j) {
        for (int i = i0 - span; i <= i0 + span; ++i) {
          if (!g.inBounds(i, j) || (i == i0 && j == j0)) continue;
          const double d = g.cellCenterDistance(i0, j0, i, j);
          if (d <= radius + 1e-12) {
            const std::size_t nidx = index_of(i, j);
            if (g.cells[nidx] != static_cast<std::uint8_t>(CellState::Occupied)) {
              g.cells[nidx] = static_cast<std::uint8_t>(CellState::Occupied);
              ++stats.dilated_cells;
            }
          }
        }
      }
    }
  }

  // ---- 5. Optionally force trajectory cells Free after inflation -----------
  for (std::size_t idx = 0; idx < total; ++idx) {
    if (traj_mask[idx] && options.force_trajectory_free) {
      g.cells[idx] = static_cast<std::uint8_t>(CellState::Free);
    }
  }
  for (int j = 0; j < g.rows; ++j) {
    for (int i = 0; i < g.cols; ++i) {
      if (traj_mask[index_of(i, j)]) g.trajectory_cells.push_back(GridCell{i, j});
    }
  }
  stats.trajectory_cells = g.trajectory_cells.size();

  // ---- 6. Counts -----------------------------------------------------------
  const OccupancyGridBuildStats counts = countOccupancy(g);
  stats.free_cells = counts.free_cells;
  stats.occupied_cells = counts.occupied_cells;
  stats.unknown_cells = counts.unknown_cells;
  if (stats_out) *stats_out = stats;
  return g;
}

}  // namespace xunjing::spatial
