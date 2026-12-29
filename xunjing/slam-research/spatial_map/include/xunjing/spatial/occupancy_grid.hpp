#pragma once
//
// 2D occupancy / traversability grid derived from the anchored 3D point cloud.
//
// Task-D (grid construction) layer.  The grid lives in the orthonormal frame
// produced by computeGridAnchor():
//     cell (i,j) centre = grid_origin + (i+0.5)*cell_units*u_axis
//                                     + (j+0.5)*cell_units*v_axis
// States: Unknown (never observed), Free (observed traversable), Occupied
// (obstacle point or inflated obstacle).
//
// Heuristic construction (documented, not a probabilistic ray-cast):
//   1. obstacle points (optionally filtered to a height band above the frame
//      plane) mark their cell Occupied;
//   2. when a ground plane is available, ground-band points mark cells Free;
//   3. trajectory samples (and optional lateral corridor) mark cells Free;
//   4. obstacles are dilated by a Euclidean radius (inflation);
//   5. optionally trajectory cells are forced Free after inflation (the
//      camera physically traversed these cells; useful for relative fallback
//      demos, disabled or harmless for synthetic rooms without trajectory).
// Other cells stay Unknown.  All lengths are VO world units; metric values
// are derived only from the anchor's scale (anchor.metric / scale_m_per_unit).
//

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "xunjing/spatial/anchor.hpp"
#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

enum class CellState : std::uint8_t {
  Unknown = 0,
  Free = 1,
  Occupied = 2,
};

struct OccupancyGridOptions {
  // Height band (VO units, along +up from the frame plane) used to select
  // obstacle points.  If obstacle_height_filter == false, every input point
  // is treated as an obstacle candidate (useful for relative fallback demos).
  bool obstacle_height_filter = true;
  double obstacle_min_height_units = 0.10;
  double obstacle_max_height_units = 0.0;  // <= 0: no upper bound

  // Ground points: |height| <= this band mark their cell Free when a ground
  // plane is available.  Metric callers usually set 0.05 / scale [m].
  double ground_free_band_units = 0.05;
  bool mark_ground_points_free = true;

  // Trajectory: mark sampled cells (and optionally a lateral corridor) Free.
  bool mark_trajectory_free = true;
  double trajectory_corridor_units = 0.0;  // lateral radius around trajectory samples
  bool force_trajectory_free = true;       // clear trajectory cells after inflation

  // Obstacle inflation radius in VO units (cells within Euclidean distance of
  // an obstacle centre become Occupied).  0 disables inflation.
  double inflation_radius_units = 0.0;
};

struct OccupancyGridBuildStats {
  std::size_t input_points = 0;
  std::size_t obstacle_points_used = 0;
  std::size_t ground_points_used = 0;
  std::size_t points_outside_bounds = 0;
  std::size_t trajectory_cells = 0;
  std::size_t dilated_cells = 0;
  std::size_t free_cells = 0;
  std::size_t occupied_cells = 0;
  std::size_t unknown_cells = 0;
};

struct OccupancyGrid {
  int cols = 0;
  int rows = 0;
  std::vector<std::uint8_t> cells;  // row-major: j*cols + i; values = CellState

  Vec3 origin = Vec3::Zero();       // corner of cell (0,0)
  Vec3 u_axis = Vec3(1.0, 0.0, 0.0);
  Vec3 v_axis = Vec3(0.0, 1.0, 0.0);
  Vec3 up_axis = Vec3(0.0, 0.0, 1.0);
  double cell_units = 0.0;
  bool metric = false;
  double cell_m = 0.0;
  double scale_m_per_unit = 0.0;
  bool gravity_aligned = false;
  std::string anchor_mode;
  std::string status;               // "ok" or explanation when grid is empty
  std::vector<GridCell> trajectory_cells;

  bool valid() const { return cols > 0 && rows > 0 && cells.size() == static_cast<std::size_t>(cols) * rows; }
  bool inBounds(int i, int j) const { return i >= 0 && j >= 0 && i < cols && j < rows; }
  CellState at(int i, int j) const {
    if (!inBounds(i, j)) return CellState::Unknown;
    return static_cast<CellState>(cells[static_cast<std::size_t>(j) * cols + i]);
  }
  CellState at(const GridCell& c) const { return at(c.i, c.j); }
  void setState(int i, int j, CellState state) {
    if (!inBounds(i, j)) return;
    cells[static_cast<std::size_t>(j) * cols + i] = static_cast<std::uint8_t>(state);
  }
  void setState(const GridCell& c, CellState state) { setState(c.i, c.j, state); }

  // World -> integer cell.  No clamping: callers must check inBounds().
  GridCell worldToCell(const Vec3& p) const;
  bool worldToCellInside(const Vec3& p, GridCell* out) const;
  Vec3 cellCenter(int i, int j) const;
  Vec3 cellCenter(const GridCell& c) const { return cellCenter(c.i, c.j); }
  double cellCenterDistance(int i0, int j0, int i1, int j1) const;
  // Signed height of a world point above the frame plane.
  double heightOf(const Vec3& p) const { return (p - origin).dot(up_axis); }
  // Convert a length in world units to metres when anchored, otherwise 0.
  double unitsToMeters(double units) const { return metric ? units * scale_m_per_unit : 0.0; }
};

// Builds the occupancy grid using the anchor frame.  `points` are obstacle /
// ground candidates; `trajectory` is a polyline in world coordinates (may be
// empty).  If the anchor has no usable frame, returns an empty grid with
// status explaining why.
OccupancyGrid buildOccupancyGrid(const GridAnchorResult& anchor,
                                 const std::vector<Vec3>& points,
                                 const std::vector<Vec3>& trajectory,
                                 const OccupancyGridOptions& options,
                                 OccupancyGridBuildStats* stats = nullptr);

// Recomputes free/occupied/unknown counts in build stats from a grid.
OccupancyGridBuildStats countOccupancy(const OccupancyGrid& grid);

}  // namespace xunjing::spatial
