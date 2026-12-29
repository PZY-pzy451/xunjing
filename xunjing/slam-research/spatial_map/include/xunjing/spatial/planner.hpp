#pragma once
//
// 2D grid A* planner (8-connected, diagonal sqrt(2), octile heuristic).
//
// Task-D (planning) layer:
//   * A* over OccupancyGrid Free cells; Unknown cells are traversable only if
//     allow_unknown=true (with a cost multiplier >= 1);
//   * diagonal moves allowed with optional no-corner-cutting rule (default:
//     both adjacent orthogonal cells must be traversable);
//   * explicit status for start/goal out-of-bounds or blocked, unreachable,
//     expansion limit;
//   * returns the cell path, world-space cell-centre path, weighted cell
//     length, world length in VO units and (if anchor is metric) metres;
//   * optional line-of-sight path smoothing over free/traversable cells.
//
// World coordinates in the result are cell centres; `start_world`/`goal_world`
// are echoed.  Path length is measured between consecutive cell centres.
//

#include <cstddef>
#include <string>
#include <vector>

#include "xunjing/spatial/occupancy_grid.hpp"
#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct AStarOptions {
  bool allow_diagonal = true;
  bool allow_unknown = false;          // treat Unknown as traversable (costly) if true
  double unknown_cost_multiplier = 1.5; // >= 1; only used if allow_unknown
  bool allow_corner_cutting = false;   // diagonal move may squeeze between two blocked cells
  double heuristic_weight = 1.0;       // >= 1 gives weighted A* (faster, not optimal)
  std::size_t max_expansions = 2000000;
  bool smooth_path = false;            // also compute smoothed_world_points
};

struct AStarResult {
  bool reached = false;
  // "ok" | "empty_grid" | "start_out_of_bounds" | "goal_out_of_bounds" |
  // "start_blocked" | "goal_blocked" | "unreachable" | "expansion_limit"
  std::string status;
  std::string message;

  GridCell start_cell;
  GridCell goal_cell;
  Vec3 start_world = Vec3::Zero();
  Vec3 goal_world = Vec3::Zero();

  std::vector<GridCell> cells;          // start cell ... goal cell
  std::vector<Vec3> world_points;       // cell centres, same length as cells
  double path_length_cells = 0.0;       // geometric steps: straight=1, diagonal=sqrt(2)
  double path_length_units = 0.0;       // path_length_cells * grid.cell_units
  double path_length_m = 0.0;           // if grid.metric, else 0
  double path_cost = 0.0;               // weighted cost incl. unknown multiplier
  std::size_t expanded = 0;
  bool metric = false;

  // Populated only when options.smooth_path == true.
  std::vector<Vec3> smoothed_world_points;
  double smoothed_length_units = 0.0;
  double smoothed_length_m = 0.0;
};

// Plans from the cell containing start_world to the cell containing goal_world.
AStarResult planAStar(const OccupancyGrid& grid, const Vec3& start_world,
                      const Vec3& goal_world,
                      const AStarOptions& options = AStarOptions());

}  // namespace xunjing::spatial
