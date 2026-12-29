// Host demo / evidence generator for the Xunjing spatial-map engine.
//
// Modes:
//   spatial_demo --mode real  --map <v2.1 map.json> --out <dir> [options]
//   spatial_demo --mode synthetic --out <dir>
//   spatial_demo --mode both --map <...> --out <dir>
//
// Writes geometry (planes/lines/residuals), anchor/frame, occupancy grid and
// A* path JSON files used by REPORT.md and scripts/visualize.py.

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "json_io.hpp"
#include "xunjing/spatial/anchor.hpp"
#include "xunjing/spatial/geometry.hpp"
#include "xunjing/spatial/occupancy_grid.hpp"
#include "xunjing/spatial/planner.hpp"
#include "xunjing/spatial/spatial_map.hpp"
#include "xunjing/spatial/synthetic_scenes.hpp"

namespace fs = std::filesystem;
using namespace xunjing::spatial;
using spatial_tools::GeometryMeta;

namespace {

struct Cli {
  std::string mode = "both";
  std::string map_path;
  std::string out_dir = "out";
  std::vector<double> up;
  bool has_up = false;
  std::vector<double> camera_pos;
  bool has_camera_pos = false;
  std::vector<double> camera_forward;
  bool has_camera_forward = false;
  double camera_height_m = 0.0;
  bool has_camera_height = false;
  double known_cell_m = 0.0;
  double observed_cell_units = 0.0;
  bool has_known_cell = false;
  int manual_ground_plane = -1;
  double cell_m = 0.25;
  double cell_units_unscaled = 0.5;
  double plane_th = 0.20;
  int plane_max = 6;
  int plane_min_inliers = 30;
  int plane_iters = 1600;
  double line_th = 0.10;
  int line_max = 6;
  int line_min_inliers = 12;
  double line_min_length = 0.5;
  int line_iters = 3000;
  std::vector<double> fallback_up{0.0, 0.0, 1.0};
  std::vector<double> fallback_forward{1.0, 0.0, 0.0};
  bool allow_relative_fallback = true;
  double inflation_units = 0.0;
  double corridor_units = 0.0;
  bool all_obstacles = false;
  double obstacle_min_units = 0.10;
  double obstacle_max_units = 0.0;
  double ground_free_band_units = 0.05;
};

[[noreturn]] void usage(const std::string& msg) {
  if (!msg.empty()) std::cerr << "error: " << msg << "\n";
  std::cerr << "usage: spatial_demo --mode real|synthetic|both --out <dir> [--map <map.json>]\n"
            << "  --up x y z | --fallback-up x y z | --camera-pos x y z | --camera-forward x y z\n"
            << "  --camera-height-m H | --known-cell-m L --observed-cell-units U\n"
            << "  --cell-m 0.25 | --cell-units-unscaled 0.5 | --manual-ground-plane idx\n"
            << "  --plane-th 0.2 --plane-max 6 --plane-min-inliers 30 --plane-iters 1600\n"
            << "  --line-th 0.1 --line-max 6 --line-min-inliers 12 --line-min-length 0.5\n"
            << "  --inflation-units R --corridor-units R --all-obstacles\n"
            << "  --obstacle-min-units H --obstacle-max-units H --ground-free-band-units H\n";
  std::exit(2);
}

std::vector<double> parseVec3(const std::string& a, const std::string& b, const std::string& c) {
  return {std::stod(a), std::stod(b), std::stod(c)};
}

Vec3 toVec3(const std::vector<double>& v) {
  return v.size() == 3 ? Vec3(v[0], v[1], v[2]) : Vec3::Zero();
}

Cli parseArgs(int argc, char** argv) {
  Cli c;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](int n) {
      if (i + n >= argc) usage("missing value after " + a);
    };
    if (a == "--mode") {
      need(1);
      c.mode = argv[++i];
    } else if (a == "--map") {
      need(1);
      c.map_path = argv[++i];
    } else if (a == "--out") {
      need(1);
      c.out_dir = argv[++i];
    } else if (a == "--up") {
      need(3);
      c.up = parseVec3(argv[i + 1], argv[i + 2], argv[i + 3]);
      c.has_up = true;
      i += 3;
    } else if (a == "--fallback-up") {
      need(3);
      c.fallback_up = parseVec3(argv[i + 1], argv[i + 2], argv[i + 3]);
      i += 3;
    } else if (a == "--fallback-forward") {
      need(3);
      c.fallback_forward = parseVec3(argv[i + 1], argv[i + 2], argv[i + 3]);
      i += 3;
    } else if (a == "--camera-pos") {
      need(3);
      c.camera_pos = parseVec3(argv[i + 1], argv[i + 2], argv[i + 3]);
      c.has_camera_pos = true;
      i += 3;
    } else if (a == "--camera-forward") {
      need(3);
      c.camera_forward = parseVec3(argv[i + 1], argv[i + 2], argv[i + 3]);
      c.has_camera_forward = true;
      i += 3;
    } else if (a == "--camera-height-m") {
      need(1);
      c.camera_height_m = std::stod(argv[++i]);
      c.has_camera_height = true;
    } else if (a == "--known-cell-m") {
      need(1);
      c.known_cell_m = std::stod(argv[++i]);
      c.has_known_cell = true;
    } else if (a == "--observed-cell-units") {
      need(1);
      c.observed_cell_units = std::stod(argv[++i]);
    } else if (a == "--manual-ground-plane") {
      need(1);
      c.manual_ground_plane = std::stoi(argv[++i]);
    } else if (a == "--cell-m") {
      need(1);
      c.cell_m = std::stod(argv[++i]);
    } else if (a == "--cell-units-unscaled") {
      need(1);
      c.cell_units_unscaled = std::stod(argv[++i]);
    } else if (a == "--plane-th") {
      need(1);
      c.plane_th = std::stod(argv[++i]);
    } else if (a == "--plane-max") {
      need(1);
      c.plane_max = std::stoi(argv[++i]);
    } else if (a == "--plane-min-inliers") {
      need(1);
      c.plane_min_inliers = std::stoi(argv[++i]);
    } else if (a == "--plane-iters") {
      need(1);
      c.plane_iters = std::stoi(argv[++i]);
    } else if (a == "--line-th") {
      need(1);
      c.line_th = std::stod(argv[++i]);
    } else if (a == "--line-max") {
      need(1);
      c.line_max = std::stoi(argv[++i]);
    } else if (a == "--line-min-inliers") {
      need(1);
      c.line_min_inliers = std::stoi(argv[++i]);
    } else if (a == "--line-min-length") {
      need(1);
      c.line_min_length = std::stod(argv[++i]);
    } else if (a == "--line-iters") {
      need(1);
      c.line_iters = std::stoi(argv[++i]);
    } else if (a == "--no-relative-fallback") {
      c.allow_relative_fallback = false;
    } else if (a == "--inflation-units") {
      need(1);
      c.inflation_units = std::stod(argv[++i]);
    } else if (a == "--corridor-units") {
      need(1);
      c.corridor_units = std::stod(argv[++i]);
    } else if (a == "--all-obstacles") {
      c.all_obstacles = true;
    } else if (a == "--obstacle-min-units") {
      need(1);
      c.obstacle_min_units = std::stod(argv[++i]);
    } else if (a == "--obstacle-max-units") {
      need(1);
      c.obstacle_max_units = std::stod(argv[++i]);
    } else if (a == "--ground-free-band-units") {
      need(1);
      c.ground_free_band_units = std::stod(argv[++i]);
    } else {
      usage("unknown argument " + a);
    }
  }
  if (c.mode != "real" && c.mode != "synthetic" && c.mode != "both") usage("bad --mode");
  if ((c.mode == "real" || c.mode == "both") && c.map_path.empty()) usage("--map required for real mode");
  return c;
}

void writeText(const fs::path& p, const std::string& text) {
  std::ofstream out(p, std::ios::binary);
  if (!out) throw std::runtime_error("cannot write " + p.string());
  out << text;
}

// ---------------------------------------------------------------------------
// Synthetic mode
// ---------------------------------------------------------------------------
void runSynthetic(const Cli& cli, const fs::path& out) {
  (void)cli;
  const SyntheticRoomScene room = makeSyntheticRoomScene();
  RansacPlaneOptions popts;
  popts.distance_threshold = 0.05;
  popts.max_planes = 6;
  popts.min_inliers = 80;
  popts.max_iterations = 1400;
  popts.refine_iterations = 2;
  popts.seed = 0x5A17C0DEull;
  popts.has_up = true;
  popts.up_world = room.gravity_up;
  const RansacPlaneResult pr = ransacPlanes(room.points, popts);
  RansacLineOptions lopts;
  lopts.distance_threshold = 0.05;
  lopts.max_lines = 5;
  lopts.min_inliers = 14;
  lopts.max_iterations = 3000;
  lopts.min_length = 0.8;
  lopts.min_sample_distance = 0.15;
  lopts.seed = 0x11AE5EEDull;
  const RansacLineResult lr = ransacLines(pr.residual_points, lopts);

  GeometryMeta gm;
  gm.dataset = "synthetic_room";
  gm.note = "Synthetic 8x6x2.8 m room + 3 rails + 24 outliers, sigma=0.012. "
            "Units are metres (scale 1). Planes 6/6, rails 3 expected.";
  gm.units = "metres (synthetic ground-truth scene)";
  writeText(out / "synthetic_room_geometry.json",
            spatial_tools::geometryToJson(gm, room.points, popts, pr, lopts, lr,
                                          pr.residual_points));

  {
    std::ostringstream os;
    os << "{\"schema\":\"xunjing.spatial.scene.v1\",\"dataset\":\"synthetic_room\","
       << "\"units\":\"metres\",\"camera_position\":" << spatial_tools::jvec3(room.camera_position)
       << ",\"camera_forward\":" << spatial_tools::jvec3(room.camera_forward)
       << ",\"gravity_up\":" << spatial_tools::jvec3(room.gravity_up)
       << ",\"camera_height_m\":" << spatial_tools::jnum(room.camera_height_m)
       << ",\"points\":" << spatial_tools::jvec3Array(room.points)
       << ",\"plane_point_count\":" << room.plane_points.size()
       << ",\"rail_point_count\":" << room.rail_points.size()
       << ",\"outlier_count\":" << room.outlier_points.size() << "}\n";
    writeText(out / "synthetic_room_scene.json", os.str());
  }

  // Anchor the room scene: gravity z-up + known camera height H=1.5 m.
  GridAnchorOptions aopts;
  aopts.has_gravity = true;
  aopts.gravity_up = room.gravity_up;
  aopts.has_camera_position = true;
  aopts.camera_position_unit = room.camera_position;
  aopts.has_camera_forward = true;
  aopts.camera_forward = room.camera_forward;
  aopts.has_camera_height = true;
  aopts.camera_height_m = room.camera_height_m;
  aopts.desired_cell_m = 0.25;
  aopts.min_normal_up_dot = 0.90;
  aopts.margin_cells = 1;
  const GridAnchorResult anchor = computeGridAnchor(room.points, pr.planes, aopts);
  writeText(out / "synthetic_room_anchor.json",
            spatial_tools::anchorToJson(
                anchor, aopts, "synthetic_room", "",
                "Synthetic room, gravity z-up, known camera height 1.5 m; metric scale should be 1.0."));

  // Synthetic navigation scene (metric, gravity z-up).
  const SyntheticNavScene nav = makeSyntheticNavScene();
  Plane floor_plane;
  floor_plane.id = 0;
  floor_plane.normal = Vec3(0.0, 0.0, 1.0);
  floor_plane.d = 0.0;
  floor_plane.centroid = Vec3(0.0, 0.0, 0.0);
  floor_plane.inlier_count = static_cast<int>(nav.floor_points.size());
  floor_plane.inlier_ratio =
      static_cast<double>(nav.floor_points.size()) / static_cast<double>(nav.points.size());
  floor_plane.rms = 0.004;
  floor_plane.orientation = "horizontal";
  std::vector<Plane> nav_planes{floor_plane};
  // Extents: include every scene point and start/goal.
  std::vector<Vec3> nav_extent_points = nav.points;
  nav_extent_points.push_back(nav.start_world);
  nav_extent_points.push_back(nav.goal_world);

  GridAnchorOptions naopts;
  naopts.has_gravity = true;
  naopts.gravity_up = nav.gravity_up;
  naopts.has_camera_position = true;
  naopts.camera_position_unit = nav.camera_position;
  naopts.has_camera_forward = true;
  naopts.camera_forward = nav.camera_forward;
  naopts.has_camera_height = true;
  naopts.camera_height_m = nav.camera_height_m;
  naopts.desired_cell_m = nav.cell_m;
  naopts.margin_cells = 1;
  const GridAnchorResult nanchor = computeGridAnchor(nav_extent_points, nav_planes, naopts);
  writeText(out / "synthetic_nav_anchor.json",
            spatial_tools::anchorToJson(
                nanchor, naopts, "synthetic_nav_scene", "",
                "Synthetic 8x6 m room with partial barrier + crates; floor plane known; gravity z-up; H=1.5 m."));

  OccupancyGridOptions gopts;
  gopts.obstacle_height_filter = true;
  gopts.obstacle_min_height_units = 0.10;
  gopts.obstacle_max_height_units = 2.0;
  gopts.ground_free_band_units = 0.08;
  gopts.mark_ground_points_free = true;
  gopts.mark_trajectory_free = true;
  gopts.force_trajectory_free = true;
  gopts.inflation_radius_units = 0.30;  // 1.2 cells
  OccupancyGridBuildStats gstats;
  const OccupancyGrid grid =
      buildOccupancyGrid(nanchor, nav.points, {}, gopts, &gstats);
  writeText(out / "synthetic_nav_grid.json",
            spatial_tools::gridToJson(
                grid, gstats, gopts, "synthetic_nav_scene",
                "Metric occupancy grid (0.25 m cells, 0.30 m obstacle inflation); floor points -> free, "
                "walls/barrier/crates -> occupied, others unknown."));

  AStarOptions astar;
  astar.allow_diagonal = true;
  astar.allow_unknown = false;
  astar.allow_corner_cutting = false;
  astar.smooth_path = true;
  const AStarResult path = planAStar(grid, nav.start_world, nav.goal_world, astar);
  writeText(out / "synthetic_nav_path.json",
            spatial_tools::pathToJson(
                path, astar, "synthetic_nav_scene",
                "A* detour around partial barrier x=0 (gap y>0.8 m) and crates; 8-connected; no corner cutting."));

  {
    std::ostringstream os;
    os << "{\"schema\":\"xunjing.spatial.scene.v1\",\"dataset\":\"synthetic_nav_scene\","
       << "\"units\":\"metres\",\"camera_position\":" << spatial_tools::jvec3(nav.camera_position)
       << ",\"camera_forward\":" << spatial_tools::jvec3(nav.camera_forward)
       << ",\"gravity_up\":" << spatial_tools::jvec3(nav.gravity_up)
       << ",\"start_world\":" << spatial_tools::jvec3(nav.start_world)
       << ",\"goal_world\":" << spatial_tools::jvec3(nav.goal_world)
       << ",\"points\":" << spatial_tools::jvec3Array(nav.points)
       << ",\"floor_point_count\":" << nav.floor_points.size()
       << ",\"obstacle_point_count\":" << nav.obstacle_points.size() << "}\n";
    writeText(out / "synthetic_nav_scene.json", os.str());
  }

  // Incremental spatial map demo on the room cloud (voxel dedup + kNN).
  SpatialMapOptions mopts;
  mopts.voxel_size = 0.20;
  IncrementalSpatialMap imap(mopts);
  const AddPointsStats astats = imap.addPoints(room.points);
  std::string why;
  const bool valid = imap.validate(&why);
  {
    std::ostringstream os;
    const SpatialMapStats st = imap.stats();
    os << "{\"schema\":\"xunjing.spatial.ikd_map_stats.v1\",\"dataset\":\"synthetic_room\","
       << "\"voxel_size\":0.20,\"input_points\":" << astats.input
       << ",\"inserted\":" << astats.inserted << ",\"duplicate_voxels\":" << astats.duplicate_voxels
       << ",\"elapsed_ms\":" << spatial_tools::jnum(astats.elapsed_ms)
       << ",\"active_points\":" << st.active_points << ",\"stored_nodes\":" << st.stored_nodes
       << ",\"height\":" << st.height << ",\"valid\":" << spatial_tools::jbool(valid)
       << ",\"rebuilds\":" << st.rebuilds << "}\n";
    writeText(out / "synthetic_room_ikd_map.json", os.str());
  }

  std::cout << "[synthetic] planes=" << pr.planes.size() << " lines=" << lr.lines.size()
            << " residual=" << pr.residual_points.size() << "\n";
  std::cout << "[synthetic] room anchor: available=" << anchor.available
            << " mode=" << anchor.mode << " scale=" << anchor.scale_m_per_unit
            << " cell_m=" << anchor.cell_m << " ground_idx=" << anchor.ground_plane_index << "\n";
  std::cout << "[synthetic] nav anchor: available=" << nanchor.available << " mode=" << nanchor.mode
            << " grid=" << nanchor.grid_cols << "x" << nanchor.grid_rows << "\n";
  std::cout << "[synthetic] grid: " << grid.cols << "x" << grid.rows << " free=" << gstats.free_cells
            << " occ=" << gstats.occupied_cells << " unknown=" << gstats.unknown_cells << "\n";
  std::cout << "[synthetic] path: reached=" << path.reached << " status=" << path.status
            << " cells=" << path.cells.size() << " len_m=" << path.path_length_m
            << " expanded=" << path.expanded
            << " smoothed_m=" << path.smoothed_length_m << "\n";
  std::cout << "[synthetic] ikd map: inserted=" << astats.inserted
            << " duplicate_voxels=" << astats.duplicate_voxels << " valid=" << valid << "\n";
}

// ---------------------------------------------------------------------------
// Real v2.1 map mode
// ---------------------------------------------------------------------------
void runReal(const Cli& cli, const fs::path& out) {
  const spatial_tools::LoadedMonoMap map = spatial_tools::loadMonoMapJson(cli.map_path);
  const Vec3 fallback_up = toVec3(cli.fallback_up);
  const Vec3 fallback_forward = toVec3(cli.fallback_forward);
  // Reference camera: explicit CLI, else last trajectory pose/heading.
  Vec3 cam_pos = map.trajectory.back();
  Vec3 cam_forward = map.trajectory_forward.empty() ? fallback_forward : map.trajectory_forward.back();
  if (cli.has_camera_pos) cam_pos = toVec3(cli.camera_pos);
  if (cli.has_camera_forward) cam_forward = toVec3(cli.camera_forward);

  // ---- geometry on map points --------------------------------------------
  RansacPlaneOptions popts;
  popts.distance_threshold = cli.plane_th;
  popts.max_planes = cli.plane_max;
  popts.min_inliers = cli.plane_min_inliers;
  popts.max_iterations = cli.plane_iters;
  popts.refine_iterations = 2;
  popts.seed = 0x5A17C0DEull;
  popts.has_up = cli.has_up;
  popts.up_world = cli.has_up ? toVec3(cli.up) : Vec3::Zero();
  const RansacPlaneResult pr = ransacPlanes(map.map_points, popts);

  RansacLineOptions lopts;
  lopts.distance_threshold = cli.line_th;
  lopts.max_lines = cli.line_max;
  lopts.min_inliers = cli.line_min_inliers;
  lopts.max_iterations = cli.line_iters;
  lopts.min_length = cli.line_min_length;
  lopts.min_sample_distance = std::max(0.05, 2.0 * cli.line_th);
  lopts.seed = 0x11AE5EEDull;
  const RansacLineResult lr = ransacLines(pr.residual_points, lopts);

  GeometryMeta gm;
  gm.dataset = "real_v2.1_euroc_mh01_mono_map";
  gm.input_path = cli.map_path;
  gm.note = "Real v2.1 mono map.json (EuRoC MH01 offline replay, 113 poses / 600 map points; pure mono, "
            "relative scale, no IMU/gravity, source=" + map.source + "). Planes/lines are fitted in VO "
            "world units; residual model misfit is reported honestly; no metric claim.";
  gm.units = "vo_world_units (monocular relative units; NOT metres)";
  writeText(out / "real_map_geometry.json",
            spatial_tools::geometryToJson(gm, map.map_points, popts, pr, lopts, lr,
                                          pr.residual_points));

  // ---- anchor (real map has no gravity unless caller supplies --up) --------
  std::vector<Vec3> extent_points = map.map_points;
  extent_points.insert(extent_points.end(), map.semantic_points.begin(), map.semantic_points.end());
  extent_points.insert(extent_points.end(), map.trajectory.begin(), map.trajectory.end());
  GridAnchorOptions aopts;
  aopts.has_gravity = cli.has_up;
  aopts.gravity_up = cli.has_up ? toVec3(cli.up) : Vec3::Zero();
  aopts.has_camera_position = true;
  aopts.camera_position_unit = cam_pos;
  aopts.has_camera_forward = true;
  aopts.camera_forward = cam_forward;
  aopts.has_camera_height = cli.has_camera_height;
  aopts.camera_height_m = cli.camera_height_m;
  aopts.has_known_cell = cli.has_known_cell;
  aopts.known_cell_m = cli.known_cell_m;
  aopts.observed_cell_units = cli.observed_cell_units;
  aopts.desired_cell_m = cli.cell_m;
  aopts.desired_cell_units_unscaled = cli.cell_units_unscaled;
  aopts.margin_cells = 2;
  aopts.min_normal_up_dot = 0.90;
  aopts.manual_ground_plane = cli.manual_ground_plane;
  aopts.allow_relative_fallback = cli.allow_relative_fallback;
  aopts.fallback_up = fallback_up;
  aopts.fallback_forward = fallback_forward;
  const GridAnchorResult anchor = computeGridAnchor(extent_points, pr.planes, aopts);
  std::string anchor_note;
  if (!cli.has_up) {
    anchor_note = "REAL v2.1 map has NO IMU/gravity and relative scale. Without --up the anchor is not "
                  "available; a relative, non-gravity, non-metric projection frame is produced only for "
                  "planning demo (fallback_up=" +
                  std::to_string(fallback_up(0)) + "," + std::to_string(fallback_up(1)) + "," +
                  std::to_string(fallback_up(2)) +
                  ", an arbitrary projection plane, NOT measured gravity).";
  } else {
    anchor_note = "REAL v2.1 map with CALLER-SUPPLIED up vector (manual hypothesis, not measured gravity) "
                  "and optional known camera height / known cell. See inputs/reason/mode for what was "
                  "actually anchored; metric is only valid if scale_available=true.";
  }
  writeText(out / "real_map_anchor.json",
            spatial_tools::anchorToJson(anchor, aopts, "real_v2.1_euroc_mh01_mono_map", cli.map_path,
                                        anchor_note));

  // ---- relative / anchored occupancy grid ---------------------------------
  OccupancyGridOptions gopts;
  gopts.obstacle_height_filter = !cli.all_obstacles;
  gopts.obstacle_min_height_units = cli.obstacle_min_units;
  gopts.obstacle_max_height_units = cli.obstacle_max_units;
  gopts.ground_free_band_units = cli.ground_free_band_units;
  gopts.mark_ground_points_free = true;
  gopts.mark_trajectory_free = true;
  gopts.trajectory_corridor_units = cli.corridor_units;
  gopts.force_trajectory_free = true;
  gopts.inflation_radius_units = cli.inflation_units;
  OccupancyGridBuildStats gstats;
  const OccupancyGrid grid =
      buildOccupancyGrid(anchor, extent_points, map.trajectory, gopts, &gstats);
  std::string grid_note = cli.has_up
                              ? "Grid built in caller-supplied-up frame; metric only if anchor.scale_available."
                              : "RELATIVE DEMO ONLY: grid in arbitrary fallback projection frame (up=" +
                                    std::string("(") + std::to_string(fallback_up(0)) + "," +
                                    std::to_string(fallback_up(1)) + "," + std::to_string(fallback_up(2)) +
                                    ")); NOT gravity-aligned and NOT metric; cell_units are VO relative units.";
  writeText(out / "real_map_grid.json",
            spatial_tools::gridToJson(grid, gstats, gopts, "real_v2.1_euroc_mh01_mono_map", grid_note));

  // ---- A* on real trajectory waypoints ------------------------------------
  AStarOptions astar;
  astar.allow_diagonal = true;
  astar.allow_unknown = true;  // relative corridor is sparse; unknown cells are allowed at higher cost
  astar.unknown_cost_multiplier = 1.5;
  astar.allow_corner_cutting = false;
  astar.smooth_path = true;
  struct Pair {
    int s;
    int g;
  };
  const int N = static_cast<int>(map.trajectory.size());
  std::vector<Pair> pairs;
  if (N >= 2) {
    // First try the pair of trajectory waypoints with the largest projected
    // 2D separation in the chosen grid frame (non-trivial route span), then
    // index-based fallbacks.
    const auto project = [&anchor](const Vec3& p) {
      const Vec3 q = p - anchor.grid_origin;
      return Vec2(q.dot(anchor.u_axis), q.dot(anchor.v_axis));
    };
    int far_i = 0, far_j = N - 1;
    double far_d2 = -1.0;
    for (int i = 0; i < N; ++i) {
      const Vec2 pi = project(map.trajectory[static_cast<std::size_t>(i)]);
      for (int j = i + 1; j < N; ++j) {
        const Vec2 pj = project(map.trajectory[static_cast<std::size_t>(j)]);
        const double d2 = (pi - pj).squaredNorm();
        if (d2 > far_d2) {
          far_d2 = d2;
          far_i = i;
          far_j = j;
        }
      }
    }
    const std::vector<Pair> extra = {{0, N - 1}, {0, 3 * N / 4}, {0, N / 2}, {N / 4, N - 1},
                                     {N / 2, 3 * N / 4}, {N / 4, 3 * N / 4}, {N / 3, 2 * N / 3},
                                     {N / 2, N - 1}};
    if (far_i != far_j) pairs.push_back(Pair{far_i, far_j});
    for (const Pair& p : extra) pairs.push_back(p);
    (void)far_d2;
  }
  AStarResult chosen;
  int chosen_s = 0, chosen_g = std::max(0, N - 1);
  bool have_chosen = false;
  for (const Pair& p : pairs) {
    if (p.s < 0 || p.g < 0 || p.s >= N || p.g >= N || p.s == p.g) continue;
    const AStarResult r = planAStar(grid, map.trajectory[p.s], map.trajectory[p.g], astar);
    if (r.reached) {
      const bool different_cells = (r.start_cell != r.goal_cell);
      if (!have_chosen || (different_cells && chosen.start_cell == chosen.goal_cell) ||
          (different_cells && r.path_length_cells > chosen.path_length_cells)) {
        chosen = r;
        chosen_s = p.s;
        chosen_g = p.g;
        have_chosen = true;
      }
    } else if (!have_chosen) {
      chosen = r;  // keep first failed attempt for honest status if none reachable
      chosen_s = p.s;
      chosen_g = p.g;
    }
  }
  if (pairs.empty()) {
    chosen = planAStar(grid, cam_pos, cam_pos, astar);
  }
  std::string path_note =
      "Plan between real trajectory waypoints (twc[" + std::to_string(chosen_s) + "] -> twc[" +
      std::to_string(chosen_g) + "], selected from candidate pairs as first reachable; unknown cells "
      "allowed at 1.5x cost in relative demo). " +
      (cli.has_up ? "Frame from caller-supplied up." : "Relative fallback frame only; NOT metric/gravity.");
  writeText(out / "real_map_path.json",
            spatial_tools::pathToJson(chosen, astar, "real_v2.1_euroc_mh01_mono_map", path_note));

  // ---- scene for visualisation ---------------------------------------------
  {
    std::ostringstream os;
    os << "{\"schema\":\"xunjing.spatial.scene.v1\",\"dataset\":\"real_v2.1_euroc_mh01_mono_map\","
       << "\"input_path\":" << spatial_tools::jstr(cli.map_path)
       << ",\"units\":\"vo_world_units (relative; NOT metres)\",\"source\":" << spatial_tools::jstr(map.source)
       << ",\"name\":" << spatial_tools::jstr(map.name)
       << ",\"scale_is_metric\":" << spatial_tools::jbool(map.scale_is_metric)
       << ",\"trajectory\":" << spatial_tools::jvec3Array(map.trajectory)
       << ",\"trajectory_forward\":" << spatial_tools::jvec3Array(map.trajectory_forward)
       << ",\"map_points\":" << spatial_tools::jvec3Array(map.map_points)
       << ",\"semantic_points\":" << spatial_tools::jvec3Array(map.semantic_points)
       << ",\"object_centers\":" << spatial_tools::jvec3Array(map.object_centers)
       << ",\"start_world\":" << spatial_tools::jvec3(chosen.start_world)
       << ",\"goal_world\":" << spatial_tools::jvec3(chosen.goal_world)
       << ",\"start_index\":" << chosen_s << ",\"goal_index\":" << chosen_g
       << ",\"camera_position\":" << spatial_tools::jvec3(cam_pos)
       << ",\"camera_forward\":" << spatial_tools::jvec3(cam_forward) << "}\n";
    writeText(out / "real_map_scene.json", os.str());
  }

  // ---- incremental ikd map stats on real map points -------------------------
  {
    SpatialMapOptions mopts;
    mopts.voxel_size = 0.5;  // relative units; illustrative dedup, not metric
    IncrementalSpatialMap sm(mopts);
    const AddPointsStats as = sm.addPoints(map.map_points);
    std::string why;
    const bool valid = sm.validate(&why);
    std::vector<IncrementalSpatialMap::Neighbor> knn;
    sm.kNearest(map.map_points.front(), 20, knn);
    const SpatialMapStats st = sm.stats();
    std::ostringstream os;
    os << "{\"schema\":\"xunjing.spatial.ikd_map_stats.v1\",\"dataset\":\"real_v2.1_euroc_mh01_mono_map\","
       << "\"voxel_size\":0.5,\"voxel_note\":\"relative VO units; illustrative only\","
       << "\"input_points\":" << as.input << ",\"inserted\":" << as.inserted
       << ",\"duplicate_voxels\":" << as.duplicate_voxels
       << ",\"elapsed_ms\":" << spatial_tools::jnum(as.elapsed_ms)
       << ",\"active_points\":" << st.active_points << ",\"stored_nodes\":" << st.stored_nodes
       << ",\"height\":" << st.height << ",\"valid\":" << spatial_tools::jbool(valid)
       << ",\"rebuilds\":" << st.rebuilds << ",\"rebuilds_balance\":" << st.rebuilds_balance
       << ",\"rebuilds_deleted\":" << st.rebuilds_deleted
       << ",\"knn20_returned\":" << knn.size() << ",\"knn20_visited\":" << st.last_query_visited
       << ",\"knn20_pruned\":" << st.last_query_pruned << "}\n";
    writeText(out / "real_map_ikd_map.json", os.str());
  }

  std::cout << "[real] map=" << map.source << " points=" << map.map_points.size()
            << " traj_poses=" << map.trajectory.size() << " semantic_points=" << map.semantic_points.size()
            << " objects=" << map.object_count << "\n";
  std::cout << "[real] geometry: planes=" << pr.planes.size() << " lines=" << lr.lines.size()
            << " residual=" << pr.residual_points.size() << "\n";
  for (std::size_t i = 0; i < pr.planes.size(); ++i) {
    const Plane& p = pr.planes[i];
    std::cout << "  plane#" << p.id << " inliers=" << p.inlier_count << " ("
              << (100.0 * p.inlier_ratio) << "%) rms=" << p.rms << " n=(" << p.normal(0) << ","
              << p.normal(1) << "," << p.normal(2) << ") d=" << p.d << "\n";
  }
  for (std::size_t i = 0; i < lr.lines.size(); ++i) {
    const Line3D& l = lr.lines[i];
    std::cout << "  line#" << l.id << " inliers=" << l.inlier_count << " length=" << l.length
              << " rms=" << l.rms << "\n";
  }
  std::cout << "[real] anchor: available=" << anchor.available << " ground=" << anchor.ground_available
            << " scale=" << anchor.scale_available << " mode=" << anchor.mode << "\n"
            << "       reason=" << anchor.reason << "\n";
  std::cout << "[real] grid: status=" << grid.status << " " << grid.cols << "x" << grid.rows
            << " free=" << gstats.free_cells << " occ=" << gstats.occupied_cells
            << " unknown=" << gstats.unknown_cells << "\n";
  std::cout << "[real] path: reached=" << chosen.reached << " status=" << chosen.status << " pair=("
            << chosen_s << "," << chosen_g << ") cells=" << chosen.cells.size()
            << " len_units=" << chosen.path_length_units << " expanded=" << chosen.expanded
            << " smoothed_units=" << chosen.smoothed_length_units << "\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Cli cli = parseArgs(argc, argv);
    const fs::path out = cli.out_dir;
    fs::create_directories(out);
    if (cli.mode == "synthetic" || cli.mode == "both") runSynthetic(cli, out);
    if (cli.mode == "real" || cli.mode == "both") runReal(cli, out);
    std::cout << "[demo] outputs written to " << out.string() << "\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "spatial_demo failed: " << e.what() << "\n";
    return 1;
  }
}
