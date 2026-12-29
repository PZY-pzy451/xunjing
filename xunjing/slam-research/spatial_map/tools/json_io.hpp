#pragma once
// JSON loading of the real v2.1 mono map and JSON serialisation helpers for
// the host demo tool outputs.  Host-tool-only; the core library and Android
// JNI never depend on this header.

#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "mini_json.hpp"
#include "xunjing/spatial/anchor.hpp"
#include "xunjing/spatial/geometry.hpp"
#include "xunjing/spatial/occupancy_grid.hpp"
#include "xunjing/spatial/planner.hpp"
#include "xunjing/spatial/spatial_map.hpp"
#include "xunjing/spatial/types.hpp"

namespace spatial_tools {

using namespace xunjing::spatial;

inline std::string jnum(double v, int precision = 10) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream os;
  os << std::setprecision(precision) << v;
  return os.str();
}

inline std::string jint(long long v) { return std::to_string(v); }
inline std::string jbool(bool v) { return v ? "true" : "false"; }

inline std::string jstr(const std::string& s) {
  std::string out = "\"";
  for (const unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          std::ostringstream os;
          os << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(c);
          out += os.str();
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  out += "\"";
  return out;
}

inline std::string jarr(const std::vector<std::string>& items) {
  std::string s = "[";
  for (std::size_t i = 0; i < items.size(); ++i) {
    if (i) s += ",";
    s += items[i];
  }
  s += "]";
  return s;
}

inline std::string jvec3(const Vec3& v, int precision = 9) {
  return "[" + jnum(v(0), precision) + "," + jnum(v(1), precision) + "," + jnum(v(2), precision) + "]";
}

inline std::string jvec2i(const GridCell& c) {
  return "[" + std::to_string(c.i) + "," + std::to_string(c.j) + "]";
}

inline std::string jintArray(const std::vector<int>& v) {
  std::vector<std::string> items;
  items.reserve(v.size());
  for (int x : v) items.push_back(std::to_string(x));
  return jarr(items);
}

inline std::string jvec3Array(const std::vector<Vec3>& pts) {
  std::vector<std::string> items;
  items.reserve(pts.size());
  for (const Vec3& p : pts) items.push_back(jvec3(p));
  return jarr(items);
}

inline std::string jcellsArray(const std::vector<GridCell>& cells) {
  std::vector<std::string> items;
  items.reserve(cells.size());
  for (const GridCell& c : cells) items.push_back(jvec2i(c));
  return jarr(items);
}

inline std::string jstrArray(const std::vector<std::string>& v) {
  std::vector<std::string> items;
  items.reserve(v.size());
  for (const auto& s : v) items.push_back(jstr(s));
  return jarr(items);
}

// ---------------------------------------------------------------------------
// Real v2.1 mono map.json loader
// ---------------------------------------------------------------------------
struct LoadedMonoMap {
  std::string schema;
  std::string schema_version;
  std::string name;
  std::string source;
  std::string calibration_id;
  std::string scale_unit;
  bool scale_is_metric = false;
  std::string pose_convention;
  std::vector<Vec3> map_points;
  std::vector<int> map_point_ids;
  std::vector<Vec3> semantic_points;
  std::vector<Vec3> trajectory;      // twc: camera centre in world
  std::vector<Vec3> trajectory_forward;  // Rwc * (0,0,1)
  std::vector<int> trajectory_frames;
  std::vector<Vec3> object_centers;
  int keyframe_count = 0;
  int object_count = 0;
};

inline LoadedMonoMap loadMonoMapJson(const std::string& path) {
  const mini_json::Value root = mini_json::parse(mini_json::readFile(path));
  if (!root.isObject()) throw std::runtime_error("map.json root is not an object");
  LoadedMonoMap m;
  m.schema = root["schema"].asString();
  m.schema_version = root["schema_version"].asString();
  m.name = root["name"].asString();
  m.source = root["source"].asString();
  m.calibration_id = root["calibration_id"].asString();
  m.scale_unit = root["scale"]["unit"].asString();
  m.scale_is_metric = root["scale"]["is_metric"].asBool(false);
  m.pose_convention = root["camera"]["pose_convention"].asString();
  m.keyframe_count = static_cast<int>(root["keyframes"].size());
  m.object_count = static_cast<int>(root["objects"].size());
  for (const auto& p : root["map_points"].asArray()) {
    const auto& xyz = p["xyz"].asArray();
    if (xyz.size() != 3) continue;
    m.map_points.emplace_back(xyz[0].asNumber(), xyz[1].asNumber(), xyz[2].asNumber());
    m.map_point_ids.push_back(static_cast<int>(p["id"].asNumber(-1)));
  }
  for (const auto& p : root["semantic_points"].asArray()) {
    const auto& xyz = p["xyz"].asArray();
    if (xyz.size() == 3) {
      m.semantic_points.emplace_back(xyz[0].asNumber(), xyz[1].asNumber(), xyz[2].asNumber());
    }
  }
  for (const auto& t : root["trajectory"].asArray()) {
    const auto& twc = t["twc"].asArray();
    if (twc.size() == 3) {
      m.trajectory.emplace_back(twc[0].asNumber(), twc[1].asNumber(), twc[2].asNumber());
      m.trajectory_frames.push_back(static_cast<int>(t["frame"].asNumber(-1)));
    }
    const auto& r = t["Rwc"].asArray();
    if (r.size() == 9) {
      Mat3 R;
      R << r[0].asNumber(), r[1].asNumber(), r[2].asNumber(),
           r[3].asNumber(), r[4].asNumber(), r[5].asNumber(),
           r[6].asNumber(), r[7].asNumber(), r[8].asNumber();
      m.trajectory_forward.push_back(R * Vec3(0.0, 0.0, 1.0));
    }
  }
  for (const auto& o : root["objects"].asArray()) {
    const auto& c = o["center"].asArray();
    if (c.size() == 3) {
      m.object_centers.emplace_back(c[0].asNumber(), c[1].asNumber(), c[2].asNumber());
    }
  }
  if (m.map_points.empty()) throw std::runtime_error("map.json contains no map_points");
  return m;
}

// ---------------------------------------------------------------------------
// Serialisers: geometry
// ---------------------------------------------------------------------------
struct GeometryMeta {
  std::string dataset;       // e.g. "real_v2.1_euroc_mh01" or "synthetic_room"
  std::string input_path;    // path of map.json (may be empty for synthetic)
  std::string note;
  std::string units = "vo_world_units (monocular relative units; NOT metres)";
};

inline std::string planeToJson(const Plane& p) {
  std::ostringstream os;
  os << "{\"id\":" << p.id << ",\"normal\":" << jvec3(p.normal)
     << ",\"d\":" << jnum(p.d) << ",\"centroid\":" << jvec3(p.centroid)
     << ",\"extent_min\":" << jvec3(p.extent_min) << ",\"extent_max\":" << jvec3(p.extent_max)
     << ",\"inlier_count\":" << p.inlier_count << ",\"inlier_ratio\":" << jnum(p.inlier_ratio)
     << ",\"rms\":" << jnum(p.rms) << ",\"orientation\":" << jstr(p.orientation)
     << ",\"inlier_indices\":" << jintArray(p.inlier_indices) << "}";
  return os.str();
}

inline std::string lineToJson(const Line3D& l) {
  std::ostringstream os;
  os << "{\"id\":" << l.id << ",\"point\":" << jvec3(l.point)
     << ",\"direction\":" << jvec3(l.direction) << ",\"start\":" << jvec3(l.start)
     << ",\"end\":" << jvec3(l.end) << ",\"inlier_count\":" << l.inlier_count
     << ",\"length\":" << jnum(l.length) << ",\"rms\":" << jnum(l.rms)
     << ",\"inlier_indices\":" << jintArray(l.inlier_indices) << "}";
  return os.str();
}

inline std::string geometryToJson(const GeometryMeta& meta,
                                  const std::vector<Vec3>& input_points,
                                  const RansacPlaneOptions& popts,
                                  const RansacPlaneResult& pr,
                                  const RansacLineOptions& lopts,
                                  const RansacLineResult& lr,
                                  const std::vector<Vec3>& line_input_points) {
  std::ostringstream os;
  os << "{\n";
  os << "  \"schema\": \"xunjing.spatial.geometry.v1\",\n";
  os << "  \"schema_version\": \"1.0\",\n";
  os << "  \"dataset\": " << jstr(meta.dataset) << ",\n";
  os << "  \"input_path\": " << jstr(meta.input_path) << ",\n";
  os << "  \"note\": " << jstr(meta.note) << ",\n";
  os << "  \"units\": " << jstr(meta.units) << ",\n";
  os << "  \"input_point_count\": " << input_points.size() << ",\n";
  os << "  \"plane_parameters\": {\"distance_threshold\":" << jnum(popts.distance_threshold)
     << ",\"max_planes\":" << popts.max_planes << ",\"min_inliers\":" << popts.min_inliers
     << ",\"max_iterations\":" << popts.max_iterations << ",\"refine_iterations\":"
     << popts.refine_iterations << ",\"seed\":" << popts.seed << ",\"has_up\":"
     << jbool(popts.has_up) << ",\"up_world\":" << jvec3(popts.up_world)
     << ",\"horizontal_cos\":" << jnum(popts.horizontal_cos)
     << ",\"vertical_cos\":" << jnum(popts.vertical_cos) << "},\n";
  os << "  \"planes\": [";
  for (std::size_t i = 0; i < pr.planes.size(); ++i) {
    if (i) os << ",";
    os << "\n    " << planeToJson(pr.planes[i]);
  }
  os << (pr.planes.empty() ? "],\n" : "\n  ],\n");
  os << "  \"line_parameters\": {\"distance_threshold\":" << jnum(lopts.distance_threshold)
     << ",\"max_lines\":" << lopts.max_lines << ",\"min_inliers\":" << lopts.min_inliers
     << ",\"max_iterations\":" << lopts.max_iterations << ",\"min_length\":"
     << jnum(lopts.min_length) << ",\"min_sample_distance\":" << jnum(lopts.min_sample_distance)
     << ",\"seed\":" << lopts.seed << ",\"line_input_point_count\":" << line_input_points.size()
     << ",\"line_input\":\"residual points after plane removal\"},\n";
  os << "  \"lines\": [";
  for (std::size_t i = 0; i < lr.lines.size(); ++i) {
    if (i) os << ",";
    os << "\n    " << lineToJson(lr.lines[i]);
  }
  os << (lr.lines.empty() ? "],\n" : "\n  ],\n");
  os << "  \"residual_count\": " << pr.residual_points.size() << ",\n";
  os << "  \"residual_indices\": " << jintArray(pr.residual_indices) << ",\n";
  os << "  \"residual_points\": " << jvec3Array(pr.residual_points) << ",\n";
  os << "  \"line_residual_count\": " << lr.residual_points.size() << ",\n";
  std::size_t plane_inliers = 0;
  for (const Plane& p : pr.planes) plane_inliers += static_cast<std::size_t>(p.inlier_count);
  os << "  \"summary\": {\"plane_count\":" << pr.planes.size() << ",\"line_count\":"
     << lr.lines.size() << ",\"plane_inlier_total\":" << plane_inliers
     << ",\"residual_count\":" << pr.residual_points.size()
     << ",\"residual_ratio\":"
     << jnum(input_points.empty() ? 0.0
                                    : static_cast<double>(pr.residual_points.size()) /
                                          static_cast<double>(input_points.size()))
     << ",\"hypotheses_plane\":" << pr.hypotheses_tried
     << ",\"hypotheses_line\":" << lr.hypotheses_tried << "}\n";
  os << "}\n";
  return os.str();
}

// ---------------------------------------------------------------------------
// Serialisers: anchor
// ---------------------------------------------------------------------------
inline std::string anchorToJson(const GridAnchorResult& a, const GridAnchorOptions& o,
                                const std::string& dataset, const std::string& input_path,
                                const std::string& note) {
  std::ostringstream os;
  os << "{\n";
  os << "  \"schema\": \"xunjing.spatial.anchor.v1\",\n";
  os << "  \"schema_version\": \"1.0\",\n";
  os << "  \"dataset\": " << jstr(dataset) << ",\n";
  os << "  \"input_path\": " << jstr(input_path) << ",\n";
  os << "  \"note\": " << jstr(note) << ",\n";
  os << "  \"available\": " << jbool(a.available) << ",\n";
  os << "  \"ground_available\": " << jbool(a.ground_available) << ",\n";
  os << "  \"scale_available\": " << jbool(a.scale_available) << ",\n";
  os << "  \"metric\": " << jbool(a.metric) << ",\n";
  os << "  \"gravity_aligned\": " << jbool(a.gravity_aligned) << ",\n";
  os << "  \"frame_usable\": " << jbool(a.frame_usable) << ",\n";
  os << "  \"mode\": " << jstr(a.mode) << ",\n";
  os << "  \"gravity_source\": " << jstr(a.gravity_source) << ",\n";
  os << "  \"reason\": " << jstr(a.reason) << ",\n";
  os << "  \"notes\": " << jstrArray(a.notes) << ",\n";
  os << "  \"up_axis\": " << jvec3(a.up_axis) << ",\n";
  os << "  \"ground_plane_index\": " << a.ground_plane_index << ",\n";
  os << "  \"manual_ground\": " << jbool(a.manual_ground) << ",\n";
  os << "  \"ground_plane\": "
     << (a.ground_available ? planeToJson(a.ground_plane) : std::string("null")) << ",\n";
  os << "  \"reference_camera_position_unit\": " << jvec3(a.reference_camera_position_unit) << ",\n";
  os << "  \"ground_anchor_point\": " << jvec3(a.ground_anchor_point) << ",\n";
  os << "  \"grid_origin\": " << jvec3(a.grid_origin) << ",\n";
  os << "  \"u_axis\": " << jvec3(a.u_axis) << ",\n";
  os << "  \"v_axis\": " << jvec3(a.v_axis) << ",\n";
  os << "  \"heading_world\": " << jvec3(a.heading_world) << ",\n";
  os << "  \"camera_height_units\": " << jnum(a.camera_height_units) << ",\n";
  os << "  \"scale_m_per_unit\": " << jnum(a.scale_m_per_unit) << ",\n";
  os << "  \"cell_m\": " << jnum(a.cell_m) << ",\n";
  os << "  \"cell_units\": " << jnum(a.cell_units) << ",\n";
  os << "  \"grid_cols\": " << a.grid_cols << ",\n";
  os << "  \"grid_rows\": " << a.grid_rows << ",\n";
  os << "  \"normal_alignment\": " << jnum(a.normal_alignment) << ",\n";
  os << "  \"ground_inlier_ratio\": " << jnum(a.ground_inlier_ratio) << ",\n";
  os << "  \"ground_rms\": " << jnum(a.ground_rms) << ",\n";
  os << "  \"confidence\": " << jnum(a.confidence) << ",\n";
  os << "  \"confidence_note\": " << jstr(a.confidence_note) << ",\n";
  os << "  \"inputs\": {\"has_gravity\":" << jbool(o.has_gravity)
     << ",\"gravity_up\":" << jvec3(o.gravity_up)
     << ",\"has_camera_position\":" << jbool(o.has_camera_position)
     << ",\"camera_position_unit\":" << jvec3(o.camera_position_unit)
     << ",\"has_camera_forward\":" << jbool(o.has_camera_forward)
     << ",\"camera_forward\":" << jvec3(o.camera_forward)
     << ",\"has_camera_height\":" << jbool(o.has_camera_height)
     << ",\"camera_height_m\":" << jnum(o.camera_height_m)
     << ",\"has_known_cell\":" << jbool(o.has_known_cell)
     << ",\"known_cell_m\":" << jnum(o.known_cell_m)
     << ",\"observed_cell_units\":" << jnum(o.observed_cell_units)
     << ",\"desired_cell_m\":" << jnum(o.desired_cell_m)
     << ",\"desired_cell_units_unscaled\":" << jnum(o.desired_cell_units_unscaled)
     << ",\"min_normal_up_dot\":" << jnum(o.min_normal_up_dot)
     << ",\"manual_ground_plane\":" << o.manual_ground_plane
     << ",\"allow_relative_fallback\":" << jbool(o.allow_relative_fallback)
     << ",\"fallback_up\":" << jvec3(o.fallback_up)
     << ",\"fallback_forward\":" << jvec3(o.fallback_forward) << "}\n";
  os << "}\n";
  return os.str();
}

// ---------------------------------------------------------------------------
// Serialisers: occupancy grid
// ---------------------------------------------------------------------------
inline std::string gridToJson(const OccupancyGrid& g, const OccupancyGridBuildStats& st,
                              const OccupancyGridOptions& o, const std::string& dataset,
                              const std::string& note) {
  std::ostringstream os;
  os << "{\n";
  os << "  \"schema\": \"xunjing.spatial.occupancy_grid.v1\",\n";
  os << "  \"schema_version\": \"1.0\",\n";
  os << "  \"dataset\": " << jstr(dataset) << ",\n";
  os << "  \"note\": " << jstr(note) << ",\n";
  os << "  \"status\": " << jstr(g.status) << ",\n";
  os << "  \"cols\": " << g.cols << ",\n";
  os << "  \"rows\": " << g.rows << ",\n";
  os << "  \"cell_units\": " << jnum(g.cell_units) << ",\n";
  os << "  \"cell_m\": " << jnum(g.cell_m) << ",\n";
  os << "  \"scale_m_per_unit\": " << jnum(g.scale_m_per_unit) << ",\n";
  os << "  \"metric\": " << jbool(g.metric) << ",\n";
  os << "  \"gravity_aligned\": " << jbool(g.gravity_aligned) << ",\n";
  os << "  \"anchor_mode\": " << jstr(g.anchor_mode) << ",\n";
  os << "  \"origin\": " << jvec3(g.origin) << ",\n";
  os << "  \"u_axis\": " << jvec3(g.u_axis) << ",\n";
  os << "  \"v_axis\": " << jvec3(g.v_axis) << ",\n";
  os << "  \"up_axis\": " << jvec3(g.up_axis) << ",\n";
  os << "  \"states\": {\"unknown\":0,\"free\":1,\"occupied\":2},\n";
  os << "  \"cells\": [";
  for (std::size_t i = 0; i < g.cells.size(); ++i) {
    if (i) os << ",";
    os << static_cast<int>(g.cells[i]);
  }
  os << "],\n";
  os << "  \"ascii_legend\": {\"unknown\":\"?\",\"free\":\".\",\"occupied\":\"#\"},\n";
  os << "  \"ascii\": [";
  for (int j = g.rows - 1; j >= 0; --j) {
    if (j != g.rows - 1) os << ",";
    os << "\n    \"";
    for (int i = 0; i < g.cols; ++i) {
      const CellState s = g.at(i, j);
      os << (s == CellState::Free ? '.' : (s == CellState::Occupied ? '#' : '?'));
    }
    os << "\"";
  }
  os << (g.rows > 0 ? "\n  ],\n" : "],\n");
  os << "  \"trajectory_cells\": " << jcellsArray(g.trajectory_cells) << ",\n";
  os << "  \"stats\": {\"input_points\":" << st.input_points
     << ",\"obstacle_points_used\":" << st.obstacle_points_used
     << ",\"ground_points_used\":" << st.ground_points_used
     << ",\"points_outside_bounds\":" << st.points_outside_bounds
     << ",\"trajectory_cells\":" << st.trajectory_cells
     << ",\"dilated_cells\":" << st.dilated_cells << ",\"free_cells\":" << st.free_cells
     << ",\"occupied_cells\":" << st.occupied_cells << ",\"unknown_cells\":" << st.unknown_cells
     << "},\n";
  os << "  \"options\": {\"obstacle_height_filter\":" << jbool(o.obstacle_height_filter)
     << ",\"obstacle_min_height_units\":" << jnum(o.obstacle_min_height_units)
     << ",\"obstacle_max_height_units\":" << jnum(o.obstacle_max_height_units)
     << ",\"ground_free_band_units\":" << jnum(o.ground_free_band_units)
     << ",\"mark_ground_points_free\":" << jbool(o.mark_ground_points_free)
     << ",\"mark_trajectory_free\":" << jbool(o.mark_trajectory_free)
     << ",\"trajectory_corridor_units\":" << jnum(o.trajectory_corridor_units)
     << ",\"force_trajectory_free\":" << jbool(o.force_trajectory_free)
     << ",\"inflation_radius_units\":" << jnum(o.inflation_radius_units) << "}\n";
  os << "}\n";
  return os.str();
}

// ---------------------------------------------------------------------------
// Serialisers: A* path
// ---------------------------------------------------------------------------
inline std::string pathToJson(const AStarResult& p, const AStarOptions& o,
                              const std::string& dataset, const std::string& note) {
  std::ostringstream os;
  os << "{\n";
  os << "  \"schema\": \"xunjing.spatial.path.v1\",\n";
  os << "  \"schema_version\": \"1.0\",\n";
  os << "  \"dataset\": " << jstr(dataset) << ",\n";
  os << "  \"note\": " << jstr(note) << ",\n";
  os << "  \"reached\": " << jbool(p.reached) << ",\n";
  os << "  \"status\": " << jstr(p.status) << ",\n";
  os << "  \"message\": " << jstr(p.message) << ",\n";
  os << "  \"start_world\": " << jvec3(p.start_world) << ",\n";
  os << "  \"goal_world\": " << jvec3(p.goal_world) << ",\n";
  os << "  \"start_cell\": " << jvec2i(p.start_cell) << ",\n";
  os << "  \"goal_cell\": " << jvec2i(p.goal_cell) << ",\n";
  os << "  \"cells\": " << jcellsArray(p.cells) << ",\n";
  os << "  \"world_points\": " << jvec3Array(p.world_points) << ",\n";
  os << "  \"path_length_cells\": " << jnum(p.path_length_cells) << ",\n";
  os << "  \"path_length_units\": " << jnum(p.path_length_units) << ",\n";
  os << "  \"path_length_m\": " << jnum(p.path_length_m) << ",\n";
  os << "  \"path_cost\": " << jnum(p.path_cost) << ",\n";
  os << "  \"expanded\": " << p.expanded << ",\n";
  os << "  \"metric\": " << jbool(p.metric) << ",\n";
  os << "  \"smoothed_world_points\": " << jvec3Array(p.smoothed_world_points) << ",\n";
  os << "  \"smoothed_length_units\": " << jnum(p.smoothed_length_units) << ",\n";
  os << "  \"smoothed_length_m\": " << jnum(p.smoothed_length_m) << ",\n";
  os << "  \"options\": {\"allow_diagonal\":" << jbool(o.allow_diagonal)
     << ",\"allow_unknown\":" << jbool(o.allow_unknown)
     << ",\"unknown_cost_multiplier\":" << jnum(o.unknown_cost_multiplier)
     << ",\"allow_corner_cutting\":" << jbool(o.allow_corner_cutting)
     << ",\"heuristic_weight\":" << jnum(o.heuristic_weight)
     << ",\"max_expansions\":" << o.max_expansions
     << ",\"smooth_path\":" << jbool(o.smooth_path) << "}\n";
  os << "}\n";
  return os.str();
}

}  // namespace spatial_tools
