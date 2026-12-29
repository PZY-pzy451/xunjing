// JNI bridge for the Xunjing spatial-map engine (task-22 / Android v3.0).
//
// Exposes offline spatial analysis (planes/lines, anchor/frame/scale, 2D
// occupancy grid, A*) to Java as JSON strings.  All heavy lifting is the same
// C++ core verified on host; this file only marshals arrays and wraps the
// existing JSON serialisers.
//
// Java class: com.xunjing.slam.SpatialMapBridge
//   nativeVersion() : String
//   nativeAnalyzeWorld(double[] xyz, double[] trajectory,
//                      double[] gravityUp, double[] cameraForward,
//                      double[] fallbackUp, double[] fallbackForward,
//                      double[] params, boolean[] flags,
//                      double[] startWorld, double[] goalWorld) : String
//   nativeSyntheticRoomJson() : String
//   nativeSyntheticNavJson()  : String
//
// See SpatialMapBridge.java for parameter/flag order and API_ANDROID.md.

#include <jni.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <sstream>
#include <string>
#include <vector>

#include "json_io.hpp"
#include "xunjing/spatial/anchor.hpp"
#include "xunjing/spatial/geometry.hpp"
#include "xunjing/spatial/occupancy_grid.hpp"
#include "xunjing/spatial/planner.hpp"
#include "xunjing/spatial/synthetic_scenes.hpp"
#include "xunjing/spatial/types.hpp"

namespace {

using namespace xunjing::spatial;
using spatial_tools::anchorToJson;
using spatial_tools::geometryToJson;
using spatial_tools::gridToJson;
using spatial_tools::jbool;
using spatial_tools::jnum;
using spatial_tools::jstr;
using spatial_tools::pathToJson;

constexpr const char* kNativeVersion = "xunjing-spatial-map 0.1.0 (C++17, Eigen-only, task-22)";

std::string readDoubleArray(JNIEnv* env, jdoubleArray arr, std::vector<double>* out) {
  out->clear();
  if (arr == nullptr) return "";
  const jsize n = env->GetArrayLength(arr);
  if (n <= 0) return "";
  std::vector<double> buf(static_cast<std::size_t>(n));
  env->GetDoubleArrayRegion(arr, 0, n, buf.data());
  if (env->ExceptionCheck()) {
    env->ExceptionClear();
    return "failed to read double[]";
  }
  *out = std::move(buf);
  return "";
}

std::vector<Vec3> toPoints(const std::vector<double>& flat) {
  std::vector<Vec3> pts;
  pts.reserve(flat.size() / 3);
  for (std::size_t i = 0; i + 2 < flat.size(); i += 3) {
    pts.emplace_back(flat[i], flat[i + 1], flat[i + 2]);
  }
  return pts;
}

bool toVec3(const std::vector<double>& flat, Vec3* out) {
  if (flat.size() < 3) return false;
  *out = Vec3(flat[0], flat[1], flat[2]);
  return out->allFinite();
}

bool readBoolFlags(JNIEnv* env, jbooleanArray arr, std::vector<bool>* out) {
  out->clear();
  if (arr == nullptr) return true;
  const jsize n = env->GetArrayLength(arr);
  if (n <= 0) return true;
  std::vector<jboolean> buf(static_cast<std::size_t>(n));
  env->GetBooleanArrayRegion(arr, 0, n, buf.data());
  if (env->ExceptionCheck()) {
    env->ExceptionClear();
    return false;
  }
  out->reserve(static_cast<std::size_t>(n));
  for (jboolean b : buf) out->push_back(b != JNI_FALSE);
  return true;
}

double paramAt(const std::vector<double>& p, std::size_t idx, double fallback) {
  return idx < p.size() && std::isfinite(p[idx]) ? p[idx] : fallback;
}

bool flagAt(const std::vector<bool>& f, std::size_t idx, bool fallback) {
  return idx < f.size() ? f[idx] : fallback;
}

std::string wrapResult(const std::string& dataset, const std::string& geometry_json,
                       const std::string& anchor_json, const std::string& grid_json,
                       const std::string& path_json) {
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
  std::ostringstream os;
  os << "{\n";
  os << "  \"schema\": \"xunjing.spatial.jni_result.v1\",\n";
  os << "  \"schema_version\": \"1.0\",\n";
  os << "  \"dataset\": " << jstr(dataset) << ",\n";
  os << "  \"native_version\": " << jstr(kNativeVersion) << ",\n";
  os << "  \"generated_utc_ms\": " << now_ms << ",\n";
  os << "  \"geometry\": " << (geometry_json.empty() ? std::string("null") : geometry_json) << ",\n";
  os << "  \"anchor\": " << (anchor_json.empty() ? std::string("null") : anchor_json) << ",\n";
  os << "  \"grid\": " << (grid_json.empty() ? std::string("null") : grid_json) << ",\n";
  os << "  \"path\": " << (path_json.empty() ? std::string("null") : path_json) << "\n";
  os << "}\n";
  return os.str();
}

std::string errorJson(const std::string& msg) {
  return "{\"schema\":\"xunjing.spatial.jni_result.v1\",\"error\":" + jstr(msg) +
         ",\"native_version\":" + jstr(kNativeVersion) + "}\n";
}

// Shared synthetic/anchor/grid/path builders used by nativeSynthetic*Json.
std::string syntheticRoomResult() {
  const SyntheticRoomScene room = makeSyntheticRoomScene();
  RansacPlaneOptions po;
  po.distance_threshold = 0.05;
  po.max_planes = 6;
  po.min_inliers = 80;
  po.max_iterations = 1400;
  po.has_up = true;
  po.up_world = room.gravity_up;
  const RansacPlaneResult pr = ransacPlanes(room.points, po);
  RansacLineOptions lo;
  lo.distance_threshold = 0.05;
  lo.max_lines = 5;
  lo.min_inliers = 14;
  lo.max_iterations = 3000;
  lo.min_length = 0.8;
  lo.min_sample_distance = 0.15;
  const RansacLineResult lr = ransacLines(pr.residual_points, lo);
  spatial_tools::GeometryMeta gm;
  gm.dataset = "jni_synthetic_room";
  gm.note = "Synthetic room (metres), generated in C++ JNI self-test.";
  gm.units = "metres (synthetic)";
  const std::string gj = geometryToJson(gm, room.points, po, pr, lo, lr, pr.residual_points);
  GridAnchorOptions ao;
  ao.has_gravity = true;
  ao.gravity_up = room.gravity_up;
  ao.has_camera_position = true;
  ao.camera_position_unit = room.camera_position;
  ao.has_camera_forward = true;
  ao.camera_forward = room.camera_forward;
  ao.has_camera_height = true;
  ao.camera_height_m = room.camera_height_m;
  ao.desired_cell_m = 0.25;
  ao.margin_cells = 1;
  const GridAnchorResult ar = computeGridAnchor(room.points, pr.planes, ao);
  const std::string aj = anchorToJson(ar, ao, "jni_synthetic_room", "",
                                      "Synthetic room, gravity z-up, H=1.5 m; expected scale ~1.0.");
  return wrapResult("jni_synthetic_room", gj, aj, "", "");
}

std::string syntheticNavResult() {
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
  const GridAnchorResult ar = computeGridAnchor(extent, {floor}, ao);
  const std::string aj = anchorToJson(ar, ao, "jni_synthetic_nav", "",
                                      "Synthetic 8x6 m nav room, known floor, gravity z-up, H=1.5 m.");
  OccupancyGridOptions go;
  go.obstacle_height_filter = true;
  go.obstacle_min_height_units = 0.10;
  go.obstacle_max_height_units = 2.0;
  go.ground_free_band_units = 0.08;
  go.mark_ground_points_free = true;
  go.mark_trajectory_free = true;
  go.force_trajectory_free = true;
  go.inflation_radius_units = 0.30;
  OccupancyGridBuildStats gs;
  const OccupancyGrid g = buildOccupancyGrid(ar, nav.points, {}, go, &gs);
  const std::string gj = gridToJson(g, gs, go, "jni_synthetic_nav",
                                    "Metric 8x6 m nav scene; 0.25 m cells; 0.30 m inflation.");
  AStarOptions as;
  as.allow_diagonal = true;
  as.allow_unknown = false;
  as.allow_corner_cutting = false;
  as.smooth_path = true;
  const AStarResult path = planAStar(g, nav.start_world, nav.goal_world, as);
  const std::string pj = pathToJson(path, as, "jni_synthetic_nav",
                                    "Detour around barrier x=0 (gap y>0.8 m) and crates.");
  return wrapResult("jni_synthetic_nav", "", aj, gj, pj);
}

}  // namespace

extern "C" {

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_SpatialMapBridge_nativeVersion(JNIEnv* env, jclass) {
  return env->NewStringUTF(kNativeVersion);
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_SpatialMapBridge_nativeSyntheticRoomJson(
    JNIEnv* env, jclass) {
  try {
    return env->NewStringUTF(syntheticRoomResult().c_str());
  } catch (const std::exception& e) {
    return env->NewStringUTF(errorJson(e.what()).c_str());
  }
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_SpatialMapBridge_nativeSyntheticNavJson(
    JNIEnv* env, jclass) {
  try {
    return env->NewStringUTF(syntheticNavResult().c_str());
  } catch (const std::exception& e) {
    return env->NewStringUTF(errorJson(e.what()).c_str());
  }
}

JNIEXPORT jstring JNICALL Java_com_xunjing_slam_SpatialMapBridge_nativeAnalyzeWorld(
    JNIEnv* env, jclass, jdoubleArray j_xyz, jdoubleArray j_trajectory,
    jdoubleArray j_gravity_up, jdoubleArray j_camera_forward,
    jdoubleArray j_fallback_up, jdoubleArray j_fallback_forward,
    jdoubleArray j_params, jbooleanArray j_flags,
    jdoubleArray j_start_world, jdoubleArray j_goal_world) {
  try {
    std::vector<double> xyz_d, traj_d, up_d, fwd_d, fup_d, ffwd_d, params, start_d, goal_d;
    std::vector<bool> flags;
    std::string err;
    if (!(err = readDoubleArray(env, j_xyz, &xyz_d)).empty()) return env->NewStringUTF(errorJson(err).c_str());
    readDoubleArray(env, j_trajectory, &traj_d);
    readDoubleArray(env, j_gravity_up, &up_d);
    readDoubleArray(env, j_camera_forward, &fwd_d);
    readDoubleArray(env, j_fallback_up, &fup_d);
    readDoubleArray(env, j_fallback_forward, &ffwd_d);
    readDoubleArray(env, j_params, &params);
    readDoubleArray(env, j_start_world, &start_d);
    readDoubleArray(env, j_goal_world, &goal_d);
    if (!readBoolFlags(env, j_flags, &flags)) return env->NewStringUTF(errorJson("failed to read flags").c_str());
    if (xyz_d.size() < 9 || xyz_d.size() % 3 != 0) {
      return env->NewStringUTF(errorJson("xyz must be a flat array of at least 3 points (length multiple of 3)").c_str());
    }
    const std::vector<Vec3> pts = toPoints(xyz_d);
    const std::vector<Vec3> trajectory = toPoints(traj_d);
    for (const Vec3& p : pts) {
      if (!p.allFinite()) return env->NewStringUTF(errorJson("xyz contains non-finite values").c_str());
    }
    for (const Vec3& p : trajectory) {
      if (!p.allFinite()) return env->NewStringUTF(errorJson("trajectory contains non-finite values").c_str());
    }
    Vec3 gravity_up, camera_forward, fallback_up(0, 0, 1), fallback_forward(0, 1, 0);
    const bool has_gravity = toVec3(up_d, &gravity_up);
    const bool has_camera_forward = toVec3(fwd_d, &camera_forward);
    if (toVec3(fup_d, &fallback_up) == false) fallback_up = Vec3(0, 0, 1);
    if (toVec3(ffwd_d, &fallback_forward) == false) fallback_forward = Vec3(0, 1, 0);

    const double camera_height_m = paramAt(params, 0, 0.0);
    const double known_cell_m = paramAt(params, 1, 0.0);
    const double observed_cell_units = paramAt(params, 2, 0.0);
    const double desired_cell_m = paramAt(params, 3, 0.25);
    const double desired_cell_units_unscaled = paramAt(params, 4, 0.25);
    const double plane_th = paramAt(params, 5, 0.20);
    const int plane_min_inliers = static_cast<int>(paramAt(params, 6, 30.0));
    const int plane_max_planes = static_cast<int>(paramAt(params, 7, 6.0));
    const double obstacle_min_units = paramAt(params, 8, 0.10);
    const double obstacle_max_units = paramAt(params, 9, 0.0);
    const double inflation_units = paramAt(params, 10, 0.0);
    const double ground_free_band_units = paramAt(params, 11, 0.05);
    const double corridor_units = paramAt(params, 12, 0.0);
    const double min_normal_up_dot = paramAt(params, 13, 0.90);
    const int margin_cells = static_cast<int>(paramAt(params, 14, 2.0));
    const bool all_obstacles = flagAt(flags, 0, false);
    const bool allow_unknown = flagAt(flags, 1, true);
    const bool smooth_path = flagAt(flags, 2, true);
    const bool allow_relative_fallback = flagAt(flags, 3, true);
    const bool mark_ground_points_free = flagAt(flags, 4, true);
    const bool mark_trajectory_free = flagAt(flags, 5, true);
    const bool force_trajectory_free = flagAt(flags, 6, true);

    // Reference camera: last trajectory point; when no trajectory is supplied
    // (e.g. synthetic nav scene) fall back to startWorld if present.
    Vec3 cam_pos = trajectory.empty() ? Vec3::Zero() : trajectory.back();
    if (trajectory.empty()) {
      Vec3 tmp;
      if (toVec3(start_d, &tmp)) cam_pos = tmp;
    }

    // Geometry.
    RansacPlaneOptions po;
    po.distance_threshold = plane_th;
    po.max_planes = std::max(1, plane_max_planes);
    po.min_inliers = std::max(3, plane_min_inliers);
    po.max_iterations = 1600;
    po.has_up = has_gravity;
    po.up_world = has_gravity ? gravity_up : Vec3::Zero();
    const RansacPlaneResult pr = ransacPlanes(pts, po);
    RansacLineOptions lo;
    lo.distance_threshold = std::max(0.05, 0.5 * plane_th);
    lo.max_lines = 6;
    lo.min_inliers = 12;
    lo.max_iterations = 3000;
    lo.min_length = std::max(0.25, 2.5 * plane_th);
    lo.min_sample_distance = std::max(0.05, 2.0 * lo.distance_threshold);
    const RansacLineResult lr = ransacLines(pr.residual_points, lo);
    spatial_tools::GeometryMeta gm;
    gm.dataset = "jni_world";
    gm.note = "JNI analysis of caller-supplied world points (VO units).";
    gm.units = "vo_world_units (caller-defined; metric only if anchor.metric)";
    const std::string gj =
        geometryToJson(gm, pts, po, pr, lo, lr, pr.residual_points);

    // Anchor / frame.
    std::vector<Vec3> extent = pts;
    extent.insert(extent.end(), trajectory.begin(), trajectory.end());
    Vec3 start_world, goal_world;
    const bool has_start = toVec3(start_d, &start_world);
    const bool has_goal = toVec3(goal_d, &goal_world);
    if (has_start) extent.push_back(start_world);
    if (has_goal) extent.push_back(goal_world);
    GridAnchorOptions ao;
    ao.has_gravity = has_gravity;
    ao.gravity_up = has_gravity ? gravity_up : Vec3::Zero();
    ao.has_camera_position = true;
    ao.camera_position_unit = cam_pos;
    ao.has_camera_forward = has_camera_forward;
    ao.camera_forward = has_camera_forward ? camera_forward : fallback_forward;
    ao.has_camera_height = camera_height_m > 0.0;
    ao.camera_height_m = std::max(0.0, camera_height_m);
    ao.has_known_cell = known_cell_m > 0.0 && observed_cell_units > 0.0;
    ao.known_cell_m = known_cell_m;
    ao.observed_cell_units = observed_cell_units;
    ao.desired_cell_m = desired_cell_m;
    ao.desired_cell_units_unscaled = desired_cell_units_unscaled;
    ao.margin_cells = std::max(0, margin_cells);
    ao.min_normal_up_dot = min_normal_up_dot;
    ao.allow_relative_fallback = allow_relative_fallback;
    ao.fallback_up = fallback_up;
    ao.fallback_forward = fallback_forward;
    const GridAnchorResult ar = computeGridAnchor(extent, pr.planes, ao);
    const std::string aj = anchorToJson(ar, ao, "jni_world", "",
                                        "JNI anchor; gravity supplied = " + std::string(has_gravity ? "yes" : "no") +
                                            "; metric only if anchor.scale_available.");

    // Occupancy grid.
    OccupancyGridOptions go;
    go.obstacle_height_filter = !all_obstacles;
    go.obstacle_min_height_units = obstacle_min_units;
    go.obstacle_max_height_units = obstacle_max_units;
    go.ground_free_band_units = ground_free_band_units;
    go.mark_ground_points_free = mark_ground_points_free;
    go.mark_trajectory_free = mark_trajectory_free;
    go.trajectory_corridor_units = corridor_units;
    go.force_trajectory_free = force_trajectory_free;
    go.inflation_radius_units = inflation_units;
    OccupancyGridBuildStats gs;
    const OccupancyGrid grid = buildOccupancyGrid(ar, extent, trajectory, go, &gs);
    const std::string gj_grid =
        gridToJson(grid, gs, go, "jni_world", "JNI occupancy grid; heuristic point-cloud grid.");

    // A*: explicit start/goal if supplied; else farthest projected trajectory pair.
    Vec3 path_start = cam_pos;
    Vec3 path_goal = cam_pos;
    if (has_start) path_start = start_world;
    if (has_goal) path_goal = goal_world;
    if ((!has_start || !has_goal) && trajectory.size() >= 2 && ar.frame_usable) {
      const auto proj = [&ar](const Vec3& p) {
        const Vec3 q = p - ar.grid_origin;
        return Vec2(q.dot(ar.u_axis), q.dot(ar.v_axis));
      };
      int bi = 0, bj = 1;
      double best = -1.0;
      for (std::size_t i = 0; i < trajectory.size(); ++i) {
        for (std::size_t j = i + 1; j < trajectory.size(); ++j) {
          const double d2 = (proj(trajectory[i]) - proj(trajectory[j])).squaredNorm();
          if (d2 > best) {
            best = d2;
            bi = static_cast<int>(i);
            bj = static_cast<int>(j);
          }
        }
      }
      if (!has_start) path_start = trajectory[static_cast<std::size_t>(bi)];
      if (!has_goal) path_goal = trajectory[static_cast<std::size_t>(bj)];
    }
    AStarOptions as;
    as.allow_diagonal = true;
    as.allow_unknown = allow_unknown;
    as.unknown_cost_multiplier = 1.5;
    as.allow_corner_cutting = false;
    as.smooth_path = smooth_path;
    const AStarResult path = planAStar(grid, path_start, path_goal, as);
    const std::string pj = pathToJson(path, as, "jni_world",
                                      "JNI A* path; unit metrics only when anchor.metric.");

    return env->NewStringUTF(wrapResult("jni_world", gj, aj, gj_grid, pj).c_str());
  } catch (const std::exception& e) {
    return env->NewStringUTF(errorJson(e.what()).c_str());
  } catch (...) {
    return env->NewStringUTF(errorJson("unknown native exception").c_str());
  }
}

}  // extern "C"
