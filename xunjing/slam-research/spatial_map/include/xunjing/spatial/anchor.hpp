#pragma once
//
// Gravity / ground-plane / grid-frame / metric-scale anchoring.
//
// Task-C layer.  IMPORTANT SCOPE / HONESTY:
//   * The real v2.1 mono map.json is pure monocular, IMU-free, relative-scale
//     and has no gravity vector.  This module does NOT invent gravity or a
//     metric scale.  Without a caller-supplied up vector, a detected ground
//     plane, and either a known camera height or a known grid-cell length,
//     it returns available=false with a reason and (optionally) a clearly
//     labelled relative/unscaled projection frame for planning demos.
//   * When up_world is supplied (from an IMU gravity estimate combined with a
//     known camera-IMU orientation, or explicitly entered by the user), the
//     ground plane is selected among detected planes by:
//         - |normal . up| >= min_normal_up_dot,
//         - camera on the positive (up) side of the plane,
//         - highest inlier_count * |normal . up|.
//     The plane normal is oriented so that n_up . up > 0 and the plane equation
//     is n_up . p + d_up = 0; the camera height in VO units is then
//         h_units = n_up . camera_position_unit + d_up.
//   * Metric scale is established only by one of:
//         (a) scale = camera_height_m / h_units   (known camera height H_m), or
//         (b) scale = known_cell_m / observed_cell_units (known grid-cell L_m).
//     This is a simple mono-scale anchor, NOT full VIO / online camera-IMU
//     calibration; accuracy is bounded by plane estimation, up-vector error,
//     camera height input and VO drift.  Confidence is a documented heuristic,
//     not a calibrated probability.
//   * grid_origin is a corner of cell (0,0) on the selected/frame plane;
//     u_axis, v_axis, up_axis are orthonormal with u x v = up.  Cell (i,j)
//     centre in world = grid_origin + ((i+0.5)*cell_units)*u
//                                  + ((j+0.5)*cell_units)*v.
//

#include <string>
#include <vector>

#include "xunjing/spatial/geometry.hpp"
#include "xunjing/spatial/types.hpp"

namespace xunjing::spatial {

struct GridAnchorOptions {
  // --- gravity / up --------------------------------------------------------
  bool has_gravity = false;             // true only if up comes from IMU/user, not invented
  Vec3 gravity_up = Vec3(0.0, 0.0, 1.0); // world-frame "up" direction (need not be unit)

  // --- reference camera pose (VO world units) ------------------------------
  bool has_camera_position = false;
  Vec3 camera_position_unit = Vec3::Zero();  // e.g. trajectory twc of reference frame
  bool has_camera_forward = false;
  Vec3 camera_forward = Vec3(0.0, 0.0, 1.0); // optical axis in world; heading for u_axis

  // --- metric anchors (optional; at least one required for metric scale) ---
  bool has_camera_height = false;
  double camera_height_m = 0.0;        // H_m: camera centre height above ground [m]
  bool has_known_cell = false;
  double known_cell_m = 0.0;           // L_m: real world length of one grid cell [m]
  double observed_cell_units = 0.0;    // same grid cell measured in VO units

  // --- grid ----------------------------------------------------------------
  double desired_cell_m = 0.25;             // cell size when metric scale is known [m]
  double desired_cell_units_unscaled = 0.5; // cell size when only relative units are known
  int margin_cells = 2;                     // grid bounds margin around supplied points

  // --- ground selection ----------------------------------------------------
  double min_normal_up_dot = 0.90;  // |n.up| threshold for a horizontal ground candidate
  int manual_ground_plane = -1;     // >=0: force planes[index] as ground candidate

  // --- relative fallback (clearly non-metric, non-gravity) ------------------
  bool allow_relative_fallback = true;
  Vec3 fallback_up = Vec3(0.0, 0.0, 1.0);      // projection normal used only in fallback
  Vec3 fallback_forward = Vec3(1.0, 0.0, 0.0); // heading for u-axis if no camera_forward
};

struct GridAnchorResult {
  // available == ground_available && scale_available && frame_usable.
  bool available = false;
  bool ground_available = false;  // a ground plane was selected (gravity or manual)
  bool scale_available = false;   // metric scale was anchored by H_m or known cell
  bool metric = false;            // scale available -> lengths in metres
  bool gravity_aligned = false;   // up came from caller as gravity (not fallback)
  bool frame_usable = false;      // a grid frame + origin + extents can be built

  // "gravity_height" | "gravity_known_cell" | "known_cell_relative_projection" |
  // "gravity_ground_no_scale" | "relative_unscaled_projection" | "unavailable"
  std::string mode;
  std::string gravity_source;  // "provided_up" | "fallback_projection" | "none"
  std::string reason;          // human-readable success/limitation reason
  std::vector<std::string> notes;

  Vec3 up_axis = Vec3(0.0, 0.0, 1.0);  // +up used by the frame (unit)
  int ground_plane_index = -1;
  Plane ground_plane;              // oriented: normal . p + d = 0, normal . up > 0
  bool manual_ground = false;

  Vec3 reference_camera_position_unit = Vec3::Zero();
  Vec3 ground_anchor_point = Vec3::Zero();  // projection of reference camera onto frame plane
  Vec3 grid_origin = Vec3::Zero();          // corner of cell (0,0) on the frame plane
  Vec3 u_axis = Vec3(1.0, 0.0, 0.0);        // unit, in-plane grid column direction
  Vec3 v_axis = Vec3(0.0, 1.0, 0.0);        // unit, in-plane grid row direction; u x v = up
  Vec3 heading_world = Vec3::Zero();        // projected forward used to choose u_axis

  double camera_height_units = 0.0;  // signed height of reference camera above ground (VO units)
  double scale_m_per_unit = 0.0;     // 0 when scale_available == false
  double cell_m = 0.0;               // 0 when metric == false
  double cell_units = 0.0;           // grid cell edge in VO world units
  int grid_cols = 0;
  int grid_rows = 0;

  double normal_alignment = 0.0;     // |ground.normal . up|
  double ground_inlier_ratio = 0.0;  // ground_plane.inlier_ratio
  double ground_rms = 0.0;           // ground_plane.rms (VO units)
  double confidence = 0.0;           // heuristic 0..1 (not a calibrated probability)
  std::string confidence_note;
};

// Builds a grid frame from optional gravity, detected planes, reference camera
// pose and optional known height / known cell.  `points` are used only for
// grid extents (so include map points, trajectory samples and any start/goal
// points you need the grid to cover).  Never throws for ordinary invalid
// numeric inputs; reports failure through available/reason instead.
GridAnchorResult computeGridAnchor(const std::vector<Vec3>& points,
                                   const std::vector<Plane>& planes,
                                   const GridAnchorOptions& options);

}  // namespace xunjing::spatial
