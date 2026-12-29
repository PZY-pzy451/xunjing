#include "xunjing/spatial/anchor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace xunjing::spatial {

namespace {

bool validUp(const Vec3& v) { return v.allFinite() && v.norm() > 1e-9; }

std::string fmtNum(double v, int digits = 4) {
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(digits);
  os << v;
  return os.str();
}

}  // namespace

GridAnchorResult computeGridAnchor(const std::vector<Vec3>& points,
                                   const std::vector<Plane>& planes,
                                   const GridAnchorOptions& options) {
  GridAnchorResult r;
  r.confidence_note =
      "heuristic: 0.55*normal_alignment + 0.30*min(1,inlier_ratio/0.25) + "
      "0.15*exp(-rms/(0.5*cell_units)); manual ground x0.7, non-gravity x0.6; "
      "not a calibrated probability";
  r.mode = "unavailable";
  r.gravity_source = "none";

  // ---- 1. Determine up vector (caller-supplied gravity or explicit fallback) ----
  Vec3 up = Vec3::Zero();
  bool gravity_aligned = false;
  bool have_up = false;
  if (options.has_gravity) {
    if (validUp(options.gravity_up)) {
      up = options.gravity_up.normalized();
      gravity_aligned = true;
      have_up = true;
      r.gravity_source = "provided_up";
    } else {
      r.notes.push_back("gravity_up was marked present but was zero/non-finite; ignored");
    }
  }
  if (!have_up) {
    if (options.allow_relative_fallback && validUp(options.fallback_up)) {
      up = options.fallback_up.normalized();
      have_up = true;
      r.gravity_source = "fallback_projection";
      r.notes.push_back(
          "projection normal is a fallback, NOT measured gravity; frame is not gravity-aligned");
    }
  }
  if (!have_up) {
    r.reason = "no_valid_up_vector: gravity_up invalid and relative fallback disabled";
    return r;
  }
  r.up_axis = up;
  r.gravity_aligned = gravity_aligned;

  // ---- 2. Reference camera position ----------------------------------------
  const bool have_cam = options.has_camera_position && options.camera_position_unit.allFinite();
  Vec3 cam = have_cam ? options.camera_position_unit : Vec3::Zero();
  r.reference_camera_position_unit = cam;

  // ---- 3. Ground-plane selection -------------------------------------------
  bool ground_ok = false;
  Plane ground;
  int ground_idx = -1;
  bool manual_ground = false;
  double alignment = 0.0;
  double cam_height_units = 0.0;
  const int manual_idx = options.manual_ground_plane;
  const bool manual_valid = manual_idx >= 0 && static_cast<std::size_t>(manual_idx) < planes.size();
  if (manual_idx >= 0 && !manual_valid) {
    r.notes.push_back("manual_ground_plane index out of range; ignored");
  }

  if (manual_valid) {
    ground = planes[static_cast<std::size_t>(manual_idx)];
    const double nn = ground.normal.norm();
    if (nn > 1e-9) {
      ground.normal /= nn;
      if (ground.normal.dot(up) < 0.0) {
        ground.normal = -ground.normal;
        ground.d = -ground.d;
      }
      ground.d = -ground.normal.dot(ground.centroid);
      alignment = std::abs(ground.normal.dot(up));
      ground_ok = true;
      ground_idx = manual_idx;
      manual_ground = true;
      r.notes.push_back("manual_ground_plane forced by caller; plane is not required to be horizontal");
      if (alignment < options.min_normal_up_dot) {
        r.notes.push_back("manual ground normal is poorly aligned with up (|n.up|=" +
                          fmtNum(alignment, 3) + ")");
      }
    } else {
      r.notes.push_back("manual_ground_plane has degenerate normal; ignored");
    }
  } else if (gravity_aligned && have_cam) {
    double best_score = -1.0;
    for (std::size_t i = 0; i < planes.size(); ++i) {
      const Plane& p = planes[i];
      const double nn = p.normal.norm();
      if (!(nn > 1e-9)) continue;
      const Vec3 n = p.normal / nn;
      const double c = n.dot(up);
      const double ac = std::abs(c);
      if (ac < options.min_normal_up_dot) continue;
      Vec3 n_up = c >= 0.0 ? n : -n;
      double d_up = c >= 0.0 ? p.d : -p.d;
      // Re-anchor d to the inlier centroid for numerical consistency.
      d_up = -n_up.dot(p.centroid);
      const double h = n_up.dot(cam) + d_up;
      if (!(h > 1e-9)) continue;  // camera not above this plane -> not ground
      const double score = static_cast<double>(std::max(0, p.inlier_count)) * ac;
      if (score > best_score) {
        best_score = score;
        ground = p;
        ground.normal = n_up;
        ground.d = d_up;
        ground_idx = static_cast<int>(i);
        alignment = ac;
        cam_height_units = h;
        ground_ok = true;
      }
    }
    if (!ground_ok) {
      r.notes.push_back(
          "no plane satisfied |n.up|>=" + fmtNum(options.min_normal_up_dot, 2) +
          " with the camera on its positive (up) side");
    }
  } else if (gravity_aligned && !have_cam) {
    r.notes.push_back(
        "camera_position_unit is required to distinguish ground from ceiling and to measure height; "
        "ground not selected");
  }

  // ---- 4. Reference point on the frame plane, and plane height -------------
  Vec3 ref_on_plane = cam;
  if (ground_ok) {
    alignment = std::abs(ground.normal.dot(up));
    cam_height_units = ground.normal.dot(cam) + ground.d;
    ref_on_plane = cam - cam_height_units * ground.normal;
    r.ground_plane = ground;
    r.ground_plane_index = ground_idx;
    r.ground_available = true;
    r.manual_ground = manual_ground;
    r.normal_alignment = alignment;
    r.ground_inlier_ratio = ground.inlier_ratio;
    r.ground_rms = ground.rms;
  } else {
    // Relative/unscaled projection plane through the reference camera centre.
    ref_on_plane = cam;
  }
  r.camera_height_units = cam_height_units;
  r.ground_anchor_point = ref_on_plane;

  // ---- 5. Orthonormal grid basis: u, v, up (u x v = up) --------------------
  Vec3 heading = options.has_camera_forward ? options.camera_forward : options.fallback_forward;
  Vec3 u = heading - heading.dot(up) * up;
  if (!(u.allFinite()) || u.norm() < 1e-8) {
    const Vec3 alt = options.fallback_forward;
    u = alt - alt.dot(up) * up;
  }
  if (!(u.allFinite()) || u.norm() < 1e-8) {
    const Vec3 ax = std::abs(up(0)) < 0.9 ? Vec3(1.0, 0.0, 0.0) : Vec3(0.0, 1.0, 0.0);
    u = ax - ax.dot(up) * up;
  }
  if (!(u.allFinite()) || u.norm() < 1e-8) {
    r.reason = "could_not_construct_grid_basis";
    return r;
  }
  u.normalize();
  Vec3 v = up.cross(u);
  if (!(v.allFinite()) || v.norm() < 1e-8) {
    r.reason = "could_not_construct_grid_basis";
    return r;
  }
  v.normalize();
  r.u_axis = u;
  r.v_axis = v;
  r.heading_world = u;

  // ---- 6. Metric scale -----------------------------------------------------
  bool scale_ok = false;
  double scale = 0.0;
  bool used_height = false;
  const bool height_usable = r.ground_available && cam_height_units > 1e-9 &&
                             options.has_camera_height && options.camera_height_m > 0.0 &&
                             std::isfinite(options.camera_height_m);
  const bool cell_usable = options.has_known_cell && options.known_cell_m > 0.0 &&
                           options.observed_cell_units > 0.0 &&
                           std::isfinite(options.known_cell_m) &&
                           std::isfinite(options.observed_cell_units);
  if (height_usable) {
    scale = options.camera_height_m / cam_height_units;
    scale_ok = true;
    used_height = true;
    if (cell_usable) {
      r.notes.push_back("both camera height and known cell supplied; camera height takes precedence");
    }
  } else if (cell_usable) {
    scale = options.known_cell_m / options.observed_cell_units;
    scale_ok = true;
  } else if (options.has_camera_height && options.camera_height_m > 0.0 && !r.ground_available) {
    r.notes.push_back("camera_height_m supplied but no ground plane selected; height-based scale unavailable");
  } else if (options.has_camera_height && options.camera_height_m > 0.0 &&
             r.ground_available && !(cam_height_units > 1e-9)) {
    r.notes.push_back("camera is not above the selected ground plane; height-based scale unavailable");
  }
  r.scale_available = scale_ok;
  r.metric = scale_ok;
  r.scale_m_per_unit = scale_ok ? scale : 0.0;

  // ---- 7. Cell size --------------------------------------------------------
  double cell_units = 0.0;
  double cell_m = 0.0;
  if (scale_ok) {
    if (!(options.desired_cell_m > 0.0) || !std::isfinite(options.desired_cell_m)) {
      r.reason = "desired_cell_m must be finite and > 0";
      return r;
    }
    cell_units = options.desired_cell_m / scale;
    cell_m = options.desired_cell_m;
  } else {
    if (!(options.desired_cell_units_unscaled > 0.0) ||
        !std::isfinite(options.desired_cell_units_unscaled)) {
      r.reason = "desired_cell_units_unscaled must be finite and > 0";
      return r;
    }
    cell_units = options.desired_cell_units_unscaled;
    cell_m = 0.0;
  }
  if (!(cell_units > 0.0) || !std::isfinite(cell_units)) {
    r.reason = "computed cell_units is invalid";
    return r;
  }
  r.cell_units = cell_units;
  r.cell_m = cell_m;

  // ---- 8. Grid bounds / origin (covering all supplied points + margin) -----
  const int margin = std::max(0, options.margin_cells);
  double min_u = 0.0, max_u = 0.0, min_v = 0.0, max_v = 0.0;
  bool first = true;
  for (const Vec3& p : points) {
    if (!p.allFinite()) continue;
    const Vec3 q = p - ref_on_plane;
    const double du = q.dot(u);
    const double dv = q.dot(v);
    if (first) {
      min_u = max_u = du;
      min_v = max_v = dv;
      first = false;
    } else {
      min_u = std::min(min_u, du);
      max_u = std::max(max_u, du);
      min_v = std::min(min_v, dv);
      max_v = std::max(max_v, dv);
    }
  }
  if (first) {
    min_u = max_u = min_v = max_v = 0.0;
  }
  const double u_min = std::floor((min_u - margin * cell_units) / cell_units) * cell_units;
  double u_max = std::ceil((max_u + margin * cell_units) / cell_units) * cell_units;
  const double v_min = std::floor((min_v - margin * cell_units) / cell_units) * cell_units;
  double v_max = std::ceil((max_v + margin * cell_units) / cell_units) * cell_units;
  if (!(u_max > u_min)) u_max = u_min + cell_units;
  if (!(v_max > v_min)) v_max = v_min + cell_units;
  const double cols_d = std::round((u_max - u_min) / cell_units);
  const double rows_d = std::round((v_max - v_min) / cell_units);
  if (!(cols_d >= 1.0) || !(rows_d >= 1.0) || cols_d > 4096.0 || rows_d > 4096.0 ||
      cols_d * rows_d > 8.0e6) {
    r.reason = "grid extent too large for a single grid (" + fmtNum(cols_d, 0) + " x " +
               fmtNum(rows_d, 0) + " cells); reduce outlier extent or use a coarser cell";
    return r;
  }
  r.grid_cols = static_cast<int>(cols_d);
  r.grid_rows = static_cast<int>(rows_d);
  r.grid_origin = ref_on_plane + u_min * u + v_min * v;
  r.frame_usable = true;

  // ---- 9. Mode / availability / confidence / reason ------------------------
  if (r.ground_available) {
    if (scale_ok) {
      if (r.manual_ground) {
        r.mode = "manual_ground_metric";
      } else if (gravity_aligned) {
        r.mode = used_height ? "gravity_height" : "gravity_known_cell";
      } else {
        r.mode = "manual_ground_metric";
      }
    } else {
      r.mode = gravity_aligned ? "gravity_ground_no_scale" : "manual_ground_no_scale";
    }
  } else if (scale_ok) {
    r.mode = gravity_aligned ? "gravity_known_cell" : "known_cell_relative_projection";
  } else {
    r.mode = "relative_unscaled_projection";
  }
  r.available = r.ground_available && r.scale_available && r.frame_usable;

  if (r.ground_available) {
    const double align = std::clamp(r.normal_alignment, 0.0, 1.0);
    const double ratio = std::clamp(r.ground_inlier_ratio / 0.25, 0.0, 1.0);
    const double rms_term = std::exp(-r.ground_rms / (0.5 * cell_units + 1e-12));
    double conf = 0.55 * align + 0.30 * ratio + 0.15 * rms_term;
    if (r.manual_ground) conf *= 0.7;
    if (!gravity_aligned) conf *= 0.6;
    r.confidence = std::clamp(conf, 0.0, 1.0);
  } else {
    r.confidence = 0.0;
  }

  if (r.available) {
    std::ostringstream os;
    os << "metric grid anchor established (" << r.mode << "): ground plane #" << r.ground_plane_index
       << " |n.up|=" << fmtNum(r.normal_alignment, 3) << ", H_units=" << fmtNum(cam_height_units, 3)
       << ", scale=" << fmtNum(r.scale_m_per_unit, 4) << " m/unit, cell=" << fmtNum(r.cell_m, 3)
       << " m (" << fmtNum(r.cell_units, 4) << " units), grid " << r.grid_cols << "x" << r.grid_rows;
    r.reason = os.str();
    if (r.manual_ground) r.notes.push_back("ground chosen manually; not an automatic gravity-based selection");
    if (!gravity_aligned) r.notes.push_back("up vector is a projection fallback, not measured gravity");
  } else {
    std::ostringstream os;
    os << "anchor not fully available:";
    if (!gravity_aligned) {
      os << " no gravity/IMU up vector supplied (pure-monocular map has no gravity);";
    }
    if (!r.ground_available) {
      os << " no ground plane selected;";
    }
    if (!r.scale_available) {
      os << " no metric scale anchor (provide camera height H_m above ground, or known grid-cell length L_m);";
    }
    os << " relative non-metric frame is " << (r.frame_usable ? "usable" : "unavailable")
       << " for planning demos only";
    r.reason = os.str();
  }
  return r;
}

}  // namespace xunjing::spatial
