#!/usr/bin/env python3
"""Collect real metrics from the task-11 runs into vio_eval/results/summary.json.

Reads only actual artifacts produced by the runs (no hand-entered numbers).
Also reads (read-only) the VINS-Fusion EuRoC baseline from euroc_eval and the
point-to-plane Isaac results from stereo-inertial-iekf for context.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
VIO = os.path.abspath(os.path.join(HERE, "..", ".."))
RES = os.path.join(VIO, "results")
SR = os.path.abspath(os.path.join(VIO, ".."))


def jload(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def pick(m):
    keys = [
        "ate_rmse_m", "ate_mean_m", "ate_median_m", "ate_p95_m", "ate_max_m",
        "terminal_error_m", "ate_rmse_orientation_anchored_m",
        "rot_rmse_deg_orientation_anchored", "rot_max_deg_orientation_anchored",
        "rot_rmse_deg", "rpe_0p5s_trans_rmse_m", "rpe_0p5s_rot_rmse_deg",
        "rpe_1p0s_trans_rmse_m", "rpe_1p0s_rot_rmse_deg",
        "ate_rmse_sim3_m", "sim3_scale_diagnostic",
        "late_quarter_ate_rmse_m", "path_collinearity_diagnostic",
        "n_est_poses", "n_matched", "coverage_fraction", "est_duration_s",
        "gt_path_length_m", "est_path_length_m", "diverged_flag",
    ]
    out = {}
    for k in keys:
        if k in m:
            out[k] = m[k]
    if "rpe_0.5s" in m:
        out["rpe_0.5s"] = m["rpe_0.5s"]
    if "rpe_1.0s" in m:
        out["rpe_1.0s"] = m["rpe_1.0s"]
    return out


def vrun(p):
    r = jload(p)
    keys = ["frames", "max_frames", "target_features", "fb_thresh_px", "pnp_reproj_px",
            "keep_reproj_px", "min_inliers", "max_new_per_frame", "resets", "wall_seconds"]
    return {k: r.get(k) for k in keys if k in r}


def frame_stats(path):
    """Aggregate frames.csv: pose_ok, fails, mean/max inliers, map growth."""
    import csv
    rows = list(csv.DictReader(open(path)))
    ok = [r for r in rows if r["ok"] == "1"]
    inl = [int(r["inliers"]) for r in ok if int(r["frame"]) > 0]
    return {
        "frames": len(rows), "pose_ok": sum(1 for r in rows if r["ok"] == "1"),
        "pose_fail": sum(1 for r in rows if r["ok"] == "0"),
        "resets": sum(1 for r in rows if r["reset"] == "1"),
        "inliers_min": min(inl) if inl else 0, "inliers_max": max(inl) if inl else 0,
        "map_final": int(rows[-1]["map_size"]) if rows else 0,
    }


out = {
    "schema": "xunjing.self_developed_stereo_vo.summary.v1",
    "date": "2026-12-28",
    "classification": {
        "implemented": [
            "stereo feature-reprojection VO: Shi-Tomasi + KLT tracking + StereoSGBM-disparity-initialised stereo landmarks + PnP-RANSAC/LM reprojection pose",
            "loosely-coupled VIO (Isaac only): 15-dim IMU error-state EKF prediction + VO 6-DoF absolute body-pose measurement",
        ],
        "not_implemented": [
            "tightly-coupled feature-reprojection VIO (landmarks not in state; no joint BA/sliding window)",
            "local bundle adjustment, loop closure, relocalisation",
            "IMU fusion on EuRoC (VO only there)",
            "any VINS-Fusion/ORB-SLAM3 code reuse",
        ],
    },
    "isaac_p0": {
        "note": "100 frames, 640x480, 4.95 s; VO uses no IMU; loose VIO fuses Isaac PhysX IMU; pure IMU open-loop is context on this ideal-IMU dataset.",
        "vo": {
            "metrics": pick(jload(os.path.join(RES, "isaac_p0_vo", "metrics.json"))),
            "run": vrun(os.path.join(RES, "isaac_p0_vo", "vo_run.json")),
            "frames": frame_stats(os.path.join(RES, "isaac_p0_vo", "frames.csv")),
        },
        "vio_loose": {
            "metrics": pick(jload(os.path.join(RES, "isaac_p0_vio_loose", "metrics_vio.json"))),
            "run": jload(os.path.join(RES, "isaac_p0_vio_loose", "vio_loose_run.json")),
        },
        "vo_same_times": pick(jload(os.path.join(RES, "isaac_p0_vio_loose", "metrics_vo.json"))),
        "imu_openloop": pick(jload(os.path.join(RES, "isaac_p0_vio_loose", "metrics_imu_openloop.json"))),
    },
    "euroc_mh01": {
        "note": "VO only (no IMU). Subsets of MH_01_easy; NOT the full 182 s sequence. First camera frames precede GT start (~1.07 s) so they are unmatched.",
        "first200_frames_10s": {
            "metrics": pick(jload(os.path.join(RES, "euroc_mh01_vo", "metrics.json"))),
            "run": vrun(os.path.join(RES, "euroc_mh01_vo", "vo_run.json")),
            "frames": frame_stats(os.path.join(RES, "euroc_mh01_vo", "frames.csv")),
        },
        "first600_frames_30s": {
            "metrics": pick(jload(os.path.join(RES, "euroc_mh01_vo_600", "metrics.json"))),
            "run": vrun(os.path.join(RES, "euroc_mh01_vo_600", "vo_run.json")),
            "frames": frame_stats(os.path.join(RES, "euroc_mh01_vo_600", "frames.csv")),
        },
    },
    "reference_context_read_only": {},
}

# --- reference context (read-only; not produced by task-11) ---
try:
    ev = jload(os.path.join(SR, "euroc_eval", "results", "vins_fusion", "eval.json"))
    out["reference_context_read_only"]["vins_fusion_euroc_mh01_full"] = {
        "method": ev.get("method"), "n_est_poses": ev.get("n_est_poses"),
        "n_matched": ev.get("n_matched"), "coverage_fraction": ev.get("coverage_fraction_of_gt_duration"),
        "ate_rmse_m": ev.get("ate_rmse_m"), "rot_rmse_deg": ev.get("rot_rmse_deg"),
        "rpe_1.0s_trans_rmse_m": ev.get("rpe", {}).get("1.0s", {}).get("trans_rmse_m"),
        "rpe_1.0s_rot_rmse_deg": ev.get("rpe", {}).get("1.0s", {}).get("rot_rmse_deg"),
        "note": "full 182 s sequence; not directly comparable with our 10 s / 30 s VO subsets",
    }
except Exception as e:
    out["reference_context_read_only"]["vins_fusion_euroc_mh01_full"] = {"error": str(e)}

try:
    ip = jload(os.path.join(SR, "stereo-inertial-iekf", "build", "isaac_real_metrics.json"))
    v0 = ip["variants"][0]
    out["reference_context_read_only"]["point_to_plane_isaac_primary_frozen"] = {
        "open_rmse_pos_m": v0["open_rmse_pos_m"], "closed_rmse_pos_m": v0["closed_rmse_pos_m"],
        "closed_terminal_pos_err_m": v0["closed_terminal_pos_err_m"],
        "closed_rmse_rot_deg": v0["closed_rmse_rot_deg"],
        "note": "task-5 frozen point-to-plane IESKF baseline; GT-first-frame map; ideal P0 IMU open loop 0.0016 m",
    }
except Exception as e:
    pass
try:
    rs = jload(os.path.join(SR, "stereo-inertial-iekf", "build", "robust_summary.json"))
    out["reference_context_read_only"]["point_to_plane_isaac_primary_robust_task9"] = \
        rs["robust_bundle"]["isaac_real_primary"]
except Exception as e:
    pass

os.makedirs(RES, exist_ok=True)
with open(os.path.join(RES, "summary.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(RES, "summary.json"))
print("Isaac VO ATE:", out["isaac_p0"]["vo"]["metrics"]["ate_rmse_m"],
      "| VIO loose ATE:", out["isaac_p0"]["vio_loose"]["metrics"]["ate_rmse_m"],
      "| IMU open-loop ATE:", out["isaac_p0"]["imu_openloop"]["ate_rmse_m"])
print("EuRoC 200f ATE:", out["euroc_mh01"]["first200_frames_10s"]["metrics"]["ate_rmse_m"],
      "| 600f ATE:", out["euroc_mh01"]["first600_frames_30s"]["metrics"]["ate_rmse_m"])
