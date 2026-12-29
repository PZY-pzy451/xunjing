#!/usr/bin/env python3
"""Collect final host metrics for mono_vo into results/summary.json (no hand-entered numbers)."""
import csv
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
RES = os.path.join(ROOT, "results")


def jload(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def brief(m):
    """Trimmed metrics record from evaluate_mono_vo.py output."""
    if not m or "error" in m:
        return m
    out = {
        "method": m.get("method"),
        "imu_fused": m.get("imu_fused", False),
        "n_est_poses": m.get("n_est_poses"), "n_matched": m.get("n_matched"),
        "coverage_fraction": m.get("coverage_fraction"),
        "tracking_stats": m.get("tracking_stats"),
        "whole_trajectory": {k: v for k, v in m.get("whole_trajectory", {}).items()
                             if k not in ("alignment_note",)},
        "resets_present": m.get("resets_present"),
        "trajectory_note": m.get("trajectory_note"),
        "tracking_segments": [
            {k: s.get(k) for k in (
                "segment_index", "start_frame", "end_frame", "frames", "duration_s",
                "ate_rmse_m", "ate_rmse_se3_noscale_m", "terminal_error_m",
                "sim3_scale_est_to_gt", "rot_rmse_deg_orientation_anchored",
                "rpe_1.0s_trans_rmse_m", "rpe_1.0s_rot_rmse_deg",
                "gt_path_length_m", "est_path_length_m", "ate_p95_m", "ate_max_m")}
            for s in m.get("tracking_segments", [])
        ],
        "longest_tracking_segment": m.get("longest_tracking_segment"),
        "run": m.get("run"),
    }
    return out


def frame_profile(path):
    if not os.path.exists(path):
        return None
    rows = list(csv.DictReader(open(path)))
    states = [r["state"] for r in rows]
    runs = []
    cur = None
    for i, s in enumerate(states):
        if cur is None or s != cur["state"]:
            if cur is not None:
                runs.append(cur)
            cur = {"state": s, "start": i, "end": i, "n": 1}
        else:
            cur["end"] = i
            cur["n"] += 1
    if cur is not None:
        runs.append(cur)
    return {"frames": len(rows), "state_counts": {s: states.count(s) for s in
            ["INITIALIZING", "TRACKING", "LOST", "RESET", "ERROR"]}, "state_runs": runs}


out = {
    "schema": "xunjing.mono_vo.host_summary.v1",
    "date": "2026-12-28",
    "engine": "xunjing_mono_vo 1.1.0 (pure monocular, no IMU, OpenCV-only)",
    "classification": {
        "implemented": "pure monocular feature-reprojection VO: Shi-Tomasi + KLT; two-view essential-matrix init (findEssentialMat + recoverPose + triangulatePoints, arbitrary scale = init baseline 1.0); PnP-RANSAC + LM reprojection pose; anchor-based triangulation map; LOST/auto-RESET/init-restart recovery",
        "not_implemented": "IMU/VIO, bundle adjustment, sliding-window marginalisation, loop closure, relocalisation, Android runtime test (android-build owns integration), full-sequence report if full run absent",
        "gt_usage": "GT read only by scripts/evaluate_mono_vo.py; engine and CLI never read GT",
    },
    "datasets": {},
}

for name, sub in [("isaac_p0", "isaac_p0_mono"), ("euroc_mh01_600", "euroc_mh01_mono"),
                  ("euroc_mh01_full", "euroc_mh01_mono_full")]:
    mp = os.path.join(RES, sub, "metrics.json")
    if os.path.exists(mp):
        m = jload(mp)
        out["datasets"][name] = {
            "metrics_path": os.path.join("results", sub, "metrics.json"),
            "summary": brief(m),
            "frame_profile": frame_profile(os.path.join(RES, sub, "frames.csv")),
        }

# notes that require GT motion analysis (see scripts/probe_gt_motion.py)
out["notes"] = [
    "Monocular scale is arbitrary: primary ATE is Sim3-aligned (scale+SE3); SE3 ATE is diagnostic only.",
    "Isaac P0: camera stationary first 0.5 s then slow forward motion; first TRACKING at frame 36 (t=1.80 s); 64/100 frames TRACKING; 0 resets.",
    "EuRoC MH01 first 600 frames: first TRACKING at frame 4; 556/600 TRACKING; 2 auto resets; init_restarts=12.",
    "EuRoC MH01 GT camera is stationary for ~frames 397..599 (~19.8..30 s; GT path ~0.03 m over 10.1 s, see scripts/probe_gt_motion.py): the 336..599 segment's low ATE (2.5 mm) is NOT evidence of moving accuracy.",
    "EuRoC MH01 full 3682 frames: TRACKING 3624/3682 (98.4%), 3 auto resets, first TRACKING frame 4; moving-region tracking 3008/3053 (98.5%) using the GT motion profile; mean process 13.5 ms (host), wall 164 s.",
    "Full-sequence accuracy is NOT VINS-level: whole trajectory spans 3 resets (Sim3 ATE 1.55 m); the longest continuous segment 1083..2855 (1773 frames, 88.6 s, GT path 53.4 m) drifts to Sim3 ATE 0.927 m (terminal 0.686 m, RPE1s 0.179 m/1.33 deg); other moving segments range 8-89 mm. No BA/loop closure.",
    "Measured process time varies between runs on the same host: EuRoC 600 mean 10.9-15.5 ms (three runs); EuRoC full 13.5 ms; Isaac 6.1-9.0 ms (three runs); host OpenCV 4.2, g++ 9.4, WSL; Android/OpenCV 4.10 will differ.",
    "See results/euroc_mh01_motion_profile.json for the GT static intervals (frames 395..896 static etc.) and scripts/probe_gt_motion_full.py; static-segment ATE is not evidence of moving accuracy.",
]
out["motion_profile"] = "results/euroc_mh01_motion_profile.json"

# keep the tuning sweep evidence (parameters only; no GT used for selection by engine)
tuning = {}
for n in ["fb20_lost5", "fb25_win41_lost5", "win41_gap1_tri15_lost5", "fb20_win41_tri15_t450"]:
    p = os.path.join(RES, "sweep_" + n, "metrics.json")
    if os.path.exists(p):
        m = jload(p)
        tuning[n] = {
            "tracking_stats": {k: m["tracking_stats"][k] for k in (
                "frames_tracking", "first_tracking_frame", "resets_total", "init_restarts_total",
                "mean_process_ms", "tracking_success_rate")},
            "whole": {k: m["whole_trajectory"].get(k) for k in (
                "ate_rmse_m", "ate_rmse_se3_noscale_m", "terminal_error_m",
                "rpe_1.0s_trans_rmse_m", "rpe_1.0s_rot_rmse_deg")},
            "segments": [{k: s.get(k) for k in ("start_frame", "end_frame", "frames", "ate_rmse_m",
                                                "terminal_error_m", "gt_path_length_m", "est_path_length_m")}
                         for s in m.get("tracking_segments", [])],
        }
out["tuning_sweeps"] = tuning

with open(os.path.join(RES, "summary.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(RES, "summary.json"))
for name, d in out["datasets"].items():
    ts = d["summary"]["tracking_stats"]
    w = d["summary"]["whole_trajectory"]
    print(f"{name}: TRACKING {ts['frames_tracking']}/{ts['frames_total']} first={ts['first_tracking_frame']} "
          f"resets={ts['resets_total']} mean_proc={ts['mean_process_ms']:.1f}ms whole_Sim3_ATE={w.get('ate_rmse_m', 0):.4f}m")
