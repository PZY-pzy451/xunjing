#!/usr/bin/env python3
"""task-36: aggregate mono_vo 2.0 (local BA + ORB reloc) evidence into
results_slam/summary_slam.json.  Reads only real run artifacts."""
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
S = os.path.join(ROOT, "results_slam")
R = os.path.join(ROOT, "results")


def jl(p):
    if not os.path.exists(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.exists(p) else None


def brief_metrics(p):
    m = jl(p)
    if not m:
        return None
    ts = m.get("tracking_stats", {})
    w = m.get("whole_trajectory", {})
    return {
        "frames": ts.get("frames_total"), "tracking": ts.get("frames_tracking"),
        "tracking_rate": ts.get("tracking_success_rate"), "lost": ts.get("frames_lost"),
        "resets": ts.get("resets_total"), "init_restarts": ts.get("init_restarts_total"),
        "init_frames": ts.get("frames_initializing"), "first_tracking_frame": ts.get("first_tracking_frame"),
        "mean_process_ms": ts.get("mean_process_ms"), "mean_pnp_ms": ts.get("mean_pnp_ms"),
        "ate_rmse_m": w.get("ate_rmse_m"), "terminal_error_m": w.get("terminal_error_m"),
        "rot_rmse_deg_orientation_anchored": w.get("rot_rmse_deg_orientation_anchored"),
        "rpe_1.0s_trans_rmse_m": w.get("rpe_1.0s_trans_rmse_m"),
        "rpe_1.0s_rot_rmse_deg": w.get("rpe_1.0s_rot_rmse_deg"),
        "sim3_scale": w.get("sim3_scale_est_to_gt"),
        "segments": [{"start": s.get("start_frame"), "end": s.get("end_frame"),
                      "frames": s.get("frames"), "ate": s.get("ate_rmse_m"),
                      "terminal": s.get("terminal_error_m"),
                      "rotOA": s.get("rot_rmse_deg_orientation_anchored"),
                      "rpe1s": s.get("rpe_1.0s_trans_rmse_m"),
                      "gt_path": s.get("gt_path_length_m")}
                     for s in m.get("tracking_segments", [])],
    }


def brief_run(p):
    j = jl(p)
    if not j:
        return None
    return {"slam_v2": j.get("slam_v2"), "forced_skip": j.get("forced_skip"),
            "mean_process_ms": j.get("mean_process_ms"), "pose_frames": j.get("pose_frames")}


out = {"task": "task-36 mono_vo 2.0 local BA + ORB relocalization", "date": "2026-12-28"}
out["invariance"] = {
    "euroc_600_noba_final_sha256": sha(os.path.join(S, "euroc_600_noba_final", "trajectory_tum.txt")),
    "old_task15_euroc_600_sha256": sha(os.path.join(R, "euroc_mh01_mono", "trajectory_tum.txt")),
    "isaac_100_noba_final_sha256": sha(os.path.join(S, "isaac_100_noba", "trajectory_tum.txt")),
    "old_task15_isaac_sha256": sha(os.path.join(R, "isaac_p0_mono", "trajectory_tum.txt")),
}
out["invariance"]["euroc_600_identical"] = out["invariance"]["euroc_600_noba_final_sha256"] == out["invariance"]["old_task15_euroc_600_sha256"]
out["invariance"]["isaac_identical"] = out["invariance"]["isaac_100_noba_final_sha256"] == out["invariance"]["old_task15_isaac_sha256"]

out["euroc_600"] = {}
for n in ["euroc_600_noba_final", "euroc_600_ba", "euroc_600_ba_w16_e4",
          "euroc_600_norel_skip150_10", "euroc_600_reloc_skip150_10"]:
    out["euroc_600"][n] = {"metrics": brief_metrics(os.path.join(S, n, "metrics.json")),
                           "run": brief_run(os.path.join(S, n, "mono_vo_run.json"))}
out["euroc_600_common_windows_ba"] = jl(os.path.join(S, "common_windows_euroc600_ba.json"))
out["euroc_600_common_windows_ba_w16_e4"] = jl(os.path.join(S, "common_windows_euroc600_ba_w16_e4.json"))

out["euroc_full"] = {
    "baseline_v12": {"metrics": brief_metrics(os.path.join(R, "euroc_mh01_mono_full", "metrics.json"))},
    "ba": {"metrics": brief_metrics(os.path.join(S, "euroc_full_ba", "metrics.json")),
           "run": brief_run(os.path.join(S, "euroc_full_ba", "mono_vo_run.json"))},
    "ba_w16_e4": {"metrics": brief_metrics(os.path.join(S, "euroc_full_ba_w16_e4", "metrics.json")),
                  "run": brief_run(os.path.join(S, "euroc_full_ba_w16_e4", "mono_vo_run.json"))},
}
out["euroc_full_common_windows_ba"] = jl(os.path.join(S, "common_windows_euroc_full_ba.json"))
out["euroc_full_common_windows_ba_w16_e4"] = jl(os.path.join(S, "common_windows_euroc_full_ba_w16_e4.json"))

out["isaac_100"] = {}
for n in ["isaac_100_noba", "isaac_100_ba", "isaac_100_slamv2"]:
    out["isaac_100"][n] = {"metrics": brief_metrics(os.path.join(S, n, "metrics.json")),
                           "run": brief_run(os.path.join(S, n, "mono_vo_run.json"))}

out["not_done"] = {
    "loop_closure_pose_graph": "not implemented / not tested (honest; see REPORT_SLAM_LEVEL.md)",
    "map_persistence": "not implemented; segment_id + resetAnchors from task-30 only",
    "android_ondevice": "Android v6.0.0/code15 AVD (API35 x86_64) 120-frame EuRoC replay A/B by android-build 2026-12-29: no GT; reloc attempts 0; physical device/long sequence untested; see REPORT_SLAM_LEVEL.md §10",
}

# Reported by android-build (not a host result); verified against
# xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/ (2026-12-29).
out["android_ondevice_reported"] = {
    "source": "android-build message + android/artifacts/v6.0.0-warehouse-semantic-nearfield/ (README §4, device-run/v60-session-slamv2.log, verification 69/69 PASS)",
    "device": "API35 x86_64 AVD 2048MB 1080x2340; NOT physical device/arm64",
    "sequence": "EuRoC replay 120 frames; no Android GT/ATE/RPE",
    "default_off_baseline": {"poses": 113, "tracking": 113, "keyframes": 37, "map_points": 780,
                             "elapsed_ms": 2333, "fps": 51.42, "ondevice_V": 24681, "ondevice_T": 41935,
                             "ondevice_ms": 6136, "note": "equals v5.0/v5.1 baseline geometry"},
    "ba_light": {"config": "w16/e4/i3", "ba_runs": 25, "ba_total_ms": 158.7, "ba_mean_ms_per_run": 6.35,
                 "poses": 113, "tracking": 113, "map_points": 752, "elapsed_ms": 2701, "fps": 44.42,
                 "ondevice_V": 23941, "ondevice_T": 41448, "ondevice_ms": 7444, "note": "BA actually ran; geometry changed; no GT -> accuracy unknown"},
    "reloc": {"config": "ORB600/try5/db20/every8", "keyframes_stored": 16, "reloc_attempts": 0,
              "reloc_successes": 0, "poses": 113, "tracking": 113, "map_points": 780,
              "elapsed_ms": 3011, "fps": 39.85, "ondevice_V": 24681, "ondevice_T": 41935,
              "ondevice_ms": 7725, "note": "attempt/success path NOT triggered on Android (no LOST); keyframe DB+stats only; enabled overhead +29% elapsed even with 0 attempts"},
    "verification": "PASS 69/69 (build/regression/integration/AVD run); does not prove accuracy or relocalization success",
}

with open(os.path.join(S, "summary_slam.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(S, "summary_slam.json"))
for stage in ["euroc_600", "isaac_100"]:
    for k, v in out.get(stage, {}).items():
        m = v["metrics"]
        if m:
            print(f"{stage}/{k}: track={m['tracking']}/{m['frames']} resets={m['resets']} ATE={m['ate_rmse_m']:.4f} "
                  f"RPE1s={m['rpe_1.0s_trans_rmse_m']:.4f}/{m['rpe_1.0s_rot_rmse_deg']:.2f} meanproc={m['mean_process_ms']:.2f} "
                  f"run={json.dumps(v['run']['slam_v2']) if v.get('run') and v['run'].get('slam_v2') else None}")
for k, v in out["euroc_full"].items():
    m = v["metrics"]
    print(f"full/{k}: track={m['tracking']}/{m['frames']} resets={m['resets']} ATE={m['ate_rmse_m']:.4f} "
          f"RPE1s={m['rpe_1.0s_trans_rmse_m']:.4f} meanproc={m['mean_process_ms']:.2f}")
