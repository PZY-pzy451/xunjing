#!/usr/bin/env python3
"""task-43: aggregate mono_vo 2.1 map-persistence / cross-session reloc / loop-probe
evidence into results_loop/summary_persist_loop.json (only real artifacts)."""
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
L = os.path.join(ROOT, "results_loop")
R = os.path.join(ROOT, "results")


def jl(p):
    if not os.path.exists(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.exists(p) else None


def brief(d):
    m = jl(os.path.join(d, "metrics.json"))
    j = jl(os.path.join(d, "mono_vo_run.json"))
    if not m:
        return None
    ts = m.get("tracking_stats", {})
    w = m.get("whole_trajectory", {})
    out = {
        "tracking": ts.get("frames_tracking"), "frames": ts.get("frames_total"),
        "tracking_rate": ts.get("tracking_success_rate"), "resets": ts.get("resets_total"),
        "lost": ts.get("frames_lost"), "init_frames": ts.get("frames_initializing"),
        "init_restarts": ts.get("init_restarts_total"), "first_tracking_frame": ts.get("first_tracking_frame"),
        "mean_process_ms": ts.get("mean_process_ms"),
        "ate_rmse_m": w.get("ate_rmse_m"), "terminal_m": w.get("terminal_error_m"),
        "rot_oa_deg": w.get("rot_rmse_deg_orientation_anchored"),
        "rpe_1.0s_trans_m": w.get("rpe_1.0s_trans_rmse_m"),
        "rpe_1.0s_rot_deg": w.get("rpe_1.0s_rot_rmse_deg"),
        "sim3_scale": w.get("sim3_scale_est_to_gt"),
        "gt_path_m": w.get("gt_path_length_m"),
        "segments": [{"start": s.get("start_frame"), "end": s.get("end_frame"),
                      "frames": s.get("frames"), "ate": s.get("ate_rmse_m")}
                     for s in m.get("tracking_segments", [])],
    }
    if j:
        out["map_persistence"] = j.get("map_persistence")
        out["slam_v2"] = j.get("slam_v2")
    return out


out = {"task": "task-43 mono_vo 2.1 map persistence + cross-session relocalization + loop probe", "date": "2026-12-29"}
out["invariance"] = {
    "euroc_600_noba_2_1_sha256": sha(os.path.join(L, "euroc_600_noba_final", "trajectory_tum.txt")),
    "old_task15_euroc_600_sha256": sha(os.path.join(R, "euroc_mh01_mono", "trajectory_tum.txt")),
}
out["invariance"]["identical"] = out["invariance"]["euroc_600_noba_2_1_sha256"] == out["invariance"]["old_task15_euroc_600_sha256"]

out["maps"] = {}
for n in ["map_euroc600_clean.bin", "map_euroc600.bin"]:
    p = os.path.join(L, n)
    if os.path.exists(p):
        out["maps"][n] = {"bytes": os.path.getsize(p), "sha256": sha(p)}

runs = ["euroc_600_sessionA2_savemap", "euroc_600_sessionA_savemap", "euroc_600_sessionB_loadmap",
        "euroc_600_slice336_fresh", "euroc_600_slice336_skip_noprior", "euroc_600_slice336_skip_prior"]
out["runs"] = {}
for n in runs:
    b = brief(os.path.join(L, n))
    if b:
        out["runs"][n] = b

out["session_reloc_analysis"] = jl(os.path.join(L, "session_reloc_analysis.json"))
lp = jl(os.path.join(L, "loop_probe_euroc600.json"))
if lp:
    out["loop_probe"] = {k: v for k, v in lp.items() if k not in ("all_candidates", "top_candidates", "false_candidates_detail")}
    out["loop_probe"]["false_candidates_detail"] = lp.get("false_candidates_detail")
    out["loop_probe"]["top5"] = lp.get("top_candidates", [])[:5]

out["not_done"] = {
    "loop_closure_pose_graph": "NOT implemented / NOT integrated; only an offline ORB similarity + F-RANSAC detection probe (script loop_probe.py) on EuRoC 600; no PnP/Sim3/pose-graph; no ATE/RPE improvement claimed",
    "map_persistence": "landmarks + ORB keyframe DB + segment/next-id; tested EuRoC 600 map save -> new process load -> relocalize -> continue tracking",
    "cross_reset_within_session": "outgoing map retained as prior on auto-reset; INITIALIZING/LOST tries it; old world restored in aggressive-reloc Session A (2 recoveries) but resets count not reduced and reloc chaining hurt tracking; loaded-prior slice skip did avoid reset (1->0).",
    "android_ondevice": "Android v7.0.0/code16 AVD 120-frame test by android-build 2026-12-29: cold-start prior relocalization at frame 0 success, 120/120 tracking, 0 resets/init, map saved 1.31MB/20KFs/780pts; no GT; see REPORT_PERSIST_LOOP.md §11",
    "loop_pose_graph": "not done",
}

# Reported by android-build (not a host result); verified against
# xunjing/android/artifacts/v7.0.0-persist-detect/ (2026-12-29).
out["android_ondevice_reported"] = {
    "source": "android-build message + android/artifacts/v7.0.0-persist-detect/ (README §2, device-run/v70-session-baseline-build.log, v70-session-reload-det.log, verification 59/59 PASS, slam_map_saved.bin sha256 22d1f6dc...6cea)",
    "device": "API35 x86_64 AVD 2048MB 1080x2340; NOT physical device/arm64",
    "sequence": "EuRoC 120-frame replay, same camera/segment/seen location; no Android GT/ATE/RPE",
    "baseline": {"poses": 113, "tracking": 113, "first_track": 7, "resets": 0, "init": 0, "map_points": 780,
                 "elapsed_ms": 4534, "fps": 26.46, "ondevice_V": 24681, "ondevice_T": 41935, "ondevice_ms": 14891},
    "build_save": {"flags": 8, "reloc_min_matches": 1000, "reloc_min_inliers": 1000, "orb": 1000, "try": 10,
                   "db": 150, "every": 6, "kf_stored": 20, "reloc_attempts": 0, "map_points": 780,
                   "save_bytes": 1311392, "save_ms": 5, "map_sha256": "22d1f6dc56258c6569d7dd9df91ea331fb67c538878aa04ea9fcf25870a76cea",
                   "elapsed_ms": 4100, "ondevice_V": 24681, "ondevice_T": 41935, "ondevice_ms": 13959},
    "cold_start_prior_reload": {"flags": 4, "prior_min_matches": 30, "prior_min_inliers": 25, "try": 20, "db": 150,
                                "prior_attempts": 1, "prior_successes": 1, "prior_matches": 76, "prior_inliers": 69,
                                "prior_kfs": 20, "prior_ms": 672.2, "map_recoveries": 1,
                                "map_loaded": True, "loaded_landmarks": 780, "loaded_keyframes": 20,
                                "poses": 120, "tracking": 120, "first_track": 0, "resets": 0, "init_attempts": 0,
                                "map_points_final": 1565, "kf_stored": 39, "current_reloc_attempts": 0,
                                "elapsed_ms": 5152, "fps": 23.29, "ondevice_V": 29076, "ondevice_T": 50778,
                                "ondevice_ms": 15549,
                                "note": "frame-0 prior relocalization succeeded once; no current-map chaining; on-device mesh change is more tracked frames/KFs, NOT accuracy"},
    "verification": "PASS 59/59 (build/regression/integration/AVD run); does not prove accuracy or SLAM-grade",
    "followup_2026_12_29_0042": "README §2 updated with overhead note (elapsed +13.6%, on-device +4.4%, frame-0 prior reloc 672.2 ms single AVD observation; not a performance conclusion; needs real-device retest); verification re-run PASS 59/59 at 2026-12-29T00:42:54+08:00; README 18890 B; APK/code unchanged: release 149214056 B sha256 7165e63c...61fcb, bench 183455159 B sha256 08657a55...39811",
}
with open(os.path.join(L, "summary_persist_loop.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(L, "summary_persist_loop.json"))
for n, b in out["runs"].items():
    print(f"{n}: track={b['tracking']}/{b['frames']} resets={b['resets']} init={b['init_frames']} first={b['first_tracking_frame']} "
          f"ATE={b['ate_rmse_m']:.4f} RPE1s={b['rpe_1.0s_trans_m']:.4f} meanproc={b['mean_process_ms']:.2f} "
          f"prior={b.get('map_persistence', {}).get('prior_reloc_attempts')}/{b.get('map_persistence', {}).get('prior_reloc_successes')}")
print("invariance:", out["invariance"]["identical"])
if "session_reloc_analysis" in out and out["session_reloc_analysis"]:
    s = out["session_reloc_analysis"]["B_cross_session_under_A_map_alignment"]
    print("B under A map alignment: ATE", round(s["ate_rmse_m"] * 1000, 2), "mm; first-frame", round(s["first_frame_translation_error_m"] * 1000, 2),
          "mm /", round(s["first_frame_rotation_error_deg"], 2), "deg")
if "loop_probe" in out:
    print("loop probe:", {k: out["loop_probe"][k] for k in ("keyframes", "pairs_checked", "candidates", "true_candidates", "false_candidates", "candidates_both_frames_in_static_tail_395_599", "true_candidates_not_both_in_static_tail")})
