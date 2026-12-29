#!/usr/bin/env python3
"""task-30: collect dynamic-mask / segment-anchor / Isaac-stress evidence into
results_robust/summary_robustness.json (all numbers read from real artifacts)."""
import csv
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
RES = os.path.join(ROOT, "results_robust")
OLD = os.path.join(ROOT, "results")


def jl(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.exists(p) else None


def dyn_from_frames(d):
    rows = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
    masked = [r for r in rows if r.get("dynamic_mask_applied", "0") == "1"]
    return {
        "frames": len(rows),
        "masked_frames": len(masked),
        "boxes_total": sum(int(r.get("dynamic_boxes_used", 0) or 0) for r in masked),
        "klt_rejected_total": sum(int(r.get("klt_rejected_dynamic", 0) or 0) for r in rows),
        "mean_mask_px_masked": round(sum(int(r.get("dynamic_mask_px", 0) or 0) for r in masked) / len(masked), 1) if masked else 0.0,
        "mean_mask_ms_masked": round(sum(float(r.get("dynamic_mask_ms", 0) or 0) for r in masked) / len(masked), 3) if masked else 0.0,
    }


def met(d):
    return jl(os.path.join(d, "metrics.json"))


def brief_track(m):
    ts = m.get("tracking_stats", {})
    w = m.get("whole_trajectory", {})
    return {
        "tracking": ts.get("frames_tracking"), "frames": ts.get("frames_total"),
        "tracking_rate": round(ts.get("tracking_success_rate", 0.0), 4),
        "first_tracking_frame": ts.get("first_tracking_frame"),
        "resets": ts.get("resets_total"), "lost": ts.get("frames_lost"),
        "init_restarts": ts.get("init_restarts_total"),
        "mean_process_ms": round(ts.get("mean_process_ms", 0.0), 2),
        "whole": {k: w.get(k) for k in ("n_matched", "ate_rmse_m", "terminal_error_m",
                                        "rot_rmse_deg_orientation_anchored", "rpe_0.5s_trans_rmse_m",
                                        "rpe_1.0s_trans_rmse_m", "rpe_1.0s_rot_rmse_deg",
                                        "sim3_scale_est_to_gt", "gt_path_length_m", "est_path_length_m")},
        "segments": [{k: s.get(k) for k in ("start_frame", "end_frame", "frames", "duration_s",
                                            "ate_rmse_m", "terminal_error_m", "rot_rmse_deg_orientation_anchored",
                                            "rpe_1.0s_trans_rmse_m", "gt_path_length_m")}
                     for s in m.get("tracking_segments", [])],
    }


out = {"task": "task-30 robustness (dynamic mask + reset segment diagnostics)", "date": "2026-12-28"}
out["yolo"] = {}
for t, label in [("yolo_euroc600", "euroc_mh01_first600"), ("yolo_isaac100", "isaac_p0_100"),
                 ("yolo_euroc_full", "euroc_mh01_full")]:
    p = os.path.join(RES, t, "yolo_summary.json")
    if os.path.exists(p):
        s = jl(p)
        out["yolo"][label] = {
            "frames": s["frames"], "raw_detections": s["detections_total_raw"],
            "model": s["model"], "input_size": s["input_size"], "raw_conf": s["raw_conf"],
            "variants": {k: {"boxes": v["boxes"], "frames_with_boxes": v["frames_with_boxes"],
                             "class_hist": v.get("class_hist")} for k, v in s["variants"].items()},
            "top_raw_classes": dict(list(s.get("class_hist_raw", {}).items())[:10]),
        }

# no-mask invariance hashes
out["invariance"] = {
    "euroc_600": {
        "new_nomask_sha256": sha(os.path.join(RES, "euroc_600_nomask", "trajectory_tum.txt")),
        "old_task15_sha256": sha(os.path.join(OLD, "euroc_mh01_mono", "trajectory_tum.txt")),
    },
    "isaac_100": {
        "new_nomask_sha256": sha(os.path.join(RES, "isaac_100_nomask", "trajectory_tum.txt")),
        "new_empty_boxes_sha256": sha(os.path.join(RES, "isaac_100_maskempty", "trajectory_tum.txt")),
        "old_task15_sha256": sha(os.path.join(OLD, "isaac_p0_mono", "trajectory_tum.txt")),
    },
}
out["invariance"]["euroc_600"]["identical"] = out["invariance"]["euroc_600"]["new_nomask_sha256"] == out["invariance"]["euroc_600"]["old_task15_sha256"]
out["invariance"]["isaac_100"]["identical"] = len({out["invariance"]["isaac_100"][k] for k in ("new_nomask_sha256", "new_empty_boxes_sha256", "old_task15_sha256")}) == 1

# EuRoC 600 variants
out["euroc_600"] = {}
for v in ["euroc_600_nomask", "euroc_600_mask_person25_pad8", "euroc_600_mask_person35_pad8", "euroc_600_mask_alldyn25_pad8"]:
    d = os.path.join(RES, v)
    if os.path.exists(os.path.join(d, "metrics.json")):
        out["euroc_600"][v] = {"metrics": brief_track(met(d)), "dynamic": dyn_from_frames(d)}

for name in ["analysis_euroc600", "common_windows_euroc600",
             "analysis_euroc_full_mask", "common_windows_euroc_full"]:
    p = os.path.join(RES, name + ".json")
    if os.path.exists(p):
        out[name] = jl(p)

# Isaac synthetic stress + Isaac YOLO empty
out["isaac"] = {}
for v in ["isaac_100_nomask", "isaac_100_maskempty", "isaac_dynstress_nomask", "isaac_dynstress_mask"]:
    d = os.path.join(RES, v)
    if os.path.exists(os.path.join(d, "metrics.json")):
        out["isaac"][v] = {"metrics": brief_track(met(d)), "dynamic": dyn_from_frames(d)}
if os.path.exists(os.path.join(OLD, "isaac_p0_mono", "metrics.json")):
    out["isaac"]["task15_isaac_p0_clean"] = {"metrics": brief_track(met(os.path.join(OLD, "isaac_p0_mono")))}
mp = os.path.join(RES, "isaac_dynstress_meta.json")
if os.path.exists(mp):
    out["isaac"]["stress_meta"] = jl(mp)

# full-sequence dynamic mask (if run finished)
fdir = os.path.join(RES, "euroc_full_mask_person25_pad8")
oldf = os.path.join(OLD, "euroc_mh01_mono_full")
if os.path.exists(os.path.join(fdir, "metrics.json")):
    mp = os.path.join(RES, "euroc_mh01_motion_profile.json")
    if not os.path.exists(mp):
        mp = os.path.join(OLD, "euroc_mh01_motion_profile.json")
    static_mask = [False] * 3682
    if os.path.exists(mp):
        pm = jl(mp)
        for it in pm.get("static_intervals", []):
            for k in range(int(it["start_frame"]), min(3682, int(it["end_frame"]) + 1)):
                static_mask[k] = True

    def motion_state(d):
        if not os.path.exists(os.path.join(d, "frames.csv")):
            return None
        rs = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
        outm = {}
        for label, want in [("moving", False), ("static", True)]:
            sub = [r for r in rs if int(r["frame"]) < len(static_mask) and static_mask[int(r["frame"])] == want]
            c = {st: sum(1 for r in sub if r["state"] == st) for st in
                 ["INITIALIZING", "TRACKING", "LOST", "RESET"]}
            c["frames"] = len(sub)
            c["tracking_rate"] = round(c["TRACKING"] / len(sub), 4) if sub else 0.0
            outm[label] = c
        return outm

    out["euroc_full"] = {
        "baseline_task15": {**brief_track(met(oldf)), "motion": motion_state(oldf)},
        "mask_person25_pad8": {**brief_track(met(fdir)), "dynamic": dyn_from_frames(fdir),
                               "motion": motion_state(fdir)},
    }
elif os.path.exists(os.path.join(fdir, "frames.csv")):
    out["euroc_full"] = {"status": "mask run finished but metrics missing"}

with open(os.path.join(RES, "summary_robustness.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(RES, "summary_robustness.json"))
for k, v in out["euroc_600"].items():
    m = v["metrics"]
    print(f"{k}: TRACKING {m['tracking']}/{m['frames']} resets={m['resets']} ATE={m['whole']['ate_rmse_m']:.4f} "
          f"RPE1s={m['whole']['rpe_1.0s_trans_rmse_m']:.4f} masked_frames={v['dynamic']['masked_frames']} "
          f"klt_rej={v['dynamic']['klt_rejected_total']}")
for k, v in out.get("isaac", {}).items():
    if isinstance(v, dict) and "metrics" in v and "dynamic" in v:
        m = v["metrics"]
        print(f"{k}: TRACKING {m['tracking']}/{m['frames']} first={m['first_tracking_frame']} "
              f"ATE={m['whole'].get('ate_rmse_m', 0):.4f} RPE1s={m['whole'].get('rpe_1.0s_trans_rmse_m', 0):.4f} "
              f"masked={v['dynamic']['masked_frames']} klt_rej={v['dynamic']['klt_rejected_total']}")
if "euroc_full" in out and "mask_person25_pad8" in out["euroc_full"]:
    b = out["euroc_full"]["baseline_task15"]
    m = out["euroc_full"]["mask_person25_pad8"]
    print(f"euroc_full: baseline TRACKING {b['tracking']}/{b['frames']} resets={b['resets']} ATE={b['whole']['ate_rmse_m']:.4f} | "
          f"mask TRACKING {m['tracking']}/{m['frames']} resets={m['resets']} ATE={m['whole']['ate_rmse_m']:.4f} "
          f"masked_frames={m['dynamic']['masked_frames']} klt_rej={m['dynamic']['klt_rejected_total']}")
