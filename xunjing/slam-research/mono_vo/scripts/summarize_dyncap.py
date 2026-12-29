#!/usr/bin/env python3
"""task-57: summarize dyncap trajectory eval + hand-eye (R/td/t) results into results_dyncap/summary_dyncap.json."""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
D = os.path.join(ROOT, "results_dyncap")
ORB = os.path.join(ROOT, "..", "vio_calib", "results", "dynamic_capture_test", "run_50hz_orb")


def jl(p):
    if not os.path.exists(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


ev = jl(os.path.join(D, "eval_dyncap.json")) or {}
out = {"task": "task-57 mono_vo dynamic-capture fixture (SYNTHETIC; 800 frames 640x480@20fps; EuRoC MH01 40s resized; GT only eval)",
       "trajectory_eval": ev}
he = {}
orb = jl(os.path.join(ORB, "result.json"))
if orb:
    te = orb.get("translation_exploratory") or {}
    tcm = None
    if te.get("gt_compare"):
        tcm = te["gt_compare"].get("t_err_norm_cm")
    elif te.get("joint_refined"):
        tcm = te["joint_refined"].get("t_err_norm_m", 0) * 100.0
    he["orb_slam3_640x480"] = {
        "pairs": orb["handeye"]["n_pairs"], "resid_median_deg": orb["handeye"]["residuals_deg"]["median"],
        "split_R_deg": orb["handeye"]["split_half"]["R_diff_deg"], "R_err_deg": orb["reference"]["R_err_deg"],
        "td_err_ms": orb["reference"]["td_err_ms"], "t_err_cm": tcm,
        "mono_scale": te.get("joint_refined", {}).get("mono_scale_s") or te.get("linear", {}).get("mono_scale_s")}
for name, sub in [("mono_vo_metaK_full", "handeye_mono_metaK"),
                  ("mono_vo_metaK_ba_light", "handeye_mono_metaK_ba_light"),
                  ("mono_vo_metaK_tf600", "handeye_mono_metaK_tf600"),
                  ("mono_vo_assumedK_full", "handeye_mono_assumedK_full")]:
    j = jl(os.path.join(D, sub, "result.json"))
    if not j:
        continue
    te = j.get("translation_exploratory") or {}
    tcm = None
    if te.get("gt_compare"):
        tcm = te["gt_compare"].get("t_err_norm_cm")
    elif te.get("joint_refined"):
        tcm = te["joint_refined"].get("t_err_norm_m", 0) * 100.0
    he[name] = {"pairs": j["handeye"]["n_pairs"], "resid_median_deg": j["handeye"]["residuals_deg"]["median"],
                "split_R_deg": j["handeye"]["split_half"]["R_diff_deg"], "R_err_deg": j["reference"]["R_err_deg"],
                "td_err_ms": j["reference"]["td_err_ms"], "t_err_cm": tcm,
                "mono_scale": te.get("joint_refined", {}).get("mono_scale_s") or te.get("linear", {}).get("mono_scale_s"),
                "dir": "results_dyncap/" + sub}
out["handeye_R_td_t"] = he
out["conclusion"] = {
    "tracking_coverage": "meta K full: 789/800 poses (98.6%), 0 resets; ba_light 794/800 (99.2%), 0 resets; assumed K 794/800 but wrong intrinsics; stride2 fails (106/400, 7 resets).",
    "rotation_accuracy_vs_gt_orb": "ORB-SLAM3: rotOA median 0.378°, max 0.633°, RPErot rmse 0.04–0.06°, R_err 0.204°; mono_vo meta K: rotOA median 4.60° (default) / 4.13° (BA light) / 25.6° (tf600), RPErot median ~0.1–0.2° but RMSE 0.9–1.5° (tails 3–4°), hand-eye R_err 4.34° (default) / 2.66° (BA light) / 1.33° (tf600).",
    "handeye_feasibility": "mono_vo meta-K gives high-coverage continuous trajectory and small MEDIAN relative rotation (~0.1–0.2°), but orientation drift/tails (~4–5°), hand-eye R_err 2.7–4.3° vs ORB 0.204°, td_err 0.8–3.3ms, t_err 21–79cm vs ORB 0.28ms/1.2cm → NOT accurate enough to replace ORB for hand-eye R/td; usable only as coarse fallback. assumed K (560) unusable (R_err 17.9°, rotOA ~17.5°); stride2 fails; tf600 has lowest hand-eye R_err 1.33° but worse anchored rot (25.6°) & ATE 154mm & 1 reset → not recommended as primary.",
    "best_mono_vo_config": "meta K (fx=390.3438, fy=457.296, cx=312.5235, cy=248.375, D EuRoC) default Euroc preset (best max rot error 5.38°, ATE 57.9mm, 0 resets, 789 poses); light BA (--local-ba 1 --ba-window 16 --ba-every 4 --ba-iters 3) improves coverage 794 & median rot/RPE & R_err 2.66°, worst max rot 8.11° & ATE 71.8mm — optional. NOT assumed 560; NOT stride2; NOT tf600 as primary.",
}
with open(os.path.join(D, "summary_dyncap.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(D, "summary_dyncap.json"))
print("hand-eye R/td/t:")
for k, v in he.items():
    print("  %-28s pairs=%s resid_med=%.3f° split_R=%.2f° R_err=%.3f° td_err=%.2fms t_err=%s cm" % (
        k, v["pairs"], v["resid_median_deg"], v["split_R_deg"], v["R_err_deg"], v["td_err_ms"],
        ("%.1f" % v["t_err_cm"]) if v["t_err_cm"] is not None else "n/a"))
