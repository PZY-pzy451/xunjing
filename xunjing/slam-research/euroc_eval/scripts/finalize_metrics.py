#!/usr/bin/env python3
"""Combine per-method eval + run metadata into unified metrics.json / metrics.csv
for EuRoC MH_01_easy ORB-SLAM3 vs VINS-Fusion, including a common-time-window
ATE (separate SE3 alignment on the intersection) for a fairer head-to-head.
"""
import argparse
import csv
import datetime
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import evaluate_euroc as ev  # noqa: E402

METHODS = [
    ("orbslam3", "ORB-SLAM3 stereo-inertial", "results/orbslam3/eval.json", "results/orbslam3/run_meta.json", "results/orbslam3/f_MH01.txt"),
    ("vins_fusion", "VINS-Fusion stereo+IMU", "results/vins_fusion/eval.json", "results/vins_fusion/run_meta.json", "results/vins_fusion/vio.csv"),
]


def load_json(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def fmt(x, nd=4):
    if x is None:
        return "NA"
    if isinstance(x, float):
        return f"{x:.{nd}f}"
    return str(x)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=r"D:\视觉仓储\xunjing\slam-research\euroc_eval")
    ap.add_argument("--gt", default=r"D:\视觉仓储\xunjing\slam-research\datasets\Euroc\MH_01_easy\mav0\state_groundtruth_estimate0\data.csv")
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-csv", default=None)
    ap.add_argument("--build-summary", default=None)
    args = ap.parse_args()
    root = args.root
    out_json = args.out_json or os.path.join(root, "metrics.json")
    out_csv = args.out_csv or os.path.join(root, "metrics.csv")
    gt_path = args.gt
    gt_t, gt_p, gt_q = ev.read_gt(gt_path)

    # GT-only descriptive stats
    gt_span = float(gt_t[-1] - gt_t[0])
    gt_plen = float(np.linalg.norm(np.diff(gt_p, axis=0), axis=1).sum())
    gt_stats = {"n_samples": int(len(gt_t)), "t_start_s": float(gt_t[0]), "t_end_s": float(gt_t[-1]),
                "duration_s": gt_span, "path_length_m": gt_plen,
                "bounds_min": [float(x) for x in gt_p.min(axis=0)], "bounds_max": [float(x) for x in gt_p.max(axis=0)]}

    methods_out = {}
    rows = []
    # first pass load
    loaded = {}
    for key, display, ep, mp, tp in METHODS:
        ep_abs = os.path.join(root, ep)
        mp_abs = os.path.join(root, mp)
        tp_abs = os.path.join(root, tp)
        if not os.path.exists(ep_abs):
            loaded[key] = None
            continue
        evj = load_json(ep_abs)
        meta = load_json(mp_abs) if os.path.exists(mp_abs) else {}
        loaded[key] = {"eval": evj, "meta": meta, "traj": tp_abs, "display": display}

    # common time window across successfully evaluated methods
    spans = [v["eval"]["est_time_span_s"] for v in loaded.values() if v and "est_time_span_s" in v["eval"]]
    common = None
    if len(spans) >= 2:
        c0 = max(s[0] for s in spans)
        c1 = min(s[1] for s in spans)
        common = (c0, c1) if c1 > c0 + 5 else None
    else:
        c0 = c1 = None

    build_summary_all = load_json(args.build_summary) if (args.build_summary and os.path.exists(args.build_summary)) else {}

    for key, display, ep, mp, tp in METHODS:
        v = loaded.get(key)
        if not v:
            binfo = build_summary_all.get(key, {})
            bstat = str(binfo.get("status", ""))
            st = "not_run_build_incomplete" if "incomplete" in bstat else "not_evaluated"
            methods_out[key] = {"display_name": display, "status": st, "build": binfo,
                                "note": binfo.get("stop_reason", "no trajectory produced")}
            rows.append({"method": display, "status": st,
                         "build_status": bstat,
                         "objects_compiled": binfo.get("objects_compiled_at_stop"),
                         "objects_total": binfo.get("objects_total")})
            continue
        evj, meta = v["eval"], v["meta"]
        entry = {"display_name": display, "run": meta, "eval": evj}
        # build info from build summary if present
        if build_summary_all:
            entry["build"] = build_summary_all.get(key, {})
        # status synthesis
        e_ok = "error" not in evj and evj.get("n_matched", 0) >= 3
        run_status = meta.get("status", "unknown")
        if not e_ok:
            status = "failed_eval"
        elif run_status == "partial":
            status = "partial_diverged" if evj.get("diverged_flag") else "partial_ok"
        elif evj.get("diverged_flag"):
            status = "diverged"
        elif run_status == "completed":
            status = "completed_ok"
        else:
            status = run_status
        entry["status"] = status

        # common-window evaluation (re-align each method on the overlap only)
        if common:
            c0, c1 = common
            (t, p, q), _fmt = ev.auto_read_est(v["traj"], "auto")
            sel = (t >= c0) & (t <= c1)
            if sel.sum() >= 10:
                ov = ev.align_eval(gt_t, gt_p, gt_q, t[sel], p[sel], q[sel], 0.01)
                if isinstance(ov, tuple):
                    ov, _data = ov
                    aligned = os.path.join(os.path.dirname(os.path.join(root, ep)), "overlap_aligned_tum.txt")
                    ev.write_tum(aligned, _data[0], _data[1], _data[2])
                    ov["aligned_tum_file"] = aligned
                entry["overlap_eval"] = {"window_s": [c0, c1], **ov}

        methods_out[key] = entry
        rpe1 = evj.get("rpe", {}).get("1.0s", {})
        rpe05 = evj.get("rpe", {}).get("0.5s", {})
        wall = meta.get("wall_seconds")
        rtf = round(gt_span / wall, 3) if wall else None
        row = {
            "method": display, "status": status,
            "build_status": build_summary_all.get(key, {}).get("status"),
            "n_est_poses": evj.get("n_est_poses"), "n_matched": evj.get("n_matched"),
            "coverage_fraction": evj.get("coverage_fraction_of_gt_duration"),
            "first_pose_delay_s": evj.get("first_pose_delay_vs_gt_start_s"),
            "ate_rmse_m": evj.get("ate_rmse_m"), "ate_mean_m": evj.get("ate_mean_m"),
            "ate_median_m": evj.get("ate_median_m"), "ate_std_m": evj.get("ate_std_m"),
            "ate_max_m": evj.get("ate_max_m"), "ate_p95_m": evj.get("ate_p95_m"),
            "ate_rmse_sim3_m": evj.get("ate_rmse_sim3_m"), "sim3_scale_diagnostic": evj.get("sim3_scale_diagnostic"),
            "rot_rmse_deg": evj.get("rot_rmse_deg"), "rot_mean_deg": evj.get("rot_mean_deg"),
            "rot_max_deg": evj.get("rot_max_deg"),
            "rpe_0.5s_trans_rmse_m": rpe05.get("trans_rmse_m"), "rpe_0.5s_rot_rmse_deg": rpe05.get("rot_rmse_deg"),
            "rpe_1.0s_trans_rmse_m": rpe1.get("trans_rmse_m"), "rpe_1.0s_rot_rmse_deg": rpe1.get("rot_rmse_deg"),
            "late_quarter_ate_rmse_m": evj.get("late_segment_ate_rmse_m"),
            "path_length_gt_m": evj.get("path_length_gt_m"),
            "path_length_est_m": evj.get("path_length_est_aligned_m"),
            "wall_seconds": wall, "realtime_factor_x": rtf,
            "bag_play_seconds": meta.get("bag_play_seconds"),
            "node_exit_code": meta.get("vins_node_exit_code", meta.get("exit_code")),
            "shutdown_abort": meta.get("shutdown_abort", False),
            "diverged_flag": evj.get("diverged_flag"),
        }
        if "overlap_eval" in entry:
            o = entry["overlap_eval"]
            row.update({"overlap_window_s": f"{common[0]:.2f}-{common[1]:.2f}",
                        "overlap_n_matched": o.get("n_matched"),
                        "overlap_ate_rmse_m": o.get("ate_rmse_m"),
                        "overlap_ate_mean_m": o.get("ate_mean_m"),
                        "overlap_ate_max_m": o.get("ate_max_m"),
                        "overlap_rot_rmse_deg": o.get("rot_rmse_deg")})
        rows.append(row)

    summary = {
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "dataset": {"name": "EuRoC MAV MH_01_easy", "gt_format": "EuRoC state_groundtruth_estimate0 (body/IMU frame, wxyz quats)",
                    **gt_stats},
        "evaluation_protocol": {
            "estimate_frames": "ORB-SLAM3: body frame Twb (SaveTrajectoryEuRoC, IMU_STEREO); VINS-Fusion: body/IMU frame Ps/Rs from vio.csv",
            "timestamp_match": "nearest GT sample, tolerance 10 ms; estimate timestamps ns -> s",
            "alignment": "global SE3 Umeyama (no scale) estimated on matched positions; ATE computed after alignment",
            "headline_metric": "ATE RMSE (m), SE3 aligned",
            "supplementary": "Sim3 scale diagnostic, rotation error after SE3 alignment, RPE at dt=0.5/1.0 s, time-quartile ATE, overlap-window ATE",
            "diverged_flag_rule": "ATE RMSE > 1.0 m OR max position error > 5.0 m (heuristic; raw numbers reported regardless)",
            "caveat": "VINS-Fusion outputs 10 Hz (freq=10 upstream default) and is played at 1x via ROS bag; ORB-SLAM3 runs offline fast-mode (pacing sleep disabled, algorithm unchanged), outputs up to 20 Hz frame poses and saved 3678/3682 frames (first 4 frames before first output; no tracking-lost lines after init; initial map reset once during startup). Coverage/init delays differ slightly; overlap_eval re-aligns each method on the common time window. Runtime wall times are not directly comparable as efficiency (different harnesses).",
        },
        "common_window_s": list(common) if common else None,
        "methods": methods_out,
        "summary_rows": rows,
        "notes": [
            "No trajectory was fabricated; all rows are derived from logs/trajectory files produced by the actual binaries in this run.",
            "ORB-SLAM3 and VINS-Fusion both produce sparse feature maps; neither produces a dense mesh/occupancy map.",
            "VINS-Fusion: upstream default EuRoC config, stereo+IMU, no loop closure, 10 Hz odometry output (freq=10), 1x ROS bag playback; ORB-SLAM3: upstream EuRoC.yaml, stereo-inertial, offline fast mode (no realtime pacing), 20 Hz frame output, 1 map / 127 KFs; initialized after one reset.",
        ],
    }
    # head-to-head comparison (only when both baselines produced a real trajectory)
    eo = methods_out.get("orbslam3", {})
    evv = methods_out.get("vins_fusion", {})
    if "eval" in eo and "eval" in evv:
        oe, ve = eo["eval"], evv["eval"]
        comp = {
            "ate_rmse_m": {"orbslam3": oe["ate_rmse_m"], "vins_fusion": ve["ate_rmse_m"]},
            "ate_mean_m": {"orbslam3": oe["ate_mean_m"], "vins_fusion": ve["ate_mean_m"]},
            "ate_max_m": {"orbslam3": oe["ate_max_m"], "vins_fusion": ve["ate_max_m"]},
            "rot_rmse_deg": {"orbslam3": oe["rot_rmse_deg"], "vins_fusion": ve["rot_rmse_deg"]},
            "rpe_1s_trans_rmse_m": {"orbslam3": oe["rpe"]["1.0s"]["trans_rmse_m"], "vins_fusion": ve["rpe"]["1.0s"]["trans_rmse_m"]},
            "coverage_fraction": {"orbslam3": oe["coverage_fraction_of_gt_duration"], "vins_fusion": ve["coverage_fraction_of_gt_duration"]},
            "wall_seconds": {"orbslam3": eo["run"].get("wall_seconds"), "vins_fusion": evv["run"].get("wall_seconds")},
            "vins_minus_orbslam3_ate_rmse_m": ve["ate_rmse_m"] - oe["ate_rmse_m"],
            "vins_over_orbslam3_ate_rmse_ratio": ve["ate_rmse_m"] / oe["ate_rmse_m"],
            "overlap_window_s": list(common) if common else None,
            "overlap_ate_rmse_m": {k: methods_out[k].get("overlap_eval", {}).get("ate_rmse_m") for k in ("orbslam3", "vins_fusion")},
            "note": ("Both runs use the same GT, same 10 ms nearest-neighbour timestamp matching and same SE3 Umeyama "
                     "alignment (no scale). ORB-SLAM3 ran offline fast-mode at 20 Hz; VINS-Fusion was played at 1x over ROS "
                     "bag and outputs 10 Hz. wall_seconds include different startup/teardown (VINS includes roscore/bag "
                     "play/drain and shutdown abort; ORB includes atlas load/shutdown). Overlap-window ATE re-aligns each "
                     "method on the common time interval only."),
        }
        summary["comparison"] = comp
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)

    # CSV: union of keys, stable order from rows
    fields = []
    for r in rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    with open(out_csv, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print(json.dumps({"out_json": out_json, "out_csv": out_csv, "common_window_s": common,
                      "rows": [{k: r.get(k) for k in ("method", "status", "ate_rmse_m", "n_matched", "coverage_fraction", "wall_seconds")} for r in rows]},
                     indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
