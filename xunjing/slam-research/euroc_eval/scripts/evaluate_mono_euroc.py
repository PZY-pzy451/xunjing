#!/usr/bin/env python3
"""Monochromatic-baseline evaluator for ORB-SLAM3 mono_euroc on EuRoC MH_01_easy.

Differences vs the stereo-inertial/VINS evaluator:
  * mono_euroc output (f_MH01.txt) is Twc in camera0 frame, arbitrary metric scale.
    We convert camera0 -> body with T_b_c0 from mav0/cam0/sensor.yaml (T_BS) and
    evaluate against body-frame GT. T_wb = T_wc * inv(T_b_c0).
  * Headline ATE for monocular uses Sim3 Umeyama (scale estimated, because a pure
    monocular map has no metric scale). SE3 (no-scale) ATE is reported for reference.
  * RPE translation uses the Sim3-scaled trajectory (mono translation RPE otherwise
    is in arbitrary map units); rotation RPE is scale independent.
  * Adds monocular-specific facts: initialization time / frames before first pose,
    tracking gaps (lost intervals), relocalization resume count, log event counts,
    frames output / expected, coverage.

Usage:
  python evaluate_mono_euroc.py --raw results/orbslam3_mono/f_MH01.txt \
      --sensor-yaml ../datasets/Euroc/MH_01_easy/mav0/cam0/sensor.yaml \
      --gt ../datasets/Euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv \
      --log logs/run_mono_euroc.log --out-json results/orbslam3_mono/eval.json \
      --out-body-tum results/orbslam3_mono/mono_mh01_body_twc_to_body.tum \
      --out-aligned-tum results/orbslam3_mono/mono_mh01_aligned_tum.txt
"""
import argparse
import json
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import evaluate_euroc as ev  # noqa: E402

CAM0_START = 1403636579.763555584
CAM0_END = 1403636763.813555456
CAM0_FRAME_DT = 0.050000128  # median cam0 dt
N_CAM_FRAMES = 3682


def read_tbs(sensor_yaml):
    """Parse T_BS 4x4 'data: [...]' from EuRoC sensor.yaml."""
    txt = open(sensor_yaml, "r", encoding="utf-8", errors="replace").read()
    i = txt.find("T_BS:")
    assert i >= 0, "T_BS not found"
    j = txt.find("data:", i)
    k = txt.find("[", j)
    depth = 0
    end = None
    for p in range(k, len(txt)):
        if txt[p] == "[":
            depth += 1
        elif txt[p] == "]":
            depth -= 1
            if depth == 0:
                end = p
                break
    vals = [float(x) for x in re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", txt[k + 1:end])]
    assert len(vals) == 16, len(vals)
    return np.asarray(vals, dtype=np.float64).reshape(4, 4)


def inv_se3(T):
    R = T[:3, :3]
    t = T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", required=True)
    ap.add_argument("--sensor-yaml", required=True)
    ap.add_argument("--gt", required=True)
    ap.add_argument("--log", default=None)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-body-tum", default=None)
    ap.add_argument("--out-aligned-tum", default=None)
    ap.add_argument("--method", default="ORB-SLAM3 monocular (no IMU)")
    ap.add_argument("--max-dt", type=float, default=0.01)
    args = ap.parse_args()

    T_b_c0 = read_tbs(args.sensor_yaml)
    T_c0_b = inv_se3(T_b_c0)
    R_cb = T_c0_b[:3, :3]
    t_cb = T_c0_b[:3, 3]
    print("T_b_c0 (body<-cam0) read from sensor.yaml:\n", np.array2string(T_b_c0, precision=6))

    est_t, p_wc, q_wc = ev.read_tum(args.raw)
    R_wc = ev.quat_to_rot(q_wc)
    # camera0 pose Twc -> body pose Twb = Twc * T_c0_b
    p_wb = p_wc + np.einsum("nij,j->ni", R_wc, t_cb)
    R_wb = np.einsum("nij,jk->nik", R_wc, R_cb)
    order = np.argsort(est_t, kind="stable")
    est_t, p_wb, R_wb = est_t[order], p_wb[order], R_wb[order]
    keep = np.r_[np.diff(est_t) > 1e-9, True]
    est_t, p_wb, R_wb = est_t[keep], p_wb[keep], R_wb[keep]
    # write body-frame raw TUM (for transparency/reuse)
    if args.out_body_tum:
        # reconstruct quats via helper write_tum
        ev.write_tum(args.out_body_tum, est_t, p_wb, R_wb)
        print("wrote body-frame TUM:", args.out_body_tum)

    gt_t, gt_p, gt_q = ev.read_gt(args.gt)
    g_R_all = ev.quat_to_rot(gt_q)

    # ---- matching ----
    idx, dt, ok = ev.match_nearest(gt_t, est_t, args.max_dt)
    n_est = int(len(est_t))
    n_m = int(ok.sum())
    e_t, e_p, e_R = est_t[ok], p_wb[ok], R_wb[ok]
    g_t, g_p, g_R = gt_t[idx[ok]], gt_p[idx[ok]], g_R_all[idx[ok]]
    assert n_m >= 10, f"too few matched poses: {n_m}"

    # ---- SE3 (no scale) reference ----
    _, R_se3, t_se3 = ev.umeyama(e_p, g_p, with_scale=False)
    p_se3 = (R_se3 @ e_p.T).T + t_se3
    err_se3 = np.linalg.norm(p_se3 - g_p, axis=1)

    # ---- Sim3 (monocular headline; scale estimated) ----
    s, R_sim, t_sim = ev.umeyama(e_p, g_p, with_scale=True)
    p_al = s * (R_sim @ e_p.T).T + t_sim
    R_al = R_sim[None, :, :] @ e_R
    err = np.linalg.norm(p_al - g_p, axis=1)
    ang = ev.rot_angle_deg(np.transpose(g_R, (0, 2, 1)) @ R_al)

    # ---- RPE: translation on Sim3-scaled poses, rotation scale-independent ----
    rpes = {}
    for delta in (0.1, 0.5, 1.0):
        rpes[f"{delta:.1f}s"] = ev.rpe_metric(e_t, s * e_p, e_R, g_t, g_p, g_R, delta)

    # ---- time-quartile segments on Sim3 errors ----
    segs = []
    t0, t1 = float(e_t[0]), float(e_t[-1])
    edges = np.linspace(t0, t1, 5)
    for k in range(4):
        sel = (e_t >= edges[k]) & (e_t <= edges[k + 1] if k == 3 else e_t < edges[k + 1])
        if sel.sum() >= 2:
            segs.append({"segment": k + 1, "t_start": float(edges[k]), "t_end": float(edges[k + 1]),
                         "n": int(sel.sum()), "ate_rmse_m": ev.rmse(err[sel]),
                         "ate_max_m": float(err[sel].max())})

    def plen(p):
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0

    gt_dur = float(gt_t[-1] - gt_t[0])
    got_span = t1 - t0

    # ---- monocular tracking / initialization analysis ----
    expected_idx = np.rint((est_t - CAM0_START) / CAM0_FRAME_DT).astype(int)
    expected_idx = np.clip(expected_idx, 0, N_CAM_FRAMES - 1)
    present = np.zeros(N_CAM_FRAMES, dtype=bool)
    present[expected_idx] = True
    # snap check: max timestamp grid residual
    grid_res = np.abs((est_t - CAM0_START) - expected_idx * CAM0_FRAME_DT)
    first_idx = int(np.argmax(present))
    last_idx = int(len(present) - 1 - np.argmax(present[::-1]))
    # missing runs after first output (before/after first output split)
    missing = ~present
    gaps = []
    i = first_idx
    while i <= last_idx:
        if missing[i]:
            j = i
            while j <= last_idx and missing[j]:
                j += 1
            gaps.append({"idx_start": i, "idx_end": j - 1, "n_frames": j - i,
                         "t_start": CAM0_START + i * CAM0_FRAME_DT,
                         "t_end": CAM0_START + (j - 1) * CAM0_FRAME_DT,
                         "duration_s": (j - i) * CAM0_FRAME_DT})
            i = j
        else:
            i += 1
    # missing at tail after last output
    tail_missing = int(missing[last_idx + 1:].sum()) if last_idx < N_CAM_FRAMES - 1 else 0
    # relocalization = a gap (lost run) that is followed by a saved pose
    reloc_resumes = sum(1 for g in gaps if g["idx_end"] < last_idx)
    missing_total = int(missing.sum())
    init_time = float(est_t[0] - CAM0_START)
    frames_before = int(round(init_time / CAM0_FRAME_DT))
    # gap between first pose and GT start etc.
    first_delay_vs_gt = float(e_t[0] - gt_t[0])

    # ---- log event counts ----
    loginfo = {}
    if args.log and os.path.exists(args.log):
        lines = open(args.log, "r", encoding="utf-8", errors="replace").read().splitlines()
        reloc_lines = sum(1 for ln in lines if "Relocalized!!" in ln)
        track_lost_lines = sum(1 for ln in lines if ("Track Lost" in ln or "Track lost" in ln or "tracking is lost" in ln.lower()))
        new_map = [ln.strip() for ln in lines if "New Map created with" in ln]
        kf_lines = [ln.strip() for ln in lines if "KFs" in ln and "Map " in ln]
        maps_lines = [ln.strip() for ln in lines if "maps in the atlas" in ln]
        loginfo = {"log_lines": len(lines), "relocalized_lines": reloc_lines,
                   "track_lost_lines": track_lost_lines,
                   "new_map_lines": new_map, "map_kf_lines": kf_lines,
                   "maps_in_atlas_lines": maps_lines,
                   "shutdown_normal": any(ln.strip() == "Shutdown" for ln in lines)}

    # ---- assemble ----
    out = {
        "method": args.method,
        "dataset": "EuRoC MH_01_easy (cam0 only, no IMU)",
        "raw_file": args.raw,
        "gt_file": args.gt,
        "sensor_yaml": args.sensor_yaml,
        "frame_conversion": "f_MH01.txt = Twc (camera0 frame). Converted to body: T_wb = T_wc * inv(T_b_c0), T_b_c0 = T_BS from mav0/cam0/sensor.yaml.",
        "T_b_c0": [[float(x) for x in row] for row in T_b_c0],
        "n_est_poses": n_est, "n_matched": n_m,
        "match_tolerance_s": args.max_dt,
        "est_time_span_s": [float(est_t[0]), float(est_t[-1])],
        "matched_time_span_s": [t0, t1],
        "est_duration_s": float(est_t[-1] - est_t[0]),
        "gt_full_span_s": [float(gt_t[0]), float(gt_t[-1])], "gt_full_duration_s": gt_dur,
        "coverage_fraction_of_gt_duration": round(got_span / gt_dur, 5) if gt_dur > 0 else None,
        "matched_fraction_of_emitted_poses": round(n_m / n_est, 5),
        "first_pose_delay_vs_gt_start_s": first_delay_vs_gt,
        "first_output_delay_vs_cam0_start_s": init_time,
        "frames_before_first_output": frames_before,
        "headline_alignment": "Sim3 Umeyama (scale estimated) est->gt; monocular scale is unobservable / arbitrary",
        "sim3_scale": float(s),
        "ate_rmse_m": ev.rmse(err), "ate_mean_m": float(err.mean()), "ate_median_m": float(np.median(err)),
        "ate_std_m": float(err.std()), "ate_min_m": float(err.min()), "ate_max_m": float(err.max()),
        "ate_p95_m": float(np.percentile(err, 95)),
        "ate_fraction_lt_0.1m": float((err < 0.1).mean()),
        "ate_fraction_lt_0.2m": float((err < 0.2).mean()),
        "ate_fraction_lt_0.5m": float((err < 0.5).mean()),
        "late_segment_ate_rmse_m": segs[-1]["ate_rmse_m"] if segs else None,
        "ate_rmse_se3_reference_m": ev.rmse(err_se3),
        "ate_mean_se3_reference_m": float(err_se3.mean()),
        "ate_max_se3_reference_m": float(err_se3.max()),
        "se3_reference_note": "SE3 alignment without scale is invalid for monocular (arbitrary map scale); reported only as reference/diagnostic.",
        "rot_rmse_deg": ev.rmse(ang), "rot_mean_deg": float(ang.mean()), "rot_median_deg": float(np.median(ang)),
        "rot_max_deg": float(ang.max()), "rot_p95_deg": float(np.percentile(ang, 95)),
        "rpe": rpes, "rpe_note": "RPE translation computed on Sim3-scaled trajectory (scale factor s above); rotation is scale-independent.",
        "segments": segs,
        "path_length_gt_m": plen(g_p), "path_length_est_scaled_m": plen(p_al),
        "path_length_est_raw_map_units": float(np.linalg.norm(np.diff(e_p, axis=0), axis=1).sum()),
        "gt_bounds_min": [float(x) for x in g_p.min(axis=0)], "gt_bounds_max": [float(x) for x in g_p.max(axis=0)],
        "est_aligned_bounds_min": [float(x) for x in p_al.min(axis=0)],
        "est_aligned_bounds_max": [float(x) for x in p_al.max(axis=0)],
        "diverged_flag": bool(ev.rmse(err) > 1.0 or float(err.max()) > 5.0),
        "tracking": {
            "frames_in_sequence": N_CAM_FRAMES,
            "frames_output": n_est,
            "frames_missing_total": missing_total,
            "frames_missing_before_first_pose": frames_before,
            "frames_missing_after_first_pose_in_gaps": int(sum(g["n_frames"] for g in gaps)),
            "frames_missing_tail_after_last_pose": tail_missing,
            "lost_gaps_after_init": gaps,
            "n_lost_episodes": len(gaps),
            "relocalization_resumes_after_lost": reloc_resumes,
            "init_time_data_s": init_time,
            "init_time_note": "data-time from cam0 first frame to first saved pose; wall-clock init not separately instrumented (offline fast mode).",
            "timestamp_grid": {"cam0_start": CAM0_START, "cam0_end": CAM0_END, "frame_dt_s": CAM0_FRAME_DT,
                               "max_grid_residual_s": float(grid_res.max())},
            "first_pose_t": float(est_t[0]), "last_pose_t": float(est_t[-1]),
            "continuous_tracking_after_init": (len(gaps) == 0 and tail_missing == 0),
        },
        "log_events": loginfo,
        "gt_path_duration_s": gt_dur,
        "diverged": False,
    }
    out["diverged"] = out["diverged_flag"]
    if args.out_aligned_tum:
        ev.write_tum(args.out_aligned_tum, e_t, p_al, R_al)
        out["aligned_tum_file"] = args.out_aligned_tum
    print(json.dumps(out, indent=2, ensure_ascii=False))
    if args.out_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
