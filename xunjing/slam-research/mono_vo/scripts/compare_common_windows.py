#!/usr/bin/env python3
"""Fair comparison of dynamic-mask variants on IDENTICAL EuRoC time windows.

Raw "tracking segments" differ between runs (resets/gaps), so comparing their
own-segment ATE is not apples-to-apples.  This script evaluates every variant on
the same fixed frame windows (Sim3 alignment computed on the window itself,
per variant) and also reports moving-region tracking rates.

Reads results_robust/<variant>/..., results/euroc_mh01_motion_profile.json;
GT only for evaluation.  No GT is used by the engine/CLI.
"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
RES = os.path.join(ROOT, "results_robust")
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402

VARIANTS = [
    "euroc_600_nomask",
    "euroc_600_mask_person25_pad8",
    "euroc_600_mask_person35_pad8",
    "euroc_600_mask_alldyn25_pad8",
]
WINDOWS = [
    ("W1_31_212", 31, 212),    # 182 frames, 9.05 s, GT ~3.20 m - person25 long moving segment
    ("W2_214_280", 214, 280),  # 67 frames, 3.3 s
    ("W3_4_282", 4, 282),      # 279 frames, 13.0 s, GT ~4.82 m - baseline long moving segment
    ("W4_31_280", 31, 280),    # 250 frames, 12.0 s (post first-reset moving part)
    ("W5_4_221", 4, 221),      # person35 first moving segment range
    ("W6_223_282", 223, 282),  # person35 second moving segment range
    ("W7_336_394", 336, 394),  # moving part before the GT-static tail (frames 395..599 static)
    ("W8_56_192", 56, 192),    # alldyn25 long moving range
]


def load_json(p):
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def main():
    euroc = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
    mp = os.path.join(RES, "euroc_mh01_motion_profile.json")
    if not os.path.exists(mp):
        mp = os.path.join(ROOT, "results", "euroc_mh01_motion_profile.json")
    motion = load_json(mp)
    static_mask = [False] * 3682
    for it in motion.get("static_intervals", []):
        for k in range(int(it["start_frame"]), int(it["end_frame"]) + 1):
            static_mask[k] = True

    t_gt, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", euroc)
    p_gt_all = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    R_gt_all = R_body @ R_BS[None, :, :]

    def gt_cam_at(t):
        """nearest GT camera pose at time t (tol 11 ms)."""
        j = int(abs(t_gt - t).argmin())
        if abs(t_gt[j] - t) > 0.011:
            return None
        return p_gt_all[j], R_gt_all[j]

    out = {"note": "common-window Sim3 ATE; per-window alignment; no GT in engine; windows fixed before comparison",
           "variants": {}, "windows": [{"name": n, "a": a, "b": b} for n, a, b in WINDOWS]}

    for v in VARIANTS:
        d = os.path.join(RES, v)
        if not os.path.exists(os.path.join(d, "metrics.json")):
            continue
        rows = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
        t_est, p_est, R_est = ev.load_est(os.path.join(d, "trajectory_tum.txt"))
        # frame -> t; match est poses to frames by time (poses valid only for some frames)
        frame_t = {int(r["frame"]): float(r["t"]) for r in rows}
        t_to_est = {round(float(t), 6): k for k, t in enumerate(t_est)}
        # index: frame -> est index or -1
        f2e = {}
        for f, t in frame_t.items():
            k = t_to_est.get(round(t, 6))
            if k is None:
                cand = np.where(np.abs(t_est - t) < 1e-4)[0]
                k = int(cand[0]) if len(cand) else -1
            f2e[f] = int(k)

        mov = [r for r in rows if int(r["frame"]) < len(static_mask) and not static_mask[int(r["frame"])]]
        sta = [r for r in rows if int(r["frame"]) < len(static_mask) and static_mask[int(r["frame"])]]
        def cnt(rs, st):
            return sum(1 for r in rs if r["state"] == st)
        moving_stats = {
            "frames": len(mov), "TRACKING": cnt(mov, "TRACKING"), "LOST": cnt(mov, "LOST"),
            "RESET": cnt(mov, "RESET"), "INITIALIZING": cnt(mov, "INITIALIZING"),
            "tracking_rate": round(cnt(mov, "TRACKING") / len(mov), 4) if mov else 0.0,
        }
        static_stats = {
            "frames": len(sta), "TRACKING": cnt(sta, "TRACKING"), "LOST": cnt(sta, "LOST"),
            "RESET": cnt(sta, "RESET"), "INITIALIZING": cnt(sta, "INITIALIZING"),
            "tracking_rate": round(cnt(sta, "TRACKING") / len(sta), 4) if sta else 0.0,
        }
        vout = {"moving": moving_stats, "static": static_stats, "windows": {}}
        for name, a, b in WINDOWS:
            sel = []  # (est index, gt p, gt R)
            for f in range(a, b + 1):
                if f not in frame_t:
                    continue
                k = f2e.get(f, -1)
                if k < 0:
                    continue
                g = gt_cam_at(frame_t[f])
                if g is None:
                    continue
                sel.append((k, g[0], g[1]))
            if len(sel) < 10:
                vout["windows"][name] = {"n": len(sel), "window_frames": b - a + 1}
                continue
            ks = np.array([s[0] for s in sel])
            pe, Re = p_est[ks], R_est[ks]
            pg = np.array([s[1] for s in sel])
            Rg = np.array([s[2] for s in sel])
            te = t_est[ks]
            R_s, t_s, s = ev.umeyama(pe, pg, True)
            pe_al = s * (R_s @ pe.T).T + t_s
            Re_al = np.einsum("ij,njk->nik", R_s, Re)
            err = np.linalg.norm(pe_al - pg, axis=1)
            R_ao = Rg[0] @ Re[0].T
            Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
            rot_ao = np.array([ev.rot_angle_deg(Rg[k].T @ Re_ao[k]) for k in range(len(sel))])
            r10 = ev.rpe(te, pg, Rg, pe_al, Re_al, 1.0)
            r05 = ev.rpe(te, pg, Rg, pe_al, Re_al, 0.5)
            gt_path = float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1)))
            vout["windows"][name] = {
                "n": int(len(sel)), "window_frames": int(b - a + 1),
                "coverage_in_window": round(len(sel) / (b - a + 1), 3),
                "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))),
                "ate_mean_m": float(err.mean()), "ate_p95_m": float(np.percentile(err, 95)),
                "ate_max_m": float(err.max()), "terminal_error_m": float(err[-1]),
                "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
                "rpe_0.5s_trans_rmse_m": r05.get("trans_rmse_m", 0.0),
                "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0),
                "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
                "rpe_1.0s_pairs": r10.get("n_pairs", 0),
                "gt_path_length_m": gt_path, "sim3_scale": float(s),
            }
        out["variants"][v] = vout
        print("=" * 100)
        print(v, "moving:", moving_stats, "| static:", static_stats)
        for name, a, b in WINDOWS:
            w = vout["windows"].get(name, {})
            if w.get("n", 0) >= 10:
                print("  %-11s n=%3d/%3d cov=%.2f ATE=%7.4fm term=%7.4f rotOA=%5.2f RPE1s=%.4f/%.2f gtPath=%.2f" % (
                    name, w["n"], w["window_frames"], w["coverage_in_window"], w["ate_rmse_m"],
                    w["terminal_error_m"], w["rot_rmse_deg_orientation_anchored"],
                    w["rpe_1.0s_trans_rmse_m"], w["rpe_1.0s_rot_rmse_deg"], w["gt_path_length_m"]))
            else:
                print("  %-11s n=%s (too few tracked/matched)" % (name, w.get("n")))
    with open(os.path.join(RES, "common_windows_euroc600.json"), "w") as f:
        json.dump(out, f, indent=2)
    print("wrote", os.path.join(RES, "common_windows_euroc600.json"))


if __name__ == "__main__":
    main()
