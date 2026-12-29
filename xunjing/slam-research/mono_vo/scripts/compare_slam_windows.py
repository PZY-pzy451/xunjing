#!/usr/bin/env python3
"""Common-window fair comparison for task-36 (SLAM v2.0 BA/reloc runs).

Usage:
  python3 scripts/compare_slam_windows.py --mode 600 \
      --variants "noba=results_slam/euroc_600_noba,ba=results_slam/euroc_600_ba" \
      --out results_slam/common_windows_euroc600.json
  python3 scripts/compare_slam_windows.py --mode full \
      --variants "baseline_v12=results/euroc_mh01_mono_full,ba=results_slam/euroc_full_ba" \
      --out results_slam/common_windows_euroc_full.json

GT only for evaluation.  Per-window Sim3 alignment, identical windows for all variants.
"""
import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402

WIN600 = [("W1_31_212", 31, 212), ("W2_214_280", 214, 280), ("W3_4_282", 4, 282),
          ("W4_31_280", 31, 280), ("W5_4_221", 4, 221), ("W6_223_282", 223, 282),
          ("W7_336_394", 336, 394), ("W8_56_192", 56, 192)]
WINFULL = [("F1_4_282", 4, 282), ("F2_336_394", 336, 394), ("F3_666_993", 666, 993),
           ("F4_995_1081", 995, 1081), ("F5_1083_2775", 1083, 2775),
           ("F6_1083_2855", 1083, 2855), ("F7_2931_3567", 2931, 3567),
           ("F8_3569_3661", 3569, 3661)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["600", "full"], required=True)
    ap.add_argument("--variants", required=True, help="name=relative_dir,...")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    windows = WIN600 if args.mode == "600" else WINFULL
    variants = {}
    for item in args.variants.split(","):
        n, d = item.split("=", 1)
        variants[n.strip()] = d.strip()
    euroc = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
    t_gt, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", euroc)
    p_gt_all = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    R_gt_all = R_body @ R_BS[None, :, :]

    def gt_at(t):
        j = int(abs(t_gt - t).argmin())
        if abs(t_gt[j] - t) > 0.011:
            return None
        return p_gt_all[j], R_gt_all[j]

    out = {"mode": args.mode, "variants": variants,
           "windows": [{"name": n, "a": a, "b": b} for n, a, b in windows], "results": {}}
    for v, rel in variants.items():
        d = rel if os.path.isabs(rel) else os.path.join(ROOT, rel)
        rows = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
        t_est, p_est, R_est = ev.load_est(os.path.join(d, "trajectory_tum.txt"))
        frame_t = {int(r["frame"]): float(r["t"]) for r in rows}
        vout = {}
        for name, a, b in windows:
            sel = []
            for f in range(a, b + 1):
                if f not in frame_t:
                    continue
                t = frame_t[f]
                cand = np.where(np.abs(t_est - t) < 1e-4)[0]
                if len(cand) == 0:
                    continue
                k = int(cand[0])
                g = gt_at(t)
                if g is None:
                    continue
                sel.append((k, g[0], g[1]))
            if len(sel) < 10:
                vout[name] = {"n": len(sel), "window_frames": b - a + 1}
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
            vout[name] = {
                "n": int(len(sel)), "window_frames": b - a + 1,
                "coverage": round(len(sel) / (b - a + 1), 3),
                "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))),
                "terminal_error_m": float(err[-1]),
                "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
                "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0),
                "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
                "gt_path_length_m": float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1))),
                "sim3_scale": float(s),
            }
        out["results"][v] = vout
        print("=" * 100)
        print(v)
        for name, a, b in windows:
            w = vout[name]
            if w.get("n", 0) >= 10:
                print("  %-13s n=%4d/%4d cov=%.2f ATE=%8.4fm term=%8.4f rotOA=%6.2f RPE1s=%.4f/%.2f" % (
                    name, w["n"], w["window_frames"], w["coverage"], w["ate_rmse_m"], w["terminal_error_m"],
                    w["rot_rmse_deg_orientation_anchored"], w["rpe_1.0s_trans_rmse_m"], w["rpe_1.0s_rot_rmse_deg"]))
            else:
                print("  %-13s n=%s" % (name, w.get("n")))
    with open(args.out, "w") as f:
        json.dump(out, f, indent=2)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
