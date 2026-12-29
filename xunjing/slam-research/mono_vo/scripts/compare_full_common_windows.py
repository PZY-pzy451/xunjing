#!/usr/bin/env python3
"""Fair common-window comparison for the full EuRoC MH01 sequence:
baseline (no mask, task-15) vs person/animal YOLO mask (person25 pad8).

GT read only for evaluation.  Writes results_robust/common_windows_euroc_full.json.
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

VARIANTS = {
    "baseline_nomask": os.path.join(ROOT, "results", "euroc_mh01_mono_full"),
    "mask_person25_pad8": os.path.join(RES, "euroc_full_mask_person25_pad8"),
}
WINDOWS = [
    ("F1_4_282", 4, 282),
    ("F2_336_394", 336, 394),
    ("F3_666_993", 666, 993),
    ("F4_995_1081", 995, 1081),
    ("F5_1083_2775", 1083, 2775),
    ("F6_1083_2855", 1083, 2855),
    ("F7_2931_3567", 2931, 3567),
    ("F8_3569_3661", 3569, 3661),
]


def main():
    euroc = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
    t_gt, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", euroc)
    p_gt_all = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    R_gt_all = R_body @ R_BS[None, :, :]

    def gt_cam_at(t):
        j = int(abs(t_gt - t).argmin())
        if abs(t_gt[j] - t) > 0.011:
            return None
        return p_gt_all[j], R_gt_all[j]

    out = {"note": "full EuRoC common-window comparison; per-window Sim3 alignment; windows fixed; GT only for eval",
           "variants": list(VARIANTS.keys()), "windows": [{"name": n, "a": a, "b": b} for n, a, b in WINDOWS], "results": {}}
    for v, d in VARIANTS.items():
        rows = list(csv.DictReader(open(os.path.join(d, "frames.csv"))))
        t_est, p_est, R_est = ev.load_est(os.path.join(d, "trajectory_tum.txt"))
        frame_t = {int(r["frame"]): float(r["t"]) for r in rows}
        vout = {}
        for name, a, b in WINDOWS:
            sel = []
            for f in range(a, b + 1):
                if f not in frame_t:
                    continue
                t = frame_t[f]
                cand = np.where(np.abs(t_est - t) < 1e-4)[0]
                if len(cand) == 0:
                    continue
                k = int(cand[0])
                g = gt_cam_at(t)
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
                "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))), "ate_p95_m": float(np.percentile(err, 95)),
                "terminal_error_m": float(err[-1]),
                "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
                "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0),
                "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
                "rpe_1.0s_pairs": r10.get("n_pairs", 0),
                "gt_path_length_m": float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1))),
                "sim3_scale": float(s),
            }
        out["results"][v] = vout
        print("=" * 100)
        print(v)
        for name, a, b in WINDOWS:
            w = vout[name]
            if w.get("n", 0) >= 10:
                print("  %-12s n=%4d/%4d cov=%.2f ATE=%7.4fm term=%7.4f rotOA=%5.2f RPE1s=%.4f/%.2f gtPath=%.2f" % (
                    name, w["n"], w["window_frames"], w["coverage"], w["ate_rmse_m"], w["terminal_error_m"],
                    w["rot_rmse_deg_orientation_anchored"], w["rpe_1.0s_trans_rmse_m"],
                    w["rpe_1.0s_rot_rmse_deg"], w["gt_path_length_m"]))
            else:
                print("  %-12s n=%s" % (name, w.get("n")))
    with open(os.path.join(RES, "common_windows_euroc_full.json"), "w") as f:
        json.dump(out, f, indent=2)
    print("wrote", os.path.join(RES, "common_windows_euroc_full.json"))


if __name__ == "__main__":
    main()
