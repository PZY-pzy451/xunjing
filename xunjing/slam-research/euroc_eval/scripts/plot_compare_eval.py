#!/usr/bin/env python3
"""Combined EuRoC MH_01_easy comparison figure (pure SVG):
left: GT vs SE3-aligned ORB-SLAM3 and VINS-Fusion XY trajectories;
right: position error vs time for both (matched samples).
Reads the same inputs as finalize_metrics.py.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import evaluate_euroc as ev  # noqa: E402

GT = r"D:\视觉仓储\xunjing\slam-research\datasets\Euroc\MH_01_easy\mav0\state_groundtruth_estimate0\data.csv"
FILES = {
    "ORB-SLAM3": (os.path.join(ROOT, "results", "orbslam3", "orbslam3_mh01_aligned_tum.txt"), "#14845e"),
    "VINS-Fusion": (os.path.join(ROOT, "results", "vins_fusion", "vins_mh01_aligned_tum.txt"), "#d97706"),
}
OUT = os.path.join(ROOT, "results", "eval_compare_mh01.svg")

W, H = 1220, 510
L, R = 66, 580
T, B = 56, 420
G = "#888888"


def main():
    gt_t, gt_p, gt_q = ev.read_gt(GT)
    data = {}
    for name, (path, color) in FILES.items():
        t, p, q = ev.read_tum(path)
        idx, dt, ok = ev.match_nearest(gt_t, t, 0.01)
        err = np.linalg.norm(p[ok] - gt_p[idx[ok]], axis=1)
        evj = json.load(open(os.path.join(os.path.dirname(path), "eval.json"), encoding="utf-8"))
        data[name] = {"t": t[ok], "p": p, "err": err, "color": color, "eval": evj}
    t0 = max(v["t"][0] for v in data.values())

    def sx(x, xmin, xmax):
        return L + (x - xmin) / (xmax - xmin) * (R - L)

    def sy(y, ymin, ymax):
        return B - (y - ymin) / (ymax - ymin) * (B - T)

    def path(pts, xmin, xmax, ymin, ymax):
        return " ".join(f"{sx(x, xmin, xmax):.1f},{sy(y, ymin, ymax):.1f}" for x, y in pts)

    allp = [gt_p[:, :2]] + [v["p"][:, :2] for v in data.values()]
    xmin = min(a[:, 0].min() for a in allp) - 0.5
    xmax = max(a[:, 0].max() for a in allp) + 0.5
    ymin = min(a[:, 1].min() for a in allp) - 0.5
    ymax = max(a[:, 1].max() for a in allp) + 0.5

    o = data["ORB-SLAM3"]["eval"]
    v = data["VINS-Fusion"]["eval"]
    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif">')
    svg.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    svg.append(f'<text x="24" y="26" font-size="18" font-weight="700" fill="#111">EuRoC MH_01_easy · ORB-SLAM3 vs VINS-Fusion · SE3-aligned ATE RMSE: {o["ate_rmse_m"]*100:.2f} cm vs {v["ate_rmse_m"]*100:.2f} cm</text>')
    # left frame
    svg.append(f'<rect x="{L}" y="{T}" width="{R-L}" height="{B-T}" fill="#fafafa" stroke="#ccc"/>')
    for k in range(6):
        xv = xmin + (xmax - xmin) * k / 5
        x = sx(xv, xmin, xmax)
        svg.append(f'<line x1="{x:.1f}" y1="{T}" x2="{x:.1f}" y2="{B}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{x:.1f}" y="{B+18}" font-size="11" text-anchor="middle" fill="{G}">{xv:.1f}</text>')
        yv = ymin + (ymax - ymin) * k / 5
        y = sy(yv, ymin, ymax)
        svg.append(f'<line x1="{L}" y1="{y:.1f}" x2="{R}" y2="{y:.1f}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{L-8}" y="{y+4:.1f}" font-size="11" text-anchor="end" fill="{G}">{yv:.1f}</text>')
    svg.append(f'<text x="{(L+R)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">x [m] (aligned estimates in GT frame)</text>')
    svg.append(f'<text x="18" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 18 {(T+B)/2})">y [m]</text>')
    svg.append(f'<polyline points="{path(gt_p[:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="#234f8c" stroke-width="2.6" opacity="0.95"/>')
    svg.append(f'<polyline points="{path(data["ORB-SLAM3"]["p"][:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="{data["ORB-SLAM3"]["color"]}" stroke-width="1.8" opacity="0.95"/>')
    svg.append(f'<polyline points="{path(data["VINS-Fusion"]["p"][:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="{data["VINS-Fusion"]["color"]}" stroke-width="1.9" stroke-dasharray="6 3"/>')
    svg.append(f'<rect x="{L+4}" y="{T+4}" width="368" height="66" rx="4" fill="#ffffff" opacity="0.86"/>')
    ly = T + 18
    for label, color, dash in [("Ground truth (body frame)", "#234f8c", False),
                               (f'ORB-SLAM3 aligned (ATE {o["ate_rmse_m"]:.3f} m)', data["ORB-SLAM3"]["color"], False),
                               (f'VINS-Fusion aligned (ATE {v["ate_rmse_m"]:.3f} m)', data["VINS-Fusion"]["color"], True)]:
        svg.append(f'<line x1="{L+10}" y1="{ly}" x2="{L+38}" y2="{ly}" stroke="{color}" stroke-width="2.3" ' + ('stroke-dasharray="6 3"' if dash else '') + '/>')
        svg.append(f'<text x="{L+46}" y="{ly+4}" font-size="12" fill="#333">{label}</text>')
        ly += 20

    # right: error over time
    RL, RR = 690, 1170
    emax = 0.42
    svg.append(f'<rect x="{RL}" y="{T}" width="{RR-RL}" height="{B-T}" fill="#fafafa" stroke="#ccc"/>')
    for k in range(7):
        yv = emax * k / 6
        y = sy(yv, 0, emax)
        svg.append(f'<line x1="{RL}" y1="{y:.1f}" x2="{RR}" y2="{y:.1f}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{RL-8}" y="{y+4:.1f}" font-size="11" text-anchor="end" fill="{G}">{yv:.2f}</text>')
        xv = 181.8 * k / 6
        x = RL + (RR - RL) * k / 6
        svg.append(f'<line x1="{x:.1f}" y1="{T}" x2="{x:.1f}" y2="{B}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{x:.1f}" y="{B+18}" font-size="11" text-anchor="middle" fill="{G}">{xv:.0f}</text>')
    for name in ("ORB-SLAM3", "VINS-Fusion"):
        d = data[name]
        ts = d["t"] - t0
        tmax = max(1e-9, ts[-1])
        pts = " ".join(f"{RL + (RR-RL)*tt/181.8:.1f},{sy(ee,0,emax):.1f}" for tt, ee in zip(ts, d["err"]))
        svg.append(f'<polyline points="{pts}" fill="none" stroke="{d["color"]}" stroke-width="1.8"/>')
        rmse = d["eval"]["ate_rmse_m"]
        y = sy(rmse, 0, emax)
        svg.append(f'<line x1="{RL}" y1="{y:.1f}" x2="{RR}" y2="{y:.1f}" stroke="{d["color"]}" stroke-dasharray="4 4" stroke-width="1.1"/>')
    svg.append(f'<text x="{RL}" y="{T-12}" font-size="12" font-weight="600" fill="#333">Position error vs time (matched samples; dashed = ATE RMSE)</text>')
    svg.append(f'<text x="{RL-44}" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 {RL-44} {(T+B)/2})">position error [m]</text>')
    svg.append(f'<text x="{(RL+RR)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">time since common window start [s]</text>')
    # annotations
    svg.append(f'<text x="{RL+10}" y="{T+22}" font-size="12" fill="{data["ORB-SLAM3"]["color"]}">ORB-SLAM3: RMSE {o["ate_rmse_m"]:.3f} m, max {o["ate_max_m"]:.3f} m, matched {o["n_matched"]}/{o["n_est_poses"]} poses ({o["coverage_fraction_of_gt_duration"]*100:.2f}% GT duration)</text>')
    svg.append(f'<text x="{RL+10}" y="{T+40}" font-size="12" fill="{data["VINS-Fusion"]["color"]}">VINS-Fusion: RMSE {v["ate_rmse_m"]:.3f} m, max {v["ate_max_m"]:.3f} m, matched {v["n_matched"]}/{v["n_est_poses"]} poses ({v["coverage_fraction_of_gt_duration"]*100:.2f}% GT duration)</text>')
    svg.append(f'<text x="24" y="{H-4}" font-size="10" fill="#777">Generated by scripts/plot_compare_eval.py from real ORB-SLAM3 f_MH01.txt + VINS-Fusion vio.csv + EuRoC GT. SE3 Umeyama alignment (no scale); common window 181.8 s.</text>')
    svg.append('</svg>')
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))
    print("wrote", OUT)
    print("ORB err first/last:", data["ORB-SLAM3"]["err"][0], data["ORB-SLAM3"]["err"][-1], "VINS err max:", data["VINS-Fusion"]["err"].max())


if __name__ == "__main__":
    main()
