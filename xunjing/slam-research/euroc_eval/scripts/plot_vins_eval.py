#!/usr/bin/env python3
"""Render a pure-SVG evaluation figure for the VINS-Fusion MH_01_easy run:
left: GT vs SE3-aligned VINS XY trajectory; right: position error vs time.
Reads GT csv + aligned TUM + eval.json (only for the matched window).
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
ALN = os.path.join(ROOT, "results", "vins_fusion", "vins_mh01_aligned_tum.txt")
EVJ = os.path.join(ROOT, "results", "vins_fusion", "eval.json")
OUT = os.path.join(ROOT, "results", "vins_fusion", "vins_mh01_eval.svg")

W, H = 1120, 470
L, R = 66, 560  # plot x ranges
T, B = 46, 400  # plot y ranges
G = "#888888"


def sx(x, xmin, xmax):
    return L + (x - xmin) / (xmax - xmin) * (R - L)


def sy(y, ymin, ymax):
    return B - (y - ymin) / (ymax - ymin) * (B - T)


def path(pts, xmin, xmax, ymin, ymax):
    return " ".join(f"{sx(x, xmin, xmax):.1f},{sy(y, ymin, ymax):.1f}" for x, y in pts)


def main():
    gt_t, gt_p, gt_q = ev.read_gt(GT)
    est_t, est_p, est_q = ev.read_tum(ALN)
    evj = json.load(open(EVJ, encoding="utf-8"))
    # match aligned est to GT for error-vs-time
    idx, dt, ok = ev.match_nearest(gt_t, est_t, 0.01)
    gt_m = gt_p[idx[ok]]
    err = np.linalg.norm(est_p[ok] - gt_m, axis=1)
    et = est_t[ok]
    t0 = gt_m[0, 0] * 0  # placeholder
    ts = et - et[0]
    xmin = min(gt_p[:, 0].min(), est_p[:, 0].min()) - 0.5
    xmax = max(gt_p[:, 0].max(), est_p[:, 0].max()) + 0.5
    ymin = min(gt_p[:, 1].min(), est_p[:, 1].min()) - 0.5
    ymax = max(gt_p[:, 1].max(), est_p[:, 1].max()) + 0.5
    emax = max(float(err.max()) * 1.12, 0.05)
    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif">')
    svg.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    svg.append(f'<text x="24" y="26" font-size="18" font-weight="700" fill="#111">EuRoC MH_01_easy · VINS-Fusion stereo+IMU · SE3-aligned ATE = {evj["ate_rmse_m"]:.3f} m</text>')
    # left plot frame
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
    svg.append(f'<text x="{(L+R)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">GT x [m] (aligned VINS x in same frame)</text>')
    svg.append(f'<text x="18" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 18 {(T+B)/2})">y [m]</text>')
    svg.append(f'<polyline points="{path(gt_p[:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="#234f8c" stroke-width="2.4" opacity="0.95"/>')
    svg.append(f'<polyline points="{path(est_p[:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="#e07b21" stroke-width="1.8" stroke-dasharray="5 3"/>')
    svg.append(f'<line x1="{L+10}" y1="{T+18}" x2="{L+38}" y2="{T+18}" stroke="#234f8c" stroke-width="2.4"/>')
    svg.append(f'<text x="{L+46}" y="{T+22}" font-size="12" fill="#333">Ground truth (state_groundtruth_estimate0, body frame)</text>')
    svg.append(f'<line x1="{L+10}" y1="{T+38}" x2="{L+38}" y2="{T+38}" stroke="#e07b21" stroke-width="1.8" stroke-dasharray="5 3"/>')
    svg.append(f'<text x="{L+46}" y="{T+42}" font-size="12" fill="#333">VINS-Fusion aligned (body/IMU frame, SE3)</text>')

    # right plot: ATE over time
    RL, RR = 680, 1090
    svg.append(f'<rect x="{RL}" y="{T}" width="{RR-RL}" height="{B-T}" fill="#fafafa" stroke="#ccc"/>')
    for k in range(6):
        yv = emax * k / 5
        y = sy(yv, 0, emax)
        svg.append(f'<line x1="{RL}" y1="{y:.1f}" x2="{RR}" y2="{y:.1f}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{RL-8}" y="{y+4:.1f}" font-size="11" text-anchor="end" fill="{G}">{yv:.2f}</text>')
        xv = ts[-1] * k / 5
        x = RL + (RR - RL) * k / 5
        svg.append(f'<line x1="{x:.1f}" y1="{T}" x2="{x:.1f}" y2="{B}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{x:.1f}" y="{B+18}" font-size="11" text-anchor="middle" fill="{G}">{xv:.0f}</text>')
    pts = " ".join(f"{RL + (RR-RL)*tt/ts[-1]:.1f},{sy(ee, 0, emax):.1f}" for tt, ee in zip(ts, err))
    svg.append(f'<polyline points="{pts}" fill="none" stroke="#b33a3a" stroke-width="1.8"/>')
    svg.append(f'<line x1="{RL}" y1="{sy(evj["ate_rmse_m"],0,emax):.1f}" x2="{RR}" y2="{sy(evj["ate_rmse_m"],0,emax):.1f}" stroke="#555" stroke-dasharray="4 4" stroke-width="1.2"/>')
    svg.append(f'<text x="{RR-6}" y="{sy(evj["ate_rmse_m"],0,emax)-6:.1f}" font-size="11" text-anchor="end" fill="#333">ATE RMSE {evj["ate_rmse_m"]:.3f} m</text>')
    svg.append(f'<text x="{RL-42}" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 {RL-42} {(T+B)/2})">position error [m]</text>')
    svg.append(f'<text x="{(RL+RR)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">time since first matched pose [s]</text>')
    svg.append(f'<text x="{RL}" y="{T-12}" font-size="12" font-weight="600" fill="#333">Position error vs time (matched {int(ok.sum())} poses, coverage {evj["coverage_fraction_of_gt_duration"]*100:.2f}% of GT duration)</text>')
    svg.append(f'<text x="24" y="{H-4}" font-size="10" fill="#777">Generated by scripts/plot_vins_eval.py from real VINS-Fusion vio.csv + EuRoC GT. SE3 Umeyama alignment (no scale).</text>')
    svg.append('</svg>')
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))
    print("wrote", OUT, "points", len(est_p), "matched", int(ok.sum()))


if __name__ == "__main__":
    main()
