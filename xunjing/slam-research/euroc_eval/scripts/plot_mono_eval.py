#!/usr/bin/env python3
"""task-16: ORB-SLAM3 mono (Sim3-aligned, camera->body) vs ORB-SLAM3 stereo-inertial
(SE3-aligned) on EuRoC MH_01_easy. Pure SVG; PN G preview made separately via Edge.
Left: GT + both aligned trajectories in XY; right: position error vs time.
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
MONO = os.path.join(ROOT, "results", "orbslam3_mono", "mono_mh01_aligned_tum.txt")
STEREO = os.path.join(ROOT, "results", "orbslam3", "orbslam3_mh01_aligned_tum.txt")
OUT = os.path.join(ROOT, "results", "orbslam3_mono", "mono_vs_stereo_mh01.svg")

W, H = 1220, 510
L, R = 66, 580
T, B = 56, 420
G = "#888888"
COL = {"mono": "#7c3aed", "stereo": "#14845e"}


def main():
    gt_t, gt_p, gt_q = ev.read_gt(GT)
    data = {}
    for name, path in (("mono", MONO), ("stereo", STEREO)):
        t, p, q = ev.read_tum(path)
        idx, dt, ok = ev.match_nearest(gt_t, t, 0.01)
        err = np.linalg.norm(p[ok] - gt_p[idx[ok]], axis=1)
        eval_dir = os.path.dirname(path)
        evj = json.load(open(os.path.join(eval_dir, "eval.json"), encoding="utf-8"))
        data[name] = {"t": t, "p": p, "err": err, "mt": t[ok], "eval": evj}
    t0 = max(data["mono"]["mt"][0], data["stereo"]["mt"][0])
    me = data["mono"]["eval"]
    se = data["stereo"]["eval"]

    def sx(x, xmin, xmax):
        return L + (x - xmin) / (xmax - xmin) * (R - L)

    def sy(y, ymin, ymax):
        return B - (y - ymin) / (ymax - ymin) * (B - T)

    def path(pts, xmin, xmax, ymin, ymax):
        return " ".join(f"{sx(x, xmin, xmax):.1f},{sy(y, ymin, ymax):.1f}" for x, y in pts)

    allp = [gt_p[:, :2]] + [data[k]["p"][:, :2] for k in data]
    xmin = min(a[:, 0].min() for a in allp) - 0.5
    xmax = max(a[:, 0].max() for a in allp) + 0.5
    ymin = min(a[:, 1].min() for a in allp) - 0.5
    ymax = max(a[:, 1].max() for a in allp) + 0.5

    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif">')
    svg.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    svg.append(f'<text x="24" y="26" font-size="18" font-weight="700" fill="#111">EuRoC MH_01_easy · ORB-SLAM3 mono (no IMU) vs ORB-SLAM3 stereo-inertial · ATE RMSE: {me["ate_rmse_m"]:.3f} m (Sim3) vs {se["ate_rmse_m"]:.3f} m (SE3)</text>')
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
    svg.append(f'<text x="{(L+R)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">x [m] (aligned estimates in GT body frame)</text>')
    svg.append(f'<text x="18" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 18 {(T+B)/2})">y [m]</text>')
    svg.append(f'<polyline points="{path(gt_p[:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="#234f8c" stroke-width="2.6" opacity="0.95"/>')
    svg.append(f'<polyline points="{path(data["stereo"]["p"][:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="{COL["stereo"]}" stroke-width="1.8" opacity="0.95"/>')
    svg.append(f'<polyline points="{path(data["mono"]["p"][:, :2], xmin, xmax, ymin, ymax)}" fill="none" stroke="{COL["mono"]}" stroke-width="1.8" stroke-dasharray="6 3"/>')
    svg.append(f'<rect x="{L+4}" y="{T+4}" width="378" height="66" rx="4" fill="#ffffff" opacity="0.88"/>')
    ly = T + 18
    for label, color, dash in [("Ground truth (body frame)", "#234f8c", False),
                               (f'ORB-SLAM3 stereo-inertial (SE3 ATE {se["ate_rmse_m"]:.3f} m)', COL["stereo"], False),
                               (f'ORB-SLAM3 mono no IMU (Sim3 ATE {me["ate_rmse_m"]:.3f} m)', COL["mono"], True)]:
        svg.append(f'<line x1="{L+10}" y1="{ly}" x2="{L+38}" y2="{ly}" stroke="{color}" stroke-width="2.3" ' + ('stroke-dasharray="6 3"' if dash else '') + '/>')
        svg.append(f'<text x="{L+46}" y="{ly+4}" font-size="12" fill="#333">{label}</text>')
        ly += 20

    RL, RR = 690, 1170
    emax = 0.42
    svg.append(f'<rect x="{RL}" y="{T}" width="{RR-RL}" height="{B-T}" fill="#fafafa" stroke="#ccc"/>')
    for k in range(7):
        yv = emax * k / 6
        y = sy(yv, 0, emax)
        svg.append(f'<line x1="{RL}" y1="{y:.1f}" x2="{RR}" y2="{y:.1f}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{RL-8}" y="{y+4:.1f}" font-size="11" text-anchor="end" fill="{G}">{yv:.2f}</text>')
        xv = 181.85 * k / 6
        x = RL + (RR - RL) * k / 6
        svg.append(f'<line x1="{x:.1f}" y1="{T}" x2="{x:.1f}" y2="{B}" stroke="#e5e5e5"/>')
        svg.append(f'<text x="{x:.1f}" y="{B+18}" font-size="11" text-anchor="middle" fill="{G}">{xv:.0f}</text>')
    for name in ("stereo", "mono"):
        d = data[name]
        ts = d["mt"] - t0
        pts = " ".join(f"{RL + (RR-RL)*tt/181.85:.1f},{sy(ee,0,emax):.1f}" for tt, ee in zip(ts, d["err"]))
        svg.append(f'<polyline points="{pts}" fill="none" stroke="{COL[name]}" stroke-width="1.8"/>')
        y = sy(d["eval"]["ate_rmse_m"], 0, emax)
        svg.append(f'<line x1="{RL}" y1="{y:.1f}" x2="{RR}" y2="{y:.1f}" stroke="{COL[name]}" stroke-dasharray="4 4" stroke-width="1.1"/>')
    svg.append(f'<text x="{RL}" y="{T-12}" font-size="12" font-weight="600" fill="#333">Position error vs time (matched samples; dashed = ATE RMSE)</text>')
    svg.append(f'<text x="{RL-44}" y="{(T+B)/2}" font-size="12" text-anchor="middle" fill="#333" transform="rotate(-90 {RL-44} {(T+B)/2})">position error [m]</text>')
    svg.append(f'<text x="{(RL+RR)/2}" y="{H-18}" font-size="12" text-anchor="middle" fill="#333">time since common matched-window start [s]</text>')
    svg.append(f'<text x="{RL+10}" y="{T+22}" font-size="12" fill="{COL["stereo"]}">stereo-inertial: RMSE {se["ate_rmse_m"]:.3f} m, max {se["ate_max_m"]:.3f} m, 3638/3678 matched, 99.97% GT</text>')
    svg.append(f'<text x="{RL+10}" y="{T+40}" font-size="12" fill="{COL["mono"]}">mono (Sim3): RMSE {me["ate_rmse_m"]:.3f} m, max {me["ate_max_m"]:.3f} m, 3638/3679 matched, 99.97% GT</text>')
    svg.append(f'<text x="24" y="{H-4}" font-size="10" fill="#777">Generated by scripts/plot_mono_eval.py from real f_MH01.txt outputs + EuRoC GT. Mono: Sim3 Umeyama, T_wb = T_wc * inv(T_b_c0); stereo: SE3 Umeyama. Different configs: mono cam0 only 600x350, no IMU; stereo 752x480 + IMU.</text>')
    svg.append('</svg>')
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))
    print("wrote", OUT)
    print("mono err median/max:", np.median(data["mono"]["err"]), data["mono"]["err"].max(), "| stereo:", np.median(data["stereo"]["err"]), data["stereo"]["err"].max())


if __name__ == "__main__":
    main()
