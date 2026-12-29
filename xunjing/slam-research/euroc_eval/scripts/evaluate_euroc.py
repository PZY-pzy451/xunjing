#!/usr/bin/env python3
"""Unified EuRoC MH_01_easy trajectory evaluator (numpy only).

Supported estimate formats
  * TUM text:   t tx ty tz qx qy qz qw   (timestamps s or ns auto-detected; ORB-SLAM3 output)
  * VINS csv:   t_ns,px,py,pz,qw,qx,qy,qz,vx,vy,vz   (VINS-Fusion vio.csv, body/IMU frame)
Ground truth
  * EuRoC state_groundtruth_estimate0/data.csv: t_ns, px,py,pz, qw,qx,qy,qz, vx,vy,vz, ...
Both baselines output body (IMU) frame poses in their own arbitrary world frame, so we
apply a global SE3 alignment (Umeyama, no scale) estimated on matched positions, exactly
the standard ATE protocol (evo_ape -a --align). Scale from an unconstrained Sim3 alignment
is reported for diagnostics but NOT used for the headline ATE.

Metrics: ATE RMSE/mean/median/std/max, rotation error after SE3 alignment, RPE for
dt=0.1/0.5/1.0 s, matched coverage, time segment ATE, path lengths, divergence flag.
"""
import argparse
import json
import math
import os
import sys

import numpy as np


def read_gt(path):
    ts, ps, qs = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) < 8:
                continue
            t = float(parts[0])
            p = [float(x) for x in parts[1:4]]
            qw, qx, qy, qz = [float(x) for x in parts[4:8]]
            ts.append(t)
            ps.append(p)
            qs.append([qx, qy, qz, qw])
    t = np.asarray(ts, dtype=np.float64)
    if t.size == 0:
        raise SystemExit(f"no GT rows in {path}")
    if np.median(t) > 1e11:
        t = t / 1e9
    return t, np.asarray(ps, dtype=np.float64), np.asarray(qs, dtype=np.float64)


def read_tum(path):
    ts, ps, qs = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) < 8:
                continue
            try:
                vals = [float(x) for x in parts[:8]]
            except ValueError:
                continue
            ts.append(vals[0])
            ps.append(vals[1:4])
            qs.append(vals[4:8])  # xyzw
    t = np.asarray(ts, dtype=np.float64)
    if t.size and np.median(t) > 1e11:
        t = t / 1e9
    return t, np.asarray(ps, dtype=np.float64), np.asarray(qs, dtype=np.float64)


def read_vins_csv(path):
    ts, ps, qs = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.replace(",", " ").split()
            if len(parts) < 8:
                continue
            try:
                vals = [float(x) for x in parts]
            except ValueError:
                continue
            t = vals[0]
            if t > 1e11:
                t = t / 1e9
            ts.append(t)
            ps.append(vals[1:4])
            qw, qx, qy, qz = vals[4:8]
            qs.append([qx, qy, qz, qw])
    return np.asarray(ts, dtype=np.float64), np.asarray(ps, dtype=np.float64), np.asarray(qs, dtype=np.float64)


def auto_read_est(path, fmt="auto"):
    if fmt == "auto":
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            first = ""
            for line in f:
                s = line.strip()
                if s and not s.startswith("#"):
                    first = s
                    break
        nfields = len(first.replace(",", " ").split())
        fmt = "vins" if ("," in first and nfields == 11) else "tum"
        if "," in first and nfields > 11:
            fmt = "vins"
    return (read_vins_csv(path) if fmt == "vins" else read_tum(path)), fmt


def quat_to_rot(q):
    # q: (..., 4) xyzw
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    q = q / np.where(n > 0, n, 1.0)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3), dtype=np.float64)
    R[..., 0, 0] = 1 - 2 * (y * y + z * z)
    R[..., 0, 1] = 2 * (x * y - z * w)
    R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w)
    R[..., 1, 1] = 1 - 2 * (x * x + z * z)
    R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w)
    R[..., 2, 1] = 2 * (y * z + x * w)
    R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def rot_angle_deg(R):
    # R: (...,3,3)
    c = (np.trace(R, axis1=-2, axis2=-1) - 1.0) / 2.0
    c = np.clip(c, -1.0, 1.0)
    return np.degrees(np.arccos(c))


def umeyama(src, dst, with_scale=False):
    """Return (s, R, t) aligning src -> dst: dst ~= s R src + t."""
    n = src.shape[0]
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    X = src - mu_s
    Y = dst - mu_d
    C = (Y.T @ X) / n
    U, D, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1.0
    R = U @ S @ Vt
    var_s = float((X ** 2).sum() / n)
    s = float(np.trace(np.diag(D) @ S) / var_s) if with_scale and var_s > 0 else 1.0
    t = mu_d - s * (R @ mu_s)
    return s, R, t


def rmse(x):
    x = np.asarray(x, dtype=np.float64)
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else float("nan")


def stats(a):
    a = np.asarray(a, dtype=np.float64)
    if a.size == 0:
        return {"n": 0}
    return {"n": int(a.size), "mean": float(np.mean(a)), "median": float(np.median(a)),
            "std": float(np.std(a)), "min": float(np.min(a)), "max": float(np.max(a)),
            "p95": float(np.percentile(a, 95))}


def match_nearest(gt_t, est_t, max_dt):
    """For each est timestamp, nearest GT index within max_dt; returns gt_idx, dt."""
    est_t = np.asarray(est_t)
    gt_t = np.asarray(gt_t)
    idx = np.searchsorted(gt_t, est_t)
    idx = np.clip(idx, 1, len(gt_t) - 1)
    left = idx - 1
    right = idx
    dl = np.abs(est_t - gt_t[left])
    dr = np.abs(gt_t[right] - est_t)
    nearest = np.where(dl <= dr, left, right)
    dt = est_t - gt_t[nearest]
    ok = np.abs(dt) <= max_dt
    return nearest, dt, ok


def rpe_metric(est_t, est_p, est_R, gt_t, gt_p, gt_R, delta, tol=0.03):
    # For each matched pose i find j whose timestamp is nearest t_i+delta (must be >i).
    idx = np.searchsorted(est_t, est_t + delta)
    j = np.clip(idx, 1, len(est_t) - 1)
    jl = j - 1
    ok_j = (j > np.arange(len(est_t))) & (j < len(est_t))
    # choose whichever of j / jl is closer to t_i+delta and still > i
    cand_l = jl
    use_l = np.abs(est_t[cand_l] - (est_t + delta)) < np.abs(est_t[j] - (est_t + delta))
    use_l &= cand_l > np.arange(len(est_t))
    jj = np.where(use_l, cand_l, j)
    valid = ok_j & (jj > np.arange(len(est_t)))
    valid &= np.abs((est_t[jj] - est_t) - delta) <= tol
    valid &= jj < len(est_t)
    e_te, e_Re, g_tg, g_Rg = [], [], [], []
    for i in np.where(valid)[0]:
        k = int(jj[i])
        dRe = est_R[i].T @ est_R[k]
        dte = est_R[i].T @ (est_p[k] - est_p[i])
        dRg = gt_R[i].T @ gt_R[k]
        dtg = gt_R[i].T @ (gt_p[k] - gt_p[i])
        E_R = dRg.T @ dRe
        E_t = dRg.T @ (dte - dtg)
        e_te.append(float(np.linalg.norm(E_t)))
        e_Re.append(float(rot_angle_deg(E_R)))
    e_te = np.asarray(e_te)
    e_Re = np.asarray(e_Re)
    return {"delta_s": delta, "tol_s": tol, "n_pairs": int(e_te.size),
            "trans_rmse_m": rmse(e_te), "trans_mean_m": float(np.mean(e_te)) if e_te.size else None,
            "trans_max_m": float(np.max(e_te)) if e_te.size else None,
            "rot_rmse_deg": rmse(e_Re), "rot_mean_deg": float(np.mean(e_Re)) if e_Re.size else None}


def align_eval(gt_t, gt_p, gt_q, est_t, est_p, est_q, max_dt=0.01):
    gt_idx, dt, ok = match_nearest(gt_t, est_t, max_dt)
    n_est = int(len(est_t))
    n_m = int(ok.sum())
    if n_m < 3:
        return {"n_est_poses": n_est, "n_matched": n_m, "match_tolerance_s": max_dt,
                "error": "fewer than 3 matched poses; cannot align/evaluate"}
    e_t, e_p, e_q = est_t[ok], est_p[ok], est_q[ok]
    g_t, g_p, g_q = gt_t[gt_idx[ok]], gt_p[gt_idx[ok]], gt_q[gt_idx[ok]]
    # sort by time (dedupe kept last already)
    e_R = quat_to_rot(e_q)
    g_R = quat_to_rot(g_q)
    # SE3 alignment (no scale)
    s1, R1, t1 = umeyama(e_p, g_p, with_scale=False)
    p_al = (R1 @ e_p.T).T + t1
    R_al = R1[None, :, :] @ e_R
    err_vec = p_al - g_p
    err = np.linalg.norm(err_vec, axis=1)
    ang = rot_angle_deg(np.transpose(g_R, (0, 2, 1)) @ R_al)
    s_sim, R_sim, t_sim = umeyama(e_p, g_p, with_scale=True)
    p_sim = s_sim * (R_sim @ e_p.T).T + t_sim
    err_sim = np.linalg.norm(p_sim - g_p, axis=1)
    # RPE on raw poses (alignment invariant)
    rpes = {}
    for d in (0.1, 0.5, 1.0):
        rpes[f"{d:.1f}s"] = rpe_metric(e_t, e_p, e_R, g_t, g_p, g_R, d)
    # time quartile segments of the matched interval
    segs = []
    t0, t1 = float(e_t[0]), float(e_t[-1])
    if t1 > t0 and n_m >= 8:
        edges = np.linspace(t0, t1, 5)
        for k in range(4):
            sel = (e_t >= edges[k]) & (e_t <= edges[k + 1] if k == 3 else e_t < edges[k + 1])
            if sel.sum() >= 2:
                segs.append({"segment": k + 1, "t_start": float(edges[k]), "t_end": float(edges[k + 1]),
                             "n": int(sel.sum()), "ate_rmse_m": rmse(err[sel]),
                             "ate_max_m": float(err[sel].max())})
    # path lengths (aligned estimate vs gt)
    def plen(p):
        return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else 0.0
    gt_dur = float(gt_t[-1] - gt_t[0])
    got_span = t1 - t0
    out = {
        "n_est_poses": n_est, "n_matched": n_m, "match_tolerance_s": max_dt,
        "est_time_span_s": [t0, t1], "est_duration_s": got_span,
        "gt_full_span_s": [float(gt_t[0]), float(gt_t[-1])], "gt_full_duration_s": gt_dur,
        "first_pose_delay_vs_gt_start_s": float(t0 - gt_t[0]),
        "coverage_fraction_of_gt_duration": round(got_span / gt_dur, 5) if gt_dur > 0 else None,
        "alignment": "SE3 Umeyama (no scale), est -> gt (standard ATE)",
        "ate_rmse_m": rmse(err), "ate_mean_m": float(err.mean()), "ate_median_m": float(np.median(err)),
        "ate_std_m": float(err.std()), "ate_max_m": float(err.max()), "ate_min_m": float(err.min()),
        "ate_p95_m": float(np.percentile(err, 95)),
        "ate_fraction_lt_0.1m": float((err < 0.1).mean()), "ate_fraction_lt_0.2m": float((err < 0.2).mean()),
        "ate_fraction_lt_0.5m": float((err < 0.5).mean()),
        "late_segment_ate_rmse_m": segs[-1]["ate_rmse_m"] if segs else None,
        "sim3_scale_diagnostic": float(s_sim), "ate_rmse_sim3_m": rmse(err_sim),
        "translation_bias_after_se3_m": [float(x) for x in err_vec.mean(axis=0)],
        "rot_rmse_deg": rmse(ang), "rot_mean_deg": float(ang.mean()), "rot_median_deg": float(np.median(ang)),
        "rot_max_deg": float(ang.max()), "rot_p95_deg": float(np.percentile(ang, 95)),
        "rpe": rpes, "segments": segs,
        "path_length_gt_m": plen(g_p), "path_length_est_aligned_m": plen(p_al),
        "gt_bounds_min": [float(x) for x in g_p.min(axis=0)], "gt_bounds_max": [float(x) for x in g_p.max(axis=0)],
        "est_aligned_bounds_min": [float(x) for x in p_al.min(axis=0)],
        "est_aligned_bounds_max": [float(x) for x in p_al.max(axis=0)],
        "diverged_flag": bool(rmse(err) > 1.0 or float(err.max()) > 5.0),
    }
    aligned = np.column_stack([e_t, p_al, np.array([0] * len(e_t))])  # placeholder; real tum written separately
    return out, (e_t, p_al, R_al, p_al - g_p, e_R, g_t, g_p, g_R)


def write_tum(path, t, p, R):
    # R -> quaternion xyzw
    q = np.empty((len(t), 4))
    tr = np.trace(R, axis1=1, axis2=2)
    # robust matrix->quat (Shepperd)
    for i in range(len(t)):
        m = R[i]
        if tr[i] > 0:
            s = math.sqrt(tr[i] + 1.0) * 2
            w = 0.25 * s
            x = (m[2, 1] - m[1, 2]) / s
            y = (m[0, 2] - m[2, 0]) / s
            z = (m[1, 0] - m[0, 1]) / s
        elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
            s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
            w = (m[2, 1] - m[1, 2]) / s
            x = 0.25 * s
            y = (m[0, 1] + m[1, 0]) / s
            z = (m[0, 2] + m[2, 0]) / s
        elif m[1, 1] > m[2, 2]:
            s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
            w = (m[0, 2] - m[2, 0]) / s
            x = (m[0, 1] + m[1, 0]) / s
            y = 0.25 * s
            z = (m[1, 2] + m[2, 1]) / s
        else:
            s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
            w = (m[1, 0] - m[0, 1]) / s
            x = (m[0, 2] + m[2, 0]) / s
            y = (m[1, 2] + m[2, 1]) / s
            z = 0.25 * s
        q[i] = [x, y, z, w]
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("# timestamp tx ty tz qx qy qz qw  (SE3-aligned estimate, body/IMU frame, TUM)\n")
        for i in range(len(t)):
            f.write(f"{t[i]:.9f} {p[i,0]:.9f} {p[i,1]:.9f} {p[i,2]:.9f} {q[i,0]:.9f} {q[i,1]:.9f} {q[i,2]:.9f} {q[i,3]:.9f}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True)
    ap.add_argument("--est", required=True)
    ap.add_argument("--format", default="auto", choices=["auto", "tum", "vins"])
    ap.add_argument("--max-dt", type=float, default=0.01)
    ap.add_argument("--out-json", default=None)
    ap.add_argument("--out-aligned-tum", default=None)
    ap.add_argument("--method", default="unknown")
    args = ap.parse_args()

    gt_t, gt_p, gt_q = read_gt(args.gt)
    # sanity: units norm
    qn = np.linalg.norm(gt_q, axis=1)
    assert np.all(np.abs(qn - 1.0) < 2e-2), f"GT quaternion norms not unit: {qn.min()}..{qn.max()}"
    (est_t, est_p, est_q), fmt = auto_read_est(args.est, args.format)
    # sort by time, dedupe timestamps (keep last)
    order = np.argsort(est_t, kind="stable")
    est_t, est_p, est_q = est_t[order], est_p[order], est_q[order]
    if len(est_t) > 1:
        keep = np.r_[np.diff(est_t) > 1e-9, True]
        est_t, est_p, est_q = est_t[keep], est_p[keep], est_q[keep]
    res, data = align_eval(gt_t, gt_p, gt_q, est_t, est_p, est_q, args.max_dt)
    out = {"method": args.method, "est_file": args.est, "gt_file": args.gt,
           "est_format_detected": fmt, **res}
    if args.out_aligned_tum and "error" not in res:
        e_t, p_al, R_al = data[0], data[1], data[2]
        write_tum(args.out_aligned_tum, e_t, p_al, R_al)
        out["aligned_tum_file"] = args.out_aligned_tum
    print(json.dumps(out, indent=2, ensure_ascii=False))
    if args.out_json:
        os.makedirs(os.path.dirname(os.path.abspath(args.out_json)), exist_ok=True)
        with open(args.out_json, "w", encoding="utf-8") as f:
            json.dump(out, f, indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
