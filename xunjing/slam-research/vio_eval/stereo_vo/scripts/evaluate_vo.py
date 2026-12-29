#!/usr/bin/env python3
"""Evaluate a self-developed VO camera trajectory against Isaac P0 / EuRoC GT.

Own implementation (numpy only): SE3 Umeyama alignment (no scale), ATE,
rotation error, RPE at fixed time deltas, terminal error, path lengths.

GT body/IMU pose is converted to the camera optical frame using calib_used:
    T_WC_gt = T_WB_gt * T_BS * T_rect^{-1}
where T_BS is the raw cam0 -> body extrinsics (calib_used R_BS,t_BS) and R1
is the raw->rectified left camera rotation (identity for Isaac; stereoRectify
R1 for EuRoC).  Translation part: p_wc = p_wb + R_wb t_BS; rotation:
R_wc = R_wb R_BS R1^T.

Usage:
  evaluate_vo.py --dataset isaac|euroc --data-root DIR --traj TUM
                 --calib calib_used.json --out metrics.json [--aligned-tum OUT]
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

TOL = {"isaac": 0.004, "euroc": 0.011}


def quat_xyzw_to_R(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ], dtype=float)


def quat_wxyz_to_R(qw, qx, qy, qz):
    return quat_xyzw_to_R(qx, qy, qz, qw)


def rot_angle_deg(R):
    c = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    return math.degrees(math.acos(c))


def load_gt(dataset, root):
    """Return (t_sec sorted array, p (N,3), R (N,3,3)) of the body/IMU pose."""
    if dataset == "isaac":
        ts, ps, Rs = [], [], []
        with open(os.path.join(root, "gt.csv"), "r") as f:
            rd = csv.DictReader(f)
            for row in rd:
                ts.append(int(row["timestamp_ns"]) * 1e-9)
                ps.append([float(row["tx"]), float(row["ty"]), float(row["tz"])])
                Rs.append(quat_xyzw_to_R(float(row["qx"]), float(row["qy"]), float(row["qz"]),
                                         float(row["qw"])))
    elif dataset == "euroc":
        path = os.path.join(root, "state_groundtruth_estimate0", "data.csv")
        ts, ps, Rs = [], [], []
        with open(path, "r") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                v = [float(x) for x in line.split(",")]
                ts.append(int(round(v[0])) * 1e-9)
                ps.append([v[1], v[2], v[3]])
                Rs.append(quat_wxyz_to_R(v[4], v[5], v[6], v[7]))
    else:
        raise SystemExit("unknown dataset " + dataset)
    order = np.argsort(ts)
    return np.array(ts)[order], np.array(ps)[order], np.array(Rs)[order]


def load_est(traj_path):
    ts, ps, Rs = [], [], []
    with open(traj_path, "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            v = [float(x) for x in line.split()]
            if len(v) < 8:
                continue
            ts.append(v[0])
            ps.append([v[1], v[2], v[3]])
            Rs.append(quat_xyzw_to_R(v[4], v[5], v[6], v[7]))
    order = np.argsort(ts)
    return np.array(ts)[order], np.array(ps)[order], np.array(Rs)[order]


def umeyama_se3(est, gt):
    """R,t aligning est -> gt (no scale)."""
    mu_e = est.mean(axis=0)
    mu_g = gt.mean(axis=0)
    Xe = est - mu_e
    Xg = gt - mu_g
    H = Xe.T @ Xg
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    R = Vt.T @ D @ U.T
    t = mu_g - R @ mu_e
    # Sim3 diagnostic scale
    var_e = (Xe ** 2).sum() / len(est)
    s = float(np.trace(np.diag(S) @ D) / var_e) if var_e > 0 else 1.0
    return R, t, s


def rpe(ts, p_gt, R_gt, p_est, R_est, dt, tol=0.03):
    """Fixed-time-delta RPE on matched, aligned trajectories."""
    trans_errs, rot_errs = [], []
    n = len(ts)
    j = 0
    for i in range(n):
        target = ts[i] + dt
        j = max(j, i + 1)
        while j < n and ts[j] < target - tol:
            j += 1
        if j >= n:
            break
        if abs((ts[j] - ts[i]) - dt) > tol:
            continue
        # relative pose in frame i: T_i^-1 T_j
        t_g = R_gt[i].T @ (p_gt[j] - p_gt[i])
        R_g = R_gt[i].T @ R_gt[j]
        t_e = R_est[i].T @ (p_est[j] - p_est[i])
        R_e = R_est[i].T @ R_est[j]
        trans_errs.append(float(np.linalg.norm(t_e - t_g)))
        rot_errs.append(rot_angle_deg(R_g.T @ R_e))
    if not trans_errs:
        return {"delta_s": dt, "n_pairs": 0}
    te = np.array(trans_errs)
    re = np.array(rot_errs)
    return {
        "delta_s": dt, "tol_s": tol, "n_pairs": int(len(te)),
        "trans_rmse_m": float(np.sqrt(np.mean(te ** 2))),
        "trans_mean_m": float(te.mean()), "trans_max_m": float(te.max()),
        "rot_rmse_deg": float(np.sqrt(np.mean(re ** 2))),
        "rot_mean_deg": float(re.mean()),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True, choices=["isaac", "euroc"])
    ap.add_argument("--data-root", required=True)
    ap.add_argument("--traj", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--aligned-tum", default="")
    ap.add_argument("--method", default="self-developed stereo feature-reprojection VO")
    args = ap.parse_args()

    cal = json.load(open(args.calib))
    R_BS = np.array(cal["R_BS"], dtype=float)
    t_BS = np.array(cal["t_BS"], dtype=float)
    R1 = np.array(cal["R1"], dtype=float)

    t_gt, p_gt_body, R_gt_body = load_gt(args.dataset, args.data_root)
    # GT camera optical pose: T_WC = T_WB * T_BS * T_rect^{-1}
    p_gt = p_gt_body + np.einsum("nij,j->ni", R_gt_body, t_BS)
    R_gt = np.einsum("nij,jk,kl->nil", R_gt_body, R_BS, R1.T)

    t_est, p_est, R_est = load_est(args.traj)
    tol = TOL[args.dataset]

    # nearest-GT matching
    idx = np.searchsorted(t_gt, t_est)
    idx = np.clip(idx, 0, len(t_gt) - 1)
    best = idx.copy()
    for k in range(len(t_est)):
        cand = []
        if idx[k] > 0:
            cand.append(idx[k] - 1)
        cand.append(idx[k])
        if idx[k] + 1 < len(t_gt):
            cand.append(idx[k] + 1)
        best[k] = min(cand, key=lambda j: abs(t_gt[j] - t_est[k]))
    dt_match = np.abs(t_gt[best] - t_est)
    ok = dt_match <= tol
    n_est = len(t_est)
    n_match = int(ok.sum())
    if n_match < 3:
        raise SystemExit(f"too few matches: {n_match}/{n_est}")

    te = t_est[ok]
    pe = p_est[ok]
    Re = R_est[ok]
    pg = p_gt[best[ok]]
    Rg = R_gt[best[ok]]

    R_al, t_al, sim3_scale = umeyama_se3(pe, pg)
    pe_al = (R_al @ pe.T).T + t_al
    Re_al = np.einsum("ij,njk->nik", R_al, Re)

    pos_err = np.linalg.norm(pe_al - pg, axis=1)
    rot_err = np.array([rot_angle_deg(Rg[k].T @ Re_al[k]) for k in range(len(te))])

    # Orientation-anchored secondary alignment: rotation fixed by the first
    # matched pose (R_align = R_gt[0] R_est[0]^T), translation by mean offset.
    # On near-straight Isaac P0 trajectories the position-only Umeyama rotation
    # about the line of motion is unobservable; this secondary rotation error
    # avoids reporting an arbitrary roll.
    R_ao = Rg[0] @ Re[0].T
    pe_ao = (R_ao @ pe.T).T
    t_ao = (pg - pe_ao).mean(axis=0)
    pe_ao = pe_ao + t_ao
    Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
    pos_err_ao = np.linalg.norm(pe_ao - pg, axis=1)
    rot_err_ao = np.array([rot_angle_deg(Rg[k].T @ Re_ao[k]) for k in range(len(te))])
    # collinearity of the GT camera-centre path (2nd singular value / 1st)
    Xc = pg - pg.mean(axis=0)
    sv = np.linalg.svd(Xc, compute_uv=False)
    collinearity = float(sv[1] / sv[0]) if sv[0] > 0 else 0.0
    sim3_reliable = bool(collinearity > 0.03)

    # Sim3 diagnostic ATE (scale + rotation + translation) -- only meaningful
    # for non-degenerate (non-collinear) trajectories.
    mu_e = pe.mean(axis=0)
    mu_g = pg.mean(axis=0)
    Xe = pe - mu_e
    Xg = pg - mu_g
    H = Xe.T @ Xg
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    R_s = Vt.T @ D @ U.T
    s = float(np.trace(np.diag(S) @ D) / max(1e-12, (Xe ** 2).sum()))
    t_s = mu_g - s * R_s @ mu_e
    pe_sim3 = s * (R_s @ pe.T).T + t_s
    ate_sim3 = float(np.sqrt(np.mean(np.sum((pe_sim3 - pg) ** 2, axis=1))))

    gt_path = float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1)))
    est_path = float(np.sum(np.linalg.norm(np.diff(pe_al, axis=0), axis=1)))

    rpe_05 = rpe(te, pg, Rg, pe_al, Re_al, 0.5)
    rpe_10 = rpe(te, pg, Rg, pe_al, Re_al, 1.0)

    metrics = {
        "method": args.method,
        "dataset": args.dataset,
        "imu_fused": False,
        "traj_file": args.traj,
        "n_est_poses": int(n_est),
        "n_matched": int(n_match),
        "match_tolerance_s": tol,
        "coverage_fraction": float(n_match / n_est),
        "est_time_span_s": [float(t_est[0]), float(t_est[-1])],
        "est_duration_s": float(t_est[-1] - t_est[0]),
        "first_pose_delay_vs_gt_start_s": float(t_est[0] - t_gt[0]),
        "alignment": "SE3 Umeyama (no scale), est camera trajectory -> GT camera trajectory",
        "ate_rmse_m": float(np.sqrt(np.mean(pos_err ** 2))),
        "ate_mean_m": float(pos_err.mean()),
        "ate_median_m": float(np.median(pos_err)),
        "ate_std_m": float(pos_err.std()),
        "ate_min_m": float(pos_err.min()),
        "ate_p95_m": float(np.percentile(pos_err, 95)),
        "ate_max_m": float(pos_err.max()),
        "terminal_error_m": float(pos_err[-1]),
        "ate_rmse_orientation_anchored_m": float(np.sqrt(np.mean(pos_err_ao ** 2))),
        "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_err_ao ** 2))),
        "rot_max_deg_orientation_anchored": float(rot_err_ao.max()),
        "path_collinearity_diagnostic": collinearity,
        "sim3_scale_reliable": sim3_reliable,
        "ate_rmse_sim3_m": ate_sim3 if sim3_reliable else None,
        "sim3_scale_diagnostic": s if sim3_reliable else None,
        "rot_rmse_deg": float(np.sqrt(np.mean(rot_err ** 2))),
        "rot_mean_deg": float(rot_err.mean()),
        "rot_median_deg": float(np.median(rot_err)),
        "rot_max_deg": float(rot_err.max()),
        "rpe_0.5s": rpe_05,
        "rpe_1.0s": rpe_10,
        "rpe_0.5s_trans_rmse_m": rpe_05.get("trans_rmse_m", 0.0),
        "rpe_0.5s_rot_rmse_deg": rpe_05.get("rot_rmse_deg", 0.0),
        "rpe_1.0s_trans_rmse_m": rpe_10.get("trans_rmse_m", 0.0),
        "rpe_1.0s_rot_rmse_deg": rpe_10.get("rot_rmse_deg", 0.0),
        "late_quarter_ate_rmse_m": float(np.sqrt(np.mean(pos_err[int(0.75 * len(pos_err)):] ** 2))),
        "gt_path_length_m": gt_path,
        "est_path_length_m": est_path,
        "diverged_flag": bool(np.sqrt(np.mean(pos_err ** 2)) > 1.5 or pos_err.max() > 5.0),
    }
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w") as f:
        json.dump(metrics, f, indent=2)

    if args.aligned_tum:
        with open(args.aligned_tum, "w") as f:
            for k in range(len(te)):
                # aligned camera pose (TUM)
                R = Re_al[k]
                # rotation matrix -> quaternion (x,y,z,w)
                tr = np.trace(R)
                if tr > 0:
                    S = math.sqrt(tr + 1.0) * 2
                    qw = 0.25 * S
                    qx = (R[2, 1] - R[1, 2]) / S
                    qy = (R[0, 2] - R[2, 0]) / S
                    qz = (R[1, 0] - R[0, 1]) / S
                elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                    S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
                    qw = (R[2, 1] - R[1, 2]) / S
                    qx = 0.25 * S
                    qy = (R[0, 1] + R[1, 0]) / S
                    qz = (R[0, 2] + R[2, 0]) / S
                elif R[1, 1] > R[2, 2]:
                    S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
                    qw = (R[0, 2] - R[2, 0]) / S
                    qx = (R[0, 1] + R[1, 0]) / S
                    qy = 0.25 * S
                    qz = (R[1, 2] + R[2, 1]) / S
                else:
                    S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
                    qw = (R[1, 0] - R[0, 1]) / S
                    qx = (R[0, 2] + R[2, 0]) / S
                    qy = (R[1, 2] + R[2, 1]) / S
                    qz = 0.25 * S
                f.write(f"{te[k]:.9f} {pe_al[k,0]:.9f} {pe_al[k,1]:.9f} {pe_al[k,2]:.9f} "
                        f"{qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}\n")

    print(f"== {args.dataset}: est={n_est} matched={n_match} ({100.0*n_match/n_est:.1f}%) ==")
    print(f"ATE RMSE={metrics['ate_rmse_m']:.4f} m  mean={metrics['ate_mean_m']:.4f}  median={metrics['ate_median_m']:.4f}  p95={metrics['ate_p95_m']:.4f}  max={metrics['ate_max_m']:.4f}  terminal={metrics['terminal_error_m']:.4f}")
    sim3_txt = f"{metrics['ate_rmse_sim3_m']:.4f} m (scale={s:.4f})" if sim3_reliable else "n/a (near-collinear path)"
    print(f"Sim3 ATE={sim3_txt}; rot RMSE(pos-Umeyama)={metrics['rot_rmse_deg']:.3f} deg; rot RMSE(orientation-anchored)={metrics['rot_rmse_deg_orientation_anchored']:.3f} deg; orientation-anchored ATE={metrics['ate_rmse_orientation_anchored_m']:.4f} m")
    print(f"RPE 0.5s trans={metrics['rpe_0.5s_trans_rmse_m']:.4f} m / {metrics['rpe_0.5s_rot_rmse_deg']:.3f} deg; RPE 1.0s trans={metrics['rpe_1.0s_trans_rmse_m']:.4f} m / {metrics['rpe_1.0s_rot_rmse_deg']:.3f} deg; collinearity={collinearity:.3f}")
    print(f"path GT={gt_path:.2f} m est={est_path:.2f} m; late-quarter ATE={metrics['late_quarter_ate_rmse_m']:.4f} m; diverged={metrics['diverged_flag']}")
    print("wrote", args.out)


if __name__ == "__main__":
    main()
