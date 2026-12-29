#!/usr/bin/env python3
"""Evaluate the self-developed pure monocular VO against Isaac P0 / EuRoC GT.

Monocular scale is arbitrary, so the PRIMARY ATE is Sim3-aligned (scale + SE3
Umeyama, est camera trajectory -> GT camera trajectory).  SE3 (no scale) ATE is
reported as a diagnostic.  Rotation error is reported both after the (possibly
ill-conditioned on near-straight paths) position alignment and after a
first-pose orientation anchor.  RPE uses the Sim3-aligned estimated trajectory
(so translation errors are in GT metres after the single global scale).

Because auto resets restart the world frame AND the arbitrary scale, a whole
trajectory spanning resets is evaluated as-is AND per contiguous TRACKING
segment; both are reported.

GT camera pose: T_WC_gt = T_WB_gt * T_BS(cam0 -> body).  Engine undistorts with
identity orientation + same K, so the estimated camera frame equals the raw
cam0 optical frame (same orientation / centre).

Usage:
  evaluate_mono_vo.py --dataset isaac|euroc --data-root DIR \
     --traj results/.../trajectory_tum.txt --run results/.../mono_vo_run.json \
     --frames results/.../frames.csv --out results/.../metrics.json
"""
import argparse
import csv
import json
import math
import os

import numpy as np

TOL = {"isaac": 0.004, "euroc": 0.011}

# cam0 -> body extrinsics (same values as the engine CLI presets).
ISAAC_R_BS = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
ISAAC_T_BS = np.array([0.22, 0.06, 0.50])
EUROC_R_BS = np.array([[0.0148655429818, -0.999880929698, 0.00414029679422],
                       [0.999557249008, 0.0149672133247, 0.025715529948],
                       [-0.0257744366974, 0.00375618835797, 0.999660727178]])
EUROC_T_BS = np.array([-0.0216401454975, -0.064676986768, 0.00981073058949])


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


def R_to_quat_xyzw(R):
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
    return qx, qy, qz, qw


def load_gt(dataset, root):
    """Return (t_sec, p_body (N,3), R_body (N,3,3))."""
    ts, ps, Rs = [], [], []
    if dataset == "isaac":
        with open(os.path.join(root, "gt.csv")) as f:
            rd = csv.DictReader(f)
            for row in rd:
                ts.append(int(row["timestamp_ns"]) * 1e-9)
                ps.append([float(row["tx"]), float(row["ty"]), float(row["tz"])])
                Rs.append(quat_xyzw_to_R(float(row["qx"]), float(row["qy"]), float(row["qz"]),
                                         float(row["qw"])))
        R_BS, t_BS = ISAAC_R_BS, ISAAC_T_BS
    else:
        path = os.path.join(root, "state_groundtruth_estimate0", "data.csv")
        with open(path) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                v = [float(x) for x in line.split(",")]
                ts.append(int(round(v[0])) * 1e-9)
                ps.append([v[1], v[2], v[3]])
                Rs.append(quat_wxyz_to_R(v[4], v[5], v[6], v[7]))
        R_BS, t_BS = EUROC_R_BS, EUROC_T_BS
    order = np.argsort(ts)
    return (np.array(ts)[order], np.array(ps)[order], np.array(Rs)[order], R_BS, t_BS)


def load_est(path):
    ts, ps, Rs = [], [], []
    with open(path) as f:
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


def umeyama(est, gt, with_scale):
    mu_e = est.mean(axis=0)
    mu_g = gt.mean(axis=0)
    Xe = est - mu_e
    Xg = gt - mu_g
    H = Xe.T @ Xg
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    R = Vt.T @ D @ U.T
    s = 1.0
    if with_scale:
        denom = float((Xe ** 2).sum())
        s = float(np.trace(np.diag(S) @ D) / denom) if denom > 1e-15 else 1.0
    t = mu_g - s * (R @ mu_e)
    return R, t, s


def rpe(ts, pg, Rg, pe, Re, dt, tol=0.03):
    te, re = [], []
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
        tg = Rg[i].T @ (pg[j] - pg[i])
        Rgr = Rg[i].T @ Rg[j]
        tee = Re[i].T @ (pe[j] - pe[i])
        Rer = Re[i].T @ Re[j]
        te.append(float(np.linalg.norm(tee - tg)))
        re.append(rot_angle_deg(Rgr.T @ Rer))
    if not te:
        return {"delta_s": dt, "n_pairs": 0}
    te = np.array(te)
    re = np.array(re)
    return {"delta_s": dt, "tol_s": tol, "n_pairs": int(len(te)),
            "trans_rmse_m": float(np.sqrt(np.mean(te ** 2))), "trans_mean_m": float(te.mean()),
            "trans_max_m": float(te.max()),
            "rot_rmse_deg": float(np.sqrt(np.mean(re ** 2))), "rot_mean_deg": float(re.mean())}


def eval_seq(ts, pe, Re, pg, Rg, with_segments=False):
    """Evaluate one contiguous matched trajectory (mono: Sim3 primary)."""
    out = {}
    if len(ts) < 3:
        return out
    R_s, t_s, s = umeyama(pe, pg, True)
    pe_al = s * (R_s @ pe.T).T + t_s
    Re_al = np.einsum("ij,njk->nik", R_s, Re)
    pos_err = np.linalg.norm(pe_al - pg, axis=1)
    rot_sim3 = np.array([rot_angle_deg(Rg[k].T @ Re_al[k]) for k in range(len(ts))])
    # SE3 (no scale) diagnostic
    R_e, t_e, _ = umeyama(pe, pg, False)
    pe_se3 = (R_e @ pe.T).T + t_e
    ate_se3 = float(np.sqrt(np.mean(np.sum((pe_se3 - pg) ** 2, axis=1))))
    # orientation-anchored rotation (first matched pose)
    R_ao = Rg[0] @ Re[0].T
    Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
    rot_ao = np.array([rot_angle_deg(Rg[k].T @ Re_ao[k]) for k in range(len(ts))])
    # collinearity of GT camera positions
    Xc = pg - pg.mean(axis=0)
    sv = np.linalg.svd(Xc, compute_uv=False)
    coll = float(sv[1] / sv[0]) if sv[0] > 0 else 0.0
    r05 = rpe(ts, pg, Rg, pe_al, Re_al, 0.5)
    r10 = rpe(ts, pg, Rg, pe_al, Re_al, 1.0)
    gt_path = float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1)))
    est_path = float(np.sum(np.linalg.norm(np.diff(pe_al, axis=0), axis=1)))
    out = {
        "n_matched": int(len(ts)),
        "duration_s": float(ts[-1] - ts[0]),
        "alignment_primary": "Sim3 Umeyama (scale + SE3), est camera -> GT camera",
        "ate_rmse_m": float(np.sqrt(np.mean(pos_err ** 2))),
        "ate_rmse_sim3_m": float(np.sqrt(np.mean(pos_err ** 2))),
        "ate_mean_m": float(pos_err.mean()),
        "ate_median_m": float(np.median(pos_err)),
        "ate_std_m": float(pos_err.std()),
        "ate_min_m": float(pos_err.min()),
        "ate_p95_m": float(np.percentile(pos_err, 95)),
        "ate_max_m": float(pos_err.max()),
        "terminal_error_m": float(pos_err[-1]),
        "ate_rmse_se3_noscale_m": ate_se3,
        "sim3_scale_est_to_gt": float(s),
        "rot_rmse_deg_sim3_aligned": float(np.sqrt(np.mean(rot_sim3 ** 2))),
        "rot_max_deg_sim3_aligned": float(rot_sim3.max()),
        "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
        "rot_max_deg_orientation_anchored": float(rot_ao.max()),
        "rpe_0.5s": r05,
        "rpe_1.0s": r10,
        "rpe_0.5s_trans_rmse_m": r05.get("trans_rmse_m", 0.0),
        "rpe_0.5s_rot_rmse_deg": r05.get("rot_rmse_deg", 0.0),
        "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0),
        "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
        "late_quarter_ate_rmse_m": float(np.sqrt(np.mean(pos_err[int(0.75 * len(pos_err)):] ** 2))),
        "gt_path_length_m": gt_path,
        "est_path_length_m": est_path,
        "path_collinearity_diagnostic": coll,
        "alignment_note": "monocular scale arbitrary; Sim3 ATE is primary; SE3 (no-scale) is diagnostic; Sim3 rotation may be ill-conditioned on near-straight paths -> also see orientation_anchored",
    }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True, choices=["isaac", "euroc"])
    ap.add_argument("--data-root", required=True)
    ap.add_argument("--traj", required=True)
    ap.add_argument("--run", required=True)
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--aligned-tum", default="")
    args = ap.parse_args()

    t_gt, p_body, R_body, R_BS, t_BS = load_gt(args.dataset, args.data_root)
    p_gt = p_body + np.einsum("nij,j->ni", R_body, t_BS)
    R_gt = np.einsum("nij,jk->nik", R_body, R_BS)
    t_est, p_est, R_est = load_est(args.traj)
    tol = TOL[args.dataset]
    if len(t_est) == 0:
        metrics = {"dataset": args.dataset, "error": "no pose rows (no TRACKING frames)", "n_est_poses": 0}
        os.makedirs(os.path.dirname(args.out), exist_ok=True)
        json.dump(metrics, open(args.out, "w"), indent=2)
        print("ERROR: no pose rows in", args.traj)
        return 2

    idx = np.searchsorted(t_gt, t_est)
    idx = np.clip(idx, 0, len(t_gt) - 1)
    best = idx.copy()
    for k in range(len(t_est)):
        cand = [j for j in (idx[k] - 1, idx[k], idx[k] + 1) if 0 <= j < len(t_gt)]
        best[k] = min(cand, key=lambda j: abs(t_gt[j] - t_est[k]))
    ok = np.abs(t_gt[best] - t_est) <= tol
    n_est = len(t_est)
    n_match = int(ok.sum())
    if n_match < 3:
        raise SystemExit(f"too few GT matches: {n_match}/{n_est}")

    te = t_est[ok]
    pe, Re = p_est[ok], R_est[ok]
    pg, Rg = p_gt[best[ok]], R_gt[best[ok]]
    # Map frames.csv rows -> ordinal among TRACKING rows -> matched index.
    # (trajectory_tum.txt contains exactly the pose_valid rows, in order.)
    frame_to_ord = [-1] * len(list(csv.DictReader(open(args.frames))))
    ord_count = 0
    for i, r in enumerate(csv.DictReader(open(args.frames))):
        if r["state"] == "TRACKING":
            frame_to_ord[i] = ord_count
            ord_count += 1
    ord_to_matched = [-1] * n_est
    mcnt = 0
    for oi in range(n_est):
        if ok[oi]:
            ord_to_matched[oi] = mcnt
            mcnt += 1

    # ---- frames.csv / run.json stats ----
    rows = list(csv.DictReader(open(args.frames)))
    states = [r["state"] for r in rows]
    counts = {s: states.count(s) for s in ["INITIALIZING", "TRACKING", "LOST", "RESET", "ERROR"]}
    run = json.load(open(args.run))
    proc = np.array([float(r["process_ms"]) for r in rows])
    pnp = np.array([float(r["pnp_ms"]) for r in rows])
    trk = np.array([float(r["track_ms"]) for r in rows])
    tri = np.array([float(r["triangulation_ms"]) for r in rows])
    first_tr = next((int(r["frame"]) for r in rows if r["state"] == "TRACKING"), None)
    total_frames = len(rows)
    post_init_frames = total_frames - counts["INITIALIZING"]
    segs = []
    cur = []
    for i, st in enumerate(states):
        if st == "TRACKING":
            cur.append(i)
        else:
            if cur:
                segs.append(cur)
                cur = []
    if cur:
        segs.append(cur)

    # whole trajectory (may span resets -> world/scale discontinuity)
    whole = eval_seq(te, pe, Re, pg, Rg)
    metrics = {
        "dataset": args.dataset,
        "method": "self-developed pure monocular feature-reprojection VO (no IMU)",
        "imu_fused": False,
        "n_est_poses": int(n_est),
        "n_matched": int(n_match),
        "match_tolerance_s": tol,
        "coverage_fraction": float(n_match / n_est),
        "run": {
            "engine": run.get("engine"),
            "frames_processed": run.get("frames_processed"),
            "pose_frames": run.get("pose_frames"),
            "first_tracking_frame": run.get("first_tracking_frame"),
            "total_init_frames": run.get("total_init_frames"),
            "init_restarts_total": run.get("init_restarts_total"),
            "resets_total": run.get("resets_total"),
            "map_points_final": run.get("map_points_final"),
            "wall_seconds": run.get("wall_seconds"),
            "mean_process_ms": run.get("mean_process_ms"),
            "mean_track_ms": run.get("mean_track_ms"),
            "mean_pnp_ms": run.get("mean_pnp_ms"),
            "mean_triangulation_ms": run.get("mean_triangulation_ms"),
            "scale_convention": run.get("scale_convention"),
            "pose_convention": run.get("pose_convention"),
        },
        "tracking_stats": {
            "frames_total": total_frames,
            "frames_initializing": counts["INITIALIZING"],
            "frames_tracking": counts["TRACKING"],
            "frames_lost": counts["LOST"],
            "frames_reset": counts["RESET"],
            "frames_error": counts["ERROR"],
            "first_tracking_frame": first_tr,
            "init_frames_before_first_tracking": first_tr,
            "init_time_s": float(rows[first_tr]["t"]) if first_tr is not None else None,
            "tracking_success_rate": counts["TRACKING"] / total_frames if total_frames else 0.0,
            "tracking_success_rate_after_init": counts["TRACKING"] / post_init_frames if post_init_frames > 0 else 0.0,
            "resets_total": run.get("resets_total"),
            "init_restarts_total": run.get("init_restarts_total"),
            "mean_process_ms": float(proc.mean()) if len(proc) else 0.0,
            "median_process_ms": float(np.median(proc)) if len(proc) else 0.0,
            "p95_process_ms": float(np.percentile(proc, 95)) if len(proc) else 0.0,
            "mean_track_ms": float(trk.mean()) if len(trk) else 0.0,
            "mean_pnp_ms": float(pnp.mean()) if len(pnp) else 0.0,
            "mean_triangulation_ms": float(tri.mean()) if len(tri) else 0.0,
            "mean_map_points": float(np.mean([int(r["map_points"]) for r in rows])) if rows else 0.0,
            "max_map_points": int(max(int(r["map_points"]) for r in rows)) if rows else 0,
        },
        "whole_trajectory": whole,
        "resets_present": bool(counts["RESET"] > 0),
        "trajectory_note": (
            "whole trajectory spans auto RESET frames (world frame and arbitrary monocular scale restart at each reset); "
            "whole_trajectory ATE is affected by those discontinuities. Per-segment metrics below evaluate each "
            "contiguous TRACKING segment under its own Sim3 alignment."
            if counts["RESET"] > 0 else "no auto resets; whole trajectory = single tracking segment"),
    }
    # per-segment metrics (>= 10 frames)
    seg_metrics = []
    for k, idxs in enumerate(segs):
        if len(idxs) < 10:
            continue
        sel_list = []
        for i in idxs:
            oi = frame_to_ord[i]
            if 0 <= oi < len(ord_to_matched) and ord_to_matched[oi] >= 0:
                sel_list.append(ord_to_matched[oi])
        sel = np.array(sel_list, dtype=int)
        if len(sel) < 10:
            continue
        m = eval_seq(te[sel], pe[sel], Re[sel], pg[sel], Rg[sel])
        m.update({"segment_index": k, "start_frame": int(rows[idxs[0]]["frame"]),
                  "end_frame": int(rows[idxs[-1]]["frame"]), "frames": len(idxs),
                  "start_t_s": float(rows[idxs[0]]["t"]), "end_t_s": float(rows[idxs[-1]]["t"])})
        seg_metrics.append(m)
    metrics["tracking_segments"] = seg_metrics
    if seg_metrics:
        longest = max(seg_metrics, key=lambda m: m["frames"])
        metrics["longest_tracking_segment"] = {
            "start_frame": longest["start_frame"], "end_frame": longest["end_frame"],
            "frames": longest["frames"], "ate_rmse_sim3_m": longest["ate_rmse_sim3_m"],
            "terminal_error_m": longest["terminal_error_m"],
            "rpe_1.0s_trans_rmse_m": longest["rpe_1.0s_trans_rmse_m"],
            "rpe_1.0s_rot_rmse_deg": longest["rpe_1.0s_rot_rmse_deg"],
        }

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    json.dump(metrics, open(args.out, "w"), indent=2)

    # optionally write Sim3-aligned whole-trajectory TUM
    if args.aligned_tum:
        R_s, t_s, s = umeyama(pe, pg, True)
        with open(args.aligned_tum, "w") as f:
            for k in range(len(te)):
                R = R_s @ Re[k]
                qx, qy, qz, qw = R_to_quat_xyzw(R)
                p = s * (R_s @ pe[k]) + t_s
                f.write(f"{te[k]:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}\n")

    print(f"== {args.dataset}: est={n_est} matched={n_match} ({100.0*n_match/n_est:.1f}%) | TRACKING {counts['TRACKING']}/{total_frames} | first_tracking_frame={first_tr} | resets={run.get('resets_total')} ==")
    if whole:
        print(f"WHOLE: Sim3 ATE RMSE={whole['ate_rmse_m']:.4f} m (scale={whole['sim3_scale_est_to_gt']:.3f}); SE3 ATE={whole['ate_rmse_se3_noscale_m']:.4f} m; terminal={whole['terminal_error_m']:.4f}; rot(orientation-anchored)={whole['rot_rmse_deg_orientation_anchored']:.3f} deg; rot(Sim3)={whole['rot_rmse_deg_sim3_aligned']:.3f} deg; RPE1.0s={whole['rpe_1.0s_trans_rmse_m']:.4f} m/{whole['rpe_1.0s_rot_rmse_deg']:.3f} deg")
    for m in seg_metrics:
        print(f"  segment {m['segment_index']}: frames {m['start_frame']}..{m['end_frame']} n={m['frames']} Sim3 ATE={m['ate_rmse_sim3_m']:.4f} m terminal={m['terminal_error_m']:.4f} rotOA={m['rot_rmse_deg_orientation_anchored']:.3f} deg RPE1s={m['rpe_1.0s_trans_rmse_m']:.4f}/{m['rpe_1.0s_rot_rmse_deg']:.3f}")
    print("wrote", args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
