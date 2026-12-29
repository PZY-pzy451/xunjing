#!/usr/bin/env python3
"""Offline camera-IMU translation (lever-arm) estimation by aligning an independent monocular
camera-frame trajectory (ORB-SLAM3 mono, arbitrary scale) to a body-frame metric trajectory.

Model (camera->world VO trajectory p_c, R_c ; body trajectory p_b, R_b ; R_cb = cam->body = R_ci^T):
    R_wc = R_v * R_c                         (R_v: VO world -> body-world orientation)
    p_wb = s * (R_v p_c) + R_wc * t_cb + c   (s: mono scale; t_cb = t_cam_imu: IMU origin in cam frame)
Unknowns: s, t_cb (3), c (3) estimated by linear least squares from time-matched samples; R_v from
orientation hand-eye (R_wb = R_v R_c R_cb) via rotation averaging. Then optional joint NLS over R_v too.
The rotation R_ci comes from calibrate_cam_imu.py (independent). Body trajectory can be:
  * VINS mono+IMU base output (body/IMU frame, metric, 0-120 s before divergence)  -> practical VIO-based,
  * EuRoC GT body pose (oracle body trajectory; NOT available on a phone)           -> sanity check of method.
"""
import argparse, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
WS = ROOT.parent
MAV0 = WS / "datasets" / "Euroc" / "MH_01_easy" / "mav0"
ORB_TRAJ = WS / "euroc_eval" / "results" / "orbslam3_mono" / "f_MH01.txt"
GT_CSV = MAV0 / "state_groundtruth_estimate0" / "data.csv"
OUT = ROOT / "results" / "calibration"
T_BS_GT = np.array([
    [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
    [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
    [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
    [0, 0, 0, 1.0]])
R_bc_gt = T_BS_GT[:3, :3]
t_bc_gt = T_BS_GT[:3, 3]
R_ci_gt = R_bc_gt.T
t_ci_gt = -R_bc_gt.T @ t_bc_gt


def load_tum(path):
    ts, ps, qs = [], [], []
    for line in open(path, encoding="utf-8", errors="replace"):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        v = [float(x) for x in s.replace(",", " ").split()[:8]]
        ts.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])
    t = np.array(ts)
    if t.size and np.median(t) > 1e11:
        t = t / 1e9
    order = np.argsort(t, kind="stable")
    t, p, q = t[order], np.array(ps)[order], np.array(qs)[order]
    keep = np.r_[np.diff(t) > 1e-9, True]
    return t[keep], p[keep], Rot.from_quat(q[keep]).as_matrix()


def load_gt():
    a = np.array([[float(x) for x in l.split(",")] for l in open(GT_CSV, encoding="utf-8", errors="replace") if l.strip() and not l.startswith("#")])
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    q = a[:, 4:8]
    R = Rot.from_quat(np.column_stack([q[:, 1], q[:, 2], q[:, 3], q[:, 0]])).as_matrix()
    return t, p, R


def load_vins_vio(path):
    a = np.array([[float(x) for x in l.strip().split(",") if x.strip()] for l in open(path, encoding="utf-8", errors="replace") if l.strip()])
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    q = a[:, 4:8]  # wxyz
    R = Rot.from_quat(np.column_stack([q[:, 1], q[:, 2], q[:, 3], q[:, 0]])).as_matrix()
    return t, p, R


def interp_pose(t_src, p_src, R_src, t_query):
    """nearest timestamp orientation/position (dense 200Hz GT -> nearest is fine)."""
    idx = np.clip(np.searchsorted(t_src, t_query), 1, len(t_src) - 1)
    left = idx - 1; right = idx
    sel = np.where(np.abs(t_src[left] - t_query) <= np.abs(t_src[right] - t_query), left, right)
    return p_src[sel], R_src[sel], (t_query - t_src[sel])


def estimate(R_ci, t_cam, p_cam, R_cam, t_body, p_body, R_body, tmax=120.0, label="", robust=True):
    """t_cam/p_cam/R_cam: ORB mono camera T_wc (arbitrary scale); body: metric T_wb."""
    R_cb = R_ci.T
    # time match camera -> body
    pb, Rb, dtb = interp_pose(t_body, p_body, R_body, t_cam)
    m = (np.abs(dtb) <= 0.04) & ((t_cam - t_cam[0]) <= tmax) & np.isfinite(p_cam).all(axis=1)
    # restrict to contiguous ORB tracking (no huge jumps): consecutive position change / orientation change sanity
    keep = m.copy()
    # drop samples with suspicious camera jump vs neighbours (ORB mono relocalization)
    dp = np.linalg.norm(np.diff(p_cam, axis=0), axis=1)
    keep[1:] &= dp < 5.0 * max(np.median(dp), 1e-6) * 3
    m = keep
    pc, Rc, pb, Rb = p_cam[m], R_cam[m], pb[m], Rb[m]
    n = int(m.sum())
    # --- R_v from orientations: R_wb = R_v R_wc R_cb  -> R_v = R_wb R_cb^T R_wc^T
    R_wc_target_from_body = np.einsum("nij,jk->nik", Rb, R_cb)     # R_wb * R_cb
    Rv_samples = np.einsum("nij,nkj->nik", R_wc_target_from_body, Rc)  # (R_wb R_cb) R_wc^T
    # rotation average via SVD of sum
    H = Rv_samples.sum(axis=0)
    U, S, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    Rv = U @ D @ Vt
    Rv_consistency_deg = np.degrees(np.linalg.norm(Rot.from_matrix(np.einsum("ij,njk->nik", Rv.T, Rv_samples)).as_rotvec(), axis=1))

    def solve_linear(Rv_):
        q = np.einsum("ij,nj->ni", Rv_, pc)                    # R_v p_c
        Rwc = np.einsum("ij,njk->nik", Rv_, Rc)               # R_v R_c = R_wc
        # p_b = s q + Rwc t_cb + c
        A = np.zeros((3 * n, 7))
        A[:, 0] = -q.reshape(-1)       # move all to A x = p_b  -> s q + Rwc t + c = p_b
        # easier: unknowns [s, t(3), c(3)]; A row for each coordinate
        for i in range(3):
            A[i::3, 1:4] = Rwc[:, i, :]
            A[i::3, 4 + i] = 1.0
        # Actually sign: rows: A x = p_b where A = [-q, Rwc, I]? we want (Rwc t + s q + c) = pb
        A[:, 0] = q.reshape(-1)        # s * q
        b = pb.reshape(-1)
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        if robust:
            r = A @ x - b
            rn = np.linalg.norm(r.reshape(-1, 3), axis=1)
            for _ in range(8):
                w = 1.0 / np.sqrt(1.0 + (rn / 0.05) ** 2)   # Cauchy-ish on metre residuals
                ww = np.repeat(w, 3)
                x, *_ = np.linalg.lstsq(A * ww[:, None], b * ww, rcond=None)
                r = A @ x - b
                rn = np.linalg.norm(r.reshape(-1, 3), axis=1)
        s = float(x[0]); t_est = x[1:4]; c = x[4:7]
        res = (A @ x - b).reshape(-1, 3)
        return s, t_est, c, res

    s, t_est, c, res = solve_linear(Rv)
    rn = np.linalg.norm(res, axis=1)

    # --- joint refine: params = [rotvec(delta Rv) (3), s, t (3), c (3)]
    def resid_joint(x):
        Rv_ = Rv @ Rot.from_rotvec(x[:3]).as_matrix()
        s_, t_, c_ = x[3], x[4:7], x[7:10]
        q = np.einsum("ij,nj->ni", Rv_, pc)
        Rwc = np.einsum("ij,njk->nik", Rv_, Rc)
        pred = s_ * q + np.einsum("nij,j->ni", Rwc, t_) + c_
        return (pred - pb).reshape(-1)

    x0 = np.r_[np.zeros(3), s, t_est, c]
    sol = least_squares(resid_joint, x0, loss="soft_l1", f_scale=0.05, max_nfev=200)
    Rv_j = Rv @ Rot.from_rotvec(sol.x[:3]).as_matrix()
    s_j = float(sol.x[3]); t_j = sol.x[4:7]; c_j = sol.x[7:10]
    rj = resid_joint(sol.x).reshape(-1, 3)
    rjn = np.linalg.norm(rj, axis=1)

    t_gt = t_ci_gt
    t_err = t_est - t_gt
    t_err_j = t_j - t_gt
    out = {
        "label": label, "n_samples": n, "tmax_s": tmax,
        "R_ci_used": R_ci.tolist(),
        "R_ci_gt": R_ci_gt.tolist(),
        "t_cam_imu_gt_m": t_ci_gt.tolist(),
        "orientation_Rv_consistency_deg": {"median": float(np.median(Rv_consistency_deg)), "p95": float(np.percentile(Rv_consistency_deg, 95))},
        "Rv_vs_identity_deg": float(np.degrees(np.linalg.norm(Rot.from_matrix(Rv).as_rotvec()))),
        "linear": {
            "mono_scale_s": s,
            "t_cam_imu_est_m": t_est.tolist(),
            "t_err_m": t_err.tolist(),
            "t_err_norm_m": float(np.linalg.norm(t_err)),
            "c_m": c.tolist(),
            "position_residual_rmse_m": float(np.sqrt(np.mean(rn ** 2))),
            "position_residual_p90_m": float(np.percentile(rn, 90)),
        },
        "joint_refined": {
            "mono_scale_s": s_j,
            "t_cam_imu_est_m": t_j.tolist(),
            "t_err_m": t_err_j.tolist(),
            "t_err_norm_m": float(np.linalg.norm(t_err_j)),
            "c_m": c_j.tolist(),
            "Rv_extra_rot_deg": float(np.degrees(np.linalg.norm(sol.x[:3]))),
            "position_residual_rmse_m": float(np.sqrt(np.mean(rjn ** 2))),
            "position_residual_p90_m": float(np.percentile(rjn, 90)),
        },
    }
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vins-vio", default=str(ROOT / "results" / "mh01_base2" / "vio.csv"))
    ap.add_argument("--calib-json", default=str(OUT / "calibration_summary.json"))
    ap.add_argument("--tmax", type=float, default=120.0)
    ap.add_argument("--out", default=str(OUT / "translation_summary.json"))
    args = ap.parse_args()

    cs = json.loads(Path(args.calib_json).read_text(encoding="utf-8"))
    orb_run = [r for r in cs["runs"] if r["label"].startswith("orbslam3_mono_lag")][0]
    R_ci = np.array(orb_run["R_cam_imu_est"])
    print("R_ci used (hand-eye, ORB mono): R_err=%.3f deg" % orb_run["R_err_deg"])

    t_cam, p_cam, R_cam = load_tum(ORB_TRAJ)
    tgt, pgt, Rgt = load_gt()

    out = {"method": "camera-IMU lever-arm by aligning ORB-SLAM3 mono camera trajectory (arbitrary scale) "
                        "to metric body trajectory; R_wc=R_v R_c, p_wb=s(R_v p_c)+R_wc t_cb+c; robust linear LS + joint NLS",
           "R_ci_source": "calibrate_cam_imu.py ORB mono hand-eye (self-estimated)", "runs": []}
    out["runs"].append(estimate(R_ci, t_cam, p_cam, R_cam, tgt, pgt, Rgt, tmax=args.tmax,
                                label="oracle_GT_body + ORB_mono_cam (method check; GT body not available on phone)"))
    print("GT body + ORB mono:", json.dumps(out["runs"][-1]["joint_refined"], indent=1))
    vp = Path(args.vins_vio)
    if vp.exists():
        tv, pv, Rv = load_vins_vio(vp)
        out["runs"].append(estimate(R_ci, t_cam, p_cam, R_cam, tv, pv, Rv, tmax=args.tmax,
                                    label="VINS_base_body + ORB_mono_cam (practical VIO-based)"))
        print("VINS body + ORB mono:", json.dumps(out["runs"][-1]["joint_refined"], indent=1))
    else:
        print("VINS vio not found:", vp)
    Path(args.out).write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print("wrote", args.out)
    for r in out["runs"]:
        print(r["label"])
        for k in ("linear", "joint_refined"):
            print("  ", k, "t_est=", np.round(r[k]["t_cam_imu_est_m"], 4), "err=", np.round(r[k]["t_err_m"], 4),
                  "norm=", round(r[k]["t_err_norm_m"] * 100, 2), "cm", "s=", round(r[k]["mono_scale_s"], 3),
                  "resid_rmse=", round(r[k]["position_residual_rmse_m"], 4))
    print("GT t_cam_imu =", np.round(t_ci_gt, 4))


if __name__ == "__main__":
    main()
