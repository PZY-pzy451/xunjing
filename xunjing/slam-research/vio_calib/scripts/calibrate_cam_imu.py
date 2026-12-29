#!/usr/bin/env python3
"""Offline camera-IMU rotation + time-offset calibration from camera-frame trajectory + gyro.

Method (hand-eye / AX=XB with time shift):
  camera trajectory gives A_k = R_wc(t_k)^T R_wc(t_j)  (rotation in camera frame)
  gyro gives B_k(td) = Exp( integral_{t_k+td}^{t_j+td} (w - b_g) dt )  (rotation in IMU frame)
  model: A_k = R_ci * B_k * R_ci^T ,  R_ci = R_cam_imu = R_BS_cam0^T (EuRoC convention)
  estimate: R_ci (3), gyro bias b_g (3), time offset td (1) by robust nonlinear least squares,
            with a grid search over td for global initialization.
  Also estimates td independently from angular-speed magnitudes ||log A_k|| vs ||log B_k(td)||.

Inputs:
  * independent camera-frame trajectories (T_wc): ORB-SLAM3 monocular (f_MH01.txt) and our mono_vo
    (trajectory_tum.txt); both are pure-vision, camera frame, arbitrary scale/gauge.
  * "oracle" camera trajectory built from EuRoC GT body pose * known T_BS_cam0 (method self-test only).
  * EuRoC imu0/data.csv (200 Hz gyro), state_groundtruth_estimate0 (GT biases for comparison only).

Reference (EuRoC cam0/sensor.yaml): T_BS = T_body_cam = [R_bc,t_bc]; T_cam_imu = inv(T_BS).
EuRoC nominal time offset between cam0 and imu0 is 0 (hardware-synchronised; no td field in sensor.yaml).
td convention: t_imu = t_cam_stamp + td (same as VINS-Fusion config).
"""
import argparse, csv, json, math, re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
WS = ROOT.parent
MAV0 = WS / "datasets" / "Euroc" / "MH_01_easy" / "mav0"
ORB_TRAJ = WS / "euroc_eval" / "results" / "orbslam3_mono" / "f_MH01.txt"
MONOVO_TRAJ = WS / "mono_vo" / "results" / "euroc_mh01_mono_full" / "trajectory_tum.txt"
OUT = ROOT / "results" / "calibration"
OUT.mkdir(parents=True, exist_ok=True)


# ----------------------------- IO -----------------------------
def parse_yaml_matrix(txt, key):
    m = re.search(key + r":\s*\n\s*cols:\s*(\d+)\s*\n\s*rows:\s*(\d+)\s*\n\s*data:\s*\[(.*?)\]", txt, re.S)
    if not m:
        raise ValueError("matrix not found: " + key)
    cols, rows = int(m.group(1)), int(m.group(2))
    vals = [float(x) for x in m.group(3).replace("\n", " ").split(",") if x.strip() != ""]
    return np.array(vals).reshape(rows, cols)


def load_sensor_mav0():
    cam_txt = (MAV0 / "cam0" / "sensor.yaml").read_text(encoding="utf-8")
    imu_txt = (MAV0 / "imu0" / "sensor.yaml").read_text(encoding="utf-8")
    T_BS_cam = parse_yaml_matrix(cam_txt, "T_BS")
    T_BS_imu = parse_yaml_matrix(imu_txt, "T_BS")
    return T_BS_cam, T_BS_imu


def load_tum(path):
    ts, ps, qs = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            parts = s.replace(",", " ").split()
            if len(parts) < 8:
                continue
            try:
                v = [float(x) for x in parts[:8]]
            except ValueError:
                continue
            t = v[0]
            ts.append(t)
            ps.append(v[1:4])
            qs.append(v[4:8])  # xyzw
    t = np.asarray(ts)
    if t.size and np.median(t) > 1e11:
        t = t / 1e9
    p = np.asarray(ps)
    q = np.asarray(qs)
    R = Rot.from_quat(q).as_matrix()
    order = np.argsort(t, kind="stable")
    t, p, R = t[order], p[order], R[order]
    keep = np.r_[np.diff(t) > 1e-9, True]
    return t[keep], p[keep], R[keep]


def load_euroc_gt():
    path = MAV0 / "state_groundtruth_estimate0" / "data.csv"
    rows = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            v = [float(x) for x in s.split(",")]
            rows.append(v)
    a = np.asarray(rows)
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    q = a[:, 4:8]  # wxyz
    R = Rot.from_quat(np.column_stack([q[:, 1], q[:, 2], q[:, 3], q[:, 0]])).as_matrix()
    v = a[:, 8:11]
    bw = a[:, 11:14]
    ba = a[:, 14:17]
    return t, p, R, v, bw, ba


def load_imu():
    path = MAV0 / "imu0" / "data.csv"
    rows = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            rows.append([float(x) for x in s.split(",")])
    a = np.asarray(rows)
    return a[:, 0] * 1e-9, a[:, 1:4], a[:, 4:7]


def load_camera_timestamps():
    path = MAV0 / "cam0" / "data.csv"
    ts = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            ts.append(float(s.split(",")[0]) * 1e-9)
    return np.asarray(ts)


# ----------------------------- helpers -----------------------------
def angle_between(Ra, Rb):
    """geodesic angle (rad) between rotation matrices, vectorized"""
    R = np.einsum("nij,njk->nik", np.swapaxes(Ra, -1, -2), Rb)
    tr = np.trace(R, axis1=-2, axis2=-1)
    return np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0))


def kabsch_rot(B, A):
    """R minimizing ||A - R B||, B,A: (N,3) rotation vectors (small-angle approximation init)."""
    H = B.T @ A
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1.0, 1.0, d])
    return Vt.T @ D @ U.T


def static_bias(t, gyro, win=1.0):
    dt = np.median(np.diff(t))
    n = max(5, int(win / dt))
    # variance of vector magnitude and components per window
    best = None
    for i in range(0, len(t) - n, max(1, n // 4)):
        g = gyro[i:i + n]
        mag = np.linalg.norm(g, axis=1)
        score = float(np.var(mag) + np.sum(np.var(g, axis=0)))
        if best is None or score < best[0]:
            best = (score, i, float(np.median(mag)), g.mean(axis=0).copy())
    return best  # (score, i, mean_mag, bias)


def make_pairs(t, R, lag, dt_max_gap=0.016, ang_min_deg=1.5, ang_max_deg=45.0):
    """pairs (k,j) separated by ~lag with continuous timestamps."""
    dts = np.diff(t)
    med = np.median(dts)
    # prefix max for gap check: any gap > threshold inside pair invalid
    bad = dts > max(dt_max_gap, 1.8 * med)  # ORB mono 20Hz -> 0.05s; allow up to 1.8*med; monovo gaps
    good_ranges = []
    i0 = 0
    for i, b in enumerate(bad):
        if b:
            good_ranges.append((i0, i))
            i0 = i + 1
    good_ranges.append((i0, len(t) - 1))
    ks, js = [], []
    for a, b in good_ranges:
        if b - a < 2:
            continue
        for k in range(a, b):
            target = t[k] + lag
            j = int(np.searchsorted(t, target))
            cand = [c for c in (j - 1, j) if a <= c <= b and c > k]
            if not cand:
                continue
            jj = min(cand, key=lambda c: abs(t[c] - target))
            if abs((t[jj] - t[k]) - lag) > max(0.02, 0.35 * lag):
                continue
            ks.append(k)
            js.append(jj)
    ks = np.asarray(ks, dtype=int)
    js = np.asarray(js, dtype=int)
    A = np.einsum("nij,njk->nik", np.swapaxes(R[ks], -1, -2), R[js])
    ang = np.rad2deg(angle_between(np.broadcast_to(np.eye(3), A.shape), A))
    m = (ang >= ang_min_deg) & (ang <= ang_max_deg)
    ks, js, A, ang = ks[m], js[m], A[m], ang[m]
    return ks, js, A, ang


# ----------------------------- estimator -----------------------------
class GyroIntegrator:
    def __init__(self, t_imu, gyro):
        self.t = t_imu
        self.g = gyro
        # cumulative trapezoid of raw gyro (rad) starting from 0
        dt = np.diff(t_imu)
        seg = 0.5 * (gyro[1:] + gyro[:-1]) * dt[:, None]
        self.cum = np.vstack([np.zeros((1, 3)), np.cumsum(seg, axis=0)])

    def integral(self, a, b):
        """integral of raw gyro from a to b (rad), vectorized; a,b arrays."""
        a = np.clip(a, self.t[0], self.t[-1])
        b = np.clip(b, self.t[0], self.t[-1])
        va = np.column_stack([np.interp(a, self.t, self.cum[:, i]) for i in range(3)])
        vb = np.column_stack([np.interp(b, self.t, self.cum[:, i]) for i in range(3)])
        return vb - va


def fit_for_td(td, A, logA, t1, t2, gi, bg0, R_init=None, f_scale=0.02, max_nfev=80):
    dt = t2 - t1
    theta_raw = gi.integral(t1 + td, t2 + td)

    def theta_of(x):
        bg = x[3:6]
        return theta_raw - bg[None, :] * dt[:, None]

    def resid(x):
        Rci = Rot.from_rotvec(x[:3]).as_matrix()
        th = theta_of(x)
        B = Rot.from_rotvec(th).as_matrix()
        Pred = np.einsum("ij,njk,lk->nil", Rci, B, Rci)
        Rerr = np.einsum("nij,njk->nik", np.swapaxes(Pred, -1, -2), A)
        r = Rot.from_matrix(Rerr).as_rotvec()
        return r.reshape(-1)

    # init by Kabsch on rotation vectors (bias 0)
    R0 = kabsch_rot(theta_of(np.r_[np.zeros(3), bg0]), logA) if R_init is None else R_init
    x0 = np.r_[Rot.from_matrix(R0).as_rotvec(), bg0]
    lo = np.r_[np.full(3, -np.pi), np.full(3, -0.2)]
    hi = np.r_[np.full(3, np.pi), np.full(3, 0.2)]
    sol = least_squares(resid, x0, bounds=(lo, hi), loss="soft_l1", f_scale=f_scale,
                        max_nfev=max_nfev, xtol=1e-10, ftol=1e-10, gtol=1e-10)
    r = resid(sol.x).reshape(-1, 3)
    rn = np.linalg.norm(r, axis=1)
    c2 = f_scale * f_scale
    rho = 2.0 * c2 * (np.sqrt(1.0 + rn ** 2 / c2) - 1.0)  # soft_l1 loss per pair
    return {
        "td": td, "x": sol.x, "R": Rot.from_rotvec(sol.x[:3]).as_matrix(), "bg": sol.x[3:6],
        "cost": float(np.mean(rho)), "median_resid_deg": float(np.median(np.rad2deg(rn))),
        "mean_resid_deg": float(np.mean(np.rad2deg(rn))), "p90_resid_deg": float(np.percentile(np.rad2deg(rn), 90)),
        "n": int(len(rn)), "nfev": int(sol.nfev), "success": bool(sol.success),
    }


def calibrate(t_cam, R_cam, t_imu, gyro, gt, lag=0.2, td_max_ms=30.0, td_step_ms=1.0,
              label="", td_shift_for_test=0.0, bg_init=None, verbose=True):
    """t_cam shifted by td_shift_for_test (for sign/sensitivity self-test)."""
    t_cam = t_cam + td_shift_for_test
    ks, js, A, ang_deg = make_pairs(t_cam, R_cam, lag)
    t1, t2 = t_cam[ks], t_cam[js]
    logA = Rot.from_matrix(A).as_rotvec()
    gi = GyroIntegrator(t_imu, gyro)
    # static bias estimate
    sc, i0, mag, bg0 = static_bias(t_imu, gyro)
    if bg_init is not None:
        bg0 = np.asarray(bg_init)
    # --- grid over td ---
    grid = np.arange(-td_max_ms, td_max_ms + 1e-9, td_step_ms) * 1e-3
    grid_out = []
    best = None
    for td in grid:
        r = fit_for_td(td, A, logA, t1, t2, gi, bg0, f_scale=0.02, max_nfev=60)
        grid_out.append({"td_ms": float(td * 1000), "cost": r["cost"], "median_resid_deg": r["median_resid_deg"]})
        if best is None or r["cost"] < best["cost"]:
            best = r
    # --- joint refine (R_ci, bg, td) ---
    dt = t2 - t1

    def theta_joint(x, td):
        return gi.integral(t1 + td, t2 + td) - x[3:6][None, :] * dt[:, None]

    def resid_joint(x):
        td = x[6]
        Rci = Rot.from_rotvec(x[:3]).as_matrix()
        B = Rot.from_rotvec(theta_joint(x, td)).as_matrix()
        Pred = np.einsum("ij,njk,lk->nil", Rci, B, Rci)
        Rerr = np.einsum("nij,njk->nik", np.swapaxes(Pred, -1, -2), A)
        return Rot.from_matrix(Rerr).as_rotvec().reshape(-1)

    x0 = np.r_[best["x"], best["td"]]
    lo = np.r_[np.full(3, -np.pi), np.full(3, -0.2), -td_max_ms * 1e-3]
    hi = np.r_[np.full(3, np.pi), np.full(3, 0.2), td_max_ms * 1e-3]
    sol = least_squares(resid_joint, x0, bounds=(lo, hi), loss="soft_l1", f_scale=0.02,
                        max_nfev=200, xtol=1e-12, ftol=1e-12, gtol=1e-12)
    r = resid_joint(sol.x).reshape(-1, 3)
    rn = np.linalg.norm(r, axis=1)
    c2 = 0.02 ** 2
    rho = 2.0 * c2 * (np.sqrt(1.0 + rn ** 2 / c2) - 1.0)
    R_ci = Rot.from_rotvec(sol.x[:3]).as_matrix()
    bg = sol.x[3:6]
    td = float(sol.x[6])
    # --- td from angular-speed magnitude only (independent of R_ci) ---
    speed_cam = np.linalg.norm(logA, axis=1) / dt  # rad/s approx
    speed_grid = []
    bg_use = bg
    for tdg in grid:
        th = gi.integral(t1 + tdg, t2 + tdg) - bg_use[None, :] * dt[:, None]
        sp = np.linalg.norm(th, axis=1) / dt
        err = np.abs(sp - speed_cam)
        speed_grid.append((float(tdg), float(np.median(err)), float(np.mean(np.minimum(err, 0.5) ** 2))))
    td_norm = min(speed_grid, key=lambda z: z[2])[0]
    # --- compare with EuRoC reference ---
    T_BS_cam, T_BS_imu = load_sensor_mav0()
    R_bc = T_BS_cam[:3, :3]
    t_bc = T_BS_cam[:3, 3]
    R_ci_gt = R_bc.T
    t_ci_gt = -R_bc.T @ t_bc
    R_err = R_ci.T @ R_ci_gt
    err_vec_deg = np.rad2deg(Rot.from_matrix(R_err).as_rotvec())
    err_deg = float(np.linalg.norm(err_vec_deg))
    # reference gyro bias from GT states within used time range (mean)
    tgt, pgt, Rgt, vgt, bwgt, bagt = gt
    m = (tgt >= t1.min()) & (tgt <= t2.max())
    bw_ref = bwgt[m].mean(axis=0) if m.any() else bwgt.mean(axis=0)
    out = {
        "label": label,
        "lag_s": lag,
        "n_pairs": int(len(t1)),
        "pair_time_range_s": [float(t1.min()), float(t2.max())],
        "td_shift_applied_to_camera_s": td_shift_for_test,
        "n_imu": int(len(t_imu)),
        "static_bias_init_rad_s": [float(x) for x in bg0],
        "static_window_start_s": float(t_imu[i0]),
        "R_cam_imu_est": R_ci.tolist(),
        "R_cam_imu_euler_xyz_deg": [float(x) for x in Rot.from_matrix(R_ci).as_euler("xyz", degrees=True)],
        "td_est_ms": float(td * 1000.0),
        "td_norm_est_ms": float(td_norm * 1000.0),
        "gyro_bias_est_rad_s": [float(x) for x in bg],
        "gyro_bias_ref_gt_mean_rad_s": [float(x) for x in bw_ref],
        "gyro_bias_err_rad_s": [float(x) for x in (bg - bw_ref)],
        "R_cam_imu_gt": R_ci_gt.tolist(),
        "R_cam_imu_gt_euler_xyz_deg": [float(x) for x in Rot.from_matrix(R_ci_gt).as_euler("xyz", degrees=True)],
        "R_err_deg": err_deg,
        "R_err_axis_deg": [float(x) for x in err_vec_deg],
        "R_err_quat_deg": None,
        "residuals_deg": {
            "median": float(np.median(np.rad2deg(rn))), "mean": float(np.mean(np.rad2deg(rn))),
            "p90": float(np.percentile(np.rad2deg(rn), 90)), "max": float(np.max(np.rad2deg(rn))),
            "frac_lt_2deg": float(np.mean(np.rad2deg(rn) < 2.0)),
            "cost": float(np.mean(rho)),
        },
        "joint_opt_success": bool(sol.success), "joint_nfev": int(sol.nfev),
        "grid_best": {"td_ms": float(best["td"] * 1000), "cost": float(best["cost"]),
                      "median_resid_deg": float(best["median_resid_deg"]), "R_bg_only": best["x"].tolist()},
        "td_grid": grid_out,
        "speed_mag_td": {"td_ms": float(td_norm), "median_err_rad_s": min(speed_grid, key=lambda z: z[2])[1],
                         "grid": speed_grid},
        "td_convention": "t_imu = t_cam_stamp + td (VINS-Fusion convention); EuRoC nominal td=0 s",
    }
    if verbose:
        print(f"[{label}] pairs={len(t1)} lag={lag}s | R_err={err_deg:.3f} deg | td={td*1000:.2f} ms "
              f"(|w| norm: {td_norm*1000:.2f} ms) | median resid={np.median(np.rad2deg(rn)):.3f} deg | "
              f"bg={np.round(bg,4)} vs gt={np.round(bw_ref,4)}")
    return out


def oracle_camera_trajectory(T_BS_cam, gt):
    """Build camera-frame T_wc from EuRoC GT body pose and known T_BS_cam0 (oracle, uses known extrinsic)."""
    tgt, pgt, Rgt, vgt, bwgt, bagt = gt
    tcam = load_camera_timestamps()
    # nearest GT (200Hz) is fine at 20Hz; interpolate rotation by nearest index (<=2.5ms)
    idx = np.searchsorted(tgt, tcam)
    idx = np.clip(idx, 1, len(tgt) - 1)
    sel = np.where(np.abs(tgt[idx - 1] - tcam) < np.abs(tgt[idx] - tcam), idx - 1, idx)
    R_bc = T_BS_cam[:3, :3]
    R_wc = np.einsum("nij,jk->nik", Rgt[sel], R_bc)
    # camera position: p_wc = p_wb + R_wb * t_bc (not used for rotation fit)
    p_wc = pgt[sel] + np.einsum("nij,j->ni", Rgt[sel], T_BS_cam[:3, 3])
    return tcam, p_wc, R_wc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lag", type=float, default=0.2)
    ap.add_argument("--td-max-ms", type=float, default=30.0)
    ap.add_argument("--td-step-ms", type=float, default=1.0)
    ap.add_argument("--out", default=str(OUT / "calibration_summary.json"))
    ap.add_argument("--quick", action="store_true", help="only oracle + ORB mono")
    args = ap.parse_args()

    T_BS_cam, T_BS_imu = load_sensor_mav0()
    t_imu, gyro, acc = load_imu()
    gt = load_euroc_gt()
    print("sensor.yaml T_BS_cam0 =", np.round(T_BS_cam, 6).tolist())
    print("T_BS_imu0 =", np.round(T_BS_imu, 6).tolist())

    results = []
    # 1) oracle camera trajectory from GT body * known T_BS (method self-test; NOT independent calibration)
    t_o, p_o, R_o = oracle_camera_trajectory(T_BS_cam, gt)
    results.append(calibrate(t_o, R_o, t_imu, gyro, gt, args.lag, args.td_max_ms, args.td_step_ms,
                             label="oracle_gtcam_lag%.2f" % args.lag))
    # 2) ORB-SLAM3 monocular camera-frame trajectory (independent pure-vision trajectory)
    t_orb, p_orb, R_orb = load_tum(ORB_TRAJ)
    results.append(calibrate(t_orb, R_orb, t_imu, gyro, gt, args.lag, args.td_max_ms, args.td_step_ms,
                             label="orbslam3_mono_lag%.2f" % args.lag))
    # 3) self-developed mono_vo camera-frame trajectory (independent pure-vision trajectory)
    if not args.quick and MONOVO_TRAJ.exists():
        t_mv, p_mv, R_mv = load_tum(MONOVO_TRAJ)
        results.append(calibrate(t_mv, R_mv, t_imu, gyro, gt, args.lag, args.td_max_ms, args.td_step_ms,
                                 label="mono_vo_full_lag%.2f" % args.lag))
    # 4) td shift sensitivity / sign self-test using ORB trajectory (camera clock artificially shifted)
    for shift_ms in (-10.0, 10.0):
        results.append(calibrate(t_orb, R_orb, t_imu, gyro, gt, args.lag, args.td_max_ms, args.td_step_ms,
                                 label=f"orbslam3_mono_shift{shift_ms:+.0f}ms_lag{args.lag:.2f}",
                                 td_shift_for_test=shift_ms * 1e-3))

    summary = {
        "reference": {
            "T_BS_cam0_body_T_cam0": T_BS_cam.tolist(),
            "T_BS_imu0": T_BS_imu.tolist(),
            "T_cam_imu_gt": (np.linalg.inv(T_BS_cam)).tolist(),
            "R_cam_imu_gt": (T_BS_cam[:3, :3].T).tolist(),
            "R_cam_imu_gt_euler_xyz_deg": [float(x) for x in Rot.from_matrix(T_BS_cam[:3, :3].T).as_euler("xyz", degrees=True)],
            "t_cam_imu_gt_m": (-T_BS_cam[:3, :3].T @ T_BS_cam[:3, 3]).tolist(),
            "td_nominal_s": 0.0,
            "source": "EuRoC MH_01_easy/mav0/cam0/sensor.yaml + imu0/sensor.yaml (T_BS); imu0 T_BS=I so body=IMU",
        },
        "method": "hand-eye R_ci from camera-frame relative rotations vs bias-corrected gyro integration; "
                  "td by td-grid + joint robust NLS and independently by angular-speed magnitude alignment",
        "runs": results,
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    # td curve csv (main runs only, without full grid duplication)
    csvp = out.parent / "td_curves.csv"
    with open(csvp, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["run", "td_ms", "robust_cost_gridfit", "median_resid_deg_gridfit", "speed_mag_median_err_rad_s"])
        for r in results:
            sg = {round(x[0] * 1000, 3): x for x in r["speed_mag_td"]["grid"]}
            for g in r["td_grid"]:
                k = round(g["td_ms"], 3)
                w.writerow([r["label"], g["td_ms"], g["cost"], g["median_resid_deg"],
                            sg.get(k, (None, None, None))[1]])
    print("wrote", out)
    for r in results:
        print(f"  {r['label']}: R_err={r['R_err_deg']:.3f} deg, td={r['td_est_ms']:.2f} ms, "
              f"td_norm={r['td_norm_est_ms']:.2f} ms, med_resid={r['residuals_deg']['median']:.3f} deg, n={r['n_pairs']}")


if __name__ == "__main__":
    main()
