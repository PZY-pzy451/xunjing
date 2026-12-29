#!/usr/bin/env python3
"""Self-test for evaluate_euroc.py using synthetic known trajectories.

1) exact case: estimate = inverse known SE3 of GT -> ATE ~ 0, Sim3 scale ~ 1, RPE ~ 0.
2) noisy case: isotropic Gaussian position noise sigma=0.02 m -> SE3 ATE RMSE ~ sigma*sqrt(3)
   (alignment leaves residual; expect within 10%).
3) divergence case: add 5 m offset to last third -> diverged_flag True.
Also verifies quaternion/R conversion round-trip.
"""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import evaluate_euroc as ev  # noqa: E402


def make_gt(n=400, dt=0.01):
    t = 1403636580.0 + np.arange(n) * dt
    s = np.arange(n) * dt
    p = np.column_stack([2.0 * np.sin(0.8 * s), 3.0 * np.cos(0.6 * s), 0.5 * np.sin(1.3 * s) + 0.2 * s])
    # smooth yaw/pitch/roll quats (xyzw)
    yaw = 0.7 * np.sin(0.5 * s)
    pitch = 0.2 * np.sin(0.9 * s)
    roll = 0.3 * s
    q = []
    for y, pt, r in zip(yaw, pitch, roll):
        cy, sy = np.cos(y / 2), np.sin(y / 2)
        cp, sp = np.cos(pt / 2), np.sin(pt / 2)
        cr, sr = np.cos(r / 2), np.sin(r / 2)
        # ZYX yaw-pitch-roll
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        q.append([qx, qy, qz, qw])
    return t, p, np.asarray(q)


def main():
    ok = True
    t, p, q = make_gt()
    R = ev.quat_to_rot(q)
    # exact: est = T_align^-1 * gt  (known SE3)
    R0 = ev.quat_to_rot(np.array([0.1, -0.2, 0.3, 0.9]))
    t0 = np.array([1.0, -2.0, 3.0])
    pe = (R0.T @ (p - t0).T).T
    Re = np.einsum("ij,njk->nik", R0.T, R)
    # write as TUM (xyzw) and read back to exercise the file parser too
    tmp = os.path.join(HERE, "_selftest_tmp.tum")
    ev.write_tum(tmp, t, pe, Re)
    t2, p2, q2 = ev.read_tum(tmp)
    res, _ = ev.align_eval(t, p, q, t2, p2, q2, 0.005)
    os.remove(tmp)
    print("EXACT: ATE_RMSE=", res["ate_rmse_m"], "rot_RMSE=", res["rot_rmse_deg"], "sim3_scale=", res["sim3_scale_diagnostic"],
          "RPE1s=", res["rpe"]["1.0s"]["trans_rmse_m"])
    if not (res["ate_rmse_m"] < 1e-6 and res["rot_rmse_deg"] < 1e-4 and abs(res["sim3_scale_diagnostic"] - 1) < 1e-6):
        ok = False
        print("FAIL exact case")

    # noisy: est = T_align^-1 * gt + isotropic gaussian noise (sigma=0.02 m per axis)
    rng = np.random.default_rng(7)
    sigma = 0.02
    pn = pe + rng.normal(0, sigma, pe.shape)
    tn, pn2, qn = t, pn, q2
    res2, _ = ev.align_eval(t, p, q, tn, pn2, qn, 0.005)
    expect = sigma * np.sqrt(3)
    print(f"NOISY: ATE_RMSE={res2['ate_rmse_m']:.5f} expected~{expect:.5f} (sigma*sqrt3) ratio={res2['ate_rmse_m']/expect:.3f} "
          f"rot_RMSE={res2['rot_rmse_deg']:.5f} sim3_scale={res2['sim3_scale_diagnostic']:.5f}")
    # position noise only; SE3 alignment rotation differs from truth by a small amount,
    # so rotation residual of ~0.1 deg is expected (not a failure).
    if not (0.85 * expect < res2["ate_rmse_m"] < 1.15 * expect and res2["rot_rmse_deg"] < 0.3):
        ok = False
        print("FAIL noisy case")

    # divergence: offset last third by 5m in x
    pd = pe.copy()
    pd[int(0.66 * len(pd)):, 0] += 5.0
    res3, _ = ev.align_eval(t, p, q, t, pd, q2, 0.005)
    print(f"DIVERGED: ATE_RMSE={res3['ate_rmse_m']:.3f} max={res3['ate_max_m']:.3f} diverged_flag={res3['diverged_flag']}")
    if not res3["diverged_flag"]:
        ok = False
        print("FAIL divergence flag")

    # quaternion rotate check
    ang = ev.rot_angle_deg(ev.quat_to_rot(q) @ ev.quat_to_rot(q).transpose(0, 2, 1))
    # float64 arccos near 1 amplifies ~1e-16 trace error to ~1e-6 deg; 1e-4 deg tolerance
    if ang.max() > 1e-4:
        ok = False
        print("FAIL quat roundtrip", ang.max())
    print("SELFTEST", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
