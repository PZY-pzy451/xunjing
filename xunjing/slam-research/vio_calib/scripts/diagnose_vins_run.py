#!/usr/bin/env python3
"""Diagnose a VINS-Fusion mono+IMU run: prefix ATE/RPE, divergence onset, orientation convention.
Reuses euroc_eval's evaluator functions; also checks VINS body-frame orientation vs EuRoC GT body orientation.
"""
import sys, json, argparse
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

WS = Path(__file__).resolve().parents[1].parent
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WS / "euroc_eval" / "scripts"))
import evaluate_euroc as ev  # noqa: E402

GT = WS / "datasets" / "Euroc" / "MH_01_easy" / "mav0" / "state_groundtruth_estimate0" / "data.csv"


def read_vins(path):
    ts, ps, qs = [], [], []
    for line in open(path, encoding="utf-8", errors="replace"):
        s = line.strip()
        if not s:
            continue
        v = [float(x) for x in s.split(",") if x.strip() != ""]
        if len(v) < 8:
            continue
        ts.append(v[0] / 1e9); ps.append(v[1:4]); qs.append([v[5], v[6], v[7], v[4]])  # xyzw
    return np.array(ts), np.array(ps), np.array(qs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vio", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--prefixes", default="60,90,120,140,160,9999")
    ap.add_argument("--task", default="vins_mono_imu")
    args = ap.parse_args()
    out = {"vio": args.vio, "task": args.task}
    gt_t, gt_p, gt_q = ev.read_gt(str(GT))
    t, p, q = read_vins(args.vio)
    R_est = Rot.from_quat(q).as_matrix()
    # nearest GT for orientation comparison
    idx = np.clip(np.searchsorted(gt_t, t), 1, len(gt_t) - 1)
    sel = np.where(np.abs(gt_t[idx - 1] - t) < np.abs(gt_t[idx] - t), idx - 1, idx)
    R_gt = Rot.from_quat(gt_q[sel]).as_matrix()
    # world-frame rotation offset R_off = R_gt^T R_est (should be constant if conventions match)
    R_off = np.einsum("nij,njk->nik", np.swapaxes(R_gt, -1, -2), R_est)
    # relative to first offset
    R_rel = np.einsum("ij,njk->nik", R_off[0].T, R_off)
    off_angle = np.rad2deg(np.abs(Rot.from_matrix(R_rel).as_rotvec()).sum(axis=1) / np.sqrt(3))
    out["orientation_offset_first_deg"] = float(np.degrees(np.linalg.norm(Rot.from_matrix(R_off[0]).as_rotvec())))
    out["orientation_offset_drift_deg"] = {"median": float(np.median(off_angle)), "p95": float(np.percentile(off_angle, 95)),
                                          "max": float(off_angle.max())}
    out["orientation_offset_at_t"] = {f"{t[i]-t[0]:.0f}s": float(np.degrees(np.linalg.norm(Rot.from_matrix(R_off[i]).as_rotvec()))) for i in range(0, len(t), max(1, len(t)//10))}
    # Prefix ATE (SE3 Umeyama on matched positions in prefix)
    prefixes = [float(x) for x in args.prefixes.split(",")]
    pres = []
    t0 = t[0]
    for pref in prefixes:
        m = (t - t0) <= pref + 1e-6
        if m.sum() < 10:
            continue
        tt, pp, qq = t[m], p[m], q[m]
        res, data = ev.align_eval(gt_t, gt_p, gt_q, tt, pp, qq, 0.02)
        e_t, p_al, R_al, err_vec, e_R, g_t2, g_p2, g_R2 = data
        rmse = float(np.sqrt(np.mean(np.sum(err_vec ** 2, axis=1))))
        # after position-based alignment, orientation error vs GT
        ang = np.degrees(ev.rot_angle_deg(np.einsum("nij,njk->nik", np.swapaxes(R_al, -1, -2), g_R2)))
        item = {"prefix_s": pref if pref < 9000 else None, "n_matched": res.get("n_matched"),
                "ate_rmse_m": rmse, "ate_max_m": res.get("ate_max_m"), "rot_rmse_deg": float(np.sqrt(np.mean(ang ** 2))),
                "rpe_0.1s_trans_rmse_m": res["rpe"]["0.1s"]["trans_rmse_m"],
                "rpe_0.5s_trans_rmse_m": res["rpe"]["0.5s"]["trans_rmse_m"],
                "rpe_1.0s_trans_rmse_m": res["rpe"]["1.0s"]["trans_rmse_m"],
                "rpe_0.5s_rot_rmse_deg": res["rpe"]["0.5s"]["rot_rmse_deg"],
                "est_duration_s": res.get("est_duration_s")}
        pres.append(item)
    out["prefix_eval"] = pres
    # divergence onset relative to alignment on the first 120 s
    cut = 120.0
    m_cut = (t - t0) <= cut
    res_cut, data_cut = ev.align_eval(gt_t, gt_p, gt_q, t[m_cut], p[m_cut], q[m_cut], 0.02)
    e_t, p_al, R_al, err_vec, e_R, g_t2, g_p2, g_R2 = data_cut
    # apply the same transform to the full trajectory using saved s,R,t from align? recompute alignment directly:
    # Umeyama on cut:
    s, R, tr = ev.umeyama(p[m_cut], gt_p[np.searchsorted(gt_t, t[m_cut])])  # rough
    # Simpler: recompute errors vs GT nearest after aligning prefix using ev.align_eval outputs already gave aligned only cut.
    # For full onset, align full using cut transform via Umeyama source/dest matched by time:
    def match_gt(tt):
        ii = np.clip(np.searchsorted(gt_t, tt), 1, len(gt_t) - 1)
        ss = np.where(np.abs(gt_t[ii - 1] - tt) < np.abs(gt_t[ii] - tt), ii - 1, ii)
        return ss
    sel_all = match_gt(t)
    s_c, R_c, t_c = ev.umeyama(p[m_cut], gt_p[sel_all[m_cut]], with_scale=False)
    p_all_al = s_c * (R_c @ p.T).T + t_c
    err_all = np.linalg.norm(p_all_al - gt_p[sel_all], axis=1)
    out["align_first_120s"] = {"s": float(s_c), "R_det": float(np.linalg.det(R_c))}
    onset = {}
    for th in (0.2, 0.5, 1.0, 2.0, 5.0):
        over = np.where(err_all > th)[0]
        onset[f"first_err_gt_{th}m_s"] = float(t[over[0]] - t0) if len(over) else None
    out["divergence_onset"] = onset
    out["error_curve"] = [{"t_s": float(t[i] - t0), "err_m": float(err_all[i])} for i in range(0, len(t), 10)]
    # last 20s positions
    out["max_pos_m"] = float(np.linalg.norm(p, axis=1).max())
    out["vins_path_len_m"] = float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())
    out["gt_body_path_len_m"] = float(np.linalg.norm(np.diff(gt_p, axis=0), axis=1).sum())
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in out.items() if k not in ("error_curve",)}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
