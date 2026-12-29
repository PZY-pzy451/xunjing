#!/usr/bin/env python3
"""task-57: evaluate mono_vo camera trajectories on the 800-frame dynamic-capture fixture
against GW body GT (oracle) / EuRoC cam0 T_BS, and compare with the existing ORB-SLAM3
camera trajectory.  GT is used ONLY for evaluation (not by mono_vo / ORB).

Metrics:
  - coverage: poses, GT-matched poses, matched/800, matched/poses, span, max gap
  - rotation error: orientation anchored at first matched GT pose (mean/median/p95/max deg)
  - relative rotation error (RPE rotation) at dt=0.5/1.0/2.0 s (deg RMSE/median)
  - position Sim3 ATE (mono scale arbitrary): Umeyama est->GT camera centres; RMSE/terminal/scale
  - mono vs ORB orientation difference (anchored at first common pose)
"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402

FIX_BASE = os.path.join(ROOT, "..", "vio_calib", "results", "dynamic_capture_test")
FIXTURE = os.path.join(FIX_BASE, "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY_GT = os.path.join(FIX_BASE, "fixture", "body_gt_oracle.tum")
SENSOR_YAML = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")
ORB_TUM = os.path.join(FIX_BASE, "run_50hz_orb", "camera_trajectory_tum.txt")
OUT_DIR = os.path.join(ROOT, "results_dyncap")


def load_tum8(path):
    ts, ps, qs = [], [], []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            p = s.replace(",", " ").split()
            if len(p) < 8:
                continue
            try:
                v = [float(x) for x in p[:8]]
            except ValueError:
                continue
            ts.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])  # xyzw
    t = np.asarray(ts, dtype=float)
    if t.size and np.median(t) > 1e11:
        t = t / 1e9  # ns -> s
    p = np.asarray(ps, dtype=float)
    q = np.asarray(qs, dtype=float)
    # xyzw -> rotation matrix (scipy not available; use quaternion formula)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(t), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - z * w); R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w); R[:, 2, 1] = 2 * (y * z + x * w); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    order = np.argsort(t, kind="stable")
    t, p, R = t[order], p[order], R[order]
    keep = np.r_[np.diff(t) > 1e-9, True]
    return t[keep], p[keep], R[keep]


def rot_angle_deg(R):
    c = (np.trace(R) - 1.0) * 0.5
    c = max(-1.0, min(1.0, float(c)))
    return float(np.degrees(np.arccos(c)))


def load_camera_gt():
    # body GT oracle: T_wb (xyzw, seconds, rebased epoch)
    tb, pb, Rb = load_tum8(BODY_GT)
    # T_BS from EuRoC cam0 sensor.yaml
    s = open(SENSOR_YAML, "r", encoding="utf-8", errors="replace").read()
    i = s.find("T_BS:")
    j = s.find("data:", i)
    lb = s.find("[", j)
    rb = s.find("]", lb)
    nums = [float(x) for x in s[lb + 1:rb].replace("\n", " ").split(",")]
    T_bs = np.array(nums, dtype=float).reshape(4, 4)
    R_bs = T_bs[:3, :3]
    t_bs = T_bs[:3, 3]
    R_wc = Rb @ R_bs[None, :, :]
    p_wc = pb + np.einsum("nij,j->ni", Rb, t_bs)
    return tb, p_wc, R_wc, T_bs


def stats_rot(errs):
    e = np.asarray(errs, dtype=float)
    if e.size == 0:
        return {}
    return {"n": int(e.size), "mean_deg": float(e.mean()), "median_deg": float(np.median(e)),
            "p95_deg": float(np.percentile(e, 95)), "max_deg": float(e.max()), "last_deg": float(e[-1])}


def rpe_rot(t, Rg, Re, dt, tol=0.03):
    errs = []
    n = len(t)
    j = 0
    for i in range(n):
        target = t[i] + dt
        j = max(j, i + 1)
        while j < n and t[j] < target - tol:
            j += 1
        if j >= n:
            break
        if abs((t[j] - t[i]) - dt) > tol:
            continue
        dRg = Rg[i].T @ Rg[j]
        dRe = Re[i].T @ Re[j]
        errs.append(rot_angle_deg(dRg.T @ dRe))
    e = np.asarray(errs, dtype=float)
    if e.size == 0:
        return {"delta_s": dt, "n_pairs": 0}
    return {"delta_s": dt, "n_pairs": int(e.size), "rmse_deg": float(np.sqrt(np.mean(e ** 2))),
            "mean_deg": float(e.mean()), "median_deg": float(np.median(e)), "p95_deg": float(np.percentile(e, 95)),
            "max_deg": float(e.max())}


def evaluate(tum_path, tb, pg, Rg, gt_tol=0.02):
    t, p, R = load_tum8(tum_path)
    if len(t) == 0:
        return None
    # match each est pose to nearest GT time
    sel_e, sel_g = [], []
    for k in range(len(t)):
        j = int(np.abs(tb - t[k]).argmin())
        if abs(tb[j] - t[k]) <= gt_tol:
            sel_e.append(k); sel_g.append(j)
    out = {"tum": tum_path, "poses": int(len(t)), "span_s": [float(t[0]), float(t[-1])],
           "max_gap_s": float(np.max(np.diff(t))) if len(t) > 1 else 0.0,
           "gt_matched": int(len(sel_e)), "gt_coverage_of_800": round(len(sel_e) / 800.0, 4),
           "gt_match_of_poses": round(len(sel_e) / len(t), 4)}
    if len(sel_e) < 10:
        return out
    sel_e = np.array(sel_e); sel_g = np.array(sel_g)
    te, pe, Re = t[sel_e], p[sel_e], R[sel_e]
    tgg, pgg, Rgg = tb[sel_g], pg[sel_g], Rg[sel_g]
    # orientation anchored at first matched GT pose
    R_ao = Rgg[0] @ Re[0].T
    Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
    rot_err = np.array([rot_angle_deg(Rgg[k].T @ Re_ao[k]) for k in range(len(Re))])
    out["rotation_orientation_anchored"] = stats_rot(rot_err)
    out["rpe_rotation"] = {str(dt): rpe_rot(te, Rgg, Re, dt) for dt in (0.5, 1.0, 2.0)}
    # position Sim3 (est->GT camera centres)
    R_s, t_s, s = ev.umeyama(pe, pgg, True)
    pe_al = s * (R_s @ pe.T).T + t_s
    e = np.linalg.norm(pe_al - pgg, axis=1)
    out["position_sim3"] = {"n": int(len(e)), "ate_rmse_m": float(np.sqrt(np.mean(e ** 2))),
                            "ate_mean_m": float(e.mean()), "ate_median_m": float(np.median(e)),
                            "ate_p95_m": float(np.percentile(e, 95)), "ate_max_m": float(e.max()),
                            "terminal_m": float(e[-1]), "sim3_scale_est_to_gt": float(s),
                            "gt_path_m": float(np.sum(np.linalg.norm(np.diff(pgg, axis=0), axis=1)))}
    return out, (te, Re)


def main():
    tb, pg, Rg, T_bs = load_camera_gt()
    print("GT body poses:", len(tb), "t=[%.3f, %.3f]s; T_BS t=" % (tb[0], tb[-1]), np.round(T_bs[:3, 3], 4).tolist())
    runs = {
        "mono_vo_metaK_full": os.path.join(OUT_DIR, "euroc_fixture_metaK_full", "trajectory_tum.txt"),
        "mono_vo_assumedK_full": os.path.join(OUT_DIR, "euroc_fixture_assumedK_full", "trajectory_tum.txt"),
        "mono_vo_metaK_stride2": os.path.join(OUT_DIR, "euroc_fixture_metaK_stride2", "trajectory_tum.txt"),
        "mono_vo_metaK_tf600": os.path.join(OUT_DIR, "euroc_fixture_metaK_tf600", "trajectory_tum.txt"),
        "mono_vo_metaK_ba_light": os.path.join(OUT_DIR, "euroc_fixture_metaK_ba_light", "trajectory_tum.txt"),
        "orb_slam3_640x480": ORB_TUM,
    }
    res = {}
    cache = {}
    for name, path in runs.items():
        if not os.path.exists(path):
            continue
        r = evaluate(path, tb, pg, Rg)
        if r is None:
            continue
        if isinstance(r, tuple):
            res[name], cache[name] = r[0], r[1]
        else:
            res[name] = r
    # ORB vs mono meta-K: orientation difference anchored at first common matched time
    for other in ("mono_vo_metaK_full", "mono_vo_assumedK_full"):
        if other in cache and "orb_slam3_640x480" in cache:
            to, Ro = cache[other]
            tb2, Rorb = cache["orb_slam3_640x480"]
            common = []
            for k in range(len(to)):
                j = int(np.abs(tb2 - to[k]).argmin())
                if abs(tb2[j] - to[k]) <= 0.02:
                    common.append((k, j))
            if len(common) >= 10:
                ks = np.array([c[0] for c in common]); js = np.array([c[1] for c in common])
                R_align = Rorb[js[0]] @ Ro[ks[0]].T
                Re_al = np.einsum("ij,njk->nik", R_align, Ro[ks])
                errs = np.array([rot_angle_deg(Rorb[js[i]].T @ Re_al[i]) for i in range(len(ks))])
                res[other]["vs_orb_orientation_anchored"] = stats_rot(errs)
                res[other]["vs_orb_common_poses"] = int(len(common))
    out = {"task": "task-57 mono_vo on dynamic-capture fixture (800 frames, 640x480@20fps, synthetic from EuRoC MH01)",
           "note": "SYNTHETIC FIXTURE, not real Android/Mi8SE capture. GT = EuRoC GT body (oracle) x T_BS (cam0). GT only for evaluation. T_wc convention; monocular scale arbitrary (position Sim3).",
           "gt": {"body_poses": int(len(tb)), "t_span_s": [float(tb[0]), float(tb[-1])], "T_BS": T_bs.tolist(),
                  "camera_gt_note": "T_wc_gt = T_wb_gt * T_BS (camera->world)"},
           "runs": res,
           "tum_convention": "standard TUM: timestamp_ns tx ty tz qx qy qz qw; T_wc (camera->world); TRACKING frames only; ms? see dyncap_run_config.json (tum_timestamp=ns)"}
    with open(os.path.join(OUT_DIR, "eval_dyncap.json"), "w") as f:
        json.dump(out, f, indent=2)
    for name, r in res.items():
        rot = r.get("rotation_orientation_anchored", {})
        rpe = r.get("rpe_rotation", {})
        pos = r.get("position_sim3", {})
        print("== %s ==" % name)
        print("  poses=%d gt_matched=%d gt_cov/800=%.3f match/poses=%.3f span=%s max_gap=%.3f" % (
            r["poses"], r["gt_matched"], r["gt_coverage_of_800"], r["gt_match_of_poses"], r["span_s"], r["max_gap_s"]))
        if rot:
            print("  rotOA(deg): mean=%.3f median=%.3f p95=%.3f max=%.3f last=%.3f" % (
                rot["mean_deg"], rot["median_deg"], rot["p95_deg"], rot["max_deg"], rot["last_deg"]))
        for dt in ("0.5", "1.0", "2.0"):
            q = rpe.get(dt, {})
            if q.get("n_pairs"):
                print("  RPErot dt=%ss n=%d rmse=%.3f median=%.3f p95=%.3f deg" % (dt, q["n_pairs"], q["rmse_deg"], q["median_deg"], q["p95_deg"]))
        if pos:
            print("  pos Sim3: ATE=%.4f m terminal=%.4f max=%.4f scale=%.3f gtpath=%.2f m" % (
                pos["ate_rmse_m"], pos["terminal_m"], pos["ate_max_m"], pos["sim3_scale_est_to_gt"], pos["gt_path_m"]))
        if "vs_orb_orientation_anchored" in r:
            v = r["vs_orb_orientation_anchored"]
            print("  mono-vs-ORB rot(deg, common=%d): median=%.3f p95=%.3f max=%.3f" % (
                r["vs_orb_common_poses"], v["median_deg"], v["p95_deg"], v["max_deg"]))
    print("wrote", os.path.join(OUT_DIR, "eval_dyncap.json"))


if __name__ == "__main__":
    main()
