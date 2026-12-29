#!/usr/bin/env python3
"""task-59: evaluate ORB+essential rotation-only TUMs vs GT/ORB and run B10 dyn_calib_cli hand-eye.
GT only for evaluation; the C++ frontend never reads GT. Run from WSL (python3, numpy, cv2 not required here)."""
import csv, json, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ORBROOT = os.path.abspath(os.path.join(HERE, ".."))
VIO = os.path.abspath(os.path.join(ORBROOT, ".."))
FIX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "body_gt_oracle.tum")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")
ORB_TUM = os.path.join(VIO, "results", "dynamic_capture_test", "run_50hz_orb", "camera_trajectory_tum.txt")
RES = os.path.join(VIO, "results", "orb_relrot")
B10 = os.path.join(VIO, "cpp", "build_host", "dyn_calib_cli")
IMU = os.path.join(FIX, "imu.csv")
META = os.path.join(FIX, "meta.json")

def load_tum8(path):
    ts, ps, qs = [], [], []
    for line in open(path, "r", encoding="utf-8", errors="replace"):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        v = s.replace(",", " ").split()
        if len(v) < 8:
            continue
        try:
            v = [float(x) for x in v[:8]]
        except ValueError:
            continue
        ts.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])
    t = np.asarray(ts, float)
    if t.size and np.median(t) > 1e11:
        t = t / 1e9
    p = np.asarray(ps, float); q = np.asarray(qs, float)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(t), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y*y+z*z); R[:, 0, 1] = 2*(x*y-z*w); R[:, 0, 2] = 2*(x*z+y*w)
    R[:, 1, 0] = 2*(x*y+z*w); R[:, 1, 1] = 1 - 2*(x*x+z*z); R[:, 1, 2] = 2*(y*z-x*w)
    R[:, 2, 0] = 2*(x*z-y*w); R[:, 2, 1] = 2*(y*z+x*w); R[:, 2, 2] = 1 - 2*(x*x+y*y)
    o = np.argsort(t, kind="stable"); t, p, R = t[o], p[o], R[o]
    keep = np.r_[np.diff(t) > 1e-9, True]
    return t[keep], p[keep], R[keep]

def ang(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))

def load_gt():
    tb, pb, Rb = load_tum8(BODY)
    s = open(SENSOR).read(); i = s.find("T_BS:"); j = s.find("data:", i); lb = s.find("[", j); rb = s.find("]", lb)
    T = np.array([float(x) for x in s[lb+1:rb].replace("\n", " ").split(",")]).reshape(4, 4)
    Rbs = T[:3, :3]; tbs = T[:3, 3]
    Rwc = Rb @ Rbs[None]; pwc = pb + np.einsum("nij,j->ni", Rb, tbs)
    return tb, pwc, Rwc, T

def stats(e):
    e = np.asarray(e, float)
    if not e.size: return {}
    return {"n": int(e.size), "mean": float(e.mean()), "median": float(np.median(e)),
            "p95": float(np.percentile(e, 95)), "max": float(e.max()), "last": float(e[-1])}

def rpe_rot(t, Rg, Re, dt, tol=0.03):
    errs = []; j = 0; n = len(t)
    for i in range(n):
        target = t[i] + dt; j = max(j, i + 1)
        while j < n and t[j] < target - tol: j += 1
        if j >= n: break
        if abs((t[j]-t[i]) - dt) > tol: continue
        errs.append(ang((Rg[i].T @ Rg[j]).T @ (Re[i].T @ Re[j])))
    e = np.asarray(errs, float)
    if not e.size: return {"delta_s": dt, "n": 0}
    return {"delta_s": dt, "n": int(e.size), "rmse": float(np.sqrt(np.mean(e**2))), "median": float(np.median(e)),
            "p95": float(np.percentile(e, 95)), "max": float(e.max())}

def eval_traj(path, tb, pg, Rg):
    t, p, R = load_tum8(path)
    sel_e, sel_g = [], []
    for k in range(len(t)):
        j = int(np.abs(tb - t[k]).argmin())
        if abs(tb[j] - t[k]) <= 0.02:
            sel_e.append(k); sel_g.append(j)
    out = {"poses": int(len(t)), "gt_matched": int(len(sel_e)), "coverage_of_800": round(len(sel_e)/800.0, 4),
           "span_s": [float(t[0]), float(t[-1])], "max_gap_s": float(np.max(np.diff(t))) if len(t) > 1 else 0.0}
    if len(sel_e) < 10: return out
    sel_e = np.array(sel_e); sel_g = np.array(sel_g)
    te, Re = t[sel_e], R[sel_e]; tg, Rgg = tb[sel_g], Rg[sel_g]
    R_ao = Rgg[0] @ Re[0].T; Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
    e = np.array([ang(Rgg[k].T @ Re_ao[k]) for k in range(len(Re))])
    out["rotation_orientation_anchored"] = stats(e)
    out["rpe_rotation"] = {str(dt): rpe_rot(te, Rgg, Re, dt) for dt in (0.2, 0.5, 1.0)}
    # consecutive relative rotation error (all adjacent GT-matched poses)
    adj = []
    for k in range(len(te) - 1):
        if 0.03 <= te[k+1] - te[k] <= 0.07:
            adj.append(ang((Rgg[k].T @ Rgg[k+1]).T @ (Re[k].T @ Re[k+1])))
    out["adjacent_rel_rot_err"] = stats(adj)
    return out

def b10(traj, tag, T_bs):
    outdir = os.path.join(RES, "b10_" + tag)
    os.makedirs(outdir, exist_ok=True)
    p = subprocess.run([B10, "--traj", traj, "--imu", IMU, "--meta", META, "--out", outdir], capture_output=True, text=True)
    rj = os.path.join(outdir, "result.json")
    d = {"traj": traj, "out_dir": outdir, "exit": p.returncode, "stdout": p.stdout.strip()}
    if not os.path.exists(rj):
        d["error"] = "no result.json"; return d
    j = json.load(open(rj))
    d["status"] = j.get("status"); d["qc_overall"] = j.get("qc", {}).get("overall")
    d["ready_for_R_td"] = j.get("qc", {}).get("ready_for_R_td")
    d["fails"] = j.get("qc", {}).get("fails"); d["warns"] = j.get("qc", {}).get("warns")
    h = j.get("handeye")
    if h:
        Rest = np.array(h["R_cam_imu"], float)
        Rgt = T_bs[:3, :3].T  # R_cam_imu = R_BS^T
        d["R_err_deg"] = ang(Rest.T @ Rgt)
        d["R_cam_imu_euler"] = h.get("R_cam_imu_euler_xyz_deg")
        d["td_est_ms"] = h.get("td_est_ms"); d["td_err_ms"] = float(h.get("td_est_ms", 0.0)) - 0.0
        ci = h.get("td_grid_heuristic_ci_ms") or [0, 0]
        d["td_ci_ms"] = float(ci[1] - ci[0])
        d["ci_heuristic_ms"] = ci
        d["resid_median_deg"] = h.get("residuals_deg", {}).get("median")
        d["resid_mean_deg"] = h.get("residuals_deg", {}).get("mean")
        d["split_R_deg"] = h.get("split_half", {}).get("R_diff_deg")
        d["n_pairs"] = h.get("n_pairs"); d["n_cam_poses"] = h.get("n_cam_poses_used")
        d["elapsed_ms"] = j.get("performance", {}).get("elapsed_ms")
        d["targets"] = {
            "R_err_lt_1.5": bool(d["R_err_deg"] < 1.5),
            "abs_td_err_lt_1ms": bool(abs(d["td_err_ms"]) < 1.0),
            "split_lt_2deg": bool(d["split_R_deg"] is not None and d["split_R_deg"] < 2.0),
            "td_ci_le_12ms": bool(d["td_ci_ms"] <= 12.0),
            "resid_median_lt_0.4deg": bool(d["resid_median_deg"] is not None and d["resid_median_deg"] < 0.4),
        }
        d["all_targets_met"] = all(d["targets"].values()) and d.get("status") == "ok"
    return d

def main():
    tb, pg, Rg, Tbs = load_gt()
    runs = {
        "orb_slam3_ref": ORB_TUM,
        "orb_relrot_adj_s1_v2": os.path.join(RES, "adj_s1_v2", "trajectory_tum.txt"),
    }
    # include any other completed runs listed on command line
    for extra in sys.argv[1:]:
        p = extra.rstrip("/\\")
        runs[os.path.basename(os.path.dirname(p))] = extra
    out = {"task": "task-59 ORB+essential relative-rotation frontend (EuRoC 800-frame synthetic fixture; GT only eval)",
           "fixture": FIX, "b10": {}, "trajectories": {}}
    for name, path in runs.items():
        if not os.path.exists(path):
            continue
        out["trajectories"][name] = eval_traj(path, tb, pg, Rg)
        tag = name
        out["b10"][tag] = b10(path, tag, Tbs)
    # mono_vo reference (task-57) for context
    mono = os.path.join(VIO, "..", "mono_vo", "results_dyncap", "handoff", "mono_vo_metaK_trajectory_tum.txt")
    if os.path.exists(mono):
        out["b10"]["mono_vo_metaK_ref"] = b10(mono, "mono_vo_metaK_ref", Tbs)
    with open(os.path.join(RES, "eval_orb_relrot.json"), "w") as f:
        json.dump(out, f, indent=2)
    for name, r in out["trajectories"].items():
        ro = r.get("rotation_orientation_anchored", {}); rp = r.get("rpe_rotation", {}).get("0.2", {})
        ad = r.get("adjacent_rel_rot_err", {})
        print("%-26s poses=%d gtm=%d span=%.2f | rotOA med=%.3f p95=%.3f max=%.3f | RPE0.2 rmse=%.3f med=%.3f | adjRel median=%.3f rmse=%.3f" % (
            name, r["poses"], r["gt_matched"], r["span_s"][1]-r["span_s"][0], ro.get("median", -1), ro.get("p95", -1), ro.get("max", -1),
            rp.get("rmse", -1), rp.get("median", -1), ad.get("median", -1), ad.get("rmse", -1)))
    print("--- B10 ---")
    for name, b in out["b10"].items():
        if "error" in b:
            print(name, "ERROR", b.get("error"), b.get("stdout"))
            continue
        print("%-26s status=%s qc=%s ready=%s | R_err=%.3f° td=%.3fms CI=%sms resid=%.3f° split=%.3f° pairs=%s | targets=%s ALL=%s" % (
            name, b.get("status"), b.get("qc_overall"), b.get("ready_for_R_td"), b.get("R_err_deg", -1), b.get("td_err_ms", 0),
            b.get("td_ci_ms"), b.get("resid_median_deg", -1), b.get("split_R_deg", -1), b.get("n_pairs"), b.get("targets"), b.get("all_targets_met")))
    print("wrote", os.path.join(RES, "eval_orb_relrot.json"))

if __name__ == "__main__":
    main()
