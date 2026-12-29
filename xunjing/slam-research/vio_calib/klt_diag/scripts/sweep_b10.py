#!/usr/bin/env python3
"""task-61: sweep B10 dyn_calib_cli options on device/host KLT TUMs; GT T_BS only for R_err reporting."""
import json, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
KD = os.path.abspath(os.path.join(HERE, ".."))
VIO = os.path.dirname(KD)
RES = os.path.join(VIO, "results", "klt_diag")
B10 = os.path.join(VIO, "cpp", "build_host", "dyn_calib_cli")
FX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
IMU = os.path.join(FX, "imu.csv"); META = os.path.join(FX, "meta.json")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")
AND = os.path.join(VIO, "..", "..", "android")
DEV = os.path.join(AND, "artifacts", "v12.0.0-ondevice-orbcalib", "device-run", "camera_trajectory_tum_klt.txt")
HOST = os.path.join(AND, "build-logs", "slam-12.0.0-ondevice-orbcalib")

def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))
def R_bs():
    s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
    T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4)
    return T[:3,:3].T  # R_cam_imu_gt = R_BS^T
RGT = R_bs()

def run_b10(tag, traj, lag=0.2, extra=None):
    out = os.path.join(RES, "b10_sweep", tag)
    os.makedirs(out, exist_ok=True)
    cmd = [B10, "--traj", traj, "--imu", IMU, "--meta", META, "--out", out, "--lag", str(lag)]
    if extra: cmd += extra
    p = subprocess.run(cmd, capture_output=True, text=True)
    rj = os.path.join(out, "result.json")
    if not os.path.exists(rj):
        return {"tag": tag, "error": "no result", "stdout": p.stdout, "stderr": p.stderr}
    j = json.load(open(rj)); h = j.get("handeye") or {}
    r = {"tag": tag, "lag": lag, "status": j.get("status"), "qc": j.get("qc", {}).get("overall"),
         "ready": j.get("qc", {}).get("ready_for_R_td"), "pairs": h.get("n_pairs")}
    if h:
        Rest = np.array(h["R_cam_imu"], float)
        r["R_err_deg"] = ang(Rest.T @ RGT)
        r["td_ms"] = h.get("td_est_ms"); r["td_err_ms"] = float(h.get("td_est_ms", 0)) - 0.0
        ci = h.get("td_grid_heuristic_ci_ms") or [0, 0]
        r["ci_ms"] = float(ci[1] - ci[0]); r["ci_range"] = ci
        r["resid_med"] = h.get("residuals_deg", {}).get("median")
        r["resid_p90"] = h.get("residuals_deg", {}).get("p90")
        r["split"] = h.get("split_half", {}).get("R_diff_deg")
        r["td_grid_span"] = h.get("split_half", {}).get("td_grid_span_ms")
        r["converged"] = h.get("converged")
        r["fails"] = j.get("qc", {}).get("fails")
        r["targets"] = {"R<1.5": r["R_err_deg"]<1.5, "|td_err|<1": abs(r["td_err_ms"])<1.0,
                        "split<2": r["split"] is not None and r["split"]<2.0,
                        "CI<=12": r["ci_ms"]<=12.0,
                        "resid_med<0.4": r["resid_med"] is not None and r["resid_med"]<0.4,
                        "p90<4": r["resid_p90"] is not None and r["resid_p90"]<4.0}
    return r

def main():
    os.makedirs(os.path.join(RES, "b10_sweep"), exist_ok=True)
    tum = {"device": DEV,
           "host_klt_124": os.path.join(HOST, "out_klt_124", "traj_klt.txt"),
           "host_klt_234": os.path.join(HOST, "out_klt_234", "traj_klt.txt"),
           "host_klt_g124_25": os.path.join(HOST, "out_klt_g124_25", "traj_klt.txt")}
    rows = []
    # 1) baseline B10 default lag 0.2 (device reproduction check)
    for name, p in tum.items():
        if os.path.exists(p):
            rows.append(run_b10(f"{name}__lag0.20", p, 0.2))
    # 2) B10 lag sweep on device + host_klt_124
    for name in ("device", "host_klt_124"):
        for lag in (0.10, 0.15, 0.25, 0.30, 0.40, 0.50):
            rows.append(run_b10(f"{name}__lag{lag:.2f}", tum[name], lag))
    # 3) f_scale sweep at default lag 0.2 (device + host_klt_124)
    for name in ("device", "host_klt_124"):
        for c in (0.005, 0.01, 0.03, 0.05):
            rows.append(run_b10(f"{name}__lag0.20__f{c}", tum[name], 0.2, ["--options-json", json.dumps({"f_scale_rad": c})]))
    # 4) td grid step finer / range narrower on device at lag 0.2
    for mm, ss in ((20, 0.5), (15, 0.5), (30, 0.5), (15, 1.0)):
        rows.append(run_b10(f"device__lag0.20__tdmax{mm}_step{ss}", DEV, 0.2,
                            ["--td-max-ms", str(mm), "--td-step-ms", str(ss)]))
    json.dump(rows, open(os.path.join(RES, "b10_sweep", "sweep_results.json"), "w"), indent=2)
    print("%-46s %-7s %-5s %6s %6s %6s %6s %6s %6s %6s %-5s" % ("tag", "status", "pairs", "Rerr", "td", "CI", "resM", "p90", "split", "conv", "targets"))
    for r in rows:
        if "R_err_deg" in r:
            t = r.get("targets", {})
            print("%-46s %-7s %5s %6.3f %6.2f %6.1f %6.3f %6.3f %6.3f %-6s %s" % (
                r["tag"], r["status"], r.get("pairs"), r["R_err_deg"], r["td_err_ms"], r["ci_ms"], r["resid_med"], r["resid_p90"], r["split"], r.get("converged"),
                "".join("1" if t.get(k) else "0" for k in ("R<1.5","|td_err|<1","split<2","CI<=12","resid_med<0.4","p90<4"))))
        else:
            print(r.get("tag"), r.get("error"), r.get("stdout", "")[:100])
    print("wrote", os.path.join(RES, "b10_sweep", "sweep_results.json"))

if __name__ == "__main__":
    main()
