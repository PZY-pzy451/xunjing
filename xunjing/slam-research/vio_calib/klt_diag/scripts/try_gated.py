#!/usr/bin/env python3
"""task-61: focus on best host candidate (gated KLT g124_25) x f_scale x lag x td range; best effort CI<=12 check."""
import json, os, subprocess
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli")
FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
TRAJ=os.path.join(HOST,"out_klt_g124_25","traj_klt.txt")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4); RGT=T[:3,:3].T
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def run(tag, f=None, lag=0.2, extra=None):
    out=os.path.join(RES,"gated_best",tag); os.makedirs(out,exist_ok=True)
    cmd=[B10,"--traj",TRAJ,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag)]
    if f is not None: cmd+=["--options-json",json.dumps({"f_scale_rad":f})]
    if extra: cmd+=extra
    subprocess.run(cmd,capture_output=True,text=True)
    rj=os.path.join(out,"result.json")
    if not os.path.exists(rj): return {"tag":tag,"error":"no result"}
    j=json.load(open(rj)); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    r={"tag":tag,"lag":lag,"f":f,"status":j.get("status"),"pairs":h.get("n_pairs")}
    if h:
        r.update({"R_err_deg":ang(np.array(h["R_cam_imu"]).T@RGT),"td_err_ms":h.get("td_est_ms"),
                  "ci_ms":(lambda c: float(c[1]-c[0]) if c else None)(h.get("td_grid_heuristic_ci_ms")),
                  "resid_med":h.get("residuals_deg",{}).get("median"),"resid_p90":h.get("residuals_deg",{}).get("p90"),
                  "split":h.get("split_half",{}).get("R_diff_deg"),"converged":h.get("converged")})
    return r
rows=[]
for lag in (0.10,0.15,0.20,0.30,0.40):
    rows.append(run("g124_f0.005_lag%.2f"%lag, 0.005, lag))
for f in (0.002,0.003,0.004):
    rows.append(run("g124_f%.3f_lag0.20"%f, f, 0.20))
for mm in (10,15,20):
    rows.append(run("g124_f0.005_lag0.20_tdmax%d"%mm, 0.005, 0.20, ["--td-max-ms",str(mm),"--td-step-ms","0.5"]))
json.dump(rows,open(os.path.join(RES,"gated_best","results.json"),"w"),indent=2)
for r in rows:
    if "R_err_deg" in r:
        print("%-34s pairs=%s Rerr=%.3f td=%.2f CI=%.1f resM=%.3f p90=%.3f split=%.3f conv=%s"%(r["tag"],r["pairs"],r["R_err_deg"],r["td_err_ms"],r["ci_ms"],r["resid_med"],r["resid_p90"],r["split"],r.get("converged")))
    else: print(r)
