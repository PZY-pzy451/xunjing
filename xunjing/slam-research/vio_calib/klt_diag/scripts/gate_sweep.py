#!/usr/bin/env python3
"""task-61: limited sweep of gyro-magnitude-gated KLT (existing android host binary, read-only) x B10 f_scale.
Runs the host KLT prototype with different gateDeg / lags into results/klt_diag/klt_g*; never writes Android dirs."""
import json, os, subprocess, time
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
BIN=os.path.join(HOST,"klt_relrot_avg"); B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4); RGT=T[:3,:3].T
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
def b10(tag,traj,f):
    out=os.path.join(RES,"gate_b10",tag); os.makedirs(out,exist_ok=True)
    subprocess.run([B10,"--traj",traj,"--imu",os.path.join(FX,"imu.csv"),"--meta",os.path.join(FX,"meta.json"),"--out",out,"--lag","0.2","--options-json",json.dumps({"f_scale_rad":f})],capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}
    if not h: return {"status":j.get("status")}
    ci=h.get("td_grid_heuristic_ci_ms") or [0,0]
    return {"R_err":ang(np.array(h["R_cam_imu"]).T@RGT),"td":h.get("td_est_ms"),"CI":float(ci[1]-ci[0]),
            "resM":h.get("residuals_deg",{}).get("median"),"p90":h.get("residuals_deg",{}).get("p90"),
            "split":h.get("split_half",{}).get("R_diff_deg"),"conv":h.get("converged"),"pairs":h.get("n_pairs")}
rows=[]
tests=[("1,2,4",5),("1,2,4",10),("1,2,4",15),("1,2,4",20),("1,2,4",30),("1,2,4,8",25),("1,2,4,8",30)]
for lags,gate in tests:
    tag="g%s_lag%s"%(gate,lags.replace(",",""))
    out=os.path.join(RES,"klt_"+tag); os.makedirs(out,exist_ok=True)
    t0=time.time()
    p=subprocess.run([BIN,FX,out,lags,"800","2.0","25","1.5","45","300","1.0",str(gate),"0"],capture_output=True,text=True,cwd=HOST)
    dt=time.time()-t0
    traj=os.path.join(out,"traj_klt.txt")
    r={"tag":tag,"lags":lags,"gate":gate,"sec":round(dt,1),"ok":os.path.exists(traj),"stdout":p.stdout.strip().splitlines()[-2:] if p.stdout else []}
    if os.path.exists(traj):
        r["b10_f0.002"]=b10(tag+"_f.002",traj,0.002)
        r["b10_f0.005"]=b10(tag+"_f.005",traj,0.005)
        b=r["b10_f0.002"]
        if "R_err" in b: print("%-20s %.1fs | f.002: R=%.3f td=%.2f CI=%.1f resM=%.3f p90=%.3f split=%.3f conv=%s pairs=%s"%(tag,dt,b["R_err"],b["td"],b["CI"],b["resM"],b["p90"],b["split"],b["conv"],b["pairs"]))
        b=r["b10_f0.005"]
        if "R_err" in b: print("%-20s        | f.005: R=%.3f td=%.2f CI=%.1f resM=%.3f p90=%.3f split=%.3f conv=%s pairs=%s"%("",b["R_err"],b["td"],b["CI"],b["resM"],b["p90"],b["split"],b["conv"],b["pairs"]))
    else:
        print(tag,"FAILED",p.returncode,p.stderr[-300:])
    rows.append(r)
json.dump(rows,open(os.path.join(RES,"gate_sweep","results.json"),"w"),indent=2)
print("done")
