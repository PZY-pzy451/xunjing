#!/usr/bin/env python3
"""task-66: edge-level gyro-angle normalization on host KLT prototype (lags 1,2,4) + B10 evaluation.
Modified copy: host_klt_norm/klt_relrot_avg_norm.cpp (same as android host prototype + normMode args 13-16)."""
import json, os, subprocess, sys, time
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
BIN=os.path.join(KD,"host_klt_norm","klt_relrot_avg_norm"); B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli")
IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json"); SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
sys.path.insert(0,HERE); import gyro_norm_tum as gnt
s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4); RGT=T[:3,:3].T

def b10(tag,traj,f,lag=0.2):
    out=os.path.join(RES,"edge_norm","b10_"+tag); os.makedirs(out,exist_ok=True)
    subprocess.run([B10,"--traj",traj,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag),"--options-json",json.dumps({"f_scale_rad":f})],capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}
    if not h: return {"status":j.get("status")}
    ci=h.get("td_grid_heuristic_ci_ms") or [0,0]
    return {"pairs":h.get("n_pairs"),"R_err":gnt.ang(np.array(h["R_cam_imu"]).T@RGT),"td_err":h.get("td_est_ms"),"CI":float(ci[1]-ci[0]),
            "resM":h.get("residuals_deg",{}).get("median"),"p90":h.get("residuals_deg",{}).get("p90"),"split":h.get("split_half",{}).get("R_diff_deg"),"conv":h.get("converged")}

def main():
    tb,pg,Rg,_=gnt.load_gt()
    os.makedirs(os.path.join(RES,"edge_norm"),exist_ok=True)
    # args after fixture,out: lags nfeat fbMax minInl rth maxAng sweeps huber gateDeg rotMode normMode rmin rmax minAngleDeg
    V=[("norm_all_c033_3",    ["1,2,4","800","2.0","25","1.5","45","300","1.0","0","0","1","0.33","3.0","0"]),
       ("norm_all_c05_2",     ["1,2,4","800","2.0","25","1.5","45","300","1.0","0","0","1","0.5","2.0","0"]),
       ("norm_all_c025_4",    ["1,2,4","800","2.0","25","1.5","45","300","1.0","0","0","1","0.25","4.0","0"]),
       ("norm_angGE03_c033_3",["1,2,4","800","2.0","25","1.5","45","300","1.0","0","0","1","0.33","3.0","0.3"]),
       ("norm_angGE05_c033_3",["1,2,4","800","2.0","25","1.5","45","300","1.0","0","0","1","0.33","3.0","0.5"]),
       ("norm_all_gate25",    ["1,2,4","800","2.0","25","1.5","45","300","1.0","25","0","1","0.33","3.0","0"]),
       ("lags12_norm_c033_3", ["1,2","800","2.0","25","1.5","45","300","1.0","0","0","1","0.33","3.0","0"]),
       ("norm_all_c033_3_lag124_8192",["1,2,4,8","800","2.0","25","1.5","45","300","1.0","0","0","1","0.33","3.0","0"]),
       ]
    out={"task":"task-66 edge-level gyro-angle normalization on host KLT prototype","variants":{}}
    for tag,args in V:
        outdir=os.path.join(RES,"edge_norm",tag); os.makedirs(outdir,exist_ok=True)
        t0=time.time(); p=subprocess.run([BIN,FX,outdir]+args,capture_output=True,text=True,cwd=KD); dt=time.time()-t0
        traj=os.path.join(outdir,"traj_klt.txt"); r={"args":args,"sec":round(dt,1),"stdout":p.stdout.strip().splitlines()[-3:] if p.stdout else []}
        if os.path.exists(traj):
            t,R=gnt.load_tum(traj); ev=gnt.eval_gt(t,R,tb,Rg)
            b2=b10(tag+"_f.002",traj,0.002); b02=b10(tag+"_f.02",traj,0.02)
            r.update({"eval":ev,"b10_f.002":b2,"b10_f.02":b02,"traj":traj})
            print("%-26s %.0fs | rotOA med=%.2f max=%.2f rpe02=%.2f ratio=%.2f | f.002: R=%.3f td=%.2f CI=%.1f res=%.3f p90=%.3f split=%.3f conv=%s pairs=%s | f.02: R=%.3f split=%.3f CI=%.1f"%(
                tag,dt,ev["rotOA_med"],ev["rotOA_max"],ev["rpe02_rmse"],ev["sum_ratio"],
                b2.get("R_err",-1),b2.get("td_err",0),b2.get("CI",0),b2.get("resM",0),b2.get("p90",0),b2.get("split",0),b2.get("conv"),b2.get("pairs",0),
                b02.get("R_err",-1),b02.get("split",0),b02.get("CI",0)))
            print("   stdout:", r["stdout"][-2:])
        else: print(tag,"FAILED",p.returncode,p.stderr[-200:])
        out["variants"][tag]=r
    json.dump(out,open(os.path.join(RES,"edge_norm","edge_norm_results.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"edge_norm","edge_norm_results.json"))
if __name__=="__main__": main()
