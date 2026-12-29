#!/usr/bin/env python3
"""task-63: verify gyro-gated KLT (g10/g25) + B10 f_scale=0.002 on host; build handoff artifacts in results/klt_diag/handoff."""
import json, os, shutil, subprocess
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli"); IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4); RGT=T[:3,:3].T
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))
TRAJS={"g10":{"path":os.path.join(RES,"klt_g10_lag124","traj_klt.txt"),"gate":10.0,"src":"results/klt_diag/klt_g10_lag124/traj_klt.txt (host klt_relrot_avg.cpp, lags 1,2,4, gate=10deg)"},
       "g25":{"path":os.path.join(HOST,"out_klt_g124_25","traj_klt.txt"),"gate":25.0,"src":"android/build-logs/slam-12.0.0-ondevice-orbcalib/out_klt_g124_25/traj_klt.txt (host klt_relrot_avg.cpp, lags 1,2,4, gate=25deg)"}}
def run(tag,traj,f,lag=0.2):
    out=os.path.join(RES,"handoff","b10_"+tag); os.makedirs(out,exist_ok=True)
    cmd=[B10,"--traj",traj,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag),"--options-json",json.dumps({"f_scale_rad":f})]
    subprocess.run(cmd,capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    if not h: return {"status":j.get("status"),"fails":qc.get("fails")}
    ci=h.get("td_grid_heuristic_ci_ms") or [0,0]
    r={"pairs":h.get("n_pairs"),"R_err_deg":ang(np.array(h["R_cam_imu"]).T@RGT),"td_err_ms":h.get("td_est_ms"),
       "ci_ms":float(ci[1]-ci[0]),"ci_range":ci,"resid_med":h.get("residuals_deg",{}).get("median"),
       "resid_p90":h.get("residuals_deg",{}).get("p90"),"split":h.get("split_half",{}).get("R_diff_deg"),
       "converged":h.get("converged"),"euler":h.get("R_cam_imu_euler_xyz_deg"),"status":j.get("status")}
    r["targets"]={"R<1.5":r["R_err_deg"]<1.5,"|td|<1":abs(r["td_err_ms"])<1.0,"split<2":r["split"]<2.0,
                  "resid_med<0.4":r["resid_med"]<0.4,"p90<4":r["resid_p90"]<4.0,"CI<=12":r["ci_ms"]<=12.0}
    r["klt_b10_targets_met_excluding_CI"]=all(v for k,v in r["targets"].items() if k!="CI<=12")
    return r
def main():
    out={"task":"task-63 gyro-gated KLT + B10 f_scale=0.002 host verification & Android patch handoff","date":"2026-12-29",
         "gate_definition":"gateDeg in DEGREES (NOT 0.10/0.25 rad). Reject edge (i,j) if |angle(R_essential_i_j) - | integral_{t_i}^{t_j}(gyro - bias) dt || > gateDeg. bias = mean of lowest-variance 1s sliding window (step nw/4); integral = trapezoid of bias-corrected gyro vectors; endpoints = sorted gyroT lower_bound at frame sensor_timestamp_ns; edge-level (at edge creation in nativeStep, equivalent before averaging); only gyro magnitude used (no axes/td). g10=10.0 deg, g25=25.0 deg; 0 disables.",
         "note_targets":"CI<=12ms is NOT met by g10/g25 (24/29ms); left to B10 CI/bootstrap task. R_err is host GT-only evaluation (not available on device).",
         "trajs":{},"handoff":{}}
    os.makedirs(os.path.join(RES,"handoff"),exist_ok=True)
    for name,info in TRAJS.items():
        traj=info["path"]; dst=os.path.join(RES,"handoff","klt_%s_trajectory_tum.txt"%name)
        if os.path.exists(traj): shutil.copyfile(traj,dst); info["handoff_tum"]="results/klt_diag/handoff/klt_%s_trajectory_tum.txt"%name
        rows={}
        for f in (0.02,0.005,0.002):
            rows["f%.3f"%f]=run("%s_f%.3f_lag0.20"%(name,f),traj,f,0.2)
        rows["f0.002_lag0.25"]=run("%s_f0.002_lag0.25"%name,traj,0.002,0.25)
        out["trajs"][name]={"gate_deg":info["gate"],"src":info["src"],"handoff_tum":info.get("handoff_tum"),"results":rows}
        print("== %s (gate %s deg) =="%(name,info["gate"]))
        for k,r in rows.items():
            if "R_err_deg" in r:
                print("  %-18s pairs=%s R=%.3f td=%.2f CI=%.1f resM=%.3f p90=%.3f split=%.3f conv=%s targets=%s exCI=%s"%(k,r["pairs"],r["R_err_deg"],r["td_err_ms"],r["ci_ms"],r["resid_med"],r["resid_p90"],r["split"],r["converged"],"".join("1" if r["targets"][x] else "0" for x in ("R<1.5","|td|<1","split<2","resid_med<0.4","p90<4","CI<=12")),r["klt_b10_targets_met_excluding_CI"]))
            else: print("  ",k,r)
    cfg={"lags":[1,2,4],"nfeat":800,"fb_max_px":2.0,"win":21,"max_level":4,"ransac_px":1.5,"min_inliers":25,"max_angle_deg":45.0,"sweeps":300,"huber_deg":1.0,"gate_deg_primary":25.0,"gate_deg_alt":10.0,
         "b10":{"lag_s":0.2,"f_scale_rad":0.002,"other_defaults":"td_max_ms30, td_step_ms1, tum abs standard"},
         "host_prototype_cmd":"klt_relrot_avg <fixture> <out> 1,2,4 800 2.0 25 1.5 45 300 1.0 <gateDeg> 0 ; B10 --traj out/traj_klt.txt --imu ... --meta ... --out b10 --options-json '{\"f_scale_rad\":0.002}'",
         "recommendation":"v14 A/B: primary g25 (KLT_GATE_DEG=25.0); alternative g10 (10.0); B10 optionsJson {\"f_scale_rad\":0.002}; keep v13/ungated as control; if device CI still >12 (expected ~24-29ms) -> still FAIL+diagnostic, no threshold lowering.",
         "expected_if_device_behaves_like_host":{"g25":out["trajs"].get("g25",{}).get("results",{}).get("f0.002"),
                                              "g10":out["trajs"].get("g10",{}).get("results",{}).get("f0.002")},
         "device_expected_caveat":"Device ungated trajectory differs from host (RPE0.2 2.48 vs 1.84 deg; orientation diff median 29.8 deg); gate benefit on device is expected (more jitter -> more outlier edges rejected) but NOT directly host-testable (device raw edges not exported); must A/B on v14. CI forecast: host gated 24-29ms, likely still >12 on device unless bootstrap CI changes."}
    json.dump(out,open(os.path.join(RES,"gate_patch_host_results.json"),"w"),indent=2)
    json.dump(cfg,open(os.path.join(RES,"handoff","klt_gate_config.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"gate_patch_host_results.json"))
if __name__=="__main__": main()
