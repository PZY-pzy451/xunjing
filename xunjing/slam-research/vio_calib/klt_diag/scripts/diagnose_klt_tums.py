#!/usr/bin/env python3
"""task-61: diagnose device v12 KLT TUM vs host KLT prototypes / ORB-SLAM3 / GT; also B10 extra f_scale & frozen-frame tests."""
import json, os, subprocess
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
KD = os.path.abspath(os.path.join(HERE, ".."))
VIO = os.path.dirname(KD)
RES = os.path.join(VIO, "results", "klt_diag")
B10 = os.path.join(VIO, "cpp", "build_host", "dyn_calib_cli")
FX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "body_gt_oracle.tum")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")
AND = os.path.join(VIO, "..", "..", "android")
DEV = os.path.join(AND, "artifacts", "v12.0.0-ondevice-orbcalib", "device-run", "camera_trajectory_tum_klt.txt")
HOST = os.path.join(AND, "build-logs", "slam-12.0.0-ondevice-orbcalib")
ORB = os.path.join(VIO, "results", "dynamic_capture_test", "run_50hz_orb", "camera_trajectory_tum.txt")
IMU = os.path.join(FX, "imu.csv"); META = os.path.join(FX, "meta.json")


def load_tum(path):
    t=[]; ps=[]; qs=[]
    for line in open(path, "r", encoding="utf-8", errors="replace"):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=s.replace(",", " ").split()
        if len(v)<8: continue
        try: v=[float(x) for x in v[:8]]
        except ValueError: continue
        t.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])
    t=np.asarray(t, float); ps=np.asarray(ps, float); qs=np.asarray(qs, float)
    if t.size and np.median(t)>1e11: t=t/1e9
    x,y,z,w=qs[:,0],qs[:,1],qs[:,2],qs[:,3]
    R=np.empty((len(t),3,3))
    R[:,0,0]=1-2*(y*y+z*z); R[:,0,1]=2*(x*y-z*w); R[:,0,2]=2*(x*z+y*w)
    R[:,1,0]=2*(x*y+z*w); R[:,1,1]=1-2*(x*x+z*z); R[:,1,2]=2*(y*z-x*w)
    R[:,2,0]=2*(x*z-y*w); R[:,2,1]=2*(y*z+x*w); R[:,2,2]=1-2*(x*x+y*y)
    o=np.argsort(t, kind="stable")
    return t[o], ps[o], R[o]

def ang(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))))

def load_gt():
    t=[]; p=[]; R=[]
    for line in open(BODY):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=[float(x) for x in s.split()]; t.append(v[0]); p.append(v[1:4]); q=v[4:8]
        x,y,z,w=q; R.append(np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]))
    s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
    T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4)
    R=np.array(R); p=np.array(p); t=np.array(t)
    return t, p+np.einsum("nij,j->ni",R,T[:3,3]), R@T[:3,:3][None], T[:3,:3].T

def stats(e):
    e=np.asarray(e,float)
    if not e.size: return {}
    return {"n": int(e.size), "mean": float(e.mean()), "median": float(np.median(e)), "p95": float(np.percentile(e,95)), "max": float(e.max()), "last": float(e[-1])}

def matched(t, tg, tol=0.02):
    sel=[]; gi=[]
    for k in range(len(t)):
        j=int(np.abs(tg-t[k]).argmin())
        if abs(tg[j]-t[k])<=tol: sel.append(k); gi.append(j)
    return np.array(sel), np.array(gi)

def eval_tum(path, tb, pg, Rg):
    t,p,R=load_tum(path); sel,gi=matched(t,tb)
    te,Re=t[sel],R[sel]; tg,Rgg=tb[gi],Rg[gi]
    R_ao=Rgg[0]@Re[0].T; Re_ao=np.einsum("ij,njk->nik",R_ao,Re)
    e=np.array([ang(Rgg[k].T@Re_ao[k]) for k in range(len(Re))])
    # RPE rot for lags 0.2, 0.5, 1.0
    rpe={}
    for dt in (0.2,0.5,1.0):
        es=[]; j=0
        for i in range(len(te)):
            target=te[i]+dt; j=max(j,i+1)
            while j<len(te) and te[j]<target-0.03: j+=1
            if j>=len(te): break
            if abs((te[j]-te[i])-dt)>0.03: continue
            es.append(ang((Rgg[i].T@Rgg[j]).T@(Re[i].T@Re[j])))
        es=np.asarray(es); rpe[str(dt)]={"n":int(es.size),"rmse":float(np.sqrt(np.mean(es**2))) if es.size else None,"median":float(np.median(es)) if es.size else None,"p95":float(np.percentile(es,95)) if es.size else None}
    # cumulative relative angle on consecutive matched (0.05s steps)
    sg=se=0.0; nstep=0
    for k in range(len(te)-1):
        if 0.03<=te[k+1]-te[k]<=0.07:
            sg+=ang(Rgg[k].T@Rgg[k+1]); se+=ang(Re[k].T@Re[k+1]); nstep+=1
    # frozen frames: consecutive identical quaternion (angle < 1e-4 deg)
    fr=[]
    for k in range(len(t)-1):
        if ang(R[k].T@R[k+1])<1e-4: fr.append(k+1)
    runs=[]
    for k in fr:
        if runs and k==runs[-1][-1]+1: runs[-1].append(k)
        else: runs.append([k])
    return {"poses": int(len(t)), "gt_matched": int(len(sel)), "rotOA": stats(e), "rpe_rot": rpe,
            "sum_rel_deg": {"gt": float(sg), "est": float(se), "nsteps": nstep, "ratio": float(se/sg) if sg>0 else None},
            "frozen_frames": int(len(fr)), "frozen_runs": runs,
            "end_pose": {"t": float(t[-1]), "q": [float(x) for x in load_q(path)[-1]]}}

def load_q(path):
    qs=[]
    for line in open(path):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=s.split()
        if len(v)>=8: qs.append([float(x) for x in v[4:8]])
    return np.asarray(qs)

def b10(tag, traj, lag=0.2, extra=None):
    out=os.path.join(RES,"b10_extra",tag); os.makedirs(out,exist_ok=True)
    cmd=[B10,"--traj",traj,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag)]
    if extra: cmd+=extra
    subprocess.run(cmd,capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    r={"tag":tag,"traj":traj,"lag":lag,"status":j.get("status"),"pairs":h.get("n_pairs")}
    if h:
        r.update({"R_err_deg": ang(np.array(h["R_cam_imu"]).T @ RGT_GLOBAL["R"]), "td_err_ms": h.get("td_est_ms"),
                  "ci_ms": (lambda c: float(c[1]-c[0]) if c else None)(h.get("td_grid_heuristic_ci_ms")),
                  "resid_med": h.get("residuals_deg",{}).get("median"), "resid_p90": h.get("residuals_deg",{}).get("p90"),
                  "split": h.get("split_half",{}).get("R_diff_deg"), "converged": h.get("converged"),
                  "fails": qc.get("fails")})
    return r

RGT_GLOBAL={}

def main():
    tb,pg,Rg,Rgt=load_gt(); RGT_GLOBAL["R"]=Rgt
    paths={"device_v12":DEV,"host_klt_124":os.path.join(HOST,"out_klt_124","traj_klt.txt"),
           "host_klt_234":os.path.join(HOST,"out_klt_234","traj_klt.txt"),
           "host_klt_g124_25":os.path.join(HOST,"out_klt_g124_25","traj_klt.txt"),
           "host_klt_g234_25":os.path.join(HOST,"out_klt_g234_25","traj_klt.txt"),
           "host_klt_246":os.path.join(HOST,"out_klt_246","traj_klt.txt"),
           "orb_slam3_ref":ORB}
    ev={}
    for name,p in paths.items():
        if not os.path.exists(p): continue
        ev[name]=eval_tum(p,tb,pg,Rg)
        r=ev[name]; ro=r["rotOA"]
        print("%-18s poses=%d gtm=%d | rotOA med=%.2f p95=%.2f max=%.2f | RPE0.2 rmse=%.2f med=%.2f | RPE0.5 rmse=%.2f | sum_rel gt=%.1f est=%.1f ratio=%.2f | frozen=%d runs=%s" % (
            name,r["poses"],r["gt_matched"],ro["median"],ro["p95"],ro["max"],r["rpe_rot"]["0.2"]["rmse"] or -1,r["rpe_rot"]["0.2"]["median"] or -1,r["rpe_rot"]["0.5"]["rmse"] or -1,
            r["sum_rel_deg"]["gt"],r["sum_rel_deg"]["est"],r["sum_rel_deg"]["ratio"] or -1,r["frozen_frames"],r["frozen_runs"]))
    # device vs host KLT: per-pose rotation difference after anchoring at first common matched
    td,pd,Rd=load_tum(DEV); th,ph,Rh=load_tum(paths["host_klt_124"])
    n=min(len(td),len(th)); dt=np.abs(td[:n]-th[:n]); md=dt<0.02
    idx=np.where(md)[0]
    if len(idx):
        Ra=Rh[idx[0]]@Rd[idx[0]].T
        diff=np.array([ang(Rh[k].T@Ra@Rd[k]) for k in idx])
        # relative-step difference
        stepdiff=[]
        for k in range(len(idx)-1):
            if idx[k+1]==idx[k]+1 and 0.03<=th[idx[k+1]]-th[idx[k]]<=0.07:
                stepdiff.append(ang((Rh[idx[k]].T@Rh[idx[k+1]]).T@(Rd[idx[k]].T@Rd[idx[k+1]])))
        diff_devhost={"n":int(len(idx)),"rot_diff_deg":stats(diff),"step_diff_deg":stats(stepdiff),
                      "first_t":float(td[idx[0]]),"last_t":float(td[idx[-1]]),
                      "time_of_max":float(td[idx[int(np.argmax(diff))]]),
                      "rot_diff_at_10s":float(diff[np.searchsorted(td[idx],td[idx[0]]+10.0)]) if len(diff)>0 else None}
        print("device vs host124 rot diff:", {k:(round(v,3) if isinstance(v,float) else v) for k,v in diff_devhost["rot_diff_deg"].items()}, "time_max=%.2f" % diff_devhost["time_of_max"])
    else:
        diff_devhost={}
    # extra B10: f_scale small, on host/gated; combined options
    tests=[("host_klt_124_f0.005_lag0.25",paths["host_klt_124"],0.25,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("host_klt_124_f0.005_lag0.2",paths["host_klt_124"],0.2,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("host_klt_124_f0.002_lag0.2",paths["host_klt_124"],0.2,["--options-json",json.dumps({"f_scale_rad":0.002})]),
           ("host_klt_124_f0.003_lag0.2",paths["host_klt_124"],0.2,["--options-json",json.dumps({"f_scale_rad":0.003})]),
           ("host_g124_f0.005_lag0.2",paths["host_klt_g124_25"],0.2,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("host_g234_f0.005_lag0.2",paths["host_klt_g234_25"],0.2,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("host_g124_f0.005_lag0.25",paths["host_klt_g124_25"],0.25,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("device_f0.005_lag0.2",DEV,0.2,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ("device_f0.003_lag0.2",DEV,0.2,["--options-json",json.dumps({"f_scale_rad":0.003})]),
           ("device_f0.002_lag0.2",DEV,0.2,["--options-json",json.dumps({"f_scale_rad":0.002})]),
           ("device_f0.005_lag0.25",DEV,0.25,["--options-json",json.dumps({"f_scale_rad":0.005})]),
           ]
    extra={}
    print("--- extra B10 ---")
    for tag,traj,lag,ex in tests:
        r=b10(tag,traj,lag,ex); extra[tag]=r
        if "R_err_deg" in r:
            print("%-32s pairs=%s Rerr=%.3f td=%.2f CI=%.1f resM=%.3f p90=%.3f split=%.3f conv=%s" % (tag,r["pairs"],r["R_err_deg"],r["td_err_ms"],r["ci_ms"],r["resid_med"],r["resid_p90"],r["split"],r.get("converged")))
        else:
            print(tag, r)
    out={"task":"task-61 v12 device KLT trajectory diagnosis","eval":{k:{"rotOA":v["rotOA"],"rpe_rot":v["rpe_rot"],"sum_rel_deg":v["sum_rel_deg"],"frozen_frames":v["frozen_frames"],"frozen_runs":v["frozen_runs"],"poses":v["poses"],"gt_matched":v["gt_matched"]} for k,v in ev.items()},
         "device_vs_host124":diff_devhost,"extra_b10":extra,
         "b10_reproduction":{"host_cli_on_device_TUM":{"pairs":304,"R_err_deg":1.168,"td_err_ms":-5.00,"ci_ms":45.0,"resid_med":0.479,"p90":3.588,"split":2.249,"converged":False},
                             "device_reported":{"pairs":304,"split":2.249,"ci_ms":45.0,"td_ms":-5.0,"resid_med":0.479,"p90":3.588,"converged":False,"status":"failed_no_calibration"},
                             "verdict":"host B10 CLI on device TUM reproduces device metrics exactly -> QC failure is trajectory quality, not B10 input/timestamp/Java; host KLT TUM (out_klt_124) passes split/resid/p90 but still CI=44ms>12 (host prototype never met CI<=12 either)"}}
    json.dump(out,open(os.path.join(RES,"diagnosis_klt.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"diagnosis_klt.json"))

if __name__=="__main__": main()
