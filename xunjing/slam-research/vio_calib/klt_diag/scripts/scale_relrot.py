#!/usr/bin/env python3
"""task-61 (lead suggestion): scale relative-rotation angles by s (rotvec) -> re-chain TUM -> GT eval + B10.
KLT relative rotations systematically over-rotate (sum rel angle host 1.83x / device 2.04x vs GT 291.5 deg).
Test s grid on host KLT 124 / gated 124 / device TUM; also estimate s from gyro magnitude ratio (no GT)."""
import json, os, subprocess, sys
import numpy as np

HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli")
FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json"); BODY=os.path.join(VIO,"results","dynamic_capture_test","fixture","body_gt_oracle.tum")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
DEV=os.path.join(AND,"artifacts","v12.0.0-ondevice-orbcalib","device-run","camera_trajectory_tum_klt.txt")
BASES={"host_klt_124":os.path.join(HOST,"out_klt_124","traj_klt.txt"),
       "host_g124_25":os.path.join(HOST,"out_klt_g124_25","traj_klt.txt"),
       "host_g234_25":os.path.join(HOST,"out_klt_g234_25","traj_klt.txt"),
       "device_v12":DEV}

def load_tum(path):
    ts=[]; qs=[]; ps=[]
    for line in open(path, encoding="utf-8", errors="replace"):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=s.replace(","," ").split()
        if len(v)<8: continue
        try: v=[float(x) for x in v[:8]]
        except ValueError: continue
        ts.append(v[0]); ps.append(v[1:4]); qs.append(v[4:8])
    t=np.asarray(ts,float); qs=np.asarray(qs,float); ps=np.asarray(ps,float)
    if np.median(t)>1e11: t=t/1e9
    # quaternion xyzw -> matrix and back helpers
    return t, ps, qs

def q2R(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def R2q(R):
    tr=np.trace(R)
    if tr>0:
        S=np.sqrt(tr+1.0)*2; w=0.25*S; x=(R[2,1]-R[1,2])/S; y=(R[0,2]-R[2,0])/S; z=(R[1,0]-R[0,1])/S
    elif R[0,0]>R[1,1] and R[0,0]>R[2,2]:
        S=np.sqrt(1+R[0,0]-R[1,1]-R[2,2])*2; w=(R[2,1]-R[1,2])/S; x=.25*S; y=(R[0,1]+R[1,0])/S; z=(R[0,2]+R[2,0])/S
    elif R[1,1]>R[2,2]:
        S=np.sqrt(1+R[1,1]-R[0,0]-R[2,2])*2; w=(R[0,2]-R[2,0])/S; x=(R[0,1]+R[1,0])/S; y=.25*S; z=(R[1,2]+R[2,1])/S
    else:
        S=np.sqrt(1+R[2,2]-R[0,0]-R[1,1])*2; w=(R[1,0]-R[0,1])/S; x=(R[0,2]+R[2,0])/S; y=(R[1,2]+R[2,1])/S; z=.25*S
    q=np.array([x,y,z,w]); return q/np.linalg.norm(q)
def logSO3(R):
    c=np.clip((np.trace(R)-1)/2,-1,1); th=np.arccos(c)
    if th<1e-10: return np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])*0.5
    return th/(2*np.sin(th))*np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])
def expSO3(v):
    th=np.linalg.norm(v)
    if th<1e-12: return np.eye(3)
    k=v/th; K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
    return np.eye(3)+np.sin(th)*K+(1-np.cos(th))*(K@K)
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))

def load_gt():
    t=[]; p=[]; R=[]
    for line in open(BODY):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=[float(x) for x in s.split()]; t.append(v[0]); p.append(v[1:4]); R.append(q2R(v[4:8]))
    s=open(SENSOR).read(); i=s.find("T_BS:"); j=s.find("data:",i); lb=s.find("[",j); rb=s.find("]",lb)
    T=np.array([float(x) for x in s[lb+1:rb].replace("\n"," ").split(",")]).reshape(4,4)
    R=np.array(R); p=np.array(p); t=np.array(t)
    return t, p+np.einsum("nij,j->ni",R,T[:3,3]), R@T[:3,:3][None], T[:3,:3].T

def scale_rel(T, s):
    # TUM q xyzw -> R; scale relative rotvec between consecutive frames; re-chain from first
    R=np.array([q2R(q) for q in T[2]]); out=np.empty_like(R)
    out[0]=R[0]
    for k in range(len(R)-1):
        dr=logSO3(R[k].T@R[k+1]); out[k+1]=out[k]@expSO3(s*dr)
    qs=np.array([R2q(x) for x in out])
    return qs, out

def eval_gt(t, R, tb, Rg):
    sel=[]; gi=[]
    for k in range(len(t)):
        j=int(np.abs(tb-t[k]).argmin())
        if abs(tb[j]-t[k])<=0.02: sel.append(k); gi.append(j)
    sel=np.array(sel); gi=np.array(gi); Re=R[sel]; Rgg=Rg[gi]
    R_ao=Rgg[0]@Re[0].T; Re_ao=np.einsum("ij,njk->nik",R_ao,Re)
    e=np.array([ang(Rgg[k].T@Re_ao[k]) for k in range(len(Re))])
    sg=se=0.0
    for k in range(len(sel)-1):
        if 0.03<=t[sel[k+1]]-t[sel[k]]<=0.07:
            sg+=ang(Rgg[k].T@Rgg[k+1]); se+=ang(Re[k].T@Re[k+1])
    return {"rotOA_med":float(np.median(e)),"rotOA_max":float(e.max()),"sum_ratio":float(se/sg),"sum_gt":float(sg),"sum_est":float(se)}

def b10(tag, traj, lag=0.2, f=None, extra=None):
    out=os.path.join(RES,"scaled","b10_"+tag); os.makedirs(out,exist_ok=True)
    cmd=[B10,"--traj",traj,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag)]
    if f is not None: cmd+=["--options-json",json.dumps({"f_scale_rad":f})]
    if extra: cmd+=extra
    subprocess.run(cmd,capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    r={"status":j.get("status"),"pairs":h.get("n_pairs")}
    if h:
        ci=h.get("td_grid_heuristic_ci_ms") or [0,0]
        r.update({"R_err_deg":ang(np.array(h["R_cam_imu"]).T@RGT),"td_err_ms":h.get("td_est_ms"),
                  "ci_ms":float(ci[1]-ci[0]),"ci_range":ci,"resid_med":h.get("residuals_deg",{}).get("median"),
                  "resid_p90":h.get("residuals_deg",{}).get("p90"),"split":h.get("split_half",{}).get("R_diff_deg"),
                  "converged":h.get("converged"),"fails":qc.get("fails")})
    return r

def gyro_scale_est(t, R, imu_csv=IMU, lag_s=0.2, td_ms=0.0):
    """Estimate s = camera_relative_angle / gyro_integrated_angle using lag pairs (td=0; magnitude ratio is td-insensitive at first order)."""
    rows=[]
    for line in open(imu_csv):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=s.split(",")
        if len(v)<7: continue
        try: tt=float(v[0])*1e-9
        except ValueError: continue
        if "gyro" in v[2].lower():
            rows.append((tt, float(v[3]),float(v[4]),float(v[5])))
    if not rows: return None
    g=np.array(rows); tg=g[:,0]; w=g[:,1:4]
    # static bias = mean gyro over last 10 s (fixture tail static window; avoids subtracting dynamic mean)
    tail=tg>=tg[-1]-10.0
    bias=np.mean(w[tail],axis=0); w=w-bias
    def integ(a,b):
        # trapezoid integral of interpolated gyro norm vector between a,b
        if b<=tg[0] or a>=tg[-1]: return np.zeros(3)
        ts=np.linspace(max(a,tg[0]), min(b,tg[-1]), 200); 
        if len(ts)<2: return np.zeros(3)
        ws=np.column_stack([np.interp(ts,tg,w[:,k]) for k in range(3)])
        return np.trapz(ws,ts,axis=0)
    rat=[]
    for k in range(len(t)):
        target=t[k]+lag_s; j=int(np.abs(t-target).argmin())
        if j<=k or abs(t[j]-target)>0.03: continue
        A=logSO3(R[k].T@R[j]); th_cam=np.linalg.norm(A)
        th_g=np.linalg.norm(integ(t[k],t[j]))
        if th_cam>np.radians(0.5) and th_g>np.radians(0.5):
            rat.append(th_cam/th_g)
    if not rat: return None
    ratio=float(np.median(rat)); return {"median_cam_over_gyro":ratio,"s_est":float(1.0/ratio),"n":len(rat)}

def main():
    tb,pg,Rg,Rgt=load_gt(); global RGT; RGT=Rgt
    bases=json.loads(sys.argv[1]) if len(sys.argv)>1 else None
    if bases: BASES.clear(); BASES.update(bases)
    s_grid=[0.45,0.5,0.55,0.6,0.65,0.7,0.75]
    out={"task":"task-61 relative-rotation angle scaling (lead suggestion)","s_grid":s_grid,"bases":{}}
    for name,path in BASES.items():
        if not os.path.exists(path): continue
        t,ps,qs=load_tum(path); R0=np.array([q2R(q) for q in qs]); info={"path":path,"base_eval":eval_gt(t,R0,tb,Rg)}
        info["gyro_est"]=gyro_scale_est(t,R0)
        print("=== %s === base rotOA med=%.2f ratio=%.2f gyro_est=%s"%(name,info["base_eval"]["rotOA_med"],info["base_eval"]["sum_ratio"],info["gyro_est"]))
        # add s=1 baseline (no scaling)
        info["rows"]=[]
        # baseline B10 at lag .2 f=.02 & f=.005 for comparison
        info["base_b10"]={"default":b10(name+"_s1.00",path,0.2,None)}
        best=None
        for s in s_grid:
            qs_s,Rs=scale_rel((t,ps,qs),s)
            tag="%s_s%.3f"%(name,s)
            traj=os.path.join(RES,"scaled",tag+".txt"); os.makedirs(os.path.dirname(traj),exist_ok=True)
            with open(traj,"w") as f:
                f.write("# relative-rotation-scaled KLT trajectory s=%.3f; t=0; T_wc; standard TUM (ts tx ty tz qx qy qz qw)\n"%s)
                for k in range(len(t)):
                    q=qs_s[k]; f.write("%.9f 0 0 0 %.9f %.9f %.9f %.9f\n"%(t[k],q[0],q[1],q[2],q[3]))
            ev=eval_gt(t,Rs,tb,Rg)
            b=b10(tag,traj,0.2,None)
            # also f_scale .005 for promising (s<=0.7)
            b5=b10(tag+"_f0.005",traj,0.2,0.005)
            row={"s":s,"eval":ev,"b10_f0.02":b,"b10_f0.005":b5,"traj":traj}
            info["rows"].append(row)
            def fmt(bb):
                if "R_err_deg" not in bb: return str(bb)
                return "R=%.3f td=%.2f CI=%.1f res=%.3f p90=%.3f split=%.3f conv=%s pairs=%s"%(bb["R_err_deg"],bb["td_err_ms"],bb["ci_ms"],bb["resid_med"],bb["resid_p90"],bb["split"],bb.get("converged"),bb.get("pairs"))
            print(" s=%.2f | rotOA=%.2f ratio=%.2f | f.02: %s | f.005: %s"%(s,ev["rotOA_med"],ev["sum_ratio"],fmt(b),fmt(b5)))
        out["bases"][name]=info
    json.dump(out,open(os.path.join(RES,"scaled","scale_results.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"scaled","scale_results.json"))

if __name__=="__main__": main()
