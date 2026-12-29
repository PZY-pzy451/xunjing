#!/usr/bin/env python3
"""task-66: per-step gyro-angle normalization of KLT relative rotations (preserve axis, set angle=gyro integral angle).
Fast TUM-level test on device v14 TUM / host KLT g25 / host KLT124 / ORB: re-chain R_rel' = Exp(Log(R_rel) * clamp(ga/a)),
GT-only evaluation + B10 (f_scale .002/.02). GT is never used by the normalization."""
import json, os, subprocess
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag"); B10=os.path.join(VIO,"cpp","build_host","dyn_calib_cli")
FX=os.path.join(VIO,"results","dynamic_capture_test","fixture","xunjing_dynamic_calib_synthetic_euroc_40s")
IMU=os.path.join(FX,"imu.csv"); META=os.path.join(FX,"meta.json"); BODY=os.path.join(VIO,"results","dynamic_capture_test","fixture","body_gt_oracle.tum")
SENSOR=os.path.join(VIO,"..","datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml")
AND=os.path.join(VIO,"..","..","android"); HOST=os.path.join(AND,"build-logs","slam-12.0.0-ondevice-orbcalib")
DEV14=os.path.join(AND,"artifacts","v14.0.0-ondevice-klt-gate","device-run","camera_trajectory_tum_klt_gate.txt")
TRAJS={"device_v14":DEV14,"host_klt_g25":os.path.join(HOST,"out_klt_g124_25","traj_klt.txt"),
       "host_klt_124":os.path.join(HOST,"out_klt_124","traj_klt.txt"),
       "orb_slam3":os.path.join(VIO,"results","dynamic_capture_test","run_50hz_orb","camera_trajectory_tum.txt")}

def q2R(q):
    x,y,z,w=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def R2q(R):
    tr=np.trace(R)
    if tr>0:
        S=np.sqrt(tr+1.0)*2; w=.25*S; x=(R[2,1]-R[1,2])/S; y=(R[0,2]-R[2,0])/S; z=(R[1,0]-R[0,1])/S
    elif R[0,0]>R[1,1] and R[0,0]>R[2,2]:
        S=np.sqrt(1+R[0,0]-R[1,1]-R[2,2])*2; w=(R[2,1]-R[1,2])/S; x=.25*S; y=(R[0,1]+R[1,0])/S; z=(R[0,2]+R[2,0])/S
    elif R[1,1]>R[2,2]:
        S=np.sqrt(1+R[1,1]-R[0,0]-R[2,2])*2; w=(R[0,2]-R[2,0])/S; x=(R[0,1]+R[1,0])/S; y=.25*S; z=(R[1,2]+R[2,1])/S
    else:
        S=np.sqrt(1+R[2,2]-R[0,0]-R[1,1])*2; w=(R[1,0]-R[0,1])/S; x=(R[0,2]+R[2,0])/S; y=(R[1,2]+R[2,1])/S; z=.25*S
    q=np.array([x,y,z,w]); return q/np.linalg.norm(q)
def logSO3(R):
    c=np.clip((np.trace(R)-1)/2,-1,1); th=np.arccos(c)
    if th<1e-10: return np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])*.5
    return th/(2*np.sin(th))*np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])
def expSO3(v):
    th=np.linalg.norm(v)
    if th<1e-12: return np.eye(3)
    k=v/th; K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
    return np.eye(3)+np.sin(th)*K+(1-np.cos(th))*(K@K)
def ang(R): return float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1))))

def load_tum(path):
    ts=[]; qs=[]
    for line in open(path,encoding="utf-8",errors="replace"):
        s=line.strip()
        if not s or s.startswith("#"): continue
        v=s.replace(","," ").split()
        if len(v)<8: continue
        try: v=[float(x) for x in v[:8]]
        except ValueError: continue
        ts.append(v[0]); qs.append(v[4:8])
    t=np.asarray(ts,float); qs=np.asarray(qs,float)
    if np.median(t)>1e11: t=t/1e9
    R=np.array([q2R(q) for q in qs]); o=np.argsort(t,kind="stable")
    return t[o], R[o]

class Gyro:
    def __init__(self):
        rows=[]
        for line in open(IMU):
            s=line.strip()
            if not s or s.startswith("#") or s.startswith("timestamp"): continue
            v=s.split(",")
            if len(v)<7 or v[2]!="gyro": continue
            rows.append((float(v[0])*1e-9,float(v[3]),float(v[4]),float(v[5])))
        a=np.array(rows); self.t=a[:,0]; self.w=a[:,1:4]
        dt=np.mean(np.diff(self.t)); nw=max(5,int(round(1.0/dt))); step=max(1,nw//4); best=1e99; bias=np.zeros(3)
        for s0 in range(0,len(self.t)-nw,step):
            m=self.w[s0:s0+nw].mean(axis=0); sc=((self.w[s0:s0+nw]-m)**2).sum()
            if sc<best: best=sc; bias=m
        self.bias=bias; self.cum=np.zeros((len(self.t),3)); acc=np.zeros(3)
        for i in range(1,len(self.t)):
            acc+=((self.w[i]-bias)+(self.w[i-1]-bias))*.5*(self.t[i]-self.t[i-1]); self.cum[i]=acc
    def angle_deg(self,ta,tb):
        if tb<ta: ta,tb=tb,ta
        ia=int(np.searchsorted(self.t,ta)); ib=int(np.searchsorted(self.t,tb))
        ia=max(0,min(len(self.t)-1,ia)); ib=max(0,min(len(self.t)-1,ib))
        return float(np.degrees(np.linalg.norm(self.cum[ib]-self.cum[ia])))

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

def eval_gt(t,R,tb,Rg):
    sel=[]; gi=[]
    for k in range(len(t)):
        j=int(np.abs(tb-t[k]).argmin())
        if abs(tb[j]-t[k])<=0.02: sel.append(k); gi.append(j)
    sel=np.array(sel); gi=np.array(gi); Re=R[sel]; Rgg=Rg[gi]
    R_ao=Rgg[0]@Re[0].T; Re_ao=np.einsum("ij,njk->nik",R_ao,Re)
    e=np.array([ang(Rgg[k].T@Re_ao[k]) for k in range(len(Re))])
    es=[]; j=0; dt=0.2
    for i in range(len(sel)):
        target=t[sel[i]]+dt; j=max(j,i+1)
        while j<len(sel) and t[sel[j]]<target-0.03: j+=1
        if j>=len(sel): break
        if abs((t[sel[j]]-t[sel[i]])-dt)>0.03: continue
        es.append(ang((Rgg[i].T@Rgg[j]).T@(Re[i].T@Re[j])))
    es=np.asarray(es)
    sg=se=0.0
    for k in range(len(sel)-1):
        if 0.03<=t[sel[k+1]]-t[sel[k]]<=0.07:
            sg+=ang(Rgg[k].T@Rgg[k+1]); se+=ang(Re[k].T@Re[k+1])
    return {"rotOA_med":float(np.median(e)),"rotOA_p95":float(np.percentile(e,95)),"rotOA_max":float(e.max()),
            "rpe02_rmse":float(np.sqrt(np.mean(es**2))),"rpe02_med":float(np.median(es)),
            "sum_gt":float(sg),"sum_est":float(se),"sum_ratio":float(se/sg)}

def normalize(t,R,g,rmin,rmax,amin=0.02):
    N=len(t); out=np.empty_like(R); out[0]=R[0]; scales=[]; skipped=0; gas=[]; angles=[]
    for k in range(N-1):
        v=logSO3(R[k].T@R[k+1]); a=float(np.degrees(np.linalg.norm(v))); ga=g.angle_deg(t[k],t[k+1])
        if a<amin: scale=1.0; skipped+=1
        else:
            scale=ga/a
            if np.isfinite(scale) and scale>0: scale=float(np.clip(scale,rmin,rmax))
            else: scale=1.0
        out[k+1]=out[k]@expSO3(v*scale); scales.append(scale); gas.append(ga); angles.append(a)
    return out, np.array(scales), np.array(gas), np.array(angles)

def b10(tag,traj,f,lag=0.2):
    out=os.path.join(RES,"gyro_norm","b10_"+tag); os.makedirs(out,exist_ok=True)
    subprocess.run([B10,"--traj",traj,"--imu",IMU,"--meta",META,"--out",out,"--lag",str(lag),"--options-json",json.dumps({"f_scale_rad":f})],capture_output=True,text=True)
    j=json.load(open(os.path.join(out,"result.json"))); h=j.get("handeye") or {}; qc=j.get("qc") or {}
    if not h: return {"status":j.get("status")}
    ci=h.get("td_grid_heuristic_ci_ms") or [0,0]
    return {"pairs":h.get("n_pairs"),"R_err":ang(np.array(h["R_cam_imu"]).T@RGT),"td_err":h.get("td_est_ms"),"CI":float(ci[1]-ci[0]),
            "resM":h.get("residuals_deg",{}).get("median"),"p90":h.get("residuals_deg",{}).get("p90"),
            "split":h.get("split_half",{}).get("R_diff_deg"),"conv":h.get("converged")}

RGT=None

def main():
    global RGT
    tb,pg,Rg,RGT=load_gt(); g=Gyro()
    print("gyro bias=",np.round(g.bias,4),"total integral deg=%.1f"%np.degrees(np.linalg.norm(g.cum[-1])))
    os.makedirs(os.path.join(RES,"gyro_norm"),exist_ok=True)
    variants=[("noclamp",0.0,1e9),("clamp0.33_3",0.33,3.0),("clamp0.5_2",0.5,2.0),("clamp0.25_4",0.25,4.0),("clamp0.4_2.5",0.40,2.5)]
    out={"task":"task-66 per-step gyro-angle normalization of KLT relative rotations (TUM-level)","gyro_bias":g.bias.tolist(),
         "gyro_total_deg":float(np.degrees(np.linalg.norm(g.cum[-1]))),"trajs":{}}
    for name,path in TRAJS.items():
        if not os.path.exists(path): continue
        t,R=load_tum(path); base=eval_gt(t,R,tb,Rg); info={"path":path,"base":base,"variants":{}}
        bb=eval_gt(t,R,tb,Rg)
        print("=== %s base: rotOA med=%.2f max=%.2f rpe02=%.2f ratio=%.2f ==="%(name,base["rotOA_med"],base["rotOA_max"],base["rpe02_rmse"],base["sum_ratio"]))
        for vn,rmin,rmax in variants:
            Rn,sc,gas,aa=normalize(t,R,g,rmin,rmax)
            ev=eval_gt(t,Rn,tb,Rg)
            tag="%s_%s"%(name,vn)
            traj=os.path.join(RES,"gyro_norm",tag+".txt")
            with open(traj,"w") as f:
                f.write("# task-66 gyro-angle-normalized KLT trajectory (%s %s); t=0; T_wc; standard TUM\n"%(name,vn))
                for k in range(len(t)):
                    q=R2q(Rn[k]); f.write("%.9f 0 0 0 %.9f %.9f %.9f %.9f\n"%(t[k],q[0],q[1],q[2],q[3]))
            b2=b10(tag+"_f.002",traj,0.002); b02=b10(tag+"_f.02",traj,0.02)
            info["variants"][vn]={"eval":ev,"scale_stats":{"mean":float(sc.mean()),"median":float(np.median(sc)),"p10":float(np.percentile(sc,10)),"p90":float(np.percentile(sc,90)),"min":float(sc.min()),"max":float(sc.max())},
                                 "b10_f.002":b2,"b10_f.02":b02,"traj":traj}
            print("  %-14s rotOA med=%.2f max=%.2f rpe02=%.2f ratio=%.2f | scale mean=%.2f p10=%.2f p90=%.2f | B10 f.002: R=%s td=%s CI=%s res=%s p90=%s split=%s conv=%s | f.02: R=%s split=%s CI=%s" % (
                vn,ev["rotOA_med"],ev["rotOA_max"],ev["rpe02_rmse"],ev["sum_ratio"],sc.mean(),np.percentile(sc,10),np.percentile(sc,90),
                (("%.3f"%b2["R_err"]) if "R_err" in b2 else b2), (("%.2f"%b2["td_err"]) if "td_err" in b2 else "-"), (("%.1f"%b2["CI"]) if "CI" in b2 else "-"),
                (("%.3f"%b2["resM"]) if "resM" in b2 else "-"), (("%.3f"%b2["p90"]) if "p90" in b2 else "-"), (("%.3f"%b2["split"]) if "split" in b2 else "-"), b2.get("conv"),
                (("%.3f"%b02["R_err"]) if "R_err" in b02 else b02), (("%.3f"%b02["split"]) if "split" in b02 else "-"), (("%.1f"%b02["CI"]) if "CI" in b02 else "-")))
        out["trajs"][name]=info
    json.dump(out,open(os.path.join(RES,"gyro_norm","tum_level_results.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"gyro_norm","tum_level_results.json"))
if __name__=="__main__": main()
