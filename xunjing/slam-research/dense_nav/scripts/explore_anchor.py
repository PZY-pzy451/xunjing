import numpy as np, struct, os, json, math
R=r"D:\视觉仓储\xunjing\slam-research"
# scene
frames=[]; Rs=[]; tw=[]
for ln in open(os.path.join(R,"dense_recon","work","scene.txt"),encoding="utf-8"):
    if ln.startswith("frame "):
        p=ln.split(); frames.append(int(p[1])); Rs.append(np.array([float(x) for x in p[4:13]]).reshape(3,3)); tw.append([float(p[-3]),float(p[-2]),float(p[-1])])
frames=np.array(frames); Rwc=np.array(Rs); twc=np.array(tw)
print("frames",frames[:5],"...",frames[-3:],"n",len(frames))
# cam0 timestamps
ts=[]; 
for ln in open(os.path.join(R,"datasets","Euroc","MH_01_easy","mav0","cam0","data.csv"),encoding="utf-8"):
    if ln.startswith("#"): continue
    ts.append(int(ln.split(",")[0]))
ts=np.array(ts); print("cam0 n",len(ts))
# GT
gt=[]
for ln in open(os.path.join(R,"datasets","Euroc","MH_01_easy","mav0","state_groundtruth_estimate0","data.csv"),encoding="utf-8"):
    if ln.startswith("#"): continue
    p=ln.split(","); gt.append([float(x) for x in p[:8]])
gt=np.array(gt); print("gt n",len(gt),"t",gt[0,0],gt[-1,0])
# T_BS from cam0 sensor.yaml
txt=open(os.path.join(R,"datasets","Euroc","MH_01_easy","mav0","cam0","sensor.yaml"),encoding="utf-8").read(); i=txt.find("data:"); j=txt.find("[",i); k=txt.find("]",j); vals=[float(x) for x in txt[j+1:k].replace("\n"," ").split(",")]; Tbc=np.array(vals).reshape(4,4)
Rbc=Tbc[:3,:3]; tbc=Tbc[:3,3]
print("Tbc t",tbc,"det",np.linalg.det(Rbc))
# GT camera poses for frames with GT available
gt_t=gt[:,0]/1e9; sel=[]; gR=[]; gp=[]
for fi in frames:
    t=ts[fi]/1e9; k=int(np.argmin(np.abs(gt_t-t)))
    if abs(gt_t[k]-t)<=0.01:
        sel.append(fi); qw,qx,qy,qz=gt[k,4:8]; p=gt[k,1:4]
        # q body->world
        Rwb=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qz*qw),2*(qx*qz+qy*qw)],[2*(qx*qy+qz*qw),1-2*(qx*qx+qz*qz),2*(qy*qz-qx*qw)],[2*(qx*qz-qy*qw),2*(qy*qz+qx*qw),1-2*(qx*qx+qy*qy)]])
        gR.append(Rwb@Rbc); gp.append(p+Rwb@tbc)
sel=np.array(sel); gR=np.array(gR); gp=np.array(gp)
print("frames with GT:",len(sel),sel[:3],sel[-3:])
# align rotations VO->GT
idx=[int(np.where(frames==f)[0][0]) for f in sel]
Hm=np.zeros((3,3))
for a,b in zip(gR, Rwc[idx]): Hm+=a@b.T
U,S,Vt=np.linalg.svd(Hm); D=np.eye(3); D[2,2]=np.sign(np.linalg.det(U@Vt)); Ral=U@D@Vt
angs=[math.degrees(math.acos(np.clip((np.trace(gR[i].T@Ral@Rwc[idx[i]])-1)/2,-1,1))) for i in range(len(sel))]
print("R_align(VO->GT):\n",np.round(Ral,4),"rot residual mean/max deg",round(float(np.mean(angs)),3),round(float(np.max(angs)),3))
up_gt=np.array([0,0,1.0]); up_vo=Ral.T@up_gt
print("gravity up in VO world:",np.round(up_vo,4))
camup_prior=np.mean(-Rwc[idx][:,:,1],axis=0); camup_prior/=np.linalg.norm(camup_prior)
print("camera-prior up in VO:",np.round(camup_prior,4),"angle(gravity,cam-prior) deg",round(math.degrees(math.acos(np.clip(up_vo@camup_prior,-1,1))),2))
print("angle gravity up vs (0,-1,0):",round(math.degrees(math.acos(np.clip(up_vo@np.array([0,-1,0]),-1,1))),2))
# Umeyama positions VO twc -> GT camera centers
src=twc[idx]; dst=gp
mu_s=src.mean(0); mu_d=dst.mean(0); X=src-mu_s; Y=dst-mu_d; n=len(src)
C=Y.T@X/n; Uu,Dd,Vv=np.linalg.svd(C); Sd=np.eye(3); 
if np.linalg.det(Uu)*np.linalg.det(Vv)<0: Sd[2,2]=-1
Rsim=Uu@Sd@Vv; s=float(np.trace(np.diag(Dd)@Sd)/((X**2).sum()/n)); t=mu_d-s*Rsim@mu_s
pal=s*(Rsim@src.T).T+t; err=np.linalg.norm(pal-dst,axis=1)
print("Sim3 VO->GT scale s=",round(s,5),"m per VO unit; R diff vs R_align deg:",round(math.degrees(math.acos(np.clip((np.trace(Rsim.T@Ral)-1)/2,-1,1))),2),"residual RMS m",round(float(np.sqrt((err**2).mean())),4),"max",round(float(err.max()),4))
print("GT camera height range (GT world z m):",round(float(dst[:,2].min()),3),round(float(dst[:,2].max()),3),"mean",round(float(dst[:,2].mean()),3))
# path lengths
print("VO cam path len units:",round(float(np.linalg.norm(np.diff(twc[idx],axis=0),axis=1).sum()),3),"GT cam path len m:",round(float(np.linalg.norm(np.diff(dst,axis=0),axis=1).sum()),3))
# depth projection check for frame 7
fi=7; k=int(np.where(frames==fi)[0][0]); d=np.fromfile(os.path.join(R,"dense_recon","work","depth",f"frame_{fi:03d}.bin"),dtype="<f4").reshape(480,752)
print("depth frame7 valid frac",float((d>0).mean()),"min/max/median positive",float(d[d>0].min()),float(d.max()),float(np.median(d[d>0])))
fx,fy,cx,cy=458.654,457.296,367.215,248.375
us=np.arange(8,752,8); vs=np.arange(6,480,8); U,V=np.meshgrid(us,vs); Z=d[V,U]; ok=Z>0
Xc=(U[ok]-cx)/fx*Z[ok]; Yc=(V[ok]-cy)/fy*Z[ok]; Pw=(Rwc[k]@np.stack([Xc,Yc,Z[ok]]))+twc[k][:,None]
print("frame7 subsampled pts",len(Pw),"world range min",np.round(Pw.min(1),2),"max",np.round(Pw.max(1),2))
# up=gravity for heights; ground offset estimate: use up_vo; histogram up-aligned mesh faces below cam
X=r"D:\视觉仓储\xunjing\slam-research\dense_recon\out\dense.xmesh"; b=open(X,"rb").read(); magic,ver,hb,V,T=struct.unpack_from("<4sIIII",b,0); po,no,co,io,fl=struct.unpack_from("<IIIII",b,44)
P=np.frombuffer(b,dtype="<f4",count=V*3,offset=po).reshape(V,3).astype(np.float64); I=np.frombuffer(b,dtype="<u4",count=T*3,offset=io).reshape(T,3).astype(np.int64); tri=P[I]; C=tri.mean(1); cr=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); tw2=np.linalg.norm(cr,axis=1); good=tw2>1e-9; nrm=cr/np.maximum(tw2[:,None],1e-12); area=0.5*tw2
for label,up in (("gravity",up_vo),("camprior",camup_prior)):
    ch=(twc[idx]@up) if label=="gravity" else (twc@up)
    hf=C@up; ny=nrm@up; selm=(ny>0.8)&good&(hf<ch.min()-0.2)
    if selm.sum()==0: print(label,"no faces"); continue
    rng=np.random.default_rng(7); cand=np.where(selm)[0]; best=None
    for _ in range(3000):
        dd=float(hf[int(rng.choice(cand))]); inl=selm&(np.abs(hf-dd)<0.35); sc=float(area[inl].sum())
        if best is None or sc>best[0]: best=(sc,dd)
    inl=selm&(np.abs(hf-best[1])<0.35); dd=float((hf[inl]*area[inl]).sum()/area[inl].sum()); inl2=selm&(np.abs(hf-dd)<0.35)
    hcam=twc@up-dd
    print(label,"ground offset",round(dd,3),"area",round(float(area[inl2].sum()),2),"faces",int(inl2.sum()),"| camera height units min/mean/max",round(float(hcam.min()),2),round(float(hcam.mean()),2),round(float(hcam.max()),2),"| metric min/mean/max",round(float(hcam.min()*s),2),round(float(hcam.mean()*s),2),round(float(hcam.max()*s),2))
# other height metrics: mesh z etc along gravity
print("mesh height above gravity-ground hist quantiles (for offset best above):")
