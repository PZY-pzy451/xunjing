import numpy as np, struct, os, json, math
R=r"D:\视觉仓储\xunjing\slam-research"
frames=[]; Rwc=[]; twc=[]
for ln in open(os.path.join(R,"dense_recon","work","scene.txt"),encoding="utf-8"):
    if ln.startswith("frame "):
        p=ln.split(); frames.append(int(p[1])); Rwc.append(np.array([float(x) for x in p[4:13]]).reshape(3,3)); twc.append([float(p[-3]),float(p[-2]),float(p[-1])])
frames=np.array(frames); Rwc=np.array(Rwc); twc=np.array(twc)
up=np.array([-0.0317,-0.9492,-0.3130]); up/=np.linalg.norm(up)
S=0.15971
# depth stats
fx,fy,cx,cy=458.654,457.296,367.215,248.375
allmed=[]; stats=[]
for i,fi in enumerate(frames):
    d=np.fromfile(os.path.join(R,"dense_recon","work","depth",f"frame_{fi:03d}.bin"),dtype="<f4").reshape(480,752)
    v=d[d>0]; stats.append((fi,float(v.min()),float(np.median(v)),float(v.max()),float((d>0).mean())))
    allmed.append(np.median(v))
print("depth median per frame: min/median/max",round(min(allmed),2),round(float(np.median(allmed)),2),round(max(allmed),2))
print("first 8 frames:",[(a,round(b,1),round(c,1),round(d_,1)) for a,b,c,d_,e in stats[:8]])
print("last 4:",[(a,round(b,1),round(c,1),round(d_,1)) for a,b,c,d_,e in stats[-4:]])
# heights of endpoints for all frames sampled every 6 px
hs=[]; dists=[]; floorlike=0; band=0; high=0; low=0
us=np.arange(3,752,6); vs=np.arange(3,480,6); U,V=np.meshgrid(us,vs)
for i,fi in enumerate(frames):
    d=np.fromfile(os.path.join(R,"dense_recon","work","depth",f"frame_{fi:03d}.bin"),dtype="<f4").reshape(480,752)
    Z=d[V,U]; ok=Z>0; z=Z[ok]; u=U[ok]; v=V[ok]
    pc=np.stack([(u-cx)/fx*z,(v-cy)/fy*z,z],axis=0)
    pw=(Rwc[i]@pc)+twc[i][:,None]
    h=pw.T@up+5.909  # relative to ground d=-5.909: h = p.up - d = p.up +5.909
    hs.append(h); dists.append(np.linalg.norm(pw-twc[i][:,None],axis=0))
hs=np.concatenate(hs); dists=np.concatenate(dists)
print("n rays total",len(hs),"endpoint height units quantiles",np.round(np.percentile(hs,[0,5,25,50,75,95,100]),2))
print("endpoint height metres quantiles",np.round(np.percentile(hs*S,[0,5,25,50,75,95,100]),2))
print("endpoint dist units quantiles",np.round(np.percentile(dists,[0,5,25,50,75,95,100]),2))
# band definitions (metric): obstacle [0.20,2.0]m -> units [1.252,12.523]; floor <=0.94 units (0.15m)
print("fractions: h<=0.94 (low/floor-ish):",round(float((hs<=0.94).mean()),3),"band 1.25..12.52:",round(float(((hs>=1.252)&(hs<=12.523)).mean()),3),">12.52:",round(float((hs>12.523).mean()),3),"0.94..1.25 blind:",round(float(((hs>0.94)&(hs<1.252)).mean()),3))
# camera heights along gravity
ch=twc@up+5.909
print("camera heights units min/mean/max",round(float(ch.min()),2),round(float(ch.mean()),2),round(float(ch.max()),2),"metres",round(float(ch.min()*S),2),round(float(ch.mean()*S),2),round(float(ch.max()*S),2))
# ground plane mesh inlier area big -> ground support cells? quick planar bounds of RANSAC inliers around h<=0.94
X=os.path.join(R,"dense_recon","out","dense.xmesh"); b=open(X,"rb").read(); magic,ver,hb,V,T=struct.unpack_from("<4sIIII",b,0); po,no,co,io,fl=struct.unpack_from("<IIIII",b,44)
P=np.frombuffer(b,dtype="<f4",count=V*3,offset=po).reshape(V,3).astype(np.float64); I=np.frombuffer(b,dtype="<u4",count=T*3,offset=io).reshape(T,3).astype(np.int64)
h_p=P@up+5.909
print("mesh vertex height units quantiles",np.round(np.percentile(h_p,[0,5,25,50,75,95,100]),2))
print("mesh vertices within |h|<=0.94:",int((np.abs(h_p)<=0.94).sum()),"within h<0:",int((h_p<0).sum()))
# plan basis u,v and camera ground coords
u0=np.array([1.0,0,0]); u0=u0-up*(u0@up); u0/=np.linalg.norm(u0); v0=np.cross(up,u0)
print("u",np.round(u0,3),"v",np.round(v0,3))
cg=twc - (twc@up+5.909)[:,None]*up
print("camera ground plan s range",round(float((cg@u0).min()),2),round(float((cg@u0).max()),2),"t range",round(float((cg@v0).min()),2),round(float((cg@v0).max()),2))
print("cam ground path 2D length",round(float(np.linalg.norm(np.diff(cg@u0),axis=0).sum() if False else np.linalg.norm(np.diff(cg,axis=0),axis=1).sum()),2),"units ->m",round(float(np.linalg.norm(np.diff(cg,axis=0),axis=1).sum()*S),2))
