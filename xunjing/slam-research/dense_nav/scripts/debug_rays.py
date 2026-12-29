import numpy as np, os, math
R=r"D:\视觉仓储\xunjing\slam-research"; D=os.path.join(R,"dense_nav","logs")
fr=json.load(open(os.path.join(D,"explore_frame.json"))); 
import json
origin=np.array(fr["origin"]); u0=np.array(fr["u"]); v0=np.array(fr["v"]); up=np.array(fr["up"]); d=fr["d"]; cell=fr["cell"]; cols=fr["cols"]; rows=fr["rows"]
frames=[]; Rwc=[]; twc=[]
for ln in open(os.path.join(R,"dense_recon","work","scene.txt"),encoding="utf-8"):
    if ln.startswith("frame "):
        p=ln.split(); frames.append(int(p[1])); Rwc.append(np.array([float(x) for x in p[4:13]]).reshape(3,3)); twc.append([float(p[-3]),float(p[-2]),float(p[-1])])
Rwc=np.array(Rwc); twc=np.array(twc)
fx,fy,cx,cy=458.654,457.296,367.215,248.375
stride=6; us=np.arange(stride//2,752,stride); vs=np.arange(stride//2,480,stride); U,V=np.meshgrid(us,vs)
G_LOW=0.20/fr["s"]; G_HIGH=2.0/fr["s"]; G_BAND=0.15/fr["s"]
# cells within 3 cells of start (32,2)
from collections import defaultdict
hits=defaultdict(list)
for i,fi in enumerate(frames):
    dep=np.fromfile(os.path.join(R,"dense_recon","work","depth",f"frame_{fi:03d}.bin"),dtype="<f4").reshape(480,752)
    Z=dep[V,U]; ok=(Z>0.05)&np.isfinite(Z); uu=U[ok]; vv=V[ok]; zz=Z[ok]
    pc=np.stack([(uu-cx)/fx*zz,(vv-cy)/fy*zz,zz],axis=0); pwT=((Rwc[i]@pc)+twc[i][:,None]).T
    h=pwT@up-d; dist=np.linalg.norm(pwT-twc[i],axis=1)
    ec=twc[i]-(twc[i]@up-d)*up
    q=pwT-origin; es=q@u0; et=q@v0; bi=np.floor(es/cell).astype(int); bj=np.floor(et/cell).astype(int)
    sel=(h>=G_LOW)&(h<=G_HIGH)
    for k in np.where(sel)[0]:
        if 26<=bi[k]<=38 and 0<=bj[k]<=8:
            hits[(int(bi[k]),int(bj[k]))].append((fi,int(uu[k]),int(vv[k]),round(float(zz[k]),2),round(float(dist[k]),2),round(float(h[k]),2)))
for cellk in [(31,3),(31,4),(33,4),(32,4),(30,5),(32,5),(32,6)]:
    L=hits.get(cellk,[]); print(cellk,"hits",len(L),"frames",sorted(set(x[0] for x in L))[:12],"dist median",round(float(np.median([x[4] for x in L])) if L else -1,2),"depth med",round(float(np.median([x[3] for x in L])) if L else -1,2),"h med",round(float(np.median([x[5] for x in L])) if L else -1,2))
    print("  sample",L[:6])
# distribution of all obstacle endpoints distance in 2D from camera ground cell center
print("frame depth stats late frames:")
for fi in (105,109,113,115,117,119):
    dep=np.fromfile(os.path.join(R,"dense_recon","work","depth",f"frame_{fi:03d}.bin"),dtype="<f4").reshape(480,752); z=dep[dep>0]
    print(fi, "min",round(float(z.min()),1),"med",round(float(np.median(z)),1),"max",round(float(z.max()),1),"frac<3u",round(float((z<3).mean()),3))
