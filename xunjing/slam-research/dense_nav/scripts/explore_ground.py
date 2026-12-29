import numpy as np, struct
from PIL import Image
X=r"D:\视觉仓储\xunjing\slam-research\dense_recon\out\dense.xmesh"; b=open(X,"rb").read()
magic,ver,hb,V,T=struct.unpack_from("<4sIIII",b,0); po,no,co,io,fl=struct.unpack_from("<IIIII",b,44)
P=np.frombuffer(b,dtype="<f4",count=V*3,offset=po).reshape(V,3).astype(np.float64)
I=np.frombuffer(b,dtype="<u4",count=T*3,offset=io).reshape(T,3).astype(np.int64)
tri=P[I]; C=tri.mean(1); cr=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); tw=np.linalg.norm(cr,axis=1); area=0.5*tw; good=tw>1e-9; n=cr/np.maximum(tw[:,None],1e-12)
pos=[]; 
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt",encoding="utf-8"):
    if ln.startswith("frame "): p=ln.split(); pos.append([float(p[-3]),float(p[-2]),float(p[-1])])
pos=np.array(pos); up=np.array([-0.0216,-0.9989,0.0415]); up/=np.linalg.norm(up)
ny=n@up; hf=C@up; camh=pos@up
print("cam h range",camh.min(),camh.max())
sel=(ny>0.8)&good&(hf<-1.8)
print("up-aligned faces below lowest camera (h<-1.8): nfaces",int(sel.sum()),"area",round(float(area[sel].sum()),1))
if sel.sum():
    hh=hf[sel]; hist,edges=np.histogram(hh,bins=24); print("h hist below:",[(round(float(edges[i]),1),int(hist[i])) for i in range(len(hist)) if hist[i]>0])
    for lo,hi in [(-20,-6),(-6,-4.5),(-4.5,-3.5),(-3.5,-2.8),(-2.8,-2.2),(-2.2,-1.8)]:
        m=sel&(hf>=lo)&(hf<hi)
        if m.sum(): print(f"  h[{lo},{hi}): faces {int(m.sum())} area {area[m].sum():.1f} ext {np.round(C[m].min(0),1)}..{np.round(C[m].max(0),1)}")
# RANSAC on up-aligned below-camera faces: top peaks
cand=np.where(sel)[0]; rng=np.random.default_rng(3); res=[]
for it in range(3000):
    d=float(hf[int(rng.choice(cand))]); inl=np.zeros(T,bool); inl[cand]=np.abs(hf[cand]-d)<0.35; res.append((int(inl.sum()),d))
res.sort(key=lambda t:-t[0]); seen=[]
for sc,d in res:
    if all(abs(d-s)>0.8 for s in seen):
        seen.append(d); inl=np.zeros(T,bool); inl[cand]=np.abs(hf[cand]-d)<0.35
        print("below-camera up-plane peak: h=%.2f faces=%d area=%.1f ext=%s..%s camheight(min/mean/max)=%.2f/%.2f/%.2f"%(d,int(inl.sum()),area[inl].sum(),np.round(C[inl].min(0),1),np.round(C[inl].max(0),1),float((camh-d).min()),float((camh-d).mean()),float((camh-d).max())))
        if len(seen)>=5: break
# plan view x-z scatter/heat: all vertices, height bands relative to candidate ground h=-2.3? just show y bands
xmin,xmax=float(P[:,0].min()),float(P[:,0].max()); zmin,zmax=float(P[:,2].min()),float(P[:,2].max())
W,H=900,620
img=np.zeros((H,W,3),np.uint8)
def px(x,z): return int((x-xmin)/(xmax-xmin)*(W-1)), int((z-zmin)/(zmax-zmin)*(H-1))
for p in P:
    x,y=px(p[0],p[2])
    if 0<=x<W and 0<=y<H:
        # color by y: below camera (y>1.8) red; camera-band yellow; above green/blue
        if p[1]>2.0: col=(255,80,60)
        elif p[1]>-1.8: col=(255,220,60)
        else: col=(70,140,255)
        img[y,x]=col
for p in pos:
    x,y=px(p[0],p[2]);
    for dx in range(-2,3):
        for dy in range(-2,3):
            if 0<=x+dx<W and 0<=y+dy<H: img[y+dy,x+dx]=(255,255,255)
Image.fromarray(img).save(r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs\explore_plan_xz.png")
print("saved plan-view xz scatter; x",xmin,xmax,"z",zmin,zmax,"colors: red y>2 (below cam), yellow -1.8..2, blue y<-1.8 (above); white cameras")
