import numpy as np, struct, os, json
X=r"D:\视觉仓储\xunjing\slam-research\dense_recon\out\dense.xmesh"
b=open(X,"rb").read()
magic,ver,hb,V,T=struct.unpack_from("<4sIIII",b,0)
bmin=np.array(struct.unpack_from("<3f",b,20)); bmax=np.array(struct.unpack_from("<3f",b,32))
po,no,co,io,fl=struct.unpack_from("<IIIII",b,44)
print("magic",magic,"V",V,"T",T,"bmin",bmin,"bmax",bmax,"offsets",po,no,co,io)
P=np.frombuffer(b,dtype="<f4",count=V*3,offset=po).reshape(V,3).astype(np.float64)
N=np.frombuffer(b,dtype=np.int8,count=V*3,offset=no).reshape(V,3).astype(np.float64)/127.0
I=np.frombuffer(b,dtype="<u4",count=T*3,offset=io).reshape(T,3).astype(np.int64)
print("P range",P.min(0),P.max(0))
for ax,nm in enumerate("xyz"):
    q=np.percentile(P[:,ax],[0,1,5,10,25,50,75,90,95,99,100]); print(nm,"quantiles:",np.round(q,2))
# triangle area-weighted normal histogram
tri=P[I]; n=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); area=0.5*np.linalg.norm(n,axis=1); nn=n/np.maximum(np.linalg.norm(n,axis=1,keepdims=True),1e-12)
print("tri total area",area.sum(),"zero-area",int((area<1e-9).sum()),"area median",np.median(area[area>1e-9]))
# dominant normals via rounded bins; area weighted
for ax,nm in enumerate("xyz"):
    pos=area*np.clip(nn[:,ax],0,None); neg=area*np.clip(-nn[:,ax],0,None)
    print(f"normal axis {nm}: +area={pos.sum():.1f} -area={neg.sum():.1f}")
# top normal bins (area weighted)
key=np.round(nn,1); d={}
for k,a in zip(map(tuple,key),area): d[k]=d.get(k,0)+a
top=sorted(d.items(), key=lambda kv:-kv[1])[:14]
print("top normal bins (area-weighted):")
for k,a in top: print("  ",k, round(a,1), f"{100*a/area.sum():.1f}%")
# camera trajectory from scene.txt
pos=[]
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt"):
    if ln.startswith("frame "):
        p=ln.split(); pos.append([float(p[-3]),float(p[-2]),float(p[-1])])
pos=np.array(pos); print("camera poses:",pos.shape,"min",np.round(pos.min(0),2),"max",np.round(pos.max(0),2),"centroid",np.round(pos.mean(0),2))
print("camera PCA std:",np.round(np.linalg.svd(pos-pos.mean(0),compute_uv=False)/np.sqrt(len(pos)),3))
# For candidate axes, camera range and point quantiles
for ax,nm in enumerate("xyz"):
    print(f"axis {nm}: camera range [{pos[:,ax].min():.2f},{pos[:,ax].max():.2f}] pts q05={np.percentile(P[:,ax],5):.2f} q50={np.percentile(P[:,ax],50):.2f} q95={np.percentile(P[:,ax],95):.2f}")
np.save(r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs\_xmesh_P.npy",P); np.save(r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs\_xmesh_I.npy",I); np.save(r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs\_xmesh_N.npy",N); np.save(r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs\_xmesh_area.npy",area)
