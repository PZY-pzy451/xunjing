import numpy as np, os, sys, json, math
D=r"D:\视觉仓储\xunjing\slam-research\dense_nav"; sys.path.insert(0,os.path.join(D,"scripts")); import run_dense_nav as rdn
fr=json.load(open(os.path.join(D,"logs","explore_frame.json"))); cell=fr["cell"]; s=fr["s"]
st=np.load(os.path.join(D,"logs","explore_state.npy")); edt=np.load(os.path.join(D,"logs","explore_edt.npy"))
origin=np.array(fr["origin"]); u0=np.array(fr["u"]); v0=np.array(fr["v"]); up=np.array(fr["up"]); d=fr["d"]
cam=[]
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt",encoding="utf-8"):
    if ln.startswith("frame "): p=ln.split(); cam.append([float(p[-3]),float(p[-2]),float(p[-1])])
cam=np.array(cam); gp=cam-(cam@up-d)[:,None]*up; q=gp-origin; ci=np.floor((q@u0)/cell).astype(int); cj=np.floor((q@v0)/cell).astype(int); i0,j0=int(ci[0]),int(cj[0])
def comps(mask):
    H,W=mask.shape; lab=np.full((H,W),-1,np.int32); out=[]
    for j in range(H):
        for i in range(W):
            if mask[j,i] and lab[j,i]<0:
                cid=len(out); cells=[]; stk=[(j,i)]; lab[j,i]=cid
                while stk:
                    y,x=stk.pop(); cells.append((x,y))
                    for dy in (-1,0,1):
                        for dx in (-1,0,1):
                            if dx==0 and dy==0: continue
                            yy,xx=y+dy,x+dx
                            if 0<=yy<H and 0<=xx<W and mask[yy,xx] and lab[yy,xx]<0: lab[yy,xx]=cid; stk.append((yy,xx))
                out.append(cells)
    return out
def bfs(seed, allowed):
    H,W=allowed.shape; dd=-np.ones((H,W),np.int32); dd[seed[1],seed[0]]=0; qq=[seed]; hd=0
    while hd<len(qq):
        x,y=qq[hd]; hd+=1
        for dy in (-1,0,1):
            for dx in (-1,0,1):
                if dx==0 and dy==0: continue
                xx,yy=x+dx,y+dy
                if 0<=yy<H and 0<=xx<W and allowed[yy,xx] and dd[yy,xx]<0: dd[yy,xx]=dd[y,x]+1; qq.append((xx,yy))
    far=qq[-1]; return far,int(dd[far[1],far[0]])
print("start",i0,j0,"state",int(st[j0,i0]),"edt",round(float(edt[j0,i0]),2),"clr_m",round(float(edt[j0,i0]*cell*s),3))
for r in (0.06,0.08,0.10,0.11,0.12,0.14,0.15,0.20,0.25,0.30):
    rc=r/(cell*s); ps=(st==1)&(edt>rc); ccs=comps(ps); ys,xs=np.where(ps); dist=np.hypot(xs-i0,ys-j0); k=int(np.argmin(dist)) if len(xs) else -1
    sc=[c for c in ccs if (i0,j0) in set(c)]
    print(f"r={r:.2f}m rc={rc:.2f}: start_pass={bool(ps[j0,i0])} start_comp={len(sc[0]) if sc else 0} passable={int(ps.sum())} top={sorted([len(c) for c in ccs],reverse=True)[:5]} nearest=({int(xs[k])},{int(ys[k])}) d={dist[k]:.1f}c={dist[k]*cell*s:.2f}m" if len(xs) else f"r={r}: none")
print("\n=== largest passable comps & ESDF path, r=0.30m ===")
r=0.30; rc=r/(cell*s); ps=(st==1)&(edt>rc); ccs=comps(ps)
for ci_,cc in enumerate(sorted(ccs,key=len,reverse=True)[:4]):
    allowed=np.zeros(st.shape,bool)
    for (x,y) in cc: allowed[y,x]=True
    a,_=bfs(cc[0],allowed); b,steps=bfs(a,allowed)
    pref=rc+3.0; pen=1.0+2.0*np.clip((pref-edt)/pref,0,1)**2
    res=rdn.astar(ps,a,b,penalty=pen,allow_diagonal=True,allow_corner_cutting=False)
    out={}
    if res["reached"]:
        cells=res["cells"]; clr=np.array([edt[jj,ii] for ii,jj in cells])*cell*s; ln=sum(math.hypot((cells[t+1][0]-cells[t][0])*cell,(cells[t+1][1]-cells[t][1])*cell) for t in range(len(cells)-1))*s; unk=sum(st[jj,ii]==0 for ii,jj in cells)
        out=dict(cells=len(cells),len_m=round(ln,3),clr_min_m=round(float(clr.min()),3),expanded=res["expanded"],unk=unk,unkfrac=round(unk/len(cells),3))
    # v3 from same a->b
    res2=rdn.astar(st!=2,a,b,unknown=(st==0),unknown_mult=1.5,allow_diagonal=True,allow_corner_cutting=False)
    v3={}
    if res2["reached"]:
        cells=res2["cells"]; clr=np.array([edt[jj,ii] for ii,jj in cells])*cell*s; ln=sum(math.hypot((cells[t+1][0]-cells[t][0])*cell,(cells[t+1][1]-cells[t][1])*cell) for t in range(len(cells)-1))*s; unk=sum(st[jj,ii]==0 for ii,jj in cells); v3=dict(cells=len(cells),len_m=round(ln,3),clr_min_m=round(float(clr.min()),3),expanded=res2["expanded"],unk=unk)
    print(f"comp{ci_} size={len(cc)} a={a} b={b} steps={steps} | esdf {out} | v3 {v3}")
# v3 from camera start to target in largest comp
cc=sorted(ccs,key=len,reverse=True)[0]; allowed=np.zeros(st.shape,bool)
for (x,y) in cc: allowed[y,x]=True
a,_=bfs(cc[0],allowed); b,steps=bfs(a,allowed)
pref=rc+3.0; pen=1.0+2.0*np.clip((pref-edt)/pref,0,1)**2
res=rdn.astar(ps,(i0,j0),b,penalty=pen,allow_diagonal=True,allow_corner_cutting=False); print("\nesdf raw camera->topcomp b:",res["status"],res.get("expanded"))
res2=rdn.astar(st!=2,(i0,j0),b,unknown=(st==0),unknown_mult=1.5,allow_diagonal=True,allow_corner_cutting=False)
if res2["reached"]:
    cells=res2["cells"]; clr=np.array([edt[jj,ii] for ii,jj in cells])*cell*s; ln=sum(math.hypot((cells[t+1][0]-cells[t][0])*cell,(cells[t+1][1]-cells[t][1])*cell) for t in range(len(cells)-1))*s; unk=sum(st[jj,ii]==0 for ii,jj in cells)
    print("v3 raw camera->topcomp b: reached cells",len(cells),"len_m",round(ln,3),"clr_min_m",round(float(clr.min()),3),"expanded",res2["expanded"],"unk",unk,"frac",round(unk/len(cells),3))
else: print("v3 raw camera->b",res2["status"])
