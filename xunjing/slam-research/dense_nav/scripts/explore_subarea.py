import numpy as np, os, sys, json, math
D=r"D:\视觉仓储\xunjing\slam-research\dense_nav"; sys.path.insert(0,os.path.join(D,"scripts")); import run_dense_nav as rdn
fr=json.load(open(os.path.join(D,"logs","explore_frame.json"))); cell=fr["cell"]; s=fr["s"]
st=np.load(os.path.join(D,"logs","explore_state.npy")); edt=np.load(os.path.join(D,"logs","explore_edt.npy"))
print("state",st.shape,"free",int((st==1).sum()),"occ",int((st==2).sum()),"unk",int((st==0).sum()))
# start cell: compute camera ground cell from twc[0] using stored frame
origin=np.array(fr["origin"]); u0=np.array(fr["u"]); v0=np.array(fr["v"]); up=np.array(fr["up"]); d=fr["d"]
cam=[]
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt",encoding="utf-8"):
    if ln.startswith("frame "): p=ln.split(); cam.append([float(p[-3]),float(p[-2]),float(p[-1])])
cam=np.array(cam); gp=cam-(cam@up-d)[:,None]*up; q=gp-origin; cs=q@u0; ct=q@v0; ci=np.floor(cs/cell).astype(int); cj=np.floor(ct/cell).astype(int)
print("camera cells",sorted(set(zip(ci.tolist(),cj.tolist())))); i0,j0=int(ci[0]),int(cj[0]); print("start",i0,j0,"state",int(st[j0,i0]),"edt_cells",round(float(edt[j0,i0]),2),"clr_m",round(float(edt[j0,i0]*cell*s),3))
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
for r_m in (0.15,0.20,0.25,0.30,0.40,0.50):
    rc=r_m/(cell*s); ps=(st==1)&(edt>rc); ccs=comps(ps)
    ys,xs=np.where(ps); dist=np.hypot(xs-i0,ys-j0)
    if len(dist)==0: print("r",r_m,"no passable"); continue
    k=int(np.argmin(dist)); ni,nj=int(xs[k]),int(ys[k]); comp=[c for c in ccs if (ni,nj) in set(c)]
    sizes=sorted([len(c) for c in ccs],reverse=True)[:5]
    print(f"r={r_m}m rc={rc:.2f}: passable={int(ps.sum())} top={sizes} nearest=({ni},{nj}) d={dist[k]:.2f}cells={dist[k]*cell*s:.2f}m clr={edt[nj,ni]*cell*s:.2f}m comp={len(comp[0]) if comp else 0} start_in={bool(ps[j0,i0])}")
# T=8 r=0.30: comp of nearest passable; far target; A* ESDF; v3; metrics
r_m=0.30; rc=r_m/(cell*s); ps=(st==1)&(edt>rc); ccs=comps(ps); ys,xs=np.where(ps); dist=np.hypot(xs-i0,ys-j0); k=int(np.argmin(dist)); ni,nj=int(xs[k]),int(ys[k]); cc=max(ccs,key=lambda c:((ni,nj) in set(c),len(c)))
print("\ncomp of nearest passable: size",len(cc),"nearest",(ni,nj),"dist cells",round(float(dist[k]),2))
# farthest pair in comp
def bfs(seed, allowed):
    H,W=allowed.shape; dd=-np.ones((H,W),np.int32); dd[seed[1],seed[0]]=0; q=[seed]; hd=0
    while hd<len(q):
        x,y=q[hd]; hd+=1
        for dy in (-1,0,1):
            for dx in (-1,0,1):
                if dx==0 and dy==0: continue
                xx,yy=x+dx,y+dy
                if 0<=yy<H and 0<=xx<W and allowed[yy,xx] and dd[yy,xx]<0: dd[yy,xx]=dd[y,x]+1; q.append((xx,yy))
    far=q[-1]; return far,int(dd[far[1],far[0]])
allowed=np.zeros(st.shape,bool)
for (x,y) in cc: allowed[y,x]=True
a,_=bfs(cc[0],allowed); b,steps=bfs(a,allowed)
print("farthest pair",a,b,"bfs steps",steps)
# ESDF A* from a to b
pref=rc+3.0; pen=1.0+2.0*np.clip((pref-edt)/pref,0,1)**2
for nm,(si,sj),(gi,gj) in [("nearest->far",(ni,nj),b),("far->nearest",b,(ni,nj))]:
    res=rdn.astar(ps,(si,sj),(gi,gj),penalty=pen,allow_diagonal=True,allow_corner_cutting=False)
    if res["reached"]:
        cells=res["cells"]; clr=np.array([edt[jj,ii] for ii,jj in cells])*cell*s; ln=sum(math.hypot((cells[t+1][0]-cells[t][0])*cell,(cells[t+1][1]-cells[t][1])*cell) for t in range(len(cells)-1))*s
        unk=sum(st[jj,ii]==0 for ii,jj in cells)
        print(nm,"reached cells",len(cells),"len_m",round(ln,3),"clr_min_m",round(float(clr.min()),3),"expanded",res["expanded"],"unk",unk)
    else: print(nm,"FAIL",res["status"])
# v3 allow_unknown from exact camera start to b
res=rdn.astar(st!=2,(i0,j0),b,unknown=(st==0),unknown_mult=1.5,allow_diagonal=True,allow_corner_cutting=False)
print("v3 start->b:"); 
if res["reached"]:
    cells=res["cells"]; clr=np.array([edt[jj,ii] for ii,jj in cells])*cell*s; ln=sum(math.hypot((cells[t+1][0]-cells[t][0])*cell,(cells[t+1][1]-cells[t][1])*cell) for t in range(len(cells)-1))*s; unk=sum(st[jj,ii]==0 for ii,jj in cells)
    print("  reached cells",len(cells),"len_m",round(ln,3),"clr_min_m",round(float(clr.min()),3),"expanded",res["expanded"],"unk",unk,"unkfrac",round(unk/len(cells),3))
else: print("  ",res["status"])
# camera cells count free
print("camera cells free:",sum(1 for (x,y) in zip(ci,cj) if st[y,x]==1),"/",len(set(zip(ci.tolist(),cj.tolist()))))
