import numpy as np, struct
X=r"D:\视觉仓储\xunjing\slam-research\dense_recon\out\dense.xmesh"; b=open(X,"rb").read()
magic,ver,hb,V,T=struct.unpack_from("<4sIIII",b,0); po,no,co,io,fl=struct.unpack_from("<IIIII",b,44)
P=np.frombuffer(b,dtype="<f4",count=V*3,offset=po).reshape(V,3).astype(np.float64)
I=np.frombuffer(b,dtype="<u4",count=T*3,offset=io).reshape(T,3).astype(np.int64)
tri=P[I]; C=tri.mean(1); cr=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]); tw=np.linalg.norm(cr,axis=1); area=0.5*tw; good=tw>1e-9; n=cr/np.maximum(tw[:,None],1e-12)
pos=[]
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt",encoding="utf-8"):
    if ln.startswith("frame "): p=ln.split(); pos.append([float(p[-3]),float(p[-2]),float(p[-1])])
pos=np.array(pos); up=np.array([-0.0216,-0.9989,0.0415]); up/=np.linalg.norm(up)
# plan basis
u=np.array([1.0,0,0]); u=u-up*(u@up); u/=np.linalg.norm(u); v=np.cross(up,u)
print("u",np.round(u,4),"v",np.round(v,4),"up",np.round(up,4))
for hg in (-1.83,-2.3,-2.64,-3.2):
    def hgt(Q): return Q@up-hg
    # ground support: vertices within |h|<=0.35, plus face centroids & normals? use vertices; then obstacle vertices 0.35<h<2.5; faces where any vertex in band
    hv=hgt(P); hc=hgt(C)
    for cell in (0.5,0.25):
        # bounds include cameras & mesh
        allp=np.vstack([P,pos]); smin=(allp@u).min()-1; tmin=(allp@v).min()-1; smax=(allp@u).max()+1; tmax=(allp@v).max()+1
        nx=int(np.ceil((smax-smin)/cell)); ny=int(np.ceil((tmax-tmin)/cell))
        si=((P@u-smin)/cell).astype(int); ti=((P@v-tmin)/cell).astype(int); ok=(si>=0)&(si<nx)&(ti>=0)&(ti<ny)
        free=np.zeros((ny,nx),bool); occ=np.zeros((ny,nx),bool)
        gmask=(np.abs(hv)<=0.35)&ok; free[ti[gmask],si[gmask]]=True
        omask=(hv>=0.35)&(hv<=2.5)&ok; occ[ti[omask],si[omask]]=True
        # faces: sample centroid + vertices? add centroids in band
        ci=((C@u-smin)/cell).astype(int); cj=((C@v-tmin)/cell).astype(int); cok=(ci>=0)&(ci<nx)&(cj>=0)&(cj<ny)
        ocish=(hc>=0.35)&(hc<=2.5)&cok; occ[cj[ocish],ci[ocish]]=True
        oc=occ&~free
        # camera cells
        psi=((pos@u-smin)/cell).astype(int); pti=((pos@v-tmin)/cell).astype(int)
        camfree=np.zeros_like(free); camfree[pti,psi]=True
        # stats
        print(f"hg={hg} cell={cell} grid {nx}x{ny}: free={int(free.sum())} occ={int(oc.sum())} unknown={int((~free&~oc).sum())} camcell_free={int((camfree&free).sum())}/{len(pos)}")
