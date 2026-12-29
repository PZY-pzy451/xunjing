import numpy as np
D=r"D:\视觉仓储\xunjing\slam-research\dense_nav\logs"
st=np.load(D+r"\explore_state.npy"); rc=np.load(D+r"\explore_raycnt.npy"); ep=np.load(D+r"\explore_endpoints.npy")
print("state shape",st.shape)
for j in range(0,12):
    print(j, "".join({0:"?",1:".",2:"#"}[int(v)] for v in st[j,22:44]))
print("ray counts near start:")
for j in range(0,10):
    print(j, " ".join(f"{int(rc[j,i]):4d}" for i in range(24,42)))
print("state[2,32]=",st[2,32])
i0,j0=32,2
ys,xs=np.where(st==2)
d=np.hypot(xs-i0,ys-j0); k=np.argsort(d)[:25]
print("nearest occupied cells to start (i,j,dist,raycnt):")
for a in k: print("  ",int(xs[a]),int(ys[a]),round(float(d[a]),2),int(rc[ys[a],xs[a]]))
# endpoints scatter near start
near=ep[np.hypot(ep[:,0]-0.5*(32+0.5),ep[:,1]-0.5*(2+0.5))<6]
print("scatter endpoints near start:",len(near),"classes",{int(c):int((near[:,2]==c).sum()) for c in np.unique(near[:,2])})
print(near[:15])
