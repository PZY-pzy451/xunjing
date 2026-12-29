import time, numpy as np, trimesh, sys
from scipy.spatial import cKDTree
sys.path.insert(0,r'D:\视觉仓储\xunjing\slam-research\dense_refine\scripts')
import eval_lib as EL
from evaluate_refine_fast import sample_surface_fast
m=trimesh.load(r'D:\视觉仓储\xunjing\slam-research\dense_refine\out\recon_midas_invd_oracle_all\dense_mesh.ply',process=False)
t=time.time(); topo=EL.mesh_topology(m); print('topo',time.time()-t)
t=time.time(); rng=np.random.default_rng(1234); surf=sample_surface_fast(m,1200000,rng); surf=np.vstack([surf,np.asarray(m.vertices,dtype=np.float32)]); print('sample',time.time()-t,len(surf))
t=time.time(); tree=cKDTree(surf); print('build',time.time()-t)
pts=np.random.default_rng(0).uniform([0,-2.4,0],[5.2,2.4,2.8],(1131102,3)).astype(np.float32)
for w in [1,-1,2]:
 t=time.time(); d=tree.query(pts[:300000],k=1,workers=w)[0]; print('query300k workers',w,time.time()-t)
