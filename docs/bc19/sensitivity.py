"""Perturb gravity/scale independently and rebuild. Counts refer to each new map's own frame."""
from pathlib import Path
import sys, json, numpy as np
from scipy.ndimage import label,distance_transform_edt
from scipy.spatial.transform import Rotation
dst=Path(__file__).resolve().parent
sys.path.insert(0,str(dst.parents[1]/'xunjing/slam-research/dense_nav/scripts'))
import vio_grid as vg
nav=vg.nav
anchor=vg.vio_anchor(*nav.load_scene())
results=[]
for angle,scale in [(0,1),(-1,1),(1,1),(0,.98),(0,1.02)]:
    def perturbed(*args):
        up=Rotation.from_euler('z',angle,degrees=True).apply(anchor['up_gravity_vo'])
        return dict(anchor,up_gravity_vo=up,metric_scale_m_per_vo_unit=anchor['metric_scale_m_per_vo_unit']*scale)
    g,c,cam,_=nav.main(perturbed,True)
    d=(distance_transform_edt(np.pad(g==1,1))[1:-1,1:-1]-np.sqrt(2))*c
    a,n=label(d>.30)
    results.append(dict(tilt_z_deg=angle,scale_ratio=scale,passable=int((a>0).sum()),largest4=int(np.bincount(a.ravel())[1:].max(initial=0)),
                        camera_bound_m=max(0,d[cam[1],cam[0]]),camera_allowed=bool(d[cam[1],cam[0]]>.30)))
(dst/'sensitivity.json').write_text(json.dumps(results,indent=2))
print(results)
