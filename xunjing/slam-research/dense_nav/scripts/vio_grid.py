"""Rebuild a near-field grid from mono depth and calibrated VINS body poses.
GT is opened only after freezing the grid. VINS csv quaternion order wxyz.
"""
from pathlib import Path
import numpy as np, json, hashlib
from scipy.spatial.transform import Rotation, Slerp
from scipy.ndimage import distance_transform_edt, label
import run_nearfield_nav as nav

root = Path(nav.RESEARCH)
mav = root/'datasets/Euroc/MH_01_easy/mav0'
output = root.parent/'android/app/src/main/assets/bc19'
output.mkdir(exist_ok=True)
summary = {}
def vio_anchor(frames, Rwc, twc):
    times = np.loadtxt(mav/'cam0/data.csv', delimiter=',',usecols=0)[frames]/1e9
    T = np.fromstring((mav/'cam0/sensor.yaml').read_text().split('[')[1].split(']')[0], sep=',').reshape(4,4)
    v = np.loadtxt(root/'vio_calib/results/full_clean_tdonly/vio.csv',delimiter=',',usecols=range(8))
    t = v[:,0]/1e9
    valid = (times>=t[0]) & (times<=t[-1])
    q = times[valid]
    assert len(q)>=20 and np.diff(t).min()>0 and np.diff(t)[np.searchsorted(t,q)-1].max()<.21
    R = Slerp(t,Rotation.from_quat(v[:,[5,6,7,4]]))(q).as_matrix()
    y = np.stack([np.interp(q,t,x) for x in v[:,1:4].T],axis=1)+R@T[:3,3]
    relative = R@T[:3,:3]@Rwc[valid].transpose(0,2,1)
    n = len(q)*2//3
    align = Rotation.from_matrix(relative[:n]).mean().as_matrix()
    up = align[2]
    x = twc[valid]@align.T
    X,Y = [a-a[:n].mean(0) for a in (x,y)]
    scale = (X[:n]*Y[:n]).sum()/(X[:n]**2).sum()
    errors = np.linalg.norm(scale*X-Y,axis=1)
    rms = lambda z: float(np.sqrt(np.mean(z*z)))
    prior = -Rwc[:,:,1].mean(0)
    prior /= np.linalg.norm(prior)
    angle = lambda a,b: float(np.degrees(np.arccos(np.clip(a@b,-1,1))))
    summary.update(train=n,holdout=len(q)-n,fit_m=rms(errors[:n]),holdout_m=rms(errors[n:]),
        scale=scale,up=up.tolist(),split_up_deg=angle(up,Rotation.from_matrix(relative[n:]).mean().as_matrix()[2]))
    print(summary)
    if not (0 < scale and summary['holdout_m'] < .1 and summary['split_up_deg'] < 3):
        raise ValueError('Inconsistent VIO anchor')
    return dict(up_gravity_vo=up,up_camera_prior_vo=prior,metric_scale_m_per_vo_unit=scale,
        up_angle_deg_gravity_vs_camera_prior=angle(up,prior),sim3_position_residual_m=dict(rms=rms(errors[:n])),gt_camera_z_range_m=None)

if __name__ == '__main__':
    grid,cell,cam,rays = nav.main(vio_anchor,True)
    # Unknown and exterior block the whole footprint. Two half-diagonals cover
    # both the obstacle square and any point inside the traversed square.
    clearance = (distance_transform_edt(np.pad(grid==1,1))[1:-1,1:-1]-np.sqrt(2))*cell
    groups,k = label(clearance>.30)
    counts = np.bincount(groups.ravel())[1:]
    assert counts.size and counts.max()>=2
    points = np.argwhere(groups==1+counts.argmax())[:,::-1]
    a = points[0]
    b = points[np.linalg.norm(points-a,axis=1).argmax()]
    doc = dict(rows=len(grid),cols=len(grid[0]),cell=cell,camera=cam,start=a.tolist(),goal=b.tolist(),
        grid=''.join(map(str,grid.flatten())),anchor=summary.copy())
    path = output/'vio_grid.json'
    path.write_text(json.dumps(doc,allow_nan=False))
    gt = nav.compute_anchors(*nav.load_scene())
    summary.update(grid_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),rays=rays,cell=cell,
        camera=cam,cam_bound_m=max(0,clearance[cam[1],cam[0]]),components=sorted(counts.tolist(),reverse=True),
        scale_error_pct=100*(summary['scale']/gt['metric_scale_m_per_vo_unit']-1),
        up_error_deg=np.degrees(np.arccos(np.clip(np.dot(summary['up'],gt['up_gravity_vo'])/np.linalg.norm(gt['up_gravity_vo']),-1,1))))
    (root/'dense_nav/v19_metrics.json').write_text(json.dumps(summary,indent=2))
    print(summary)
