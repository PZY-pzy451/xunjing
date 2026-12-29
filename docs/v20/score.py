"""GT score computed only after acquisition. Exclude the entire artificial return segment."""
from pathlib import Path
import json,re,io,numpy as np
from scipy.spatial.transform import Rotation
d=Path(__file__).resolve().parent
m=d.parents[1]/'xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0'
gt=np.loadtxt(m/'state_groundtruth_estimate0/data.csv',delimiter=',',usecols=range(8))
ts=np.loadtxt(m/'cam0/data.csv',delimiter=',',usecols=0)
T=np.fromstring((m/'cam0/sensor.yaml').read_text().split('[')[1].split(']')[0],sep=',').reshape(4,4)
cam=gt[:,1:4]+Rotation.from_quat(gt[:,[5,6,7,4]]).apply(T[:3,3])
def evaluate(t,x,body=False):
    idx=np.clip(np.searchsorted(gt[:,0],t),1,len(gt)-1)
    idx-=(np.abs(gt[idx-1,0]-t)<np.abs(gt[idx,0]-t))
    ok=np.abs(gt[idx,0]-t)<=(2e7 if body else 1.1e7)
    a=x[ok];b=(gt[:,1:4] if body else cam)[idx[ok]]
    a-=a.mean(0);b-=b.mean(0)
    u,s,w=np.linalg.svd(a.T@b);j=np.diag([1,1,np.sign(np.linalg.det(u@w))])
    k=s@j.diagonal()/(a*a).sum()
    e=np.linalg.norm(a@u@j@w-b,axis=1)
    return dict(matched=len(e),se3_rmse_m=float(np.sqrt(np.mean(e*e))),p95_m=float(np.percentile(e,95)),posthoc_sim3_scale=k,
                sim3_rmse_m=np.sqrt(np.mean(np.sum((k*a@u@j@w-b)**2,axis=1))),span_s=np.ptp(t[ok])/1e9)
results={}
for api in [29,35]:
    file=d/f'api{api}.txt'
    if not file.exists():continue
    raw=file.read_text(encoding='utf8')
    log=raw.split('RETURN frames=')[0]
    f=np.loadtxt(io.StringIO('\n'.join(l[2:] for l in log.splitlines() if l.startswith('F '))))
    mask=(f[:,0]<=120)&(f[:,3]==1)
    ids=f[mask,0].astype(int)-1
    assert np.all(np.diff(ids)>0) and np.ptp(f[mask,2])==0 and np.isfinite(f).all()
    summaries={}
    for name in ('FORWARD','RETURN','STOP'):
        rows=re.findall('^'+name+' (.*)$',raw,re.M)
        if rows:summaries[name]={k:int(v) for k,v in re.findall(r'(\w+)=(\d+)',rows[-1])}
    results[str(api)]=dict(summaries=summaries,metric=evaluate(ts[ids],f[mask,6:9]),
        mono_sim3_m=evaluate(ts[ids],f[mask,-3:])['sim3_rmse_m'],initial_frame=int(ids[0]+1),
        fwd_depth_points_max=int(f[mask,14].max()),scale=float(f[mask,5][0]),
        loop_frames=f[f[:,12]>0,0].astype(int).tolist(),forward_hz=120000/summaries['FORWARD']['elapsedMs'],
        reasons=re.findall('^PLAN (.*)$',log,re.M))
if (d/'estimated_vio.csv').exists():
    poses=np.loadtxt(d/'estimated_vio.csv',delimiter=',',usecols=range(4))
    results['vins_self_calibrated']=evaluate(poses[:,0],poses[:,1:],True)
    results['vins_self_calibrated']['poses']=len(poses)
(d/'scores.json').write_text(json.dumps(results,indent=2,allow_nan=False))
for k,v in results.items():print(k,v.get('metric',v),v.get('summaries'))
