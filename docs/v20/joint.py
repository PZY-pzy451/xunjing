"""Visual acceleration / IMU alignment. Extrinsic GT used only for scoring.
Rbc maps camera -> body. Derivative identity:
scale * pc'' = g + Rwb*(accelerometer - bias) + Rwb'' * tbc.
Integrate both sides against a triangular kernel, using first differences
of the visual poses instead of differentiating noisy IMU angular rates.
"""
import json,numpy as np,hashlib
from pathlib import Path
from scipy.spatial.transform import Rotation,Slerp
from scipy.optimize import least_squares
here=Path(__file__).resolve().parent
root=here.parents[1]/'xunjing/slam-research'
mav=root/'datasets/Euroc/MH_01_easy/mav0'
camfile=root/'euroc_eval/results/orbslam3_mono/f_MH01.txt'
imufile=mav/'imu0/data.csv'
cam=np.loadtxt(camfile)
imu=np.loadtxt(imufile,delimiter=',')
handeye=next(x for x in json.loads((here.parent/'bc19/calibration_summary.json').read_text())['runs'] if x['label']=='orbslam3_mono_lag0.20')
bc=np.array(handeye['R_cam_imu_est']).T
td=handeye['td_est_ms']/1000
tc=(cam[:,0]-imu[0,0])*1e-9+td
ti=(imu[:,0]-imu[0,0])*1e-9
Rwc=Rotation.from_quat(cam[:,4:8])
Rwb=Rwc.as_matrix()@bc.T
R=Slerp(tc,Rotation.from_matrix(Rwb))(ti.clip(tc[0],tc[-1])).as_matrix()
acc=(R@imu[:,4:,None])[:,:,0]
def solve(width,start,end):
    blocks=[];rhs=[]
    for j in range(width,len(tc)-width,2):
        i,k=j-width,j+width
        if tc[i]<start or tc[k]>end or np.diff(tc[i:k+1]).max()>.08:continue
        h,g=tc[j]-tc[i],tc[k]-tc[j]
        duration=(h+g)/2
        l,r=np.searchsorted(ti,[tc[i],tc[k]])
        weights=np.minimum((ti[l:r]-tc[i])/h,(tc[k]-ti[l:r])/g)
        weights/=weights.sum()
        def delta(x):return ((x[k]-x[j])/g-(x[j]-x[i])/h)/duration
        blocks.append(np.column_stack((delta(cam[:,1:4]),-np.eye(3),-delta(Rwb),np.einsum('i,ijk->jk',weights,R[l:r]))))
        rhs.append(weights@acc[l:r])
    A=np.vstack(blocks);b=np.concatenate(rhs)
    x=np.linalg.lstsq(A,b,rcond=None)[0]
    fit=least_squares(lambda v:np.r_[A@v-b,30*(np.linalg.norm(v[1:4])-9.81)],x,loss='soft_l1',f_scale=.15)
    v=fit.x
    return dict(pairs=len(blocks),scale=v[0],g=v[1:4].tolist(),tbc=v[4:7].tolist(),ba=v[7:].tolist(),
                rms=np.sqrt(np.mean((A@v-b)**2)),condition=np.linalg.cond(A),success=fit.success)
res={name:solve(6,a,b) for name,a,b in [('all',0,1e5),('early',0,90),('late',90,1e5)]}
split=np.linalg.norm(np.subtract(res['early']['tbc'],res['late']['tbc']))
# No validation target enters the fit.
T=np.fromstring((mav/'cam0/sensor.yaml').read_text().split('[')[1].split(']')[0],sep=',').reshape(4,4)
for v in res.values():v['t_error_m']=np.linalg.norm(v['tbc']-T[:3,3])
out=dict(results=res,rotation_bc=bc.tolist(),td_s=td,split_delta_m=split,conditioned_on_full_handeye=True,
         reference_t=T[:3,3].tolist(),sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [camfile,imufile]})
print(res,split)
(here/'joint.json').write_text(json.dumps(out,indent=2,allow_nan=False))
