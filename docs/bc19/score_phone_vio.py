"""Independent trajectory scores and static phone data audit. No profile writes."""
from pathlib import Path
import cv2 as cv, csv,io,zipfile,hashlib,json,numpy as np
from scipy.spatial.transform import Rotation
dst=Path(__file__).resolve().parent
root=dst.parents[1]
r=root/'xunjing/slam-research'
mav=r/'datasets/Euroc/MH_01_easy/mav0'
gt=np.loadtxt(mav/'state_groundtruth_estimate0/data.csv',delimiter=',',usecols=range(8))
gt[:,0]/=1e9
T=np.fromstring((mav/'cam0/sensor.yaml').read_text().split('[')[1].split(']')[0],sep=',').reshape(4,4)
cam=gt[:,1:4]+Rotation.from_quat(gt[:,[5,6,7,4]]).apply(T[:3,3])
def score(path,mono):
    v=np.loadtxt(path,delimiter=None if mono else ',',usecols=range(4))
    if not mono:v[:,0]/=1e9
    i=np.clip(np.searchsorted(gt[:,0],v[:,0]),1,len(gt)-1)
    i-=np.abs(gt[i-1,0]-v[:,0])<np.abs(gt[i,0]-v[:,0])
    ok=np.abs(gt[i,0]-v[:,0])<=(.011 if mono else .02)
    x=v[ok,1:4]; y=(cam if mono else gt[:,1:4])[i[ok]]
    x-=x.mean(0);y-=y.mean(0)
    u,s,w=np.linalg.svd(x.T@y)
    D=np.diag([1,1,np.sign(np.linalg.det(u@w))])
    k=(s@D.diagonal())/(x*x).sum() if mono else 1
    e=np.linalg.norm(k*x@u@D@w-y,axis=1)
    return dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(),poses=len(v),matched=len(e),scale=k,
                ate_m=float(np.sqrt(np.mean(e**2))),p95_m=float(np.percentile(e,95)))
out={name:score(r/'vio_calib/results'/name/'vio.csv',False) for name in ('full_clean_base','full_clean_tdonly')}
for name in ('device_reference/device_trajectory_tum.txt','ocv410_run_output/trajectory_tum.txt'):
    out[name]=score(r/'mono_vo/android_port/opencv410_alignment'/name,True)
out['mono_no_loop']=score(r/'mono_vo/results_slam/euroc_600_noba_final/trajectory_tum.txt',True)
print(out,flush=True)
if (dst/'estimated_vio.csv').exists():out['estimated_rt_fresh']=score(dst/'estimated_vio.csv',False)
for api in (29,35):
    f=dst/f'trajectory{api}.txt'
    if f.is_file():out[f'v19_api{api}']=score(f,True)
data=next(root.glob('视觉仓储_手机*/datas/session_20261228_134634*zip'))
z=zipfile.ZipFile(data)
assert z.testzip() is None
p=json.loads(next(root.glob('视觉仓储_Mi8*/calibration_profile*json')).read_text(encoding='utf-8-sig'))['intrinsics']
K,D=np.array(p['K']),np.array(p['D'])
board=cv.aruco.CharucoBoard((14,8),.025,.01875,cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_100))
board.setLegacyPattern(True)
det=cv.aruco.CharucoDetector(board)
frames=[]; imu=[]
for name in sorted(z.namelist()):
    if name.endswith('.csv'):
        rows=list(csv.DictReader(io.StringIO(z.read(name).decode())))
        for sensor in ('gyro','accel'):
            ts=np.array([int(row['timestamp_ns']) for row in rows if row['sensor']==sensor])/1e9
            if len(ts)>1:imu.append(dict(sensor=sensor,n=len(ts),seconds=np.ptp(ts),max_gap_ms=np.diff(ts).max()*1000))
    if not name.endswith('.jpg'):continue
    img=cv.imdecode(np.frombuffer(z.read(name),np.uint8),cv.IMREAD_GRAYSCALE|cv.IMREAD_IGNORE_ORIENTATION)
    assert list(img.shape[::-1])==p['image_size']
    corners,ids,_,_=det.detectBoard(img)
    rec=dict(n=0 if ids is None else len(ids))
    if rec['n']>=8:
        obj,uv=board.matchImagePoints(corners,ids)
        ok,rv,tv=cv.solvePnP(obj,uv,K,D)
        if ok:
            diff=cv.projectPoints(obj,rv,tv,K,D)[0].reshape(-1,2)-uv.reshape(-1,2)
            rec['rms_px']=float(np.sqrt(np.mean(np.sum(diff**2,axis=1))))
    frames.append(rec)
out['phone']=dict(sha256=hashlib.sha256(data.read_bytes()).hexdigest(),opencv=cv.__version__,frames=frames,imu=imu)
print(out['phone'])
(dst/'trajectories_phone.json').write_text(json.dumps(out,indent=2,allow_nan=False))
