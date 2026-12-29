"""Feed the exploratory R,t estimate back to VINS in an isolated full replay."""
import json, numpy as np,re
from pathlib import Path
dst=Path(__file__).resolve().parent
src=dst.parents[1]/'xunjing/slam-research/vio_calib'
matrix=np.eye(4)
cal=json.loads((dst/'calibration_summary.json').read_text())['runs']
matrix[:3,:3]=next(s for s in cal if s['label'].startswith('orbslam3_mono_lag'))['R_cam_imu_est']
matrix[:3,3]=json.loads((dst/'translation_summary.json').read_text())['runs'][1]['joint_refined']['t_cam_imu_est_m']
cfg=(src/'configs/round3_tdonly_clean.yaml').read_text()
cfg=re.sub(r'data: \[[^\]]+\]', 'data: '+json.dumps(np.linalg.inv(matrix).ravel().tolist()),cfg,count=1)
cfg=cfg.replace('full_clean_tdonly','bc19_est_rt').replace('cam0_mei.yaml','../../xunjing/slam-research/vio_calib/configs/cam0_mei.yaml')
(dst/'estimated.yaml').write_bytes(('\n'.join(s.rstrip() for s in cfg.splitlines())+'\n').encode())
