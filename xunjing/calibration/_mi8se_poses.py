import sys,glob,os,json
import numpy as np,cv2
sys.path.insert(0,'/mnt/d/视觉仓储/xunjing/calibration'); import calibrate_phone as cp
base='/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634'
root='/mnt/d/视觉仓储/xunjing/calibration/inbox/mi8se_20261228_134634/session_20261228_134634'
d=json.load(open(base+'/subset14/calibration.json',encoding='utf-8')); K=np.array(d['camera_matrix_K']); D=np.array(d['distortion_coefficients']); cfg=cp.BOARDS['charuco_screen_14x8']
rows=[]
for entry in d['per_image']:
 fn=entry['file']; sc=json.load(open(os.path.join(root,fn[:-4]+'.json'),encoding='utf-8'))
 gray=cp.load_gray(os.path.join(root,fn)); res,nm=cp.detect_charuco(gray,cfg); obj,img=res
 ok,rv,tv=cv2.solvePnP(np.asarray(obj,dtype=np.float32),np.asarray(img,dtype=np.float32),K,D,flags=cv2.SOLVEPNP_ITERATIVE)
 R,_=cv2.Rodrigues(rv)
 rows.append(dict(file=fn,ts_ns=int(sc['capture_result']['sensor_timestamp_ns']),saved_utc=sc['photo']['captured_at_utc_iso'],rvec=rv.reshape(-1).tolist(),tvec=tv.reshape(-1).tolist(),R_board_to_cam=R.tolist()))
out=dict(note='PnP camera poses on EXIF-corrected portrait images; p_cam = R*p_board + t; units from nominal board square_mm=25 (not metric screen scale)',poses=rows)
json.dump(out,open(base+'/analysis/board_poses_exif_display.json','w'),indent=2)
print('wrote',len(rows),'poses')
# raw orientation poses
import importlib
# monkey patch load_gray raw
def load_raw(path): return cv2.imdecode(np.fromfile(str(path),dtype=np.uint8),cv2.IMREAD_GRAYSCALE|cv2.IMREAD_IGNORE_ORIENTATION)
cp.load_gray=load_raw
d2=json.load(open(base+'/subset14_raw_orientation/calibration.json',encoding='utf-8')); K2=np.array(d2['camera_matrix_K']); D2=np.array(d2['distortion_coefficients'])
rows2=[]
for entry in d2['per_image']:
 fn=entry['file']; sc=json.load(open(os.path.join(root,fn[:-4]+'.json'),encoding='utf-8'))
 gray=cp.load_gray(os.path.join(root,fn)); res,nm=cp.detect_charuco(gray,cfg); obj,img=res
 ok,rv,tv=cv2.solvePnP(np.asarray(obj,dtype=np.float32),np.asarray(img,dtype=np.float32),K2,D2,flags=cv2.SOLVEPNP_ITERATIVE)
 R,_=cv2.Rodrigues(rv)
 rows2.append(dict(file=fn,ts_ns=int(sc['capture_result']['sensor_timestamp_ns']),rvec=rv.reshape(-1).tolist(),tvec=tv.reshape(-1).tolist(),R_board_to_cam=R.tolist()))
json.dump(dict(note='PnP camera poses on raw landscape sensor image (EXIF ignored); p_cam = R*p_board + t; units nominal square_mm=25',poses=rows2),open(base+'/analysis/board_poses_raw_sensor.json','w'),indent=2)
print('wrote raw',len(rows2))
