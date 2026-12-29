import sys,glob,os,json
import numpy as np,cv2
sys.path.insert(0,'/mnt/d/视觉仓储/xunjing/calibration'); import calibrate_phone as cp
base='/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634'
disp=json.load(open(base+'/subset14/calibration.json',encoding='utf-8')); K=np.array(disp['camera_matrix_K']); D=np.array(disp['distortion_coefficients']); cfg=cp.BOARDS['charuco_screen_14x8']
root='/mnt/d/视觉仓储/xunjing/calibration/inbox/mi8se_20261228_134634/session_20261228_134634'
excluded=['IMG_20261228_134754_474_cam0.jpg','IMG_20261228_134717_089_cam0.jpg','IMG_20261228_134711_345_cam0.jpg','IMG_20261228_134757_212_cam0.jpg']
res=[]
for fn in excluded:
 gray=cp.load_gray(os.path.join(root,fn)); out,nm=cp.detect_charuco(gray,cfg); obj,img=out
 ok,rv,tv=cv2.solvePnP(np.asarray(obj,dtype=np.float32),np.asarray(img,dtype=np.float32),K,D,flags=cv2.SOLVEPNP_ITERATIVE)
 proj,_=cv2.projectPoints(obj.astype(np.float32),rv,tv,K,D); e=(proj.reshape(-1,2)-img.reshape(-1,2)).astype(np.float64)
 r=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))); res.append(dict(file=fn,markers=nm,rms_px=r))
print(json.dumps(res,indent=2)); json.dump(dict(model='subset14 standard K/D applied to excluded images',results=res,mean_rms_px=float(np.mean([x['rms_px'] for x in res]))),open(base+'/analysis/excluded_eval.json','w'),indent=2)
