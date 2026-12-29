import sys, os, json, glob, math
import numpy as np, cv2
sys.path.insert(0,'/mnt/d/视觉仓储/xunjing/calibration')
import calibrate_phone as cp
base='/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634'
inp=base+'/inputs/subset14'
out=base+'/analysis'
os.makedirs(out,exist_ok=True)
cfg=cp.BOARDS['charuco_screen_14x8']
files=sorted(glob.glob(inp+'/*.jpg'))
dets=[]; fails=[]
for p in files:
    gray=cp.load_gray(p)
    res,nmarkers=cp.detect_charuco(gray,cfg)
    if res is None:
        fails.append(os.path.basename(p)); continue
    obj,corners=res
    dets.append(dict(file=os.path.basename(p),obj=obj,img=corners,corners=len(corners),markers=nmarkers,gray=gray))
img_size=(int(dets[0]['gray'].shape[1]),int(dets[0]['gray'].shape[0]))
obj=[d['obj'] for d in dets]; img=[d['img'] for d in dets]
rms,K,D,rvecs,tvecs,stdInt,stdExt,perView=cv2.calibrateCameraExtended(obj,img,img_size,None,None,flags=0)
K=np.asarray(K); D=np.asarray(D).reshape(-1); stdInt=np.asarray(stdInt).reshape(-1); perView=np.asarray(perView).reshape(-1)
# std deviation ordering for 5-coeff model: fx,fy,cx,cy,k1,k2,p1,p2,k3
names=['fx','fy','cx','cy','k1','k2','p1','p2','k3']
# recompute per-view RMS for consistency
pv=[]
for i,d in enumerate(dets):
    proj,_=cv2.projectPoints(d['obj'].astype(np.float32),rvecs[i],tvecs[i],K,D)
    e=(proj.reshape(-1,2)-d['img'].reshape(-1,2)).astype(np.float64)
    pv.append(dict(file=d['file'],corners=d['corners'],markers=d['markers'],rms_px=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),mean_err_px=float(np.mean(np.hypot(e[:,0],e[:,1]))),max_err_px=float(np.max(np.hypot(e[:,0],e[:,1])))))
# coverage of image corners / image
cov=[]
for d,gray in zip(dets,[d['gray'] for d in dets]):
    pts=d['img'].reshape(-1,2); H,W=gray.shape
    xmin,xmax=pts[:,0].min(),pts[:,0].max(); ymin,ymax=pts[:,1].min(),pts[:,1].max()
    cov.append(dict(file=d['file'],bbox=[float(xmin),float(ymin),float(xmax),float(ymax)],x_span_frac=float((xmax-xmin)/W),y_span_frac=float((ymax-ymin)/H),hull_area_frac=float(cv2.contourArea(cv2.convexHull(pts.astype(np.float32)))/(W*H))))
# FOV & normalized distortion samples using pinhole approximate
fx,fy,cx,cy=K[0,0],K[1,1],K[0,2],K[1,2]; W,H=img_size
def fov(dim,f): return math.degrees(2*math.atan(dim/(2*f)))
fov_info=dict(width=W,height=H,hfov_deg=fov(W,fx),vfov_deg=fov(H,fy),diag_fov_deg=fov(math.hypot(W,H),math.hypot(fx,fy)),snapshot_note='pinhole undistorted approximate; calibrated distortion included in actual projection')
# sample distortion mapping at normalized points (fx scale)
def udist(x,y): return x*K[0,0]+cx, y*K[1,1]+cy
rows=[]
for label,xn,yn in [('center',0,0),('mid_x',0.45,0),('mid_y',0,0.45),('corner_ray_4_3',0.55,0.42),('corner_ray_16_9',0.6,0.34),('edge_r0.65',0.65,0)]:
    r2=xn*xn+yn*yn
    k1,k2,p1,p2,k3=D[:5]
    rad=1+k1*r2+k2*r2*r2+k3*r2*r2*r2
    xd=xn*rad+2*p1*xn*yn+p2*(r2+2*xn*xn)
    yd=yn*rad+p1*(r2+2*yn*yn)+2*p2*xn*yn
    u,v=udist(xd,yd)
    rows.append(dict(label=label,xn=xn,yn=yn,r_norm=math.sqrt(r2),x_distorted=xd,y_distorted=yd,u=u,v=v,radial_factor=rad))
# K-fold (7-fold, leave 2 each) validation
rng=np.random.RandomState(20261228); perm=rng.permutation(len(dets)); folds=np.array_split(perm,7)
fold_res=[]
allerrs=[]
for fi,val_idx in enumerate(folds):
    train_idx=[i for i in range(len(dets)) if i not in set(val_idx.tolist())]
    rmsf,Kf,Df,rvf,tvf=cv2.calibrateCamera([dets[i]['obj'] for i in train_idx],[dets[i]['img'] for i in train_idx],img_size,None,None,flags=0)
    errs=[]
    for i in val_idx:
        d=dets[i]
        n,rv,tv=cv2.solvePnP(np.asarray(d['obj'],dtype=np.float32),np.asarray(d['img'],dtype=np.float32),Kf,Df,flags=cv2.SOLVEPNP_ITERATIVE)
        proj,_=cv2.projectPoints(d['obj'].astype(np.float32),rv,tv,Kf,Df)
        e=(proj.reshape(-1,2)-d['img'].reshape(-1,2)).astype(np.float64)
        er=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))); errs.append(er); allerrs.append(er)
    fold_res.append(dict(fold=fi,val=[dets[i]['file'] for i in val_idx],mean_rms_px=float(np.mean(errs)),max_rms_px=float(np.max(errs)),train_fx=float(Kf[0,0]),train_fy=float(Kf[1,1])))
res=dict(schema='xunjing.calibration.extended_analysis.v1',dataset='Mi 8 SE session_20261228_134634 accepted14',image_size=dict(width=img_size[0],height=img_size[1]),images_used=len(dets),overall_reprojection_rms_px=float(rms),std_intrinsics_1sigma=dict(zip(names,[float(x) for x in stdInt[:len(names)]])),per_image=pv,coverage=cov,fov=fov_info,distortion_samples=rows,kfold_7leave2=dict(folds=fold_res,mean_validation_rms_px=float(np.mean(allerrs)),std_validation_rms_px=float(np.std(allerrs)),max_validation_rms_px=float(np.max(allerrs)),all_holdout_errors_px=allerrs),notes=['std_intrinsics from OpenCV calibrateCameraExtended; units: pixels for fx/fy/cx/cy and dimensionless distortion coeffs; 1-sigma approximate','K-fold holdout uses solvePnP on held-out images with train-only calibration; random seed 20261228'])
json.dump(res,open(out+'/extended_analysis.json','w',encoding='utf-8'),ensure_ascii=False,indent=2)
print(json.dumps({k:res[k] for k in ['overall_reprojection_rms_px','std_intrinsics_1sigma','fov','kfold_7leave2']},ensure_ascii=False,indent=2)[:3500])
print('coverage bbox fractions mean',np.mean([c['hull_area_frac'] for c in cov]),'min',min(c['hull_area_frac'] for c in cov),'max',max(c['hull_area_frac'] for c in cov))
print('per-image rms min/mean/max',min(x['rms_px'] for x in pv),np.mean([x['rms_px'] for x in pv]),max(x['rms_px'] for x in pv))
print('distortion samples')
for r in rows: print(r)
