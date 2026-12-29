import cv2, numpy as np, json, os, glob
root='/mnt/d/视觉仓储/xunjing/calibration/inbox/mi8se_20261228_134634/session_20261228_134634'
out='/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634/analysis'
os.makedirs(out,exist_ok=True)
cal=json.load(open('/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634/standard/calibration.json',encoding='utf-8'))
rms={x['file']:x['rms_px'] for x in cal['per_image']}
files=sorted(glob.glob(root+'/*.jpg'))
thumbs=[]; stats=[]
for p in files:
    im=cv2.imdecode(np.fromfile(p,dtype=np.uint8),cv2.IMREAD_COLOR)
    g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
    h,w=g.shape
    lap=cv2.Laplacian(g,cv2.CV_64F)
    # central region exlude extreme borders
    roi=lap[int(h*.1):int(h*.9),int(w*.1):int(w*.9)]
    gx=cv2.Sobel(g,cv2.CV_64F,1,0,ksize=3); gy=cv2.Sobel(g,cv2.CV_64F,0,1,ksize=3)
    stats.append(dict(file=os.path.basename(p),w=w,h=h,rms_px=rms[os.path.basename(p)],lap_std=float(roi.std()),lap_absmean=float(np.abs(roi).mean()),bright=float(g.mean()),sat99=float(np.percentile(g,99)),dark01=float(np.percentile(g,1)),sobel_mean=float(np.mean(np.hypot(gx,gy)))))
    th=cv2.resize(im,(w//7,h//7),interpolation=cv2.INTER_AREA)
    cv2.putText(th,os.path.basename(p)[4:19],(8,24),cv2.FONT_HERSHEY_SIMPLEX,0.65,(0,255,0),2)
    cv2.putText(th,'rms %.2f'%rms[os.path.basename(p)],(8,50),cv2.FONT_HERSHEY_SIMPLEX,0.65,(0,255,255),2)
    thumbs.append(th)
# 6 cols x 3 rows, each about432x576
cols=6; rows=3; tw=432; thh=576
sheet=np.zeros((rows*thh,cols*tw,3),np.uint8)
for i,th in enumerate(thumbs):
    th=cv2.resize(th,(tw,thh))
    r=i//cols;c=i%cols;sheet[r*thh:(r+1)*thh,c*tw:(c+1)*tw]=th
cv2.imwrite(out+'/contact_sheet.jpg',sheet,[cv2.IMWRITE_JPEG_QUALITY,92])
json.dump(stats,open(out+'/sharpness_stats.json','w'),indent=2)
print('wrote',out)
for s in sorted(stats,key=lambda x:x['lap_std'],reverse=True): print(s['file'], 'rms',s['rms_px'],'lap_std',round(s['lap_std'],2),'bright',round(s['bright'],1),'sobel',round(s['sobel_mean'],1))
