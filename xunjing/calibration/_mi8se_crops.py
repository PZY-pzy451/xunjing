import cv2,numpy as np,os
root='/mnt/d/视觉仓储/xunjing/calibration/inbox/mi8se_20261228_134634/session_20261228_134634'
out='/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634/analysis'
for fn in ['IMG_20261228_134754_474_cam0.jpg','IMG_20261228_134750_533_cam0.jpg','IMG_20261228_134717_089_cam0.jpg','IMG_20261228_134729_583_cam0.jpg']:
 im=cv2.imdecode(np.fromfile(root+'/'+fn,dtype=np.uint8),cv2.IMREAD_COLOR)
 h,w=im.shape[:2]
 # crop board upper-middle, exact pixels
 crop=im[int(h*.15):int(h*.15)+900,int(w*.15):int(w*.15)+1200]
 cv2.imwrite(out+'/crop_'+fn[4:19]+'.jpg',crop,[cv2.IMWRITE_JPEG_QUALITY,95])
 print(fn,im.shape)
