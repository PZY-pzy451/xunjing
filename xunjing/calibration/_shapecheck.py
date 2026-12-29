import cv2,numpy as np,os
p='/mnt/d/视觉仓储/xunjing/calibration/inbox/mi8se_20261228_134634/session_20261228_134634/IMG_20261228_134711_345_cam0.jpg'
for fl,nm in [(cv2.IMREAD_GRAYSCALE,'gray'),(cv2.IMREAD_COLOR,'color'),(cv2.IMREAD_GRAYSCALE|cv2.IMREAD_IGNORE_ORIENTATION,'gray_ignore')]:
 im=cv2.imdecode(np.fromfile(p,dtype=np.uint8),fl); print(nm,im.shape)
