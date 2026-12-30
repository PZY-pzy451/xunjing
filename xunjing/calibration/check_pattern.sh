#!/bin/bash
cd "$(dirname "$0")"
python3 - <<'PY'
import cv2, numpy as np
print('cv2',cv2.__version__)
im=cv2.imread('screen_patterns/charuco_screen_14x8_2560x1440.png',0)
print('shape',im.shape)
# find nonwhite bbox and sample square centers from margin40 + 170 cells
nz=np.where(im<250); y0,y1=nz[0].min(),nz[0].max(); x0,x1=nz[1].min(),nz[1].max(); print('bbox',x0,y0,x1,y1)
# pattern outer margin 40, board starts x0+40; square centers
bx=x0+40; by=y0+40; sq=170
for (r,c) in [(0,0),(0,1),(1,0),(7,13),(7,0)]:
 print((r,c),int(im[by+r*sq+sq//2, bx+c*sq+sq//2]))
d=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
for legacy in [False,True]:
 b=cv2.aruco.CharucoBoard((14,8),25.0,18.75,d)
 try: b.setLegacyPattern(legacy)
 except Exception as e: print('legacy set err',e)
 img=b.draw((2460,1440),marginSize=40)
 cv2.imwrite('/tmp/charuco_test_legacy_%d.png'%legacy,img)
 # compare after crop? sizes differ; compare central board 2380x1360 from x0=40 etc
 print('drawn',legacy,img.shape,int(img[40+sq//2,40+sq//2]))
PY
EOF
