import sys, cv2, numpy as np
sys.path.insert(0,'/mnt/d/视觉仓储/xunjing/calibration')
import calibrate_phone as cp
def load_gray_raw(path):
    arr=cv2.imdecode(np.fromfile(str(path),dtype=np.uint8),cv2.IMREAD_GRAYSCALE|cv2.IMREAD_IGNORE_ORIENTATION)
    return arr
cp.load_gray=load_gray_raw
sys.argv=['calibrate_phone.py','--input','/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634/inputs/subset14','--output','/mnt/d/视觉仓储/xunjing/calibration/reports/mi8se_20261228_134634/subset14_raw_orientation','--board','charuco_screen_14x8','--model','standard','--no-overlays']
rc=cp.main(); print('RC',rc); sys.exit(rc)
