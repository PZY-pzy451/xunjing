import cv2, glob, numpy as np
D = "/mnt/d/视觉仓储/xunjing/slam-research/vio_calib/results/dynamic_capture_test/avd_api35_20261229_030749/_work/_pkg_extract/xunjing_dynamic_calib_20261229_030749/frames"
fs = sorted(glob.glob(D + "/*.jpg"))
print("n", len(fs))
ims = {}
for i in [0, 1, 10, 100, 300, 500, 700, 869]:
    im = cv2.imread(fs[i], cv2.IMREAD_GRAYSCALE)
    ims[i] = im
    orb = cv2.ORB_create(nfeatures=500)
    kp = orb.detect(im, None)
    print(f"frame {i+1}: shape={im.shape} mean={im.mean():.1f} std={im.std():.1f} ORB_kp={len(kp)}")
base = ims[0].astype(np.float32)
for i in [1, 10, 100, 300, 500, 700, 869]:
    d = np.abs(ims[i].astype(np.float32) - base)
    print(f"diff frame{i+1} vs frame1: mean_abs={d.mean():.2f} p95={np.percentile(d,95):.1f} max={d.max():.0f}")
# feature matching between frame 1 and others (ORB BF)
orb = cv2.ORB_create(nfeatures=500)
k0, d0 = orb.detectAndCompute(ims[0], None)
bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
for i in [1, 10, 100, 300, 500, 700, 869]:
    k1, d1 = orb.detectAndCompute(ims[i], None)
    m = bf.match(d0, d1) if d0 is not None and d1 is not None else []
    good = [x for x in m if x.distance < 50]
    print(f"matches frame1 vs frame{i+1}: total={len(m)} good<50={len(good)}")
