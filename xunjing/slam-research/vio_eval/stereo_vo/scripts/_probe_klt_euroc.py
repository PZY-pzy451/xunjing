#!/usr/bin/env python3
# temp diagnostic: KLT survival between EuRoC raw cam0 frames
import cv2, numpy as np
DS = "/mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0"
files = []
with open(DS + "/data.csv") as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        files.append(line.split(",")[1])
print("frames:", len(files))
def g(k):
    return cv2.imread(f"{DS}/data/{files[k]}", cv2.IMREAD_GRAYSCALE)
for (a,b) in [(0,1),(1,2),(2,3),(3,4),(4,5),(10,11),(20,21),(50,51),(100,101)]:
    ga, gb = g(a), g(b)
    if ga is None or gb is None:
        print(a,b,"missing"); continue
    mask = np.full(ga.shape, 255, np.uint8); mask[:8,:]=0; mask[-8:,:]=0; mask[:,:8]=0; mask[:,-8:]=0
    pts = cv2.goodFeaturesToTrack(ga, maxCorners=400, qualityLevel=0.01, minDistance=10, mask=mask, blockSize=7)
    lk = dict(winSize=(31,31), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,0.01), minEigThreshold=1e-4)
    nxt, st, err = cv2.calcOpticalFlowPyrLK(ga, gb, pts, None, **lk)
    back, st2, err2 = cv2.calcOpticalFlowPyrLK(gb, ga, nxt, None, **lk)
    s = st.ravel().astype(bool) & st2.ravel().astype(bool)
    fb = np.linalg.norm((back-nxt).reshape(-1,2), axis=1)
    disp = np.linalg.norm((nxt-pts).reshape(-1,2), axis=1)
    print(f"--- {a}->{b}: features={len(pts)} diff={np.abs(ga.astype(float)-gb).mean():.2f} status={s.sum()} "
          f"fb_med={np.median(fb[s]) if s.any() else 0:.2f} disp_med={np.median(disp[s]) if s.any() else 0:.2f} disp_p90={np.percentile(disp[s],90) if s.any() else 0:.2f}")
    for thr in [1.5, 3.0, 5.0, 10.0]:
        print(f"   fb<{thr}: {int((s&(fb<thr)).sum())}/{len(pts)}")
