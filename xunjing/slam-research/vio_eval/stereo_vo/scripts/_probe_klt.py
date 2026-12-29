#!/usr/bin/env python3
# temp diagnostic: KLT survival between frames around f040-f042 with different settings
import cv2, numpy as np
DS = "/mnt/d/视觉仓储/xunjing/slam-research/isaac_sim/out/warehouse_smoke_01"
def g(k): return cv2.imread(f"{DS}/cam0/{k:06d}.png", cv2.IMREAD_GRAYSCALE)
for (a,b) in [(10,11),(39,40),(40,41),(41,42),(44,45),(50,51),(55,56),(60,61),(65,66),(70,71)]:
    ga, gb = g(a), g(b)
    mask = np.full(ga.shape, 255, np.uint8); mask[:, :102] = 0; mask[:8,:]=0; mask[-8:,:]=0; mask[:,-8:]=0
    pts = cv2.goodFeaturesToTrack(ga, maxCorners=400, qualityLevel=0.03, minDistance=10, mask=mask, blockSize=7)
    print(f"--- {a}->{b}: features={len(pts)} ---")
    for win,lev in [(31,4)]:
        lk = dict(winSize=(win,win), maxLevel=lev, criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,30,0.01), minEigThreshold=1e-4)
        nxt, st, err = cv2.calcOpticalFlowPyrLK(ga, gb, pts, None, **lk)
        back, st2, err2 = cv2.calcOpticalFlowPyrLK(gb, ga, nxt, None, **lk)
        s = st.ravel().astype(bool) & st2.ravel().astype(bool)
        fb = np.linalg.norm((back-nxt).reshape(-1,2), axis=1)
        disp = np.linalg.norm((nxt-pts).reshape(-1,2), axis=1)
        for thr in [1.5, 2.5, 3.5, 5.0]:
            ok = s & (fb < thr) & (disp < 200)
            print(f"win{win} lev{lev} fb<{thr}: n={ok.sum():3d}/{len(pts)}  med_disp={np.median(disp[s]) if s.any() else 0:.2f}px")
        okf = st.ravel().astype(bool)
        print(f"win{win} lev{lev} forward-only: n={okf.sum():3d}/{len(pts)} med_fb={np.median(fb[s]):.2f}px med_err={np.median(err.ravel()[okf]):.1f}")
