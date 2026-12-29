#!/usr/bin/env python3
# temp diagnostic: consecutive-frame image difference around the tracking collapse
import cv2, numpy as np
DS = "/mnt/d/视觉仓储/xunjing/slam-research/isaac_sim/out/warehouse_smoke_01"
prev = None
for k in list(range(0, 12)) + list(range(34, 46)):
    g = cv2.imread(f"{DS}/cam0/{k:06d}.png", cv2.IMREAD_GRAYSCALE).astype(np.float32)
    if prev is not None:
        print(f"diff {k-1}->{k}: meanabs={np.abs(g-prev).mean():.3f}")
    prev = g
