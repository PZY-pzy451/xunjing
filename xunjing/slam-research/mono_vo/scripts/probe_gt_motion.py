#!/usr/bin/env python3
"""Diagnostic: GT camera motion profile (path per second) for EuRoC MH01 cam0 first 600 frames."""
import csv
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
euroc = os.path.join(ROOT, "datasets", "Euroc", "MH_01_easy", "mav0")
rows = []
with open(os.path.join(euroc, "cam0", "data.csv")) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        ts, fn = line.split(",")
        rows.append(int(ts) * 1e-9)
gt_t, gt_p = [], []
with open(os.path.join(euroc, "state_groundtruth_estimate0", "data.csv")) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        v = [float(x) for x in line.split(",")]
        gt_t.append(int(round(v[0])) * 1e-9)
        gt_p.append(v[1:4])
print("EuRoC GT motion profile (first 600 cam0 frames = 30 s), path per second:")
print("sec  frames   path_m  displacement_from_t0_m")
for sec in range(0, 31):
    lo = rows[0] + sec
    hi = rows[0] + sec + 1
    idx = [i for i, t in enumerate(gt_t) if lo <= t < hi]
    if len(idx) < 2:
        continue
    path = sum(math.dist(gt_p[idx[k]], gt_p[idx[k - 1]]) for k in range(1, len(idx)))
    disp = math.dist(gt_p[idx[0]], gt_p[idx[-1]])
    print(f"{sec:3d}  {sec*20:3d}-{min(600,(sec+1)*20)-1:3d}  {path:6.3f}  {disp:6.3f}")
# Also the start position offset & frame 397..599 path
p397 = gt_p[[i for i, t in enumerate(gt_t) if abs(t - rows[397]) < 0.003][0]]
p599 = gt_p[[i for i, t in enumerate(gt_t) if abs(t - rows[599]) < 0.003][0]]
print("GT cam0-ish pos at frame 397 / 599:", p397, p599, "distance", math.dist(p397, p599))
