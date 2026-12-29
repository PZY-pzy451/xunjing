#!/usr/bin/env python3
"""Diagnostic for full EuRoC MH01: GT motion profile and tracking-state coverage in
static vs moving regions (GT path per second).  Used to avoid claiming accuracy
from stationary intervals."""
import csv
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
EUROC = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
FRAMES = os.path.join(ROOT, "results", "euroc_mh01_mono_full", "frames.csv")

cam_t = []
with open(os.path.join(EUROC, "cam0", "data.csv")) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        cam_t.append(int(line.split(",")[0]) * 1e-9)
gt_t, gt_p = [], []
with open(os.path.join(EUROC, "state_groundtruth_estimate0", "data.csv")) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        v = [float(x) for x in line.split(",")]
        gt_t.append(int(round(v[0])) * 1e-9)
        gt_p.append(v[1:4])

# GT path per camera frame interval (between consecutive matched GT samples)
# For each cam frame k, path speed = path over [t_k, t_{k+1}].
speed = []
for k in range(len(cam_t)):
    lo = cam_t[k]
    hi = cam_t[k + 1] if k + 1 < len(cam_t) else cam_t[k] + 0.05
    idx = [i for i, t in enumerate(gt_t) if lo <= t < hi]
    if len(idx) < 2:
        speed.append(0.0)
        continue
    p = sum(math.dist(gt_p[idx[j]], gt_p[idx[j - 1]]) for j in range(1, len(idx)))
    speed.append(p)
STATIC_THR = 0.005  # m per frame (0.1 m/s at 20 Hz)
static = [s < STATIC_THR for s in speed]

runs = []
cur = None
for k, s in enumerate(static):
    if cur is None or s != cur["static"]:
        if cur:
            runs.append(cur)
        cur = {"static": s, "start": k, "end": k, "n": 1}
    else:
        cur["end"] = k
        cur["n"] += 1
if cur:
    runs.append(cur)

rows = list(csv.DictReader(open(FRAMES)))
state = [r["state"] for r in rows]
counts = {}
for label, mask in [("moving", [not s for s in static]), ("static", static)]:
    idx = [i for i, m in enumerate(mask) if m and i < len(state)]
    c = {s: sum(1 for i in idx if state[i] == s) for s in ["INITIALIZING", "TRACKING", "LOST", "RESET", "ERROR"]}
    counts[label] = {"frames": len(idx), **c}
# motion coverage of tracked frames
tracked_moving = sum(1 for i in range(len(state)) if state[i] == "TRACKING" and i < len(static) and not static[i])
tracked_static = sum(1 for i in range(len(state)) if state[i] == "TRACKING" and i < len(static) and static[i])
total_gt_path = sum(speed)
total_moving_path = sum(s for s, st in zip(speed, static) if not st)

out = {
    "cam_frames": len(cam_t),
    "gt_total_path_m": total_gt_path,
    "gt_moving_path_m": total_moving_path,
    "static_threshold_m_per_frame": STATIC_THR,
    "static_intervals": [{"start_frame": r["start"], "end_frame": r["end"], "n": r["n"],
                          "start_s": round(cam_t[r["start"]] - cam_t[0], 2),
                          "end_s": round(cam_t[r["end"]] - cam_t[0], 2)}
                         for r in runs if r["static"] and r["n"] >= 5],
    "tracking_counts_by_motion": counts,
    "tracked_frames_moving": tracked_moving,
    "tracked_frames_static": tracked_static,
    "notes": "static = GT camera path per 0.05 s < 0.005 m; NOT used by the engine, only for honest interpretation of ATE.",
}
print(json.dumps(out, indent=2))
json.dump(out, open(os.path.join(ROOT, "results", "euroc_mh01_motion_profile.json"), "w"), indent=2)
