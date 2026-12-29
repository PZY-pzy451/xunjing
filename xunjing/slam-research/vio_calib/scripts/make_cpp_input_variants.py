#!/usr/bin/env python3
"""Create TUM layout/time-origin variants of the EuRoC 50Hz ORB trajectory for C++ CLI convention tests.
ORB-SLAM3 f_dyn.txt writes timestamps in integer nanoseconds; the C++ core accepts ns or seconds.
Outputs to results/ondevice_calib_cpp/input_variants/ and prints traj-start-ns."""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "results" / "dynamic_capture_test" / "run_50hz_orb" / "camera_trajectory_tum.txt"
OUT = ROOT / "results" / "ondevice_calib_cpp" / "input_variants"
OUT.mkdir(parents=True, exist_ok=True)

rows = []
for line in SRC.read_text(encoding="utf-8", errors="replace").splitlines():
    s = line.strip()
    if not s or s.startswith("#"):
        continue
    v = [float(x) for x in s.split()[:8]]
    rows.append(v)  # t tx ty tz qx qy qz qw
raw_t0 = rows[0][0]
is_ns = raw_t0 > 1e11
t0_ns = int(round(raw_t0)) if is_ns else int(round(raw_t0 * 1e9))
# tqw layout: t qx qy qz qw tx ty tz (same timestamp units as source)
with open(OUT / "camera_trajectory_tqw.txt", "w", encoding="utf-8", newline="\n") as f:
    for t, tx, ty, tz, qx, qy, qz, qw in rows:
        ts = f"{t:.0f}" if is_ns else f"{t:.9f}"
        f.write(f"{ts} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f} {tx:.9f} {ty:.9f} {tz:.9f}\n")
# relative-time standard TUM: t - t0 as integer ns
with open(OUT / "camera_trajectory_rel.txt", "w", encoding="utf-8", newline="\n") as f:
    for t, tx, ty, tz, qx, qy, qz, qw in rows:
        rel_ns = int(round(t - raw_t0)) if is_ns else int(round((t - raw_t0) * 1e9))
        f.write(f"{rel_ns} {tx:.9f} {ty:.9f} {tz:.9f} {qx:.9f} {qy:.9f} {qz:.9f} {qw:.9f}\n")
info = {"source": str(SRC), "n_rows": len(rows), "first_t_raw": raw_t0, "is_ns": is_ns,
        "first_t_sec": t0_ns * 1e-9, "traj_start_ns": t0_ns,
        "tqw": str(OUT / "camera_trajectory_tqw.txt"), "rel": str(OUT / "camera_trajectory_rel.txt")}
(OUT / "variants_info.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
print(json.dumps(info, indent=2))
