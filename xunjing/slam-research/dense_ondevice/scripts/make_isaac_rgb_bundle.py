#!/usr/bin/env python3
"""Build a tiny RGB dense test bundle from Isaac P0 cam0 + camera_poses.csv.
Used for v24 host RGB tests (20 KFs, frames 20..77 step3).  GT poses are used
as input poses only (not for depth alignment); map_points=[] so the v23 ORB
fallback is exercised too.  Run on Windows Python; writes build/test_tmp/isaac_rgb20.
"""
import os, csv, json, math, shutil

RESEARCH = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
P0 = os.path.join(RESEARCH, "isaac_sim", "out", "warehouse_smoke_01")
DST = os.path.join(RESEARCH, "dense_ondevice", "build", "test_tmp", "isaac_rgb20")


def q2R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def main():
    rows = {int(r["frame_index"]): r for r in csv.DictReader(open(os.path.join(P0, "camera_poses.csv"), newline="", encoding="utf-8"))}
    shutil.rmtree(DST, ignore_errors=True)
    os.makedirs(os.path.join(DST, "keyframes"))
    frames = list(range(20, 80, 3))
    kfs, traj, kfsp = [], [], []
    for i, k in enumerate(frames):
        r = rows[k]
        q = [float(r["cam0_qw"]), float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"])]
        R = q2R(q)
        t = [float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])]
        rel = "keyframes/frame_%04d.png" % k
        shutil.copyfile(os.path.join(P0, "cam0", "%06d.png" % k), os.path.join(DST, rel))
        rr = [v for row in R for v in row]
        kfs.append({"seq": i, "frame": k, "timestamp_ns": int(r["timestamp_ns"]), "ts_ns": int(r["timestamp_ns"]),
                    "image_rel": rel, "image": rel, "width": 640, "height": 480, "Rwc": rr, "twc": t,
                    "K": [[480.0, 0, 320.0], [0, 480.0, 240.0], [0, 0, 1]],
                    "K_row_major": [480.0, 0, 320.0, 0, 480.0, 240.0, 0, 0, 1], "D": [0, 0, 0, 0]})
        traj.append({"frame": k, "ts_ns": int(r["timestamp_ns"]), "Rwc": rr, "twc": t})
        if i % 4 == 0 or i == len(frames) - 1:
            kfsp.append({"frame": k, "trajectory_index": i, "Rwc": rr, "twc": t})
    json.dump({"schema": "xunjing.dense_keyframes.v1", "map_id": "isaac_p0_rgb20", "source": "isaac_p0_rgb20",
               "keyframe_count": len(kfs), "frames": kfs}, open(os.path.join(DST, "dense_keyframes.json"), "w", encoding="utf-8"))
    json.dump({"id": "isaac_p0_rgb20", "name": "Isaac P0 RGB 20KF", "schema": "xunjing.map.v1",
               "created_utc_ms": 1798550000000, "map_points": [], "trajectory": traj, "keyframes": kfsp,
               "stats": {"map_points": 0, "trajectory_poses": len(traj), "keyframes": len(kfsp)},
               "notes": "RGB P0 test bundle for v24; GT poses used as input poses only; map_points=[] -> v23 ORB fallback"},
              open(os.path.join(DST, "map.json"), "w", encoding="utf-8"))
    print("wrote", DST, "frames", len(kfs))


if __name__ == "__main__":
    main()
