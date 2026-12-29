#!/usr/bin/env python3
"""task-30 controlled SYNTHETIC dynamic-occlusion stress on Isaac P0.

Isaac P0 warehouse has no people/animals (YOLO dynamic boxes = 0), so to test the
dynamic-mask mechanism with a real person appearance we composite a cropped
person (EuRoC MH01 frame 0, left person) onto every Isaac cam0 frame, moving it
across the image (scale 1.5, ~5 px/frame, ~9% image area).  The exact paste
rectangle is the "oracle" dynamic box passed to the engine.  This is a
controlled synthetic stress test, NOT real Isaac dynamics and NOT a real YOLO
detection (score field=1.0 dummy); label it as such.  For comparison, the
baseline runs on the same overlaid frames with NO mask, and the original Isaac
run is kept as reference.
"""
import csv
import json
import os
import shutil

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
ISAAC = os.path.join(ROOT, "..", "isaac_sim", "out", "warehouse_smoke_01")
EUROC = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
OUT = os.path.join(ROOT, "results_robust", "isaac_dynstress")
BOXES = os.path.join(ROOT, "results_robust", "isaac_dynstress_boxes.csv")


def main():
    os.makedirs(os.path.join(OUT, "cam0"), exist_ok=True)
    # EuRoC frame 0: person box from YOLOv8n-320 (conf 0.424): x1,y1,x2,y2 = 124.7,138.2,203.8,296.2
    eu0_name = None
    with open(os.path.join(EUROC, "cam0", "data.csv")) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#"):
                eu0_name = line.split(",")[1]
                break
    eu_img = cv2.imread(os.path.join(EUROC, "cam0", "data", eu0_name), cv2.IMREAD_COLOR)
    if eu_img is None:
        raise SystemExit("cannot read EuRoC frame 0")
    x1, y1, x2, y2 = 121, 135, 208, 300  # YOLO box + small margin
    patch = eu_img[y1:y2, x1:x2].copy()
    scale = 2.2
    patch = cv2.resize(patch, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
    ph, pw = patch.shape[:2]
    print("person patch:", pw, "x", ph, "from EuRoC", eu0_name)

    with open(os.path.join(ISAAC, "sim_meta.csv")) as f:
        meta = f.read()
    shutil.copyfile(os.path.join(ISAAC, "sim_meta.csv"), os.path.join(OUT, "sim_meta.csv"))
    # parse cam0 files from sim_meta
    lines = meta.strip().splitlines()
    hdr = lines[0].split(",")
    c_cam = hdr.index("cam0_file")
    cam_files = [l.split(",")[c_cam] for l in lines[1:] if l.strip()]

    rows = []
    frame_boxes = []
    W, H = 640, 480
    y0 = 60
    for i, rel in enumerate(cam_files):
        img = cv2.imread(os.path.join(ISAAC, rel), cv2.IMREAD_COLOR)
        if img is None:
            raise SystemExit("cannot read " + rel)
        # move left -> right, stay inside image
        x0 = int(round(20 + (W - pw - 20) * i / max(1, len(cam_files) - 1)))
        yy0 = min(y0, H - ph - 1)
        img[yy0:yy0 + ph, x0:x0 + pw] = patch
        cv2.imwrite(os.path.join(OUT, "cam0", "%06d.png" % i), img)
        bx1, by1, bx2, by2 = x0, yy0, x0 + pw - 1, yy0 + ph - 1
        rows.append((i, bx1, by1, bx2, by2, 0, 1.0))
        frame_boxes.append({"frame": i, "box": [bx1, by1, bx2, by2], "center": [x0 + pw / 2, yy0 + ph / 2]})
    with open(BOXES, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["frame", "x1", "y1", "x2", "y2", "class_id", "score"])
        for r in rows:
            w.writerow(["%d" % r[0], r[1], r[2], r[3], r[4], r[5], "%.2f" % r[6]])
    with open(os.path.join(ROOT, "results_robust", "isaac_dynstress_meta.json"), "w") as f:
        json.dump({
            "kind": "SYNTHETIC controlled dynamic-occlusion stress (NOT real Isaac dynamics)",
            "source_patch": "EuRoC MH01 frame 0 left person (box + margin), scaled 2.2x",
            "patch_px": [pw, ph], "area_fraction_of_640x480": round(pw * ph / (640 * 480), 4),
            "motion": "moves left->right x=20..%d, 5 px/frame; y=%d" % (W - pw - 20, yy0),
            "boxes": "results_robust/isaac_dynstress_boxes.csv (oracle paste rectangles; class_id=0 dummy, score=1.0 dummy)",
            "frames": len(cam_files), "out_dir": "results_robust/isaac_dynstress",
        }, f, indent=2)
    print("wrote", len(cam_files), "overlaid frames to", OUT, "and", BOXES)


if __name__ == "__main__":
    main()
