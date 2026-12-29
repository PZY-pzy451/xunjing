#!/usr/bin/env python3
"""Run the semantic_mvp host YOLO (YOLOv8n-320, COCO-80) over Isaac/EuRoC frames and
write per-frame dynamic-object boxes for mono_vo_cli --dynamic-boxes-file.

- Raw detections are run once at a low conf threshold (default 0.20), then
  filtered in post-processing at multiple score thresholds.
- Dynamic sets:
    person_animal : COCO 0 (person) + 14..23 (animals)       -> default (matches monoVoIsDynamicCocoClass)
    all_dynamic   : + vehicles 1..8 (for ablation; note false positives like
                    static gate labelled "train" on EuRoC)
- No GT is used.  YOLO is a real pretrained detector from semantic_mvp (AGPL-3.0
  weights; host-only evaluation; Android v5 uses its own MonoYolo boxes).

Outputs in --out-dir:
  yolo_raw_detections.json     (all YOLO detections, conf >= --raw-conf)
  yolo_boxes_<set>_conf<C>.csv (frame,x1,y1,x2,y2,class_id,score) 0-based frame idx
  yolo_summary.json            counts per class / frames
"""
import argparse
import csv
import json
import os
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SM = os.path.join(ROOT, "semantic_mvp")
DEFAULT_MODEL = os.path.join(SM, "models", "yolov8n-320.onnx")
DEFAULT_CLI = os.path.join(SM, "build", "yolo_cli")

PERSON_ANIMAL = {0} | set(range(14, 24))
VEHICLES = set(range(1, 9))


def list_images(dataset, data_root, max_frames):
    imgs = []
    if dataset == "euroc":
        with open(os.path.join(data_root, "cam0", "data.csv")) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                v = line.split(",")
                imgs.append(os.path.join(data_root, "cam0", "data", v[1]))
                if max_frames > 0 and len(imgs) >= max_frames:
                    break
    elif dataset == "isaac":
        with open(os.path.join(data_root, "sim_meta.csv")) as f:
            hdr = next(f).strip().split(",")
            c_cam = hdr.index("cam0_file")
            for line in f:
                line = line.strip()
                if not line:
                    continue
                v = line.split(",")
                imgs.append(os.path.join(data_root, v[c_cam]))
                if max_frames > 0 and len(imgs) >= max_frames:
                    break
    else:
        raise SystemExit("dataset must be isaac|euroc")
    return imgs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True, choices=["isaac", "euroc"])
    ap.add_argument("--data-root", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--max-frames", type=int, default=0)
    ap.add_argument("--size", type=int, default=320)
    ap.add_argument("--raw-conf", type=float, default=0.20)
    ap.add_argument("--iou", type=float, default=0.45)
    ap.add_argument("--batch", type=int, default=80)
    ap.add_argument("--conf-list", default="0.25,0.35")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--yolo-cli", default=DEFAULT_CLI)
    args = ap.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    imgs = list_images(args.dataset, args.data_root, args.max_frames)
    print("frames:", len(imgs))
    all_images = []
    batch_dir = os.path.join(args.out_dir, "_yolo_batches")
    os.makedirs(batch_dir, exist_ok=True)
    for b0 in range(0, len(imgs), args.batch):
        batch = imgs[b0:b0 + args.batch]
        outj = os.path.join(batch_dir, "batch_%04d.json" % b0)
        cmd = [args.yolo_cli, "predict", "--model", args.model, "--size", str(args.size),
               "--images", ",".join(batch), "--conf", str(args.raw_conf), "--iou", str(args.iou),
               "--out", outj]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print("YOLO batch failed at", b0, r.stderr[-800:], file=sys.stderr)
            raise SystemExit(1)
        d = json.load(open(outj))
        for rec in d["images"]:
            all_images.append(rec)
        print("batch", b0, "-", b0 + len(batch) - 1, "done; total images", len(all_images))
    # order as requested (yolo_cli returns same order)
    assert len(all_images) == len(imgs), (len(all_images), len(imgs))

    raw = {
        "schema": "xunjing.mono_vo.yolo_dynamic_boxes.raw.v1",
        "dataset": args.dataset,
        "data_root": args.data_root,
        "model": args.model,
        "input_size": args.size,
        "raw_conf": args.raw_conf,
        "iou": args.iou,
        "note": "YOLOv8n COCO-80 host detections (semantic_mvp yolo_cli). Used only to generate dynamic mask boxes; no GT.",
        "images": [{"frame": i, "file": rec["file"], "width": rec["width"], "height": rec["height"],
                    "detections": rec["detections"]} for i, rec in enumerate(all_images)],
    }
    with open(os.path.join(args.out_dir, "yolo_raw_detections.json"), "w") as f:
        json.dump(raw, f, indent=1)

    confs = [float(x) for x in args.conf_list.split(",") if x.strip()]
    sets = {
        "person_animal": PERSON_ANIMAL,
        "all_dynamic": PERSON_ANIMAL | VEHICLES,
    }
    hist = {}
    for i, rec in enumerate(all_images):
        for det in rec["detections"]:
            key = "%d:%s" % (det["class_id"], det.get("label_en", "?"))
            hist[key] = hist.get(key, 0) + 1

    summary = {
        "dataset": args.dataset, "max_frames": args.max_frames, "frames": len(imgs),
        "model": os.path.basename(args.model), "input_size": args.size,
        "raw_conf": args.raw_conf, "iou": args.iou,
        "detections_total_raw": sum(len(r["detections"]) for r in all_images),
        "class_hist_raw": dict(sorted(hist.items(), key=lambda kv: -kv[1])),
        "variants": {},
        "dynamic_class_sets": {
            "person_animal": sorted(PERSON_ANIMAL),
            "all_dynamic": sorted(PERSON_ANIMAL | VEHICLES),
        },
        "note": "per-frame boxes for mono_vo_cli --dynamic-boxes-file; frame = 0-based image ordinal; xyxy pixels in raw image.",
    }
    for set_name, cls_set in sets.items():
        for conf in confs:
            rows = []
            frames_with = 0
            for i, rec in enumerate(all_images):
                n = 0
                for det in rec["detections"]:
                    if float(det["score"]) < conf:
                        continue
                    if int(det["class_id"]) not in cls_set:
                        continue
                    rows.append((i, det["x1"], det["y1"], det["x2"], det["y2"],
                                 int(det["class_id"]), float(det["score"])))
                    n += 1
                if n:
                    frames_with += 1
            name = "yolo_boxes_%s_conf%.2f.csv" % (set_name, conf)
            with open(os.path.join(args.out_dir, name), "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["frame", "x1", "y1", "x2", "y2", "class_id", "score"])
                for r in rows:
                    w.writerow(["%d" % r[0], "%.2f" % r[1], "%.2f" % r[2], "%.2f" % r[3], "%.2f" % r[4],
                                "%d" % r[5], "%.4f" % r[6]])
            byclass = {}
            for r in rows:
                byclass[str(r[5])] = byclass.get(str(r[5]), 0) + 1
            summary["variants"]["%s_conf%.2f" % (set_name, conf)] = {
                "csv": name, "boxes": len(rows), "frames_with_boxes": frames_with,
                "class_hist": byclass,
            }
            print(f"{set_name} conf>={conf:.2f}: {len(rows)} boxes on {frames_with}/{len(imgs)} frames")
    with open(os.path.join(args.out_dir, "yolo_summary.json"), "w") as f:
        json.dump(summary, f, indent=2)
    print("wrote", args.out_dir)


if __name__ == "__main__":
    main()
