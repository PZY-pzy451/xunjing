#!/usr/bin/env python3
"""Evaluate raw detections dumped by `yolo_cli eval` against real COCO ground truth.

Computes COCO-style AP@0.5 and AP@0.5:0.95 (101-point interpolation, per class,
greedy score-ordered matching, class-aware), plus precision/recall/TP/FP/FN at
operating thresholds (default conf 0.25 and 0.50, IoU 0.5).

This is a compact self-contained evaluator (no pycocotools dependency); it is
cross-checked against Ultralytics' own validation numbers on the same model.

Supported GT formats:
  * yolo: Ultralytics COCO128 layout labels/train2017/*.txt
          (one line per box: class cx cy w h, normalized to image size)
  * coco: official instances_val2017.json (class id mapped by category name)

Usage:
  python scripts/evaluate_coco.py \
      --raw results/coco128_dets_640.json \
      --gt-format yolo --labels-dir datasets/coco128/labels/train2017 \
      --dataset coco128 --out results/coco128_metrics_640.json
  python scripts/evaluate_coco.py \
      --raw results/cocoval200_dets_640.json \
      --gt-format coco --annotations .cache/coco_val/annotations/instances_val2017.json \
      --dataset coco_val2017_mini --out results/cocoval200_metrics_640.json
"""
import argparse
import json
import os
import sys
from collections import Counter, defaultdict

import numpy as np

COCO80 = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]
NAME_TO_ID = {n: i for i, n in enumerate(COCO80)}
IOU_THRESHOLDS = [round(0.5 + 0.05 * i, 2) for i in range(10)]


def box_iou_matrix(a, b):
    """a: (N,4), b: (M,4) xyxy -> (N,M) IoU."""
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)), dtype=np.float32)
    ax1, ay1, ax2, ay2 = a[:, 0:1], a[:, 1:2], a[:, 2:3], a[:, 3:4]
    bx1, by1, bx2, by2 = b[None, :, 0], b[None, :, 1], b[None, :, 2], b[None, :, 3]
    iw = np.clip(np.minimum(ax2, bx2) - np.maximum(ax1, bx1), 0, None)
    ih = np.clip(np.minimum(ay2, by2) - np.maximum(ay1, by1), 0, None)
    inter = iw * ih
    area_a = np.clip(ax2 - ax1, 0, None) * np.clip(ay2 - ay1, 0, None)
    area_b = np.clip(bx2 - bx1, 0, None) * np.clip(by2 - by1, 0, None)
    union = area_a + area_b - inter
    return np.where(union > 0, inter / np.maximum(union, 1e-9), 0.0).astype(np.float32)


def load_ground_truth(args, raw):
    """Returns {image_filename: {class_id: np.array(N,4)}} plus merged crowd boxes skipped."""
    gt = defaultdict(lambda: defaultdict(list))
    image_sizes = {im["file"]: (im["width"], im["height"]) for im in raw["images"]}
    if args.gt_format == "yolo":
        for fn in sorted(os.listdir(args.labels_dir)):
            if not fn.endswith(".txt"):
                continue
            stem = os.path.splitext(fn)[0]
            candidates = [f for f in image_sizes if os.path.splitext(f)[0] == stem]
            if not candidates:
                continue
            image_file = candidates[0]
            w, h = image_sizes[image_file]
            with open(os.path.join(args.labels_dir, fn), "r", encoding="utf-8") as f:
                for line in f:
                    parts = line.strip().split()
                    if len(parts) < 5:
                        continue
                    c = int(float(parts[0]))
                    cx, cy, bw, bh = [float(x) for x in parts[1:5]]
                    x1 = max(0.0, (cx - bw / 2.0) * w)
                    y1 = max(0.0, (cy - bh / 2.0) * h)
                    x2 = min(float(w), (cx + bw / 2.0) * w)
                    y2 = min(float(h), (cy + bh / 2.0) * h)
                    if x2 > x1 and y2 > y1:
                        gt[image_file][c].append([x1, y1, x2, y2])
    elif args.gt_format == "coco":
        with open(args.annotations, "r", encoding="utf-8") as f:
            coco = json.load(f)
        cat_id_to_cls = {}
        for c in coco["categories"]:
            name = c["name"]
            if name in NAME_TO_ID:
                cat_id_to_cls[c["id"]] = NAME_TO_ID[name]
        id_to_file = {im["id"]: im["file_name"] for im in coco["images"]}
        # Map by sanitized base name without extension for robust path handling.
        base_to_raw = {}
        for f in image_sizes:
            base_to_raw[f] = f
            base_to_raw[os.path.splitext(f)[0]] = f
        for ann in coco["annotations"]:
            if ann.get("iscrowd", 0):
                continue
            cls = cat_id_to_cls.get(ann["category_id"])
            if cls is None:
                continue
            fname = id_to_file.get(ann["image_id"])
            key = base_to_raw.get(fname) or base_to_raw.get(os.path.splitext(os.path.basename(fname))[0])
            if key is None:
                continue
            x, y, w, h = ann["bbox"]
            x1, y1, x2, y2 = max(0.0, x), max(0.0, y), min(image_sizes[key][0], x + w), min(image_sizes[key][1], y + h)
            if x2 > x1 and y2 > y1:
                gt[key][cls].append([x1, y1, x2, y2])
    else:
        raise ValueError(args.gt_format)
    out = {}
    for f, clsmap in gt.items():
        out[f] = {c: np.asarray(v, dtype=np.float32) for c, v in clsmap.items() if len(v) > 0}
    return out


def detections_by_class(raw, conf_min=0.0):
    by_cls = defaultdict(list)  # cls -> list of (image_file, score, box)
    for im in raw["images"]:
        for d in im["detections"]:
            if d["score"] < conf_min:
                continue
            by_cls[int(d["class_id"])].append((im["file"], float(d["score"]), [d["x1"], d["y1"], d["x2"], d["y2"]]))
    for c in by_cls:
        by_cls[c].sort(key=lambda t: -t[1])
    return by_cls


def match_class(dets, gt_by_img, iou_thr):
    """Greedy matching for one class at one IoU threshold.
    Returns (tp_flags, gt_counts, n_gt). dets: list of (img, score, box) sorted by score desc.
    """
    n_gt = sum(len(v) for v in gt_by_img.values())
    used = {img: np.zeros(len(boxes), dtype=bool) for img, boxes in gt_by_img.items()}
    tp = np.zeros(len(dets), dtype=bool)
    for i, (img, score, box) in enumerate(dets):
        g = gt_by_img.get(img)
        if g is None or len(g) == 0:
            continue
        ious = box_iou_matrix(np.asarray([box], dtype=np.float32), g)[0]
        avail = np.where(~used[img])[0]
        if len(avail) == 0:
            continue
        j = avail[int(np.argmax(ious[avail]))]
        if ious[j] >= iou_thr:
            tp[i] = True
            used[img][j] = True
    return tp, n_gt


def pr_curve(tp, n_gt):
    if n_gt == 0:
        return None
    tp_c = np.cumsum(tp.astype(np.float64))
    fp_c = np.cumsum((~tp).astype(np.float64))
    recalls = tp_c / n_gt
    precisions = tp_c / np.maximum(tp_c + fp_c, 1e-12)
    return recalls, precisions


def ap_coco101(tp, n_gt):
    pc = pr_curve(tp, n_gt)
    if pc is None:
        return None
    recalls, precisions = pc
    mrec = np.concatenate(([0.0], recalls, [1.0]))
    mpre = np.concatenate(([0.0], precisions, [0.0]))
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    # COCO uses recall thresholds 0, 0.01, ..., 1.00; np.interp with left/right envelope.
    rgrid = np.linspace(0.0, 1.0, 101)
    pvals = np.interp(rgrid, mrec, mpre)
    return float(np.mean(pvals))


def eval_ap(gt, dets_by_cls):
    present = sorted(c for c in range(len(COCO80)) if any(c in m for m in gt.values()))
    total_gt = {c: sum(len(m.get(c, [])) for m in gt.values()) for c in range(len(COCO80))}
    per_class = {}
    map50_vals = []
    map5095_vals = []
    for c in present:
        gt_by_img = {f: m[c] for f, m in gt.items() if c in m}
        dets = dets_by_cls.get(c, [])
        aps = {}
        for thr in IOU_THRESHOLDS:
            tp, n_gt = match_class(dets, gt_by_img, thr)
            aps[thr] = ap_coco101(tp, n_gt)
        ap50 = aps[0.5]
        ap5095 = float(np.mean([aps[t] for t in IOU_THRESHOLDS]))
        per_class[COCO80[c]] = {
            "class_id": c,
            "gt": int(total_gt[c]),
            "raw_detections": len(dets),
            "ap50": round(ap50, 6),
            "ap50_95": round(ap5095, 6),
        }
        map50_vals.append(ap50)
        map5095_vals.append(ap5095)
    out = {
        "num_gt_classes_present": len(present),
        "map50": float(np.mean(map50_vals)) if map50_vals else 0.0,
        "map50_95": float(np.mean(map5095_vals)) if map5095_vals else 0.0,
        "map50_over_80": float(np.sum(map50_vals) / 80.0),
        "map50_95_over_80": float(np.sum(map5095_vals) / 80.0),
        "per_class": per_class,
    }
    return out, total_gt


def operating_point(gt, dets_by_cls, conf, iou_thr=0.5):
    tp_total = fp_total = fn_total = 0
    per_cls = []
    misses = []
    false_pos = []
    miss_counter = Counter()
    fp_counter = Counter()
    present = sorted(c for c in range(len(COCO80)) if any(c in m for m in gt.values()))
    for c in range(len(COCO80)):
        gt_by_img = {f: m[c] for f, m in gt.items() if c in m}
        n_gt = sum(len(v) for v in gt_by_img.values())
        dets = [d for d in dets_by_cls.get(c, []) if d[1] >= conf]
        dets_by_img = defaultdict(list)
        for img, score, box in dets:
            dets_by_img[img].append((score, box))
        tp = 0
        fp = 0
        matched_gt = 0
        for img, gboxes in gt_by_img.items():
            ds = sorted(dets_by_img.get(img, []), key=lambda t: -t[0])
            if not ds:
                continue
            used = np.zeros(len(gboxes), dtype=bool)
            for score, box in ds:
                ious = box_iou_matrix(np.asarray([box], dtype=np.float32), gboxes)[0]
                avail = np.where(~used)[0]
                if len(avail) == 0:
                    fp += 1
                    fp_counter[COCO80[c]] += 1
                    if len(false_pos) < 40:
                        false_pos.append({"image": img, "class": COCO80[c], "score": round(score, 4)})
                    continue
                j = avail[int(np.argmax(ious[avail]))]
                if ious[j] >= iou_thr:
                    used[j] = True
                    tp += 1
                else:
                    fp += 1
                    fp_counter[COCO80[c]] += 1
                    if len(false_pos) < 40:
                        false_pos.append({"image": img, "class": COCO80[c], "score": round(score, 4)})
            missed_idx = np.where(~used)[0]
            matched_gt += int(len(gboxes) - len(missed_idx))
            for j in missed_idx:
                miss_counter[COCO80[c]] += 1
                if len(misses) < 40:
                    misses.append({"image": img, "class": COCO80[c], "gt": [round(float(v), 1) for v in gboxes[j]]})
        # Detections of this class on images with no GT box of this class are false positives.
        for img, ds in dets_by_img.items():
            if img in gt_by_img:
                continue
            for score, box in ds:
                fp += 1
                fp_counter[COCO80[c]] += 1
                if len(false_pos) < 40:
                    false_pos.append({"image": img, "class": COCO80[c], "score": round(score, 4)})
        fn = n_gt - matched_gt
        tp_total += tp
        fp_total += fp
        fn_total += fn
        if c in present:
            prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
            rec = tp / n_gt if n_gt > 0 else 0.0
            per_cls.append({
                "class": COCO80[c], "class_id": c, "gt": n_gt, "tp": tp, "fp": fp, "fn": fn,
                "precision": round(prec, 4), "recall": round(rec, 4),
            })
    precision = tp_total / (tp_total + fp_total) if (tp_total + fp_total) > 0 else 0.0
    recall = tp_total / (tp_total + fn_total) if (tp_total + fn_total) > 0 else 0.0
    f1 = 2 * precision * recall / (precision + recall) if (precision + recall) > 0 else 0.0
    return {
        "conf_threshold": conf,
        "iou_threshold": iou_thr,
        "tp": tp_total, "fp": fp_total, "fn": fn_total,
        "precision": round(precision, 5),
        "recall": round(recall, 5),
        "f1": round(f1, 5),
        "per_class": sorted(per_cls, key=lambda x: (x["ap50"] if "ap50" in x else 0, -x["gt"])),
        "_misses": misses,
        "_false_pos": false_pos,
        "_miss_counter": dict(miss_counter),
        "_fp_counter": dict(fp_counter),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", required=True, help="raw detections JSON from yolo_cli eval")
    ap.add_argument("--gt-format", choices=["yolo", "coco"], required=True)
    ap.add_argument("--labels-dir", default=None)
    ap.add_argument("--annotations", default=None)
    ap.add_argument("--dataset", default="coco128")
    ap.add_argument("--notes", default="")
    ap.add_argument("--op-confs", default="0.25,0.5")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    with open(args.raw, "r", encoding="utf-8") as f:
        raw = json.load(f)
    gt = load_ground_truth(args, raw)
    n_images = len(raw["images"])
    n_gt = sum(len(b) for m in gt.values() for b in m.values())
    dets_by_cls = detections_by_class(raw, 0.0)
    n_raw = sum(len(v) for v in dets_by_cls.values())

    ap_res, total_gt = eval_ap(gt, dets_by_cls)
    op_confs = [float(x) for x in args.op_confs.split(",") if x.strip()]
    ops = {}
    for c in op_confs:
        op = operating_point(gt, dets_by_cls, c, 0.5)
        key = f"{c:.2f}"
        ops[key] = op
        print(f"op conf={key}: TP={op['tp']} FP={op['fp']} FN={op['fn']} P={op['precision']:.4f} R={op['recall']:.4f} F1={op['f1']:.4f}")
    # Add ap50 per class to operating point per-class rows
    ap_by_c = ap_res["per_class"]
    for key, op in ops.items():
        for row in op["per_class"]:
            row["ap50"] = ap_by_c.get(row["class"], {}).get("ap50")
    prim_key = f"{op_confs[0]:.2f}" if op_confs else ""
    misses = ops[prim_key]["_misses"] if op_confs else []
    fps = ops[prim_key]["_false_pos"] if op_confs else []
    miss_counter = Counter(ops[prim_key]["_miss_counter"]) if op_confs else Counter()
    fp_counter = Counter(ops[prim_key]["_fp_counter"]) if op_confs else Counter()
    for op in ops.values():
        op.pop("_misses", None)
        op.pop("_false_pos", None)
        op.pop("_miss_counter", None)
        op.pop("_fp_counter", None)

    # Aggregate miss / false-positive counts at the primary operating conf (counts are full;
    # the examples lists are capped at 40 entries each).
    prim = ops[prim_key] if op_confs else None
    hard_cases = {
        "note": "missed_gt_by_class and false_positives_by_class are FULL counts at the primary operating conf (IoU 0.5); example lists are truncated.",
        "primary_conf": op_confs[0] if op_confs else None,
        "missed_gt_by_class": dict(miss_counter.most_common()),
        "false_positives_by_class": dict(fp_counter.most_common()),
        "missed_examples": misses[:25],
        "false_positive_examples": fps[:25],
    }

    result = {
        "schema": "xunjing.semantic.coco_eval/1",
        "dataset": args.dataset,
        "notes": args.notes,
        "evaluator": "scripts/evaluate_coco.py (COCO-style 101-point interpolation, class-aware greedy matching, IoU 0.50:0.05:0.95; iscrowd skipped)",
        "num_images": n_images,
        "num_gt_boxes": n_gt,
        "num_gt_boxes_present_classes": sum(total_gt[c] for c in range(80) if total_gt[c] > 0),
        "num_gt_classes_present": ap_res["num_gt_classes_present"],
        "num_raw_detections": n_raw,
        "model": raw.get("model"),
        "model_bytes": raw.get("model_bytes"),
        "input_size": raw.get("input_size"),
        "detection_settings": {
            "conf_threshold": raw.get("conf_threshold"),
            "iou_threshold": raw.get("iou_threshold"),
            "max_detections": raw.get("max_detections"),
        },
        "map50": round(ap_res["map50"], 6),
        "map50_95": round(ap_res["map50_95"], 6),
        "map50_over_80": round(ap_res["map50_over_80"], 6),
        "map50_95_over_80": round(ap_res["map50_95_over_80"], 6),
        "operating_points": ops,
        "per_class": ap_by_c,
        "hard_cases_at_primary_op": hard_cases,
        "latency_ms": raw.get("latency_ms"),
        "forward_ms": raw.get("forward_ms"),
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(result, f, ensure_ascii=False, indent=2)

    print(f"\n=== {args.dataset}: images={n_images}, GT boxes={n_gt}, classes present={ap_res['num_gt_classes_present']}, raw dets={n_raw} ===")
    print(f"mAP@0.5        = {result['map50']:.4f}   (over {ap_res['num_gt_classes_present']} present classes)")
    print(f"mAP@0.5:0.95   = {result['map50_95']:.4f}")
    print(f"mAP@0.5 (over all 80, absent=0) = {result['map50_over_80']:.4f}")
    if prim:
        print(f"@conf {prim['conf_threshold']:.2f}: precision={prim['precision']:.4f} recall={prim['recall']:.4f} TP={prim['tp']} FP={prim['fp']} FN={prim['fn']}")
    worst = sorted(ap_by_c.items(), key=lambda kv: kv[1]["ap50"])[:5]
    print("lowest AP50 classes:", ", ".join(f"{k}={v['ap50']:.3f}" for k, v in worst))
    print("wrote", args.out)


if __name__ == "__main__":
    sys.exit(main())
