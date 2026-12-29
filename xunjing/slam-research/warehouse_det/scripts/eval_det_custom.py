#!/usr/bin/env python3
"""COCO-style custom mAP evaluation for warehouse detection (task-44), aligned with task-39 comparison.

Modes:
  --weights best.pt          run Ultralytics predict on held-out test frames (conf .001, iou .6, max_det 300) -> preds JSON + AP
  --det-json preds.json      evaluate existing predictions (our C++ OpenCV output, or zero-shot yolo_cli JSON with --oiv7-map)
GT: isaac_semantic/data_rl/boxes2d.json (tight visible-instance boxes; pixel_count filter).
Eval subsets:
  --classes 0,1,2,3,4,5,6 --min-px 16   -> 7-class (comparable to Ultralytics val; all boxes incl stuff)
  --classes 3,4,5,6 --min-px 64          -> object-only aligned to task-39 UNet-derived mAP50 0.422 & zero-shot OIV7 0.0417
Metrics: AP50 / AP50:95 (all-point, greedy IoU>=thr, per frame/class), per-class AP50/AP50:95, P/R at conf thresholds 0.25/0.5 (IoU .5), counts.
"""
import argparse
import json
import os
import sys
from collections import defaultdict

import numpy as np
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
NAMES = ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]


def iou(a, b):
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    iw = max(0.0, x2 - x1); ih = max(0.0, y2 - y1); inter = iw * ih
    ua = max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / ua


def match_tp(preds, gts, thr):
    """preds: [(score,box)], gts: [box]; greedy by score desc; returns list of (score, is_tp)."""
    used = [False] * len(gts); out = []
    for sc, box in sorted(preds, key=lambda x: -x[0]):
        bi = -1; bv = thr
        for j, g in enumerate(gts):
            if used[j]: continue
            v = iou(box, g)
            if v >= bv:
                bv = v; bi = j
        if bi >= 0:
            used[bi] = True; out.append((sc, 1))
        else:
            out.append((sc, 0))
    return out, sum(1 for u in used if not u)


def ap_from_pairs(pairs, n_gt):
    if n_gt == 0 and not pairs:
        return None
    if n_gt == 0:
        return 0.0
    pairs = sorted(pairs, key=lambda x: -x[0])
    tp = np.cumsum([p[1] for p in pairs]); fp = np.cumsum([1 - p[1] for p in pairs])
    rec = tp / n_gt; prec = tp / np.maximum(1, tp + fp)
    mrec = np.concatenate([[0.0], rec, [1.0]]); mpre = np.concatenate([[0.0], prec, [0.0]])
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))


def eval_preds(preds_by_frame, gt_by_frame, class_ids, conf_pr=(0.25, 0.5)):
    """preds_by_frame: {fr: [(class,score,box)]}; gt_by_frame: {fr: [(class,box)]}."""
    res = {"classes": [NAMES[c] for c in class_ids], "per_class": {}, "mAP50": None, "mAP50_95": None}
    thr_iou = [round(0.5 + 0.05 * k, 2) for k in range(10)]
    for c in class_ids:
        ap_by_thr = []; n_gt = sum(1 for fr in gt_by_frame for cc, _ in gt_by_frame[fr] if cc == c)
        for t in thr_iou:
            pairs = []
            for fr in gt_by_frame:
                gts = [b for cc, b in gt_by_frame[fr] if cc == c]
                prs = [(sc, b) for cc, sc, b in preds_by_frame.get(fr, []) if cc == c]
                pp, _ = match_tp(prs, gts, t)
                pairs.extend(pp)
            ap_by_thr.append(ap_from_pairs(pairs, n_gt))
        res["per_class"][NAMES[c]] = {"n_gt": n_gt, "ap50": round(ap_by_thr[0], 4) if ap_by_thr[0] is not None else None,
                                      "ap50_95": round(float(np.mean(ap_by_thr)), 4) if ap_by_thr[0] is not None else None}
    vals50 = [v["ap50"] for v in res["per_class"].values() if v["ap50"] is not None]
    vals = [v["ap50_95"] for v in res["per_class"].values() if v["ap50_95"] is not None]
    res["mAP50"] = round(float(np.mean(vals50)), 4) if vals50 else None
    res["mAP50_95"] = round(float(np.mean(vals)), 4) if vals else None
    # P/R at conf thresholds (IoU 0.5, per class micro)
    pr = {}
    for ct in conf_pr:
        tp = fp = fn = 0; per = {}
        for c in class_ids:
            tpc = fpc = fnc = 0
            for fr in gt_by_frame:
                gts = [b for cc, b in gt_by_frame[fr] if cc == c]
                prs = [(sc, b) for cc, sc, b in preds_by_frame.get(fr, []) if cc == c and sc >= ct]
                pp, fn_i = match_tp(prs, gts, 0.5)
                tpc += sum(p[1] for p in pp); fpc += sum(1 - p[1] for p in pp); fnc += fn_i
            per[NAMES[c]] = {"tp": tpc, "fp": fpc, "fn": fnc, "precision": round(tpc / max(1, tpc + fpc), 4), "recall": round(tpc / max(1, tpc + fnc), 4)}
            tp += tpc; fp += fpc; fn += fnc
        pr[str(ct)] = {"tp": tp, "fp": fp, "fn": fn, "precision": round(tp / max(1, tp + fp), 4), "recall": round(tp / max(1, tp + fn), 4), "per_class": per}
    res["pr_at_conf"] = pr
    return res


def load_gt(boxes2d_path, test_ids, class_ids, min_px):
    b2 = json.load(open(boxes2d_path, encoding="utf-8"))
    if isinstance(b2["frames"], dict):
        frames = {int(k): v for k, v in b2["frames"].items() if int(k) in test_ids}
    else:
        frames = {int(f["frame"]): f for f in b2["frames"] if int(f["frame"]) in test_ids}
    gt = {}
    for fr in test_ids:
        lst = []
        for bx in frames.get(fr, {}).get("boxes", []):
            c = int(bx["class_id"])
            if c in class_ids and int(bx.get("pixel_count", 9999)) >= min_px:
                lst.append((c, [float(v) for v in bx["bbox_xyxy"]]))
        gt[fr] = lst
    return gt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="", help="ultralytics .pt; runs predict on test frames")
    ap.add_argument("--det-json", default="", help="existing detections JSON (C++ OpenCV output or yolo_cli OIV7 output with --oiv7-map)")
    ap.add_argument("--data-root", default=os.path.join(RESEARCH, "isaac_semantic", "data_rl"))
    ap.add_argument("--imgsz", type=int, default=480)
    ap.add_argument("--conf", type=float, default=0.001)
    ap.add_argument("--iou", type=float, default=0.6)
    ap.add_argument("--max-det", type=int, default=300)
    ap.add_argument("--classes", default="3,4,5,6")
    ap.add_argument("--min-px", type=int, default=64)
    ap.add_argument("--model-class-map", default="", help="map model class index -> original class id, e.g. '3,4,5,6' for 4c model")
    ap.add_argument("--oiv7-map", action="store_true", help="apply task-39 OIV7 mapping: Shelf/Bookcase->shelf(3), Box->carton(5), Door/Lamp/...->other(6)")
    ap.add_argument("--out", default="")
    ap.add_argument("--save-preds", default="")
    ap.add_argument("--name", default="")
    ap.add_argument("--frames", default="", help="explicit comma-separated frame ids (overrides split); e.g. 220,221,... for data_multi test/reverse-core, 0..39 for data_multi_ood")
    ap.add_argument("--split-key", default="test")
    args = ap.parse_args()
    class_ids = [int(x) for x in args.classes.split(",")]
    split = json.load(open(os.path.join(args.data_root, "split.json"), encoding="utf-8"))
    if args.frames:
        test_ids = [int(x) for x in args.frames.split(",")]
    elif isinstance(split.get(args.split_key), list):
        test_ids = [int(x) for x in split[args.split_key]]
    elif isinstance(split.get("frames"), dict) and args.split_key in split["frames"]:
        test_ids = [int(x) for x in split["frames"][args.split_key]]
    elif args.split_key in ("test", "val", "train") and "sequences" in split:
        test_ids = [int(x) for sq in split["sequences"] if sq.get("split") == args.split_key for x in sq["frames"]]
    elif "ood_test" in split.get("frames", {}):
        test_ids = [int(x) for x in split["frames"]["ood_test"]]
    else:
        raise SystemExit("cannot resolve frame ids; pass --frames")
    boxes2d = os.path.join(args.data_root, "boxes2d.json")
    gt = load_gt(boxes2d, test_ids, class_ids, args.min_px)
    class_map = [int(x) for x in args.model_class_map.split(",")] if args.model_class_map else None
    preds = {fr: [] for fr in test_ids}
    extra = {}
    if args.weights:
        from ultralytics import YOLO
        model = YOLO(args.weights)
        img_dir = os.path.join(args.data_root, "images", "cam0")
        imgs = [os.path.join(img_dir, f"{i:06d}.png") for i in test_ids]
        results = model.predict(imgs, imgsz=args.imgsz, conf=args.conf, iou=args.iou, max_det=args.max_det, device="cpu", verbose=False, save=False)
        counts = defaultdict(int)
        for fr, r in zip(test_ids, results):
            if r.boxes is None: continue
            b = r.boxes
            xyxy = b.xyxy.cpu().numpy(); confs = b.conf.cpu().numpy(); clss = b.cls.cpu().numpy().astype(int)
            lst = []
            for bb, sc, c in zip(xyxy, confs, clss):
                c_orig = class_map[c] if class_map else c
                counts[NAMES[c_orig]] += 1
                lst.append({"class_id": int(c_orig), "class_en": NAMES[c_orig], "score": float(sc), "x1": round(float(bb[0]), 2), "y1": round(float(bb[1]), 2), "x2": round(float(bb[2]), 2), "y2": round(float(bb[3]), 2)})
            preds[fr] = [(class_map[c] if class_map else c, float(sc), [float(v) for v in bb]) for bb, sc, c in zip(xyxy, confs, clss)]
        extra["raw_det_counts"] = dict(counts)
        if args.save_preds:
            json.dump({"schema": "xunjing.warehouse_det.predictions/1", "weights": args.weights, "imgsz": args.imgsz, "conf": args.conf, "iou": args.iou,
                       "images": [{"frame": int(fr), "file": f"{fr:06d}.png", "detections": [{"class_id": int(c), "score": round(float(sc), 5), "x1": round(float(b[0]), 2), "y1": round(float(b[1]), 2), "x2": round(float(b[2]), 2), "y2": round(float(b[3]), 2)} for c, sc, b in preds[fr]]} for fr in test_ids]}, open(args.save_preds, "w"), indent=1)
    elif args.det_json:
        d = json.load(open(args.det_json, encoding="utf-8"))
        if args.oiv7_map:
            mp = {"shelf": 3, "bookcase": 3, "box": 5, "carton": 5, "door": 6, "lamp": 6, "light bulb": 6, "light switch": 6, "stop sign": 6, "traffic sign": 6, "door handle": 6}
        else:
            mp = None
        for im in d.get("images", []):
            fn = os.path.basename(im.get("file", im.get("image", "")))
            try:
                fr = int(os.path.splitext(fn)[0].split("_")[-1])
            except Exception:
                continue
            if fr not in preds: continue
            for det in im.get("detections", []):
                if mp is not None:
                    nm = (det.get("label_en") or det.get("class_en") or "").lower()
                    if nm not in mp: continue
                    c = mp[nm]
                else:
                    c = int(det.get("class_id", det.get("class", -1)))
                    if class_map is not None and 0 <= c < len(class_map): c = class_map[c]
                sc = float(det.get("score", det.get("conf", 0.0)))
                b = [float(det[k]) for k in ("x1", "y1", "x2", "y2")] if "x1" in det else [float(v) for v in det.get("xyxy", det.get("box", [0, 0, 0, 0]))]
                if sc >= args.conf:
                    preds[fr].append((c, sc, b))
    else:
        raise SystemExit("need --weights or --det-json")
    res = eval_preds(preds, gt, class_ids)
    res.update({"schema": "xunjing.warehouse_det.eval_custom/1", "mode": "ultralytics_predict" if args.weights else "det_json", "weights": args.weights or None, "det_json": args.det_json or None,
                "imgsz": args.imgsz, "conf": args.conf, "iou": args.iou, "max_det": args.max_det, "min_px": args.min_px, "test_ids": test_ids,
                "eval_note": "GT = boxes2d (visible tight boxes, pixel_count filter); greedy IoU matching per frame/class; all-point AP; AP50:95 over IoU .50:.05:.95. 7-class/all boxes is comparable to Ultralytics val; object-only aligned (classes 3-6, min_px 64) is comparable to task-39 UNet-derived mAP50 0.422 & zero-shot OIV7 0.0417.", **extra})
    print(f"[eval] mode={res['mode']} classes={[NAMES[c] for c in class_ids]} min_px={args.min_px} mAP50={res['mAP50']} mAP50:95={res['mAP50_95']} | P/R@0.25={res['pr_at_conf']['0.25']['precision']}/{res['pr_at_conf']['0.25']['recall']} | per-class AP50={ {k: v['ap50'] for k, v in res['per_class'].items()} }")
    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        def clean(o):
            if isinstance(o, dict):
                return {str(k): clean(v) for k, v in o.items()}
            if isinstance(o, (list, tuple)):
                return [clean(x) for x in o]
            if isinstance(o, np.integer):
                return int(o)
            if isinstance(o, np.floating):
                return float(o)
            if isinstance(o, np.ndarray):
                return o.tolist()
            return o
        json.dump(clean(res), open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
