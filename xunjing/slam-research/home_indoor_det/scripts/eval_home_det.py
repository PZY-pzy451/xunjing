#!/usr/bin/env python3
"""Evaluate 24-class home-indoor detector on held-out COCO val2017 test split (task-47).
Modes:
  --weights best.pt     fine-tuned 24-class model: Ultralytics predict on dataset/images/test -> AP
  --zero-shot           COCO-pretrained YOLOv8n (80 cls) -> map target names to 24 classes -> AP on same test
  --det-json dets.json  evaluate detections (C++ OpenCV output: images[{frame, detections[{class_id,score,x1..}]}])
GT: gt.json (COCO val2017 instances, non-crowd, target classes; 24 classes).
Metrics: AP50, AP50:95 (all-point, greedy IoU matching per image/class), per-class AP, P/R@conf .25/.5, n_gt/n_pred.
"""
import argparse
import json
import os

import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COCO80 = ["person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush"]


def iou(a, b):
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    ua = max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / ua


def match_tp(preds, gts, thr):
    used = [False] * len(gts); out = []
    for sc, box in sorted(preds, key=lambda x: -x[0]):
        bi = -1; bv = thr
        for j, g in enumerate(gts):
            if used[j]: continue
            v = iou(box, g)
            if v >= bv: bv = v; bi = j
        if bi >= 0: used[bi] = True; out.append((sc, 1))
        else: out.append((sc, 0))
    return out


def ap_from_pairs(pairs, n_gt):
    if n_gt == 0: return None
    if not pairs: return 0.0
    pairs = sorted(pairs, key=lambda x: -x[0])
    tp = np.cumsum([p[1] for p in pairs]); fp = np.cumsum([1 - p[1] for p in pairs])
    rec = tp / n_gt; prec = tp / np.maximum(1, tp + fp)
    mrec = np.concatenate([[0.0], rec, [1.0]]); mpre = np.concatenate([[0.0], prec, [0.0]])
    for i in range(len(mpre) - 2, -1, -1): mpre[i] = max(mpre[i], mpre[i + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default="")
    ap.add_argument("--zero-shot", action="store_true")
    ap.add_argument("--det-json", default="")
    ap.add_argument("--imgsz", type=int, default=480)
    ap.add_argument("--conf", type=float, default=0.001)
    ap.add_argument("--iou", type=float, default=0.6)
    ap.add_argument("--max-det", type=int, default=300)
    ap.add_argument("--out", default="")
    ap.add_argument("--save-preds", default="")
    ap.add_argument("--name", default="")
    ap.add_argument("--coco80-map", action="store_true", help="det-json from 80-class COCO model: map model class_id (0..79) by COCO80 name to target new id; drop non-target")
    args = ap.parse_args()
    labels = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    names = [c["en"] for c in labels]; name2id = {c["en"]: c["id"] for c in labels}
    gtj = json.load(open(os.path.join(SRC, "gt.json"), encoding="utf-8"))["splits"]["test"]
    gt = {int(im["id"]): [(int(b["cls"]), [float(v) for v in b["bbox_xyxy"]]) for b in im["boxes"]] for im in gtj}
    img_map = {int(im["id"]): im for im in gtj}
    preds = {iid: [] for iid in gt}
    raw_counts = {}
    mode = "det_json" if args.det_json else ("zero_shot" if args.zero_shot else "weights")
    if args.zero_shot or args.weights:
        from ultralytics import YOLO
        model = YOLO(args.weights if args.weights else os.path.join(SRC, "models", "pretrained", "yolov8n.pt"))
        idmap = None; classes_arg = None
        if args.zero_shot:
            idmap = {}; classes_arg = []
            for idx, nm in (model.names.items() if isinstance(model.names, dict) else enumerate(model.names)):
                if nm in name2id:
                    idmap[int(idx)] = name2id[nm]; classes_arg.append(int(idx))
            print("[zero-shot] mapped COCO classes:", len(idmap), sorted(name2id[nm] for nm in model.names.values() if nm in name2id))
        files = [os.path.join(SRC, "dataset", "images", "test", im["file"]) for im in gtj]
        results = model.predict(files, imgsz=args.imgsz, conf=args.conf, iou=args.iou, max_det=args.max_det, device="cpu", verbose=False, save=False, classes=classes_arg)
        cnt = {}
        for im, r in zip(gtj, results):
            iid = int(im["id"])
            if r.boxes is None: continue
            xyxy = r.boxes.xyxy.cpu().numpy(); cf = r.boxes.conf.cpu().numpy(); cl = r.boxes.cls.cpu().numpy().astype(int)
            for bb, sc, c in zip(xyxy, cf, cl):
                cid = idmap[c] if idmap is not None else int(c)
                preds[iid].append((cid, float(sc), [float(v) for v in bb]))
                cnt[names[cid]] = cnt.get(names[cid], 0) + 1
        raw_counts = cnt
    elif args.det_json:
        d = json.load(open(args.det_json, encoding="utf-8"))
        for im in d.get("images", []):
            iid = int(im["frame"])
            if iid not in preds: continue
            for det in im.get("detections", []):
                sc = float(det.get("score", 0.0))
                if sc >= args.conf:
                    cid = int(det["class_id"])
                    if args.coco80_map:
                        cid = name2id.get(COCO80[cid], -1)
                        if cid < 0: continue
                    preds[iid].append((cid, sc, [float(det[k]) for k in ("x1", "y1", "x2", "y2")]))
        raw_counts = {k: 0 for k in names}
        for v in preds.values():
            for c, _, _ in v: raw_counts[names[c]] += 1
    else:
        raise SystemExit("need --weights, --zero-shot, or --det-json")
    res = {"schema": "xunjing.home_indoor_det.eval/1", "task": "task-47", "mode": mode, "weights": args.weights or None, "imgsz": args.imgsz, "conf": args.conf, "iou": args.iou, "max_det": args.max_det,
           "test_images": len(gt), "test_instances": sum(len(v) for v in gt.values()), "raw_det_counts": raw_counts, "per_class": {}, "mAP50": None, "mAP50_95": None}
    thr_iou = [round(0.5 + 0.05 * k, 2) for k in range(10)]
    for c in range(len(names)):
        n_gt = sum(1 for iid in gt for cc, _ in gt[iid] if cc == c)
        aps = []
        for t in thr_iou:
            pairs = []
            for iid in gt:
                gts = [b for cc, b in gt[iid] if cc == c]
                prs = [(sc, b) for cc, sc, b in preds[iid] if cc == c]
                pairs.extend(match_tp(prs, gts, t))
            aps.append(ap_from_pairs(pairs, n_gt))
        res["per_class"][names[c]] = {"n_gt": n_gt, "ap50": round(aps[0], 4) if aps[0] is not None else None, "ap50_95": round(float(np.mean(aps)), 4) if aps[0] is not None else None}
    a50 = [v["ap50"] for v in res["per_class"].values() if v["ap50"] is not None]
    a = [v["ap50_95"] for v in res["per_class"].values() if v["ap50_95"] is not None]
    res["mAP50"] = round(float(np.mean(a50)), 4) if a50 else None
    res["mAP50_95"] = round(float(np.mean(a)), 4) if a else None
    pr = {}
    for ct in [0.25, 0.5]:
        tp = fp = fn = 0; per = {}
        for c in range(len(names)):
            tpc = fpc = fnc = 0
            for iid in gt:
                gts = [b for cc, b in gt[iid] if cc == c]
                prs = [(sc, b) for cc, sc, b in preds[iid] if cc == c and sc >= ct]
                pp = match_tp(prs, gts, 0.5)
                ti = sum(p[1] for p in pp); fi = sum(1 - p[1] for p in pp)
                tpc += ti; fpc += fi; fnc += len(gts) - ti
            per[names[c]] = {"tp": tpc, "fp": fpc, "fn": fnc, "p": round(tpc / max(1, tpc + fpc), 4), "r": round(tpc / max(1, tpc + fnc), 4)}
            tp += tpc; fp += fpc; fn += fnc
        pr[str(ct)] = {"tp": tp, "fp": fp, "fn": fn, "precision": round(tp / max(1, tp + fp), 4), "recall": round(tp / max(1, tp + fn), 4), "per_class": per}
    res["pr_at_conf"] = pr
    if args.save_preds:
        json.dump({"schema": "xunjing.home_indoor_det.predictions/1", "mode": mode, "imgsz": args.imgsz, "conf": args.conf, "iou": args.iou,
                   "images": [{"frame": iid, "file": img_map[iid]["file"], "detections": [{"class_id": int(c), "label_en": names[c], "score": round(float(sc), 5), "x1": round(float(b[0]), 2), "y1": round(float(b[1]), 2), "x2": round(float(b[2]), 2), "y2": round(float(b[3]), 2)} for c, sc, b in preds[iid]]} for iid in sorted(preds)]}, open(args.save_preds, "w", encoding="utf-8"), indent=1)
    print(f"[eval] mode={mode} test={len(gt)} imgs/{res['test_instances']} inst mAP50={res['mAP50']} mAP50:95={res['mAP50_95']} P/R@.25={pr['0.25']['precision']}/{pr['0.25']['recall']} P/R@.5={pr['0.5']['precision']}/{pr['0.5']['recall']}")
    print("[eval] per-class AP50:", {k: v["ap50"] for k, v in res["per_class"].items()})
    if args.out:
        os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
        json.dump(res, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
