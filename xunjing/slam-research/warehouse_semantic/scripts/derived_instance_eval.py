#!/usr/bin/env python3
"""Supplementary instance-level evaluation (object classes only).

1) Derived instance boxes from the semantic segmentation: connected components of predicted
   masks for shelf/pallet/carton/other (>= min_px), bbox + mean class-prob score; vs GT boxes2d.
2) Zero-shot OIV7-416 boxes (mapped Shelf/Bookcase->shelf, Box->carton, Door/Lamp/...->other) vs GT boxes2d.
Greedy IoU>=0.5 matching, AP50 (all-point area under PR envelope). Clearly supplementary: this is NOT a
trained instance detector; shelf regions often merge; no floor/wall/ceiling instance AP.
"""
import argparse
import json
import os
import sys

import numpy as np
import cv2

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
OBJ_CLASSES = [("shelf", 3), ("pallet", 4), ("carton", 5), ("other", 6)]
OIV_MAP = {"shelf": {"shelf", "bookcase"}, "carton": {"box"}, "other": {"door", "lamp", "light bulb", "light switch", "stop sign", "traffic sign", "door handle"}}
CLS_TO_NAME = {3: "shelf", 4: "pallet", 5: "carton", 6: "other"}


def iou(a, b):
    x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3])
    iw = max(0, x2 - x1); ih = max(0, y2 - y1); inter = iw * ih
    ua = max(1, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / ua


def ap50(preds_by_frame, gt_by_frame, thr=0.5):
    """preds_by_frame: list of [(score,[x1,y1,x2,y2])]; gt_by_frame: list of [[...]]; matches only within frame."""
    allp = []
    for fr, preds in preds_by_frame.items():
        gts = gt_by_frame.get(fr, [])
        used = [False] * len(gts)
        for score, box in sorted(preds, key=lambda x: -x[0]):
            bi = -1; bv = thr
            for j, g in enumerate(gts):
                if used[j]:
                    continue
                v = iou(box, g)
                if v >= bv:
                    bv = v; bi = j
            if bi >= 0:
                used[bi] = True; allp.append((score, 1, 1))
            else:
                allp.append((score, 0, 1))
    n_gt = sum(len(v) for v in gt_by_frame.values())
    if n_gt == 0 and not allp:
        return None
    allp.sort(key=lambda x: -x[0])
    tp = np.cumsum([x[1] for x in allp]); fp = np.cumsum([1 - x[1] for x in allp])
    rec = tp / max(1, n_gt); prec = tp / np.maximum(1, tp + fp)
    # all-point AP with precision envelope
    mrec = np.concatenate([[0.0], rec, [1.0]]); mpre = np.concatenate([[0.0], prec, [0.0]])
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    ap = float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))
    tp_tot = int(tp[-1]) if len(tp) else 0; fp_tot = int(fp[-1]) if len(fp) else 0
    return {"ap50": round(ap, 4), "tp": tp_tot, "fp": fp_tot, "fn": int(n_gt - tp_tot), "n_gt": int(n_gt), "n_pred": len(allp),
            "precision": round(tp_tot / max(1, len(allp)), 4), "recall": round(tp_tot / max(1, n_gt), 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", default=os.path.join(SRC, "results", "unet_small_rl"))
    ap.add_argument("--data-root", default=os.path.join(RESEARCH, "isaac_semantic", "data_rl"))
    ap.add_argument("--out", default=os.path.join(SRC, "results", "instance_metrics.json"))
    ap.add_argument("--min-px", type=int, default=64)
    args = ap.parse_args()
    split = json.load(open(os.path.join(args.data_root, "split.json"), encoding="utf-8"))
    test_ids = [i for i in split["test"]]
    b2 = json.load(open(os.path.join(args.data_root, "boxes2d.json"), encoding="utf-8"))
    frames = {f["frame"]: f for f in b2["frames"] if f["frame"] in test_ids}
    z = np.load(os.path.join(args.run_dir, "test_predictions.npz"))
    gt_by = {c: {fr: [] for fr in test_ids} for _, c in OBJ_CLASSES}
    for fr in test_ids:
        for bx in frames.get(fr, {}).get("boxes", []):
            cid = int(bx["class_id"])
            if cid in CLS_TO_NAME and int(bx.get("pixel_count", 9999)) >= args.min_px:
                gt_by[cid][fr].append([float(v) for v in bx["bbox_xyxy"]])
    res = {"schema": "xunjing.warehouse_semantic.instance_eval/1", "run_dir": args.run_dir, "data_root": args.data_root, "test_ids": test_ids,
           "min_px": args.min_px, "iou_thr": 0.5, "classes": [n for n, _ in OBJ_CLASSES],
           "note": "Supplementary: derived boxes from semantic segmentation connected components (not an instance detector); zero-shot OIV7 mapped boxes. floor/wall/ceiling (stuff) excluded; AP50 all-point, greedy IoU>=0.5 per frame/class.",
           "derived_from_segmentation": {}, "zeroshot_oiv7416": {}}
    # --- derived from segmentation ---
    for name, cid in OBJ_CLASSES:
        preds = {}
        for fr in test_ids:
            pred = z[f"pred_{fr}"]; prob = z[f"prob_{fr}"][cid].astype(np.float32) / 255.0 if f"prob_{fr}" in z.files else None
            m = (pred == cid).astype(np.uint8)
            n, lab, stats, cent = cv2.connectedComponentsWithStats(m, connectivity=8)
            lst = []
            for k in range(1, n):
                area = int(stats[k, cv2.CC_STAT_AREA])
                if area < args.min_px:
                    continue
                x = int(stats[k, cv2.CC_STAT_LEFT]); y = int(stats[k, cv2.CC_STAT_TOP]); w = int(stats[k, cv2.CC_STAT_WIDTH]); h = int(stats[k, cv2.CC_STAT_HEIGHT])
                sc = float(prob[lab == k].mean()) if prob is not None else 1.0
                lst.append((sc, [x, y, x + w, y + h]))
            preds[fr] = lst
        res["derived_from_segmentation"][name] = ap50(preds, gt_by[cid])
    # --- zero-shot OIV7 ---
    detp = os.path.join(SRC, "results", "zeroshot", "det_oiv7416.json")
    if os.path.exists(detp):
        d = json.load(open(detp, encoding="utf-8"))
        zs = {name: {} for name, _ in OBJ_CLASSES}
        for im in d["images"]:
            fr = int(os.path.basename(im["file"]).split(".")[0])
            if fr not in test_ids:
                continue
            for name in zs:
                zs[name][fr] = []
            for det in im["detections"]:
                nm = det["label_en"].lower()
                for name, names in OIV_MAP.items():
                    if nm in names:
                        zs[name][fr].append((float(det["score"]), [float(det[k]) for k in ("x1", "y1", "x2", "y2")]))
        for name, _ in OBJ_CLASSES:
            res["zeroshot_oiv7416"][name] = ap50(zs[name], gt_by[[c for n, c in OBJ_CLASSES if n == name][0]])
    # mAP over classes with non-null AP
    for key in ["derived_from_segmentation", "zeroshot_oiv7416"]:
        vals = [v["ap50"] for v in res[key].values() if v is not None]
        res[key + "_mAP50"] = round(float(np.mean(vals)), 4) if vals else None
    json.dump(res, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("derived mAP50", res.get("derived_from_segmentation_mAP50"), {k: (v["ap50"] if v else None) for k, v in res["derived_from_segmentation"].items()})
    print("zeroshot mAP50", res.get("zeroshot_oiv7416_mAP50"), {k: (v["ap50"] if v else None) for k, v in res["zeroshot_oiv7416"].items()})
    print("wrote", args.out)


if __name__ == "__main__":
    main()
