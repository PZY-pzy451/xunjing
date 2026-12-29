#!/usr/bin/env python3
"""Same-data evaluation for the v3 indoor model study.

Two clean real indoor validation sets (annotation-only selection, no model outputs):
  * results/oiv7_subset/gt.json        Open Images V7 validation indoor subset (240 images)
  * results/coco_indoor_subset/gt.json COCO val2017 indoor subset (200 images)

Comparisons:
  A. OIV7 subset, unified indoor taxonomy (scripts/taxonomy.py):
       COCO YOLOv8n-320/416/640  mapped COCO->taxonomy
       OIV7 YOLOv8n-oiv7-320/416/640 mapped OIV7->taxonomy (all 601, core allowlist, extended allowlist)
     -> mAP50 / mAP50:95 / P/R / FP/FN / per-class AP, including OIV7-only indoor classes
        (cabinet/shelf, box, door, window, lamp, pillow, curtain, towel, ...).
  B. COCO subset, COCO-80 GT:
       COCO YOLOv8n-320/416/640 directly
       OIV7 YOLOv8n-oiv7-320/416/640 mapped OIV7->COCO-80 (only defensible mappings; merged by NMS)
  C. OIV7 subset, native OIV7 labels (supplementary): OIV7 model evaluated per OIV7 class.

Evaluation protocol: COCO-style 101-point interpolation, class-aware score-ordered
greedy matching at IoU 0.50:0.05:0.95; AP averaged over classes present in GT;
operating points (P/R/TP/FP/FN) at IoU 0.5 for conf 0.15/0.20/0.25/0.30/0.35/0.45.
Duplicates created by mapping multiple native labels to one taxonomy class are merged
with greedy NMS (IoU 0.6 taxonomy; 0.7 COCO-80) before scoring. COCO crowd boxes were
excluded from GT; OIV7 GT here already excludes IsGroupOf/IsDepiction boxes.
"""
import argparse
import json
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import taxonomy as TAX

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
IOU_THRS = [round(0.5 + 0.05 * i, 2) for i in range(10)]
OP_CONFS = [0.15, 0.20, 0.25, 0.30, 0.35, 0.45]


def box_iou_matrix(a, b):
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


def nms_boxes(boxes_scores, iou):
    """boxes_scores: list of (score, [x1,y1,x2,y2]) -> kept list sorted score desc."""
    if not boxes_scores:
        return []
    arr = sorted(boxes_scores, key=lambda t: -t[0])
    boxes = np.asarray([b for _, b in arr], dtype=np.float32)
    keep, removed = [], np.zeros(len(arr), dtype=bool)
    for i in range(len(arr)):
        if removed[i]:
            continue
        keep.append(arr[i])
        if i + 1 < len(arr):
            ious = box_iou_matrix(boxes[i:i + 1], boxes)[0]
            removed[i + 1:] |= ious[i + 1:] >= iou
    return keep


def ap_coco101(tp, n_gt):
    if n_gt == 0:
        return None
    tp_c = np.cumsum(tp.astype(np.float64))
    fp_c = np.cumsum((~tp).astype(np.float64))
    rec = tp_c / n_gt
    prec = tp_c / np.maximum(tp_c + fp_c, 1e-12)
    mrec = np.concatenate(([0.0], rec, [1.0]))
    mpre = np.concatenate(([0.0], prec, [0.0]))
    for i in range(len(mpre) - 2, -1, -1):
        mpre[i] = max(mpre[i], mpre[i + 1])
    return float(np.mean(np.interp(np.linspace(0.0, 1.0, 101), mrec, mpre)))


def match_class(dets, gt_by_img, iou_thr):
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


def evaluate(gt, dets, class_names, op_confs=OP_CONFS):
    """gt: {img: {cls: np.array(N,4)}}; dets: {img: [(cls, score, [x1,y1,x2,y2])]}"""
    present = sorted(c for c in range(len(class_names)) if any(c in m for m in gt.values()))
    dets_by_cls = defaultdict(list)
    for img, lst in dets.items():
        for cls, score, box in lst:
            if 0 <= cls < len(class_names):
                dets_by_cls[cls].append((img, float(score), [float(v) for v in box]))
    for c in dets_by_cls:
        dets_by_cls[c].sort(key=lambda t: -t[1])
    per_class = {}
    map50, map5095 = [], []
    for c in present:
        gt_by_img = {img: m[c] for img, m in gt.items() if c in m}
        ds = dets_by_cls.get(c, [])
        aps = {}
        for thr in IOU_THRS:
            tp, n_gt = match_class(ds, gt_by_img, thr)
            aps[thr] = ap_coco101(tp, n_gt)
        per_class[class_names[c]] = {
            "class_idx": c, "gt": int(sum(len(v) for v in gt_by_img.values())),
            "raw_detections": len(ds),
            "ap50": round(aps[0.5], 6), "ap50_95": round(float(np.mean([aps[t] for t in IOU_THRS])), 6),
        }
        map50.append(aps[0.5]); map5095.append(float(np.mean([aps[t] for t in IOU_THRS])))
    out = {
        "num_gt_classes_present": len(present),
        "num_gt_boxes": int(sum(len(v) for m in gt.values() for v in m.values())),
        "map50": round(float(np.mean(map50)) if map50 else 0.0, 6),
        "map50_95": round(float(np.mean(map5095)) if map5095 else 0.0, 6),
        "per_class": per_class,
        "operating_points": {},
    }
    for conf in op_confs:
        tp_t = fp_t = fn_t = 0
        per_cls = []
        for c in range(len(class_names)):
            gt_by_img = {img: m[c] for img, m in gt.items() if c in m}
            n_gt = sum(len(v) for v in gt_by_img.values())
            ds = [d for d in dets_by_cls.get(c, []) if d[1] >= conf]
            by_img = defaultdict(list)
            for img, score, box in ds:
                by_img[img].append((score, box))
            tp = fp = matched = 0
            for img, gboxes in gt_by_img.items():
                dd = sorted(by_img.get(img, []), key=lambda t: -t[0])
                if not dd:
                    continue
                used = np.zeros(len(gboxes), dtype=bool)
                for score, box in dd:
                    ious = box_iou_matrix(np.asarray([box], dtype=np.float32), gboxes)[0]
                    avail = np.where(~used)[0]
                    if len(avail) == 0:
                        fp += 1
                        continue
                    j = avail[int(np.argmax(ious[avail]))]
                    if ious[j] >= 0.5:
                        used[j] = True
                        tp += 1
                    else:
                        fp += 1
                matched += int(used.sum())
            for img, dd in by_img.items():
                if img not in gt_by_img:
                    fp += len(dd)
            fn = n_gt - matched
            tp_t += tp; fp_t += fp; fn_t += fn
            if n_gt > 0:
                per_cls.append({"class": class_names[c], "gt": n_gt, "tp": tp, "fp": fp, "fn": fn,
                                "precision": round(tp / (tp + fp), 4) if tp + fp else 0.0,
                                "recall": round(tp / n_gt, 4) if n_gt else 0.0,
                                "ap50": per_class.get(class_names[c], {}).get("ap50")})
        prec = tp_t / (tp_t + fp_t) if tp_t + fp_t else 0.0
        rec = tp_t / (tp_t + fn_t) if tp_t + fn_t else 0.0
        f1 = 2 * prec * rec / (prec + rec) if prec + rec else 0.0
        out["operating_points"][f"{conf:.2f}"] = {
            "conf_threshold": conf, "iou_threshold": 0.5,
            "tp": tp_t, "fp": fp_t, "fn": fn_t,
            "precision": round(prec, 5), "recall": round(rec, 5), "f1": round(f1, 5),
            "per_class": sorted(per_cls, key=lambda x: (x["ap50"] if x["ap50"] is not None else 0)),
        }
    return out


# ----------------------------------------------------------------------------- loaders
def load_oiv7_gt_taxonomy():
    g = json.load(open(os.path.join(ROOT, "results", "oiv7_subset", "gt.json"), encoding="utf-8"))
    oiv_tax, _ = TAX.build_maps()
    out = {}
    for iid, im in g["images"].items():
        fn = os.path.basename(im["file"])
        buckets = defaultdict(list)
        for b in im["boxes"]:
            k = oiv_tax.get(b["en"])
            if k:
                buckets[k].append([b["x1"], b["y1"], b["x2"], b["y2"]])
        m = {}
        for k, boxes in buckets.items():
            # merge duplicate GT labels mapped to the same taxonomy class (NMS 0.6, bigger first)
            bs = sorted(boxes, key=lambda b: -((b[2] - b[0]) * (b[3] - b[1])))
            kept = []
            arr = np.asarray(bs, dtype=np.float32)
            for i, b in enumerate(bs):
                if kept:
                    ious = box_iou_matrix(np.asarray([b], dtype=np.float32), np.asarray(kept, dtype=np.float32))[0]
                    if float(ious.max()) >= 0.6:
                        continue
                kept.append(b)
            m[TAX.TAX_KEYS.index(k)] = np.asarray(kept, dtype=np.float32)
        out[fn] = m
    return out


def load_coco_gt_taxonomy():
    g = json.load(open(os.path.join(ROOT, "results", "coco_indoor_subset", "gt.json"), encoding="utf-8"))
    _, coco_tax = TAX.build_maps()
    out = {}
    for fn, im in g["images"].items():
        buckets = defaultdict(list)
        for b in im["boxes"]:
            k = coco_tax.get(b["en"])
            if k:
                buckets[k].append([b["x1"], b["y1"], b["x2"], b["y2"]])
        m = {}
        for k, boxes in buckets.items():
            bs = sorted(boxes, key=lambda b: -((b[2] - b[0]) * (b[3] - b[1])))
            kept = []
            for b in bs:
                if kept:
                    ious = box_iou_matrix(np.asarray([b], dtype=np.float32), np.asarray(kept, dtype=np.float32))[0]
                    if float(ious.max()) >= 0.8:
                        continue
                kept.append(b)
            m[TAX.TAX_KEYS.index(k)] = np.asarray(kept, dtype=np.float32)
        out[fn] = m
    return out


def load_coco_gt_coco80():
    g = json.load(open(os.path.join(ROOT, "results", "coco_indoor_subset", "gt.json"), encoding="utf-8"))
    out = {}
    for fn, im in g["images"].items():
        buckets = defaultdict(list)
        for b in im["boxes"]:
            buckets[b["class_id"]].append([b["x1"], b["y1"], b["x2"], b["y2"]])
        out[fn] = {c: np.asarray(v, dtype=np.float32) for c, v in buckets.items()}
    return out


def load_oiv7_gt_native():
    g = json.load(open(os.path.join(ROOT, "results", "oiv7_subset", "gt.json"), encoding="utf-8"))
    out = {}
    for iid, im in g["images"].items():
        fn = os.path.basename(im["file"])
        buckets = defaultdict(list)
        for b in im["boxes"]:
            buckets[b["class_id"]].append([b["x1"], b["y1"], b["x2"], b["y2"]])
        out[fn] = {c: np.asarray(v, dtype=np.float32) for c, v in buckets.items()}
    return out


def load_raw(name):
    p = os.path.join(ROOT, "results", "raw", name)
    raw = json.load(open(p, encoding="utf-8"))
    out = {}
    for im in raw["images"]:
        out[im["file"]] = im["detections"]
    return out, raw


def oiv7_names():
    cols = json.load(open(os.path.join(ROOT, "class_colors.json"), encoding="utf-8"))
    return {c["id"]: c for c in cols["classes"]}


def coco_names():
    lab = json.load(open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), encoding="utf-8"))["labels"]
    return {l["id"]: l["en"] for l in lab}


def raw_to_taxonomy(raw, model, filt=None, oiv_core=None, iou=0.6, to_coco80=False):
    """Convert raw detections to taxonomy class ids (or COCO80 ids if to_coco80)."""
    oiv = oiv7_names()
    coco = coco_names()
    name2coco = {v: k for k, v in coco.items()}
    oiv_tax, coco_tax = TAX.build_maps()
    out = {}
    for fn, dets in raw.items():
        buckets = defaultdict(list)
        for d in dets:
            cid = int(d["class_id"]); score = float(d["score"])
            box = [d["x1"], d["y1"], d["x2"], d["y2"]]
            if model == "oiv7":
                if filt is not None and cid not in filt:
                    continue
                en = oiv[cid]["en"]
                if to_coco80:
                    cn = TAX.OIV7_TO_COCO80.get(en)
                    if cn is None:
                        continue
                    buckets[name2coco[cn]].append((score, box))
                else:
                    k = oiv_tax.get(en)
                    if k is None:
                        continue
                    buckets[TAX.TAX_KEYS.index(k)].append((score, box))
            else:  # coco model
                en = coco[cid]
                if to_coco80:
                    buckets[cid].append((score, box))
                else:
                    k = coco_tax.get(en)
                    if k is None:
                        continue
                    buckets[TAX.TAX_KEYS.index(k)].append((score, box))
        lst = []
        for c, bs in buckets.items():
            for score, box in nms_boxes(bs, iou):
                lst.append((c, score, box))
        out[fn] = lst
    return out


def raw_to_native(raw):
    out = {}
    for fn, dets in raw.items():
        out[fn] = [(int(d["class_id"]), float(d["score"]), [d["x1"], d["y1"], d["x2"], d["y2"]]) for d in dets]
    return out


def summarize(m):
    return {k: m[k] for k in ["map50", "map50_95", "num_gt_classes_present", "num_gt_boxes"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default="results/eval")
    args = ap.parse_args()
    out_dir = os.path.join(ROOT, args.out_dir)
    os.makedirs(out_dir, exist_ok=True)
    cols = json.load(open(os.path.join(ROOT, "class_colors.json"), encoding="utf-8"))
    core = set(cols["allowlists"]["core"]["ids"])
    extended = set(cols["allowlists"]["extended"]["ids"])
    tax_names = [TAX.TAX_ZH[k] + " " + k for k in TAX.TAX_KEYS]

    # ---------------- A. OIV7 subset, unified taxonomy ----------------
    print("=== A. OIV7 indoor subset / unified taxonomy ===")
    gt_a = load_oiv7_gt_taxonomy()
    raw_a = {}
    for model in ["coco", "oiv7"]:
        for sz in [320, 416, 640]:
            raw_a[(model, sz)], _ = load_raw(f"{model}_{sz}__oiv7indoor.json")
    res_a = {"dataset": "oiv7_indoor_subset (240 images, OIV7 validation)",
             "gt": "unified indoor taxonomy (scripts/taxonomy.py); GT boxes mapped OIV7->taxonomy, duplicate labels merged NMS 0.6",
             "models": {}}
    for model in ["coco", "oiv7"]:
        for sz in [320, 416, 640]:
            det = raw_to_taxonomy(raw_a[(model, sz)], model, iou=0.6)
            m = evaluate(gt_a, det, tax_names)
            key = f"{model}_{sz}"
            res_a["models"][key] = m
            print(f"  {key:10s}: mAP50={m['map50']:.4f} mAP50:95={m['map50_95']:.4f}  (classes={m['num_gt_classes_present']})")
            if model == "oiv7":
                for tag, filt in [("core", core), ("extended", extended)]:
                    detf = raw_to_taxonomy(raw_a[(model, sz)], model, filt=filt, iou=0.6)
                    mf = evaluate(gt_a, detf, tax_names)
                    res_a["models"][f"{key}_{tag}"] = mf
                    print(f"  {key}_{tag:8s}: mAP50={mf['map50']:.4f} mAP50:95={mf['map50_95']:.4f}")
    # common-subset summary (classes where COCO can in principle detect)
    common_idx = [i for i, k in enumerate(TAX.TAX_KEYS) if TAX.TAX_COMMON[k]]
    for key, m in res_a["models"].items():
        vals = [v["ap50"] for v in m["per_class"].values() if v["class_idx"] in common_idx]
        m["map50_common_subset"] = round(float(np.mean(vals)) if vals else 0.0, 6)
        vals95 = [v["ap50_95"] for v in m["per_class"].values() if v["class_idx"] in common_idx]
        m["map50_95_common_subset"] = round(float(np.mean(vals95)) if vals95 else 0.0, 6)
    json.dump(res_a, open(os.path.join(out_dir, "oiv7subset__taxonomy.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ---------------- B. COCO subset, COCO-80 ----------------
    print("=== B. COCO val2017 indoor subset / COCO-80 GT ===")
    gt_b = load_coco_gt_coco80()
    cnames = [f"{l['zh']} {l['en']}" for l in json.load(open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), encoding="utf-8"))["labels"]]
    res_b = {"dataset": "coco_indoor_subset (200 images, COCO val2017)",
             "gt": "COCO-80 GT (crowd skipped); OIV7 detections mapped OIV7->COCO-80 (defensible mappings only, merged NMS 0.7 per class)",
             "models": {}}
    for (model, sz) in [(m, s) for m in ["coco", "oiv7"] for s in [320, 416, 640]]:
        raw, _ = load_raw(f"{model}_{sz}__cocoindoor.json")
        det = raw_to_taxonomy(raw, model, iou=0.7, to_coco80=True)
        m = evaluate(gt_b, det, cnames)
        key = f"{model}_{sz}"
        res_b["models"][key] = m
        print(f"  {key:10s}: mAP50={m['map50']:.4f} mAP50:95={m['map50_95']:.4f}  (classes={m['num_gt_classes_present']})")
    json.dump(res_b, open(os.path.join(out_dir, "cocosubset__coco80.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ---------------- C. OIV7 subset, native OIV7 classes (supplementary) ----------------
    print("=== C. OIV7 subset / native OIV7 classes ===")
    gt_c = load_oiv7_gt_native()
    oiv = oiv7_names()
    native_names = [f"{oiv[i]['zh']} {oiv[i]['en']}" for i in range(601)]
    res_c = {"dataset": "oiv7_indoor_subset (240 images)",
             "gt": "native OIV7 labels (multi-label; IsGroupOf/IsDepiction excluded); AP per OIV7 class (overlap between labels is possible by design)",
             "models": {}}
    for sz in [320, 416, 640]:
        raw, _ = load_raw(f"oiv7_{sz}__oiv7indoor.json")
        det = raw_to_native(raw)
        m = evaluate(gt_c, det, native_names)
        res_c["models"][f"oiv7_{sz}"] = m
        print(f"  oiv7_{sz}: native mAP50={m['map50']:.4f} mAP50:95={m['map50_95']:.4f} (classes present={m['num_gt_classes_present']})")
    json.dump(res_c, open(os.path.join(out_dir, "oiv7subset__native_oiv7.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ---------------- compact summary ----------------
    summary = {"A_oiv7_subset_taxonomy": {k: summarize(v) for k, v in res_a["models"].items()},
               "B_coco_subset_coco80": {k: summarize(v) for k, v in res_b["models"].items()},
               "C_oiv7_subset_native": {k: summarize(v) for k, v in res_c["models"].items()}}
    json.dump(summary, open(os.path.join(out_dir, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote", out_dir)


if __name__ == "__main__":
    main()
