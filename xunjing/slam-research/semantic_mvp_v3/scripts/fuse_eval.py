#!/usr/bin/env python3
"""Hybrid evaluation: COCO primary + OIV7 OIV7-only indoor classes (auxiliary).

Why hybrid: on the same OIV7 indoor validation subset (unified taxonomy), COCO-80
wins on the classes it knows (common subset mAP50 0.563@320 vs OIV7 0.449@320),
while OIV7 uniquely finds new indoor classes (cabinet/shelf 0.37, desk 0.20, door,
window, curtain, lamp, pillow, box, ...) where COCO scores 0. Combining both
(COCO detections for all taxonomy classes + OIV7 detections only for OIV7-only
taxonomy classes) gives the best overall taxonomy mAP.

Also computes COCO-subset metrics restricted to COCO indoor classes and the effect of
a COCO indoor allowlist on operating-point precision/recall.

Outputs results/eval/fusion.json, results/eval/cocoindoor__indoor_classes.json
"""
import json
import os
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_v3 as E
import taxonomy as TAX

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NEW_IDX = {TAX.TAX_KEYS.index(k) for k in TAX.TAX_KEYS if not TAX.TAX_COMMON[k]}
COMMON_IDX = {TAX.TAX_KEYS.index(k) for k in TAX.TAX_KEYS if TAX.TAX_COMMON[k]}
# COCO indoor allowlist = COCO classes considered indoor-relevant (same set as subset selection)
COCO_INDOOR = {
    "person", "backpack", "umbrella", "handbag", "tie", "suitcase", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table",
    "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
    "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
}


def main():
    cols = json.load(open(os.path.join(ROOT, "class_colors.json"), encoding="utf-8"))
    core = set(cols["allowlists"]["core"]["ids"])
    tax_names = [TAX.TAX_ZH[k] + " " + k for k in TAX.TAX_KEYS]
    gt = E.load_oiv7_gt_taxonomy()
    raw = {}
    for m in ["coco", "oiv7"]:
        for s in [320, 416, 640]:
            raw[(m, s)] = E.load_raw(f"{m}_{s}__oiv7indoor.json")[0]

    # ---- fusion on OIV7 subset / unified taxonomy ----
    fusion = {"note": "COCO primary (all taxonomy-mappable classes) + OIV7 auxiliary on OIV7-only taxonomy classes (non-common). OIV7 auxiliary uses core allowlist; duplicates merged NMS 0.6 within taxonomy class.",
              "new_only_taxonomy_classes": [TAX.TAX_ZH[k] + " " + k for k in TAX.TAX_KEYS if not TAX.TAX_COMMON[k]],
              "common_only_taxonomy_classes": [TAX.TAX_ZH[k] + " " + k for k in TAX.TAX_KEYS if TAX.TAX_COMMON[k]],
              "variants": {}}
    for s in [320, 416, 640]:
        dc = E.raw_to_taxonomy(raw[("coco", s)], "coco", iou=0.6)
        do = E.raw_to_taxonomy(raw[("oiv7", s)], "oiv7", filt=core, iou=0.6)
        fused = {}
        for fn in gt:
            fused[fn] = list(dc.get(fn, [])) + [d for d in do.get(fn, []) if d[0] in NEW_IDX]
        m = E.evaluate(gt, fused, tax_names)
        # summary by subsets
        common_ap = [v["ap50"] for v in m["per_class"].values() if v["class_idx"] in COMMON_IDX]
        new_ap = [v["ap50"] for v in m["per_class"].values() if v["class_idx"] in NEW_IDX]
        m["map50_common_subset"] = round(float(np.mean(common_ap)), 6) if common_ap else 0.0
        m["map50_new_subset"] = round(float(np.mean(new_ap)), 6) if new_ap else 0.0
        m["map50_95_common_subset"] = round(float(np.mean([v["ap50_95"] for v in m["per_class"].values() if v["class_idx"] in COMMON_IDX])), 6)
        m["map50_95_new_subset"] = round(float(np.mean([v["ap50_95"] for v in m["per_class"].values() if v["class_idx"] in NEW_IDX])), 6)
        fusion["variants"][f"fused_{s}"] = m
        print(f"fused_{s}: mAP50={m['map50']:.4f} mAP50:95={m['map50_95']:.4f} common={m['map50_common_subset']:.4f} new={m['map50_new_subset']:.4f}")
        for c in ["0.20", "0.25", "0.30", "0.35"]:
            op = m["operating_points"][c]
            print(f"    op {c}: P={op['precision']:.3f} R={op['recall']:.3f} TP={op['tp']} FP={op['fp']} FN={op['fn']}")

    # ---- per-class table for report: gt, COCO320, COCO416, OIV7-320, OIV7-416, fused320, fused416 ----
    A = json.load(open(os.path.join(ROOT, "results", "eval", "oiv7subset__taxonomy.json"), encoding="utf-8"))
    rows = []
    for k in TAX.TAX_KEYS:
        nm = TAX.TAX_ZH[k] + " " + k
        vals = {}
        for mk in ["coco_320", "coco_416", "oiv7_320", "oiv7_416", "oiv7_640"]:
            v = A["models"][mk]["per_class"].get(nm)
            vals[mk] = v["ap50"] if v else None
            gt_n = v["gt"] if v else 0
        fv = {f"fused_{s}": fusion["variants"][f"fused_{s}"]["per_class"].get(nm, {}).get("ap50") for s in [320, 416, 640]}
        rows.append({"taxonomy": k, "zh": TAX.TAX_ZH[k], "gt": gt_n, "common": TAX.TAX_COMMON[k],
                     "coco_320": vals["coco_320"], "coco_416": vals["coco_416"], "oiv7_320": vals["oiv7_320"],
                     "oiv7_416": vals["oiv7_416"], "oiv7_640": vals["oiv7_640"], **fv})
    fusion["per_class"] = rows
    json.dump(fusion, open(os.path.join(ROOT, "results", "eval", "fusion.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ---- COCO subset: indoor-only classes + allowlist effect ----
    B = json.load(open(os.path.join(ROOT, "results", "eval", "cocosubset__coco80.json"), encoding="utf-8"))
    labels = json.load(open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), encoding="utf-8"))["labels"]
    indoor_coco_ids = {l["id"] for l in labels if l["en"] in COCO_INDOOR}
    cnames = [f"{l['zh']} {l['en']}" for l in labels]
    # re-evaluate COCO80 subset restricted to indoor COCO classes (GT & detections filtered)
    gt_c = E.load_coco_gt_coco80()
    gt_c_ind = {fn: {c: b for c, b in m.items() if c in indoor_coco_ids} for fn, m in gt_c.items()}
    res_ind = {"note": "COCO subset restricted to COCO indoor classes; COCO allowlist = drop COCO outdoor classes from detections.",
               "indoor_classes": [l["en"] for l in labels if l["id"] in indoor_coco_ids], "variants": {}}
    for mname in ["coco", "oiv7"]:
        for s in [320, 416, 640]:
            rawc = E.load_raw(f"{mname}_{s}__cocoindoor.json")[0]
            if mname == "coco":
                det_all = E.raw_to_taxonomy(rawc, "coco", iou=0.7, to_coco80=True)
                det_allow = {fn: [d for d in lst if d[0] in indoor_coco_ids] for fn, lst in det_all.items()}
            else:
                det_all = E.raw_to_taxonomy(rawc, "oiv7", iou=0.7, to_coco80=True)
                det_allow = det_all
            m_all = E.evaluate(gt_c_ind, det_all, cnames)
            m_allow = E.evaluate(gt_c_ind, det_allow, cnames)
            key = f"{mname}_{s}"
            res_ind["variants"][key] = {"all": {k: m_all[k] for k in ["map50", "map50_95", "num_gt_classes_present", "operating_points"]},
                                        "allowlist": {k: m_allow[k] for k in ["map50", "map50_95", "operating_points"]}}
            print(f"COCO-indoor classes {key}: all mAP50={m_all['map50']:.4f}; allowlist mAP50={m_allow['map50']:.4f}; "
                  f"op25 all P/R={m_all['operating_points']['0.25']['precision']:.3f}/{m_all['operating_points']['0.25']['recall']:.3f} "
                  f"allow P/R={m_allow['operating_points']['0.25']['precision']:.3f}/{m_allow['operating_points']['0.25']['recall']:.3f}")
    json.dump(res_ind, open(os.path.join(ROOT, "results", "eval", "cocoindoor__indoor_classes.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote fusion.json + cocoindoor__indoor_classes.json")


if __name__ == "__main__":
    main()
