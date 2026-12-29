#!/usr/bin/env python3
"""Select & extract a clean indoor subset of COCO val2017 (same-data comparison
for the COCO-80 baseline vs OIV7 mapped to COCO-80).

Selection (annotation-only, deterministic):
  * indoor COCO classes = person + indoor objects/furniture/electronics/tableware/
    food/plants/office/bags; eligible image: >=2 indoor boxes, indoor boxes >= 60%
    of all boxes, >=1 key object box (not just person).
  * greedy key-class coverage (>=6 images for each key class where available), then
    fill to 200 by score = 2*distinct_indoor + 0.5*distinct_key + log1p(indoor_boxes).
Outputs:
  .cache/coco_indoor/images/<id>.jpg
  results/coco_indoor_subset/gt.json, selection.json
"""
import json
import math
import os
import shutil
import zipfile
from collections import Counter, defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, ".cache", "coco_val")
OUT = os.path.join(ROOT, ".cache", "coco_indoor")
OUT_IMGS = os.path.join(OUT, "images")
RES = os.path.join(ROOT, "results", "coco_indoor_subset")
N_TARGET = 200

INDOOR = {
    "person", "backpack", "umbrella", "handbag", "tie", "suitcase", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange", "broccoli", "carrot",
    "hot dog", "pizza", "donut", "cake", "chair", "couch", "potted plant", "bed", "dining table",
    "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
    "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
}
KEY = {"chair", "couch", "dining table", "tv", "laptop", "bottle", "cup", "book", "potted plant",
       "bed", "sink", "refrigerator", "microwave", "oven", "toaster", "keyboard", "mouse", "remote",
       "cell phone", "clock", "vase", "backpack", "suitcase", "handbag", "umbrella"}


def main():
    labels = json.load(open(os.path.join(ROOT, "labels", "labels_coco80_zh.json"), encoding="utf-8"))["labels"]
    coco_id2our = {l["en"]: l["id"] for l in labels}
    ann = json.load(open(os.path.join(CACHE, "annotations", "instances_val2017.json"), encoding="utf-8"))
    cat = {c["id"]: c["name"] for c in ann["categories"]}
    imgs = {im["id"]: im for im in ann["images"]}
    img_boxes = defaultdict(list)
    for a in ann["annotations"]:
        if a.get("iscrowd", 0):
            continue
        nm = cat[a["category_id"]]
        if nm not in INDOOR:
            continue
        x, y, w, h = a["bbox"]
        img_boxes[a["image_id"]].append({"en": nm, "class_id": coco_id2our[nm],
                                         "bbox": [x, y, x + w, y + h], "area": a.get("area", w * h)})
    total_per_img = Counter(a["image_id"] for a in ann["annotations"] if not a.get("iscrowd", 0))
    cand = []
    for iid, boxes in img_boxes.items():
        names = [b["en"] for b in boxes]
        s = set(names)
        non_person_key = s & KEY
        if len(boxes) < 2 or not non_person_key or len(boxes) / max(1, total_per_img[iid]) < 0.6:
            continue
        score = 2 * len(s) + 0.5 * len(s & KEY) + math.log1p(len(boxes))
        cand.append({"id": iid, "score": round(score, 3), "classes": s, "n": len(boxes)})
    cand.sort(key=lambda c: (-c["score"], c["id"]))
    print("eligible COCO candidates:", len(cand))
    key_our = [coco_id2our[n] for n in KEY]
    selected, sel_ids, cover = [], set(), Counter()
    for kid in sorted(key_our, key=lambda k: sum(1 for c in cand if k in {coco_id2our[n] for n in c["classes"]})):
        for c in cand:
            if cover[kid] >= 6:
                break
            if kid in {coco_id2our[n] for n in c["classes"]} and c["id"] not in sel_ids:
                selected.append(c["id"]); sel_ids.add(c["id"])
                for n in c["classes"]:
                    if n in KEY:
                        cover[coco_id2our[n]] += 1
    for c in cand:
        if len(selected) >= N_TARGET:
            break
        if c["id"] not in sel_ids:
            selected.append(c["id"]); sel_ids.add(c["id"])
            for n in c["classes"]:
                if n in KEY:
                    cover[coco_id2our[n]] += 1
    selected = selected[:N_TARGET]
    print("selected", len(selected), "key coverage:", {labels[k]["en"]: cover[k] for k in sorted(cover)})

    os.makedirs(OUT_IMGS, exist_ok=True)
    os.makedirs(RES, exist_ok=True)
    want = {f"val2017/{imgs[i]['file_name']}": i for i in selected}
    n_extracted = 0
    with zipfile.ZipFile(os.path.join(CACHE, "val2017.zip")) as z:
        for n in z.namelist():
            if n in want:
                data = z.read(n)
                fn = os.path.basename(n)
                with open(os.path.join(OUT_IMGS, fn), "wb") as f:
                    f.write(data)
                n_extracted += 1
                if n_extracted % 40 == 0:
                    print("  extracted", n_extracted, flush=True)
    images = {}
    sel = []
    for i in selected:
        im = imgs[i]
        fn = im["file_name"]
        w, h = im["width"], im["height"]
        boxes = []
        for b in img_boxes[i]:
            x1, y1, x2, y2 = b["bbox"]
            x1, y1 = max(0.0, x1), max(0.0, y1)
            x2, y2 = min(float(w), x2), min(float(h), y2)
            if x2 <= x1 or y2 <= y1:
                continue
            boxes.append({"class_id": b["class_id"], "en": b["en"], "x1": round(x1, 2), "y1": round(y1, 2),
                          "x2": round(x2, 2), "y2": round(y2, 2)})
        images[fn] = {"file": ".cache/coco_indoor/images/" + fn, "width": w, "height": h,
                      "boxes": boxes, "classes": sorted({b["class_id"] for b in boxes})}
        sel.append({"image_id": i, "filename": fn, "width": w, "height": h,
                    "num_boxes": len(boxes), "classes": sorted({b["en"] for b in boxes})})
    json.dump({"schema": "xunjing.semantic.coco_indoor_gt/1", "dataset": "COCO val2017 indoor subset",
               "note": "COCO val2017 clean holdout; annotation-only indoor selection. iscrowd skipped.",
               "num_images": len(images), "images": images},
              open(os.path.join(RES, "gt.json"), "w", encoding="utf-8"), ensure_ascii=False)
    json.dump({"schema": "xunjing.semantic.coco_indoor_selection/1", "num_images": len(images),
               "requested": N_TARGET, "selection_rule": "eligible: >=2 indoor boxes, >=60% indoor, >=1 key object; greedy key coverage (>=6) + score; deterministic",
               "images": sel,
               "class_image_counts": {labels[k]["en"]: sum(1 for im in images.values() if k in im["classes"]) for k in sorted({c for im in images.values() for c in im["classes"]})}},
              open(os.path.join(RES, "selection.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote", RES, "images", len(images), "boxes", sum(len(v["boxes"]) for v in images.values()))


if __name__ == "__main__":
    main()
