#!/usr/bin/env python3
"""Select and download a clean, deterministic indoor subset of Open Images V7 validation.

Inputs (already downloaded into .cache):
  oidv7-class-descriptions-boxable.csv   MID -> DisplayName (601 boxable classes)
  validation-annotations-bbox.csv        human-verified boxes for OIV7 validation
  validation-images-with-rotation.csv    ImageID -> OriginalURL / Thumbnail300KURL / license
  labels/oiv7_names_raw.json             model class index -> name (601, from YOLOv8n-oiv7)

Selection rule (annotation-only, no model outputs):
  * boxes: Confidence==1; skip IsGroupOf==1 and IsDepiction==1 (standard OI detection ignores those)
  * indoor target set = the OIV7 `core` allowlist names (people/furniture/electronics/tableware/
    plants/decor/doors-windows/bathroom/kitchen)
  * eligible image: >=2 target boxes, target boxes >= 50% of all its boxes, and >=1 non-person target.
  * deterministic greedy coverage: first add best-scoring images for every key class so each key
    class has >=5 images where available, then fill to N by score = 2*distinct_target + log(1+n_target).
  * images downloaded from Thumbnail300KURL (640-ish, preserves aspect; normalized GT boxes remain
    valid) with OriginalURL as fallback.

Outputs:
  .cache/oiv7_indoor/images/<ImageID>.jpg
  results/oiv7_subset/gt.json          {images:{id:{file,w,h,classes:[...],boxes:[{mid,class_id,en,bbox}]}}}
  results/oiv7_subset/selection.json   provenance (license/author/title/urls/selection stats)
"""
import csv
import json
import math
import os
import re
import sys
import time
import urllib.request
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed

from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, ".cache")
OUT_IMG = os.path.join(CACHE, "oiv7_indoor", "images")
OUT_DIR = os.path.join(ROOT, "results", "oiv7_subset")
N_TARGET = 240


def norm(s):
    s = s.lower()
    s = re.sub(r"\([^)]*\)", "", s).strip()
    return s


def main():
    names = {int(k): v for k, v in json.load(open(os.path.join(ROOT, "labels", "oiv7_names_raw.json"), encoding="utf-8")).items()}
    n2id = {norm(v): k for k, v in names.items()}
    aliases = {"/m/015h_t": "Human beard", "/m/01r546": "Earrings", "/m/0cmf2": "Airplane", "/m/0xzly": "Maracas"}
    display = {}
    with open(os.path.join(CACHE, "oidv7-class-descriptions-boxable.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            display[r["LabelName"]] = r["DisplayName"]
    mid2id = {}
    for mid, dn in display.items():
        if mid in aliases:
            mid2id[mid] = n2id[norm(aliases[mid])]
        elif norm(dn) in n2id:
            mid2id[mid] = n2id[norm(dn)]
    assert len(mid2id) >= 601, len(mid2id)

    cols = json.load(open(os.path.join(ROOT, "class_colors.json"), encoding="utf-8"))
    core_ids = set(cols["allowlists"]["core"]["ids"])
    core_names = {names[i] for i in core_ids}
    key_names = ["Chair", "Couch", "Table", "Coffee table", "Kitchen & dining room table", "Desk",
                 "Bed", "Bookcase", "Cabinetry", "Cupboard", "Wardrobe", "Shelf", "Drawer",
                 "Television", "Computer monitor", "Laptop", "Computer keyboard", "Computer mouse",
                 "Bottle", "Mug", "Coffee cup", "Wine glass", "Plate", "Bowl", "Book", "Houseplant",
                 "Flowerpot", "Vase", "Sink", "Bathtub", "Toilet", "Box", "Door", "Window",
                 "Cabinet", "Bathroom cabinet", "Filing cabinet", "Lamp"]
    key_ids = {n2id[norm(n)] for n in key_names if norm(n) in n2id}

    img_cls = defaultdict(set)
    img_boxes = defaultdict(list)
    total_boxes = Counter()
    with open(os.path.join(CACHE, "validation-annotations-bbox.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["Confidence"] != "1":
                continue
            if r["IsGroupOf"] == "1" or r["IsDepiction"] == "1":
                continue
            mid = r["LabelName"]
            if mid not in mid2id:
                continue
            cid = mid2id[mid]
            iid = r["ImageID"]
            total_boxes[iid] += 1
            img_cls[iid].add(cid)
            img_boxes[iid].append({"class_id": cid, "en": names[cid],
                                   "bbox_norm": [float(r["XMin"]), float(r["YMin"]), float(r["XMax"]), float(r["YMax"])],
                                   "occluded": int(r["IsOccluded"]), "truncated": int(r["IsTruncated"])})

    meta = {}
    with open(os.path.join(CACHE, "validation-images-with-rotation.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if r["ImageID"] in img_cls:
                meta[r["ImageID"]] = {"original_url": r["OriginalURL"], "thumb_url": r["Thumbnail300KURL"],
                                      "license": r["License"], "author": r["Author"], "title": r["Title"]}

    cand = []
    for iid, cls in img_cls.items():
        if iid not in meta:
            continue
        target = cls & core_ids
        non_person = target - {n2id["person"]}
        if len(target) < 2 or len(non_person) < 1:
            continue
        if len(target) / max(1, total_boxes[iid]) < 0.5:
            continue
        score = 2 * len(target) + math.log1p(sum(1 for b in img_boxes[iid] if b["class_id"] in core_ids))
        score += 0.5 * len(target & key_ids)
        cand.append({"id": iid, "score": round(score, 3), "target_classes": sorted(target),
                     "non_person_target": sorted(non_person), "total_boxes": total_boxes[iid]})
    cand.sort(key=lambda c: (-c["score"], c["id"]))
    print(f"eligible candidates: {len(cand)}")

    # deterministic greedy coverage for key classes (target >= 5 images each where possible)
    selected = []
    sel_ids = set()
    cover = Counter()
    for iid in sorted(key_ids, key=lambda k: sum(1 for c in cand if k in c["target_classes"])):
        need = 5
        for c in cand:
            if cover[iid] >= need:
                break
            if iid in c["target_classes"] and c["id"] not in sel_ids:
                selected.append(c["id"])
                sel_ids.add(c["id"])
                for k in c["target_classes"]:
                    if k in key_ids:
                        cover[k] += 1
    for c in cand:
        if len(selected) >= N_TARGET:
            break
        if c["id"] not in sel_ids:
            selected.append(c["id"])
            sel_ids.add(c["id"])
            for k in c["target_classes"]:
                if k in key_ids:
                    cover[k] += 1
    selected = selected[:N_TARGET]
    print(f"selected {len(selected)} images; key class coverage (min):", {names[k]: cover[k] for k in sorted(key_ids)})

    os.makedirs(OUT_IMG, exist_ok=True)
    os.makedirs(OUT_DIR, exist_ok=True)

    def fetch(iid):
        m = meta[iid]
        dst = os.path.join(OUT_IMG, iid + ".jpg")
        urls = [m["thumb_url"], m["original_url"]]
        for u in urls:
            if not u:
                continue
            try:
                if os.path.exists(dst) and os.path.getsize(dst) > 1000:
                    Image.open(dst).verify()
                    return iid, dst, u, "cached"
                req = urllib.request.Request(u, headers={"User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64)"})
                data = urllib.request.urlopen(req, timeout=25).read()
                if len(data) < 1000:
                    continue
                with open(dst + ".tmp", "wb") as f:
                    f.write(data)
                im = Image.open(dst + ".tmp")
                im.load()
                w, h = im.size
                im.convert("RGB").save(dst, quality=92)
                os.remove(dst + ".tmp")
                if os.path.exists(dst + ".tmp"):
                    os.remove(dst + ".tmp")
                return iid, dst, u, f"{w}x{h}"
            except Exception as e:
                last = str(e)[:80]
        return iid, None, "", f"FAIL {last if 'last' in locals() else ''}"

    ok = {}
    fails = []
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=8) as ex:
        futs = {ex.submit(fetch, iid): iid for iid in selected}
        for i, fut in enumerate(as_completed(futs)):
            iid, dst, url, note = fut.result()
            if dst:
                ok[iid] = url
            else:
                fails.append((iid, note))
            if (i + 1) % 40 == 0:
                print(f"  downloaded {len(ok)}/{len(selected)} (fails {len(fails)}) {time.time()-t0:.0f}s", flush=True)
    print(f"download done: ok={len(ok)} fail={len(fails)}; fails sample={fails[:5]}")
    if fails:
        # fill from next candidates if possible
        for c in cand:
            if len(ok) >= N_TARGET:
                break
            if c["id"] in ok or c["id"] in selected:
                continue
            iid, dst, url, note = fetch(c["id"])
            if dst:
                ok[iid] = url
                selected.append(iid)
                print("  filled", iid, note)
    files = []
    for iid in sorted(ok):
        dst = os.path.join(OUT_IMG, iid + ".jpg")
        try:
            w, h = Image.open(dst).size
        except Exception:
            continue
        files.append({"image_id": iid, "file": os.path.relpath(dst, ROOT).replace(os.sep, "/"),
                      "width": w, "height": h,
                      "url": ok[iid], "license": meta[iid]["license"], "author": meta[iid]["author"],
                      "title": meta[iid]["title"]})
    images = {}
    for f in files:
        iid = f["image_id"]
        w, h = f["width"], f["height"]
        boxes = []
        for b in img_boxes[iid]:
            x1, y1, x2, y2 = b["bbox_norm"]
            boxes.append({"class_id": b["class_id"], "en": b["en"],
                          "x1": round(max(0.0, x1) * w, 2), "y1": round(max(0.0, y1) * h, 2),
                          "x2": round(min(1.0, x2) * w, 2), "y2": round(min(1.0, y2) * h, 2),
                          "occluded": b["occluded"], "truncated": b["truncated"]})
        images[iid] = {"file": f["file"], "width": w, "height": h,
                       "boxes": boxes, "classes": sorted({b["class_id"] for b in boxes})}
    gt = {"schema": "xunjing.semantic.oiv7_indoor_gt/1", "dataset": "Open Images V7 validation indoor subset",
          "selection": "deterministic annotation-only indoor selection; see prepare_oiv7_indoor_subset.py",
          "num_images": len(images), "images": images}
    json.dump(gt, open(os.path.join(OUT_DIR, "gt.json"), "w", encoding="utf-8"), ensure_ascii=False)
    sel = {"schema": "xunjing.semantic.oiv7_indoor_selection/1", "num_images": len(images),
           "requested": N_TARGET, "selection_rule": "eligible: >=2 core target boxes, >=50% core boxes, >=1 non-person target; greedy key coverage + score; deterministic",
           "images": files,
           "key_class_coverage": {names[k]: sum(1 for im in images.values() if k in im["classes"]) for k in sorted(key_ids)},
           "class_image_counts": {names[c]: sum(1 for im in images.values() if c in im["classes"]) for c in sorted({b["class_id"] for im in images.values() for b in im["boxes"]})}}
    json.dump(sel, open(os.path.join(OUT_DIR, "selection.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote", OUT_DIR, "images:", len(images), "boxes:", sum(len(im["boxes"]) for im in images.values()))
    print("key coverage:", sel["key_class_coverage"])


if __name__ == "__main__":
    main()
