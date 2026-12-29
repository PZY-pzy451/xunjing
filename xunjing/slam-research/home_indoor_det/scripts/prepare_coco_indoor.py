#!/usr/bin/env python3
"""Build a real home-indoor COCO val2017 subset for 24 household object classes (task-47).
- Reads COCO annotations_trainval2017.zip (instances_val2017.json) from .cache (or extracted path).
- 24 target classes: COCO household/indoor objects (see TARGETS; includes chair/couch/bed/tv/laptop/book/bottle/cup/bowl/fridge/...).
- Scene heuristic: COCO has no indoor flag. Candidate image must contain a strong-indoor seed (couch/bed/dining table/tv/refrigerator/oven/microwave/sink/toaster/toilet; bbox >=0.8% image area or >=2 seed instances), >=3 target instances & >=2 target classes, and NO outdoor-indicator COCO classes (car/bus/truck/motorcycle/bicycle/boat/airplane/train/traffic light/stop sign/bench/fire hydrant/parking meter).
- Deterministic per-image split 600 train / 120 val / 150 test (or 70/15/15 if pool smaller), class-coverage-first.
- Uses full val2017.zip if already downloaded, else downloads only selected official COCO val2017 images (parallel).
- Writes YOLO dataset + labels/colors/data.yaml/split/stats/contact sheet.
Run: venv python scripts/prepare_coco_indoor.py
"""
import concurrent.futures as cf
import json
import os
import random
import shutil
import sys
import time
import urllib.request
import zipfile
import ssl
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(SRC, ".cache")
ANNZIP = os.path.join(CACHE, "annotations_trainval2017.zip")
IMGZIP = os.path.join(CACHE, "val2017.zip")
IMGDIR = os.path.join(CACHE, "images")

TARGETS = [  # (COCO name, COCO id, new id, zh, hex)
    ("chair", 62, 0, "椅子", "#E08A2E"), ("couch", 63, 1, "沙发", "#5B7DB1"), ("potted plant", 64, 2, "盆栽", "#4B9B58"),
    ("bed", 65, 3, "床", "#9C6B3C"), ("dining table", 67, 4, "餐桌", "#B86B9B"), ("toilet", 70, 5, "马桶", "#7E8CA0"),
    ("tv", 72, 6, "电视", "#3C6E9E"), ("laptop", 73, 7, "笔记本电脑", "#C75B5B"), ("mouse", 74, 8, "鼠标", "#8A6FB0"),
    ("remote", 75, 9, "遥控器", "#D4A017"), ("keyboard", 76, 10, "键盘", "#5E8C61"), ("cell phone", 77, 11, "手机", "#D06A8E"),
    ("microwave", 78, 12, "微波炉", "#A07850"), ("oven", 79, 13, "烤箱", "#B24C3D"), ("toaster", 80, 14, "烤面包机", "#E0A96D"),
    ("sink", 81, 15, "水槽", "#58A6A6"), ("refrigerator", 82, 16, "冰箱", "#6C8EBF"), ("book", 84, 17, "书", "#C9A227"),
    ("clock", 85, 18, "时钟", "#8C6D62"), ("vase", 86, 19, "花瓶", "#7FA37A"), ("teddy bear", 88, 20, "泰迪熊", "#C98B5A"),
    ("bottle", 44, 21, "瓶子", "#3B8EA5"), ("cup", 47, 22, "杯子", "#D98B5F"), ("bowl", 51, 23, "碗", "#9B7EBD"),
]
NAME2NEW = {t[0]: t[2] for t in TARGETS}
ID2NEW = {t[1]: t[2] for t in TARGETS}
STRONG = {"couch", "bed", "dining table", "tv", "refrigerator", "oven", "microwave", "sink", "toaster", "toilet"}
OUTDOOR_BAD = {"car", "bus", "truck", "motorcycle", "bicycle", "boat", "airplane", "train", "traffic light", "stop sign", "bench", "fire hydrant", "parking meter"}
SPLIT_CAPS = {"train": 600, "val": 120, "test": 150}
SEED = 20261229


def load_annotations():
    p = os.path.join(CACHE, "annotations", "instances_val2017.json")
    if os.path.exists(p) and os.path.getsize(p) > 10_000_000:
        return json.load(open(p, encoding="utf-8"))
    z = zipfile.ZipFile(ANNZIP)
    names = [n for n in z.namelist() if n.endswith("instances_val2017.json")]
    print("[ann] reading from zip:", names)
    return json.loads(z.read(names[0]).decode("utf-8"))


def download_one(fn):
    dst = os.path.join(IMGDIR, fn)
    if os.path.exists(dst) and os.path.getsize(dst) > 2000:
        return fn, "cached"
    urls = [f"https://s3.amazonaws.com/images.cocodataset.org/val2017/{fn}", f"http://images.cocodataset.org/val2017/{fn}"]
    last = None
    try:
        import requests
    except Exception:
        requests = None
    for i in range(4):
        for u in urls:
            try:
                if requests is not None:
                    r = requests.get(u, timeout=30, headers={"User-Agent": "Mozilla/5.0"})
                    data = r.content
                else:
                    ctx = ssl._create_unverified_context()
                    req = urllib.request.Request(u, headers={"User-Agent": "Mozilla/5.0"})
                    with urllib.request.urlopen(req, timeout=25, context=ctx) as rr:
                        data = rr.read()
                if len(data) > 2000 and data[:2] == b"\xff\xd8":
                    with open(dst, "wb") as f:
                        f.write(data)
                    return fn, "ok"
                last = f"bad data {len(data)}"
            except Exception as e:
                last = str(e)[:80]
                time.sleep(0.4)
    return fn, "FAIL " + str(last)


def main():
    os.makedirs(IMGDIR, exist_ok=True)
    t0 = time.time()
    ann = load_annotations()
    cats = {c["id"]: c["name"] for c in ann["categories"]}
    imgs = {im["id"]: im for im in ann["images"]}
    print(f"[ann] images={len(imgs)} anns={len(ann['annotations'])} cats={len(cats)} loaded {time.time()-t0:.1f}s")
    per = {iid: [] for iid in imgs}
    bad_count = {iid: 0 for iid in imgs}
    for a in ann["annotations"]:
        iid = a["image_id"]
        nm = cats.get(a["category_id"])
        if nm in OUTDOOR_BAD:
            bad_count[iid] += 1
        if nm in NAME2NEW and a.get("iscrowd", 0) == 0:
            x, y, w, h = a["bbox"]
            if w > 0 and h > 0:
                per[iid].append({"cls": NAME2NEW[nm], "en": nm, "coco_id": a["category_id"], "bbox": [float(x), float(y), float(w), float(h)], "area": float(a.get("area", w * h)), "iscrowd": 0})
    cand = []
    for iid, lst in per.items():
        if not lst or bad_count[iid] > 0:
            continue
        im = imgs[iid]; iw, ih = im["width"], im["height"]; imarea = iw * ih
        cls = {d["cls"] for d in lst}
        if len(lst) < 3 or len(cls) < 2:
            continue
        seed_boxes = [d for d in lst if d["en"] in STRONG]
        seed_any = any(d["area"] >= 0.008 * imarea for d in seed_boxes) or len(seed_boxes) >= 2
        if not seed_any:
            continue
        score = len(cls) * 2 + min(len(lst), 20) + sum(1 for d in seed_boxes if d["area"] >= 0.03 * imarea)
        cand.append(iid)
    print(f"[filter] candidates={len(cand)} (pool={len(imgs)}) elapsed={time.time()-t0:.1f}s")
    if not cand:
        raise SystemExit("no candidates")
    rng = random.Random(SEED); pool = list(cand); rng.shuffle(pool)
    cnt = {c: sum(1 for i in pool if any(d["cls"] == c for d in per[i])) for c in range(len(TARGETS))}
    print("[filter] class image counts in pool:", {TARGETS[c][0]: n for c, n in cnt.items()})
    cap = SPLIT_CAPS if len(pool) >= sum(SPLIT_CAPS.values()) else {"train": int(len(pool) * 0.70), "val": int(len(pool) * 0.15), "test": len(pool) - int(len(pool) * 0.70) - int(len(pool) * 0.15)}
    splits = {k: [] for k in cap}; used = set()
    def pick(split, cls_need=None, k=1):
        added = 0
        for i in pool:
            if added >= k or len(splits[split]) >= cap[split]:
                break
            if i in used: continue
            if cls_need is not None and not any(d["cls"] == cls_need for d in per[i]): continue
            splits[split].append(i); used.add(i); added += 1
        return added
    # coverage-first: rarest classes first (val/test 2 images each, train 3)
    for c in sorted(range(len(TARGETS)), key=lambda c: cnt[c]):
        if cnt[c] == 0: continue
        for split, k in [("test", 2), ("val", 2), ("train", 3)]:
            pick(split, c, k)
    for split in ["test", "val", "train"]:
        pick(split, None, cap[split] - len(splits[split]))
    # top up if some class missing in val/test due caps (swap not needed if pool large)
    sel = [i for k in cap for i in splits[k]]
    print("[split] sizes:", {k: len(v) for k, v in splits.items()})
    # download images: prefer full zip if present & valid
    fullzip = os.path.exists(IMGZIP) and os.path.getsize(IMGZIP) > 700_000_000
    missing = []
    if fullzip:
        try:
            z = zipfile.ZipFile(IMGZIP)
            names = {os.path.basename(n): n for n in z.namelist() if n.lower().endswith(".jpg")}
            for iid in sel:
                fn = imgs[iid]["file_name"]; dst = os.path.join(IMGDIR, fn)
                if not (os.path.exists(dst) and os.path.getsize(dst) > 2000):
                    if fn in names:
                        with open(dst, "wb") as f: f.write(z.read(names[fn]))
                if not (os.path.exists(dst) and os.path.getsize(dst) > 2000): missing.append(fn)
            print(f"[img] extracted {len(sel)-len(missing)} from val2017.zip in {time.time()-t0:.1f}s")
        except Exception as e:
            print("[img] zip read failed:", e); missing = [imgs[i]["file_name"] for i in sel]
    else:
        missing = [imgs[i]["file_name"] for i in sel]
    if missing:
        print(f"[img] downloading {len(missing)} selected val2017 images...")
        fails = []
        with cf.ThreadPoolExecutor(max_workers=12) as ex:
            for j, (fn, st) in enumerate(ex.map(download_one, missing)):
                if st.startswith("FAIL"): fails.append((fn, st))
                if (j + 1) % 100 == 0: print(f"  {j+1}/{len(missing)} fail={len(fails)} t={time.time()-t0:.0f}s")
        print(f"[img] done t={time.time()-t0:.1f}s fails={len(fails)}", fails[:3])
        if fails: print("[warn] failed images will be skipped")
    # write YOLO dataset
    DS = os.path.join(SRC, "dataset")
    for split in ["train", "val", "test"]:
        for sub in ["images", "labels"]: os.makedirs(os.path.join(DS, sub, split), exist_ok=True)
        for iid in splits[split]:
            fn = imgs[iid]["file_name"]; src = os.path.join(IMGDIR, fn); base = os.path.splitext(fn)[0]
            if not (os.path.exists(src) and os.path.getsize(src) > 2000): continue
            shutil.copy2(src, os.path.join(DS, "images", split, fn))
            iw, ih = imgs[iid]["width"], imgs[iid]["height"]; lines = []
            for d in per[iid]:
                x, y, w, h = d["bbox"]; cx = min(1.0, max(0.0, (x + w / 2) / iw)); cy = min(1.0, max(0.0, (y + h / 2) / ih))
                ww = min(1.0, max(0.0, w / iw)); hh = min(1.0, max(0.0, h / ih))
                if ww <= 0.0 or hh <= 0.0: continue
                lines.append(f"{d['cls']} {cx:.6f} {cy:.6f} {ww:.6f} {hh:.6f}")
            open(os.path.join(DS, "labels", split, base + ".txt"), "w").write("\n".join(lines) + ("\n" if lines else ""))
    # write labels / yaml / split / stats
    labels = {"schema": "xunjing.home_indoor_det.labels/1", "num_classes": len(TARGETS), "classes": [
        {"id": t[2], "en": t[0], "zh": t[3], "color": t[4], "coco_id": t[1]} for t in TARGETS],
        "note": "24 COCO household/indoor object classes; mapping from COCO category names; new ids 0..23. Excluded: person/pets/vehicles/outdoor; kitchen extras (wine glass/fork/knife/spoon/scissors/hair drier/toothbrush) omitted to keep 24."}
    json.dump(labels, open(os.path.join(SRC, "labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    yaml = f"path: {SRC.replace(os.sep, '/')}/dataset\ntrain: images/train\nval: images/val\ntest: images/test\nnc: {len(TARGETS)}\nnames:\n" + "".join(f"  {t[2]}: {t[0]}\n" for t in TARGETS)
    open(os.path.join(SRC, "data_home24.yaml"), "w", encoding="utf-8").write(yaml)
    split_out = {"schema": "xunjing.home_indoor_det.split/1", "seed": SEED, "source": "COCO val2017 (instances_val2017.json)", "selection": "strong-indoor seed + >=3 target instances + >=2 target classes + no outdoor-indicator classes; class-coverage-first random split", "caps": cap,
                 "splits": {k: [imgs[i]["file_name"] for i in v] for k, v in splits.items()},
                 "frame_ids": {k: [int(i) for i in v] for k, v in splits.items()}}
    json.dump(split_out, open(os.path.join(SRC, "split.json"), "w", encoding="utf-8"), indent=1)
    # GT json (xyxy) for selected images
    gt_out = {"schema": "xunjing.home_indoor_det.gt/1", "splits": {}}
    for split in ["train", "val", "test"]:
        arr = []
        for iid in splits[split]:
            fn = imgs[iid]["file_name"]
            if not os.path.exists(os.path.join(DS, "images", split, fn)): continue
            im = imgs[iid]
            arr.append({"id": int(iid), "file": fn, "width": im["width"], "height": im["height"],
                        "boxes": [{"cls": d["cls"], "en": d["en"], "coco_id": d["coco_id"], "bbox_xyxy": [d["bbox"][0], d["bbox"][1], d["bbox"][0] + d["bbox"][2], d["bbox"][1] + d["bbox"][3]]} for d in per[iid]]})
        gt_out["splits"][split] = arr
    json.dump(gt_out, open(os.path.join(SRC, "gt.json"), "w", encoding="utf-8"), ensure_ascii=False)
    stats = {"pool_candidates": len(cand), "total_images_annotated": len(imgs), "split_sizes": {k: len(v) for k, v in splits.items()}, "per_split": {}, "criteria": {"strong_indoor_seed": sorted(STRONG), "outdoor_bad": sorted(OUTDOOR_BAD), "min_target_instances": 3, "min_target_classes": 2, "seed_bbox_area_frac": 0.008}}
    for split in ["train", "val", "test"]:
        cls_n = {t[0]: 0 for t in TARGETS}; inst = 0; img_sizes = []; with_target = 0
        outdir = os.path.join(DS, "labels", split)
        for iid in splits[split]:
            if not os.path.exists(os.path.join(DS, "images", split, imgs[iid]["file_name"])): continue
            with_target += 1; img_sizes.append([imgs[iid]["width"], imgs[iid]["height"]])
            for d in per[iid]: cls_n[d["en"]] += 1; inst += 1
        stats["per_split"][split] = {"images": with_target, "instances": inst, "class_instance_counts": cls_n, "image_w_median": int(np.median([s[0] for s in img_sizes])) if img_sizes else None, "image_h_median": int(np.median([s[1] for s in img_sizes])) if img_sizes else None}
    json.dump(stats, open(os.path.join(SRC, "stats.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("[stats] sizes", stats["split_sizes"], "instances", {k: v["instances"] for k, v in stats["per_split"].items()})
    print("[stats] train class counts:", stats["per_split"]["train"]["class_instance_counts"])
    print("[stats] test class counts:", stats["per_split"]["test"]["class_instance_counts"])
    # contact sheet: 8 test images with GT boxes
    try:
        from PIL import Image, ImageDraw, ImageFont
        picks = splits["test"][:8]
        W, H = 640, 480; cols = 2; rows = (len(picks) + 1) // 2
        sheet = Image.new("RGB", (cols * W, rows * (H + 26)), (18, 18, 18)); dr = ImageDraw.Draw(sheet)
        for k, iid in enumerate(picks):
            im = Image.open(os.path.join(IMGDIR, imgs[iid]["file_name"])).convert("RGB"); ow, oh = im.size; im = im.resize((W, H)); sx, sy = W / ow, H / oh
            x0 = (k % cols) * W; y0 = (k // cols) * (H + 26)
            sheet.paste(im, (x0, y0 + 26)); dr.text((x0 + 6, y0 + 6), f"COCO val2017 {imgs[iid]['file_name']} — test (held-out; GT boxes)", fill=(255, 255, 255))
            for d in per[iid]:
                t = TARGETS[d["cls"]]; c = t[4]; rgb = tuple(int(c[i:i + 2], 16) for i in (1, 3, 5))
                x, y, w, h = d["bbox"]; bx = [x0 + x * sx, y0 + 26 + y * sy, x0 + (x + w) * sx, y0 + 26 + (y + h) * sy]
                dr.rectangle(bx, outline=rgb, width=2); dr.text((bx[0] + 2, max(y0 + 28, bx[1] - 10)), t[0], fill=rgb)
        sheet.save(os.path.join(SRC, "contact_sheet.jpg"), quality=88)
        print("[contact] wrote contact_sheet.jpg")
    except Exception as e:
        print("[contact] skipped:", e)
    print(f"[done] total {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
