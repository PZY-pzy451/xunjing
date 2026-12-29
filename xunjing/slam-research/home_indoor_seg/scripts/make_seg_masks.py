#!/usr/bin/env python3
"""Build real COCO val2017 polygon/RLE semantic segmentation GT for the 24 home-indoor classes
+ background (class 24) + ignore (255), using the SAME 699 images & split as home_indoor_det.
- target classes 0..23 = home_indoor_det labels order; class 24 = background; 255 = ignore.
- ignore = COCO crowd instances + non-target COCO object instances (person/pets/food/vehicles/...);
  background = pixels not covered by any COCO annotation (walls/floor/misc stuff) and unannotated regions.
- target instances merged, drawn large->small (small/occluder on top); non-target/crowd drawn afterwards as ignore.
- reads home_indoor_det (read-only): .cache/annotations_trainval2017.zip, dataset/images/{split}, split.json, labels.json.
- writes home_indoor_seg/{dataset/images,dataset/masks,labels.json,split.json,seg_stats.json,contact_sheet_gt.jpg}.
"""
import json
import os
import shutil
import time
import zipfile

import cv2
import numpy as np
from PIL import Image, ImageDraw

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DET = os.path.join(os.path.dirname(SRC), "home_indoor_det")
BG = 24
IGNORE = 255


def rle_decode(seg, h, w):
    counts = seg["counts"]
    if isinstance(counts, (bytes, str)):
        raise ValueError("compressed RLE not supported without pycocotools")
    flat = np.zeros(h * w, dtype=np.uint8)
    idx = 0; val = 0
    for c in counts:
        c = int(c)
        if val: flat[idx:idx + c] = 1
        idx += c; val = 1 - val
    return flat.reshape((h, w), order="F")  # COCO RLE is column-major


def seg_mask(seg, h, w):
    if isinstance(seg, list):
        m = np.zeros((h, w), dtype=np.uint8)
        for poly in seg:
            pts = np.asarray(poly, dtype=np.float32).reshape(-1, 2)
            if len(pts) < 3: continue
            pts[:, 0] = np.clip(pts[:, 0], 0, w - 1); pts[:, 1] = np.clip(pts[:, 1], 0, h - 1)
            cv2.fillPoly(m, [np.round(pts).astype(np.int32)], 1)
        return m
    if isinstance(seg, dict):
        return rle_decode(seg, h, w)
    return np.zeros((h, w), dtype=np.uint8)


def main():
    t0 = time.time()
    split = json.load(open(os.path.join(DET, "split.json"), encoding="utf-8"))
    lab_det = json.load(open(os.path.join(DET, "labels.json"), encoding="utf-8"))["classes"]
    names = [c["en"] for c in lab_det]; name2id = {n: i for i, n in enumerate(names)}
    z = zipfile.ZipFile(os.path.join(DET, ".cache", "annotations_trainval2017.zip"))
    ann = json.loads(z.read("annotations/instances_val2017.json").decode())
    cats = {c["id"]: c["name"] for c in ann["categories"]}
    imgs = {im["id"]: im for im in ann["images"]}
    fn2id = {im["file_name"]: im["id"] for im in ann["images"]}
    anns_by = {}
    for a in ann["annotations"]:
        anns_by.setdefault(a["image_id"], []).append(a)
    os.makedirs(os.path.join(SRC, "dataset", "images"), exist_ok=True); os.makedirs(os.path.join(SRC, "dataset", "masks"), exist_ok=True)
    stats = {"schema": "xunjing.home_indoor_seg.stats/1", "source": "COCO val2017 instances_val2017.json segmentation polygons/RLE (same 699 images/split as home_indoor_det)", "class_order": names + ["background"], "ignore": 255,
             "background_id": BG, "states": "0..23=24 target classes; 24=background (not covered by any COCO annotation); 255=ignore (crowd + non-target COCO object instances)", "splits": {}}
    sanity = {"ann_area_ratio": [], "bbox_inside_frac": [], "mask_size_mismatch": 0, "n_target_anns": 0, "n_ignore_anns": 0}
    for sp in ["train", "val", "test"]:
        os.makedirs(os.path.join(SRC, "dataset", "images", sp), exist_ok=True); os.makedirs(os.path.join(SRC, "dataset", "masks", sp), exist_ok=True)
        files = split["splits"][sp]
        cnt = np.zeros(25, dtype=np.int64); ign = 0; per_img_cls = np.zeros(24, dtype=np.int64)
        for fn in files:
            iid = fn2id[fn]; im = imgs[iid]; h, w = im["height"], im["width"]
            # copy image (self-contained)
            shutil.copy2(os.path.join(DET, "dataset", "images", sp, fn), os.path.join(SRC, "dataset", "images", sp, fn))
            mask = np.full((h, w), BG, dtype=np.uint8)
            anns = anns_by.get(iid, [])
            targets = [a for a in anns if cats[a["category_id"]] in name2id and a.get("iscrowd", 0) == 0]
            targets.sort(key=lambda a: a.get("area", 0.0), reverse=True)  # large first, small occluders on top
            for a in targets:
                mi = seg_mask(a["segmentation"], h, w)
                cid = name2id[cats[a["category_id"]]]
                mask[mi > 0] = cid
                # sanity: decoded area vs ann area & bbox containment
                x, y, bw, bh = a["bbox"]; px = int(mi.sum())
                if px > 0:
                    sanity["ann_area_ratio"].append(px / max(1e-6, float(a.get("area", px))))
                    x1 = max(0, int(np.floor(x)) - 2); y1 = max(0, int(np.floor(y)) - 2); x2 = min(w, int(np.ceil(x + bw)) + 2); y2 = min(h, int(np.ceil(y + bh)) + 2)
                    inside = int((mi[y1:y2, x1:x2] > 0).sum()); sanity["bbox_inside_frac"].append(inside / px)
                    sanity["n_target_anns"] += 1
            # non-target & crowd -> ignore
            for a in anns:
                nm = cats[a["category_id"]]
                is_t = nm in name2id and a.get("iscrowd", 0) == 0
                if is_t: continue
                mi = seg_mask(a["segmentation"], h, w)
                if mi.any():
                    mask[mi > 0] = IGNORE; sanity["n_ignore_anns"] += 1
            Image.fromarray(mask, mode="L").save(os.path.join(SRC, "dataset", "masks", sp, os.path.splitext(fn)[0] + ".png"))
            cnt += np.bincount(mask.reshape(-1), minlength=256)[:25]
            ign += int((mask == IGNORE).sum())
            for c in range(24):
                if (mask == c).any(): per_img_cls[c] += 1
        labeled = int(cnt.sum()); total = labeled + ign
        stats["splits"][sp] = {"images": len(files), "pixels_total": total, "labeled_pixels": labeled, "ignore_pixels": ign, "ignore_pct": round(100.0 * ign / max(1, total), 3),
                                "pixel_counts": {names[c]: int(cnt[c]) for c in range(24)}, "background_pixels": int(cnt[BG]),
                                "class_pct_of_labeled": {names[c]: round(100.0 * cnt[c] / max(1, labeled), 3) for c in range(24)}, "background_pct_of_labeled": round(100.0 * cnt[BG] / max(1, labeled), 3),
                                "images_with_class": {names[c]: int(per_img_cls[c]) for c in range(24)}}
    # labels (25 incl background)
    labels = [{"id": c["id"], "en": c["en"], "zh": c["zh"], "color": c["color"], "coco_id": c.get("coco_id")} for c in lab_det]
    labels.append({"id": BG, "en": "background", "zh": "背景/其他", "color": "#202020", "coco_id": None, "note": "not covered by any COCO annotation (walls/floor/misc stuff); non-target COCO objects are ignore 255"})
    json.dump({"schema": "xunjing.home_indoor_seg.labels/1", "num_classes": 25, "ignore": 255, "classes": labels,
               "note": "0..23 = home_indoor_det 24 target classes (same IDs/colors as detection labels); 24 = background; 255 ignore (crowd + non-target COCO objects)."}, open(os.path.join(SRC, "labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump(split, open(os.path.join(SRC, "split.json"), "w", encoding="utf-8"), indent=1)
    # sanity
    ar = np.array(sanity["ann_area_ratio"]); bi = np.array(sanity["bbox_inside_frac"])
    stats["sanity"] = {"target_anns": sanity["n_target_anns"], "ignore_anns": sanity["n_ignore_anns"], "ann_area_ratio_median": round(float(np.median(ar)), 4), "ann_area_ratio_p10": round(float(np.percentile(ar, 10)), 4),
                       "ann_area_ratio_p90": round(float(np.percentile(ar, 90)), 4), "bbox_inside_frac_mean": round(float(bi.mean()), 5), "bbox_inside_frac_min": round(float(bi.min()), 4),
                       "note": "ann_area_ratio = decoded mask pixels / COCO segmentation area (occlusion/overlap may reduce); bbox_inside = decoded pixels inside COCO bbox+2px; mask sizes equal image sizes."}
    json.dump(stats, open(os.path.join(SRC, "seg_stats.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[stats] sizes {stats['splits']['train']['images']}/{stats['splits']['val']['images']}/{stats['splits']['test']['images']} total {time.time()-t0:.1f}s")
    for sp in ["train", "val", "test"]:
        s = stats["splits"][sp]; print(f"[{sp}] labeled={s['labeled_pixels']/1e6:.2f}M ignore={s['ignore_pct']}% bg={s['background_pct_of_labeled']}% ; missing classes:", [names[c] for c in range(24) if s['pixel_counts'][names[c]] == 0], "; min px:", min(s['pixel_counts'].values()))
    print("[sanity]", stats["sanity"])
    print("[train class pct]:", {k: v for k, v in stats["splits"]["train"]["class_pct_of_labeled"].items()})
    # contact sheet: 8 test images RGB | GT
    try:
        picks = split["splits"]["test"][:8]
        # choose a few varied: first 8 include 540502 etc; add some with more classes
        gt_g = json.load(open(os.path.join(DET, "gt.json"), encoding="utf-8"))["splits"]["test"]
        score = sorted(gt_g, key=lambda im: (-len(set(b["en"] for b in im["boxes"])), -len(im["boxes"])))
        picks = [im["file"] for im in score[:8]]
        W, H = 560, 420; sheet = Image.new("RGB", (2 * W, len(picks) * (H + 24)), (18, 18, 18)); dr = ImageDraw.Draw(sheet)
        for k, fn in enumerate(picks):
            im = Image.open(os.path.join(SRC, "dataset", "images", "test", fn)).convert("RGB"); im = im.resize((W, H))
            m = np.array(Image.open(os.path.join(SRC, "dataset", "masks", "test", os.path.splitext(fn)[0] + ".png")))
            col = np.zeros((m.shape[0], m.shape[1], 3), np.uint8); col[m == BG] = (32, 32, 32); col[m == IGNORE] = (230, 30, 30)
            for c in range(24):
                rgb = tuple(int(labels[c]["color"][i:i + 2], 16) for i in (1, 3, 5)); col[m == c] = rgb
            colim = Image.fromarray(col).resize((W, H), Image.NEAREST)
            y0 = k * (H + 24); dr.text((6, y0 + 5), f"COCO {fn} — test: RGB | GT (24 classes + bg; red=ignore)", fill=(255, 255, 255))
            sheet.paste(im, (0, y0 + 24)); sheet.paste(colim, (W, y0 + 24))
        sheet.save(os.path.join(SRC, "contact_sheet_gt.jpg"), quality=88)
        print("[contact] wrote contact_sheet_gt.jpg")
    except Exception as e:
        print("[contact] skipped:", repr(e))


if __name__ == "__main__":
    main()
