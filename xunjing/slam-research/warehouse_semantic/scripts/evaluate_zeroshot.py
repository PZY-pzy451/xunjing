#!/usr/bin/env python3
"""Zero-shot baseline: unfine-tuned COCO-320 / OIV7-416 detectors on P0 test frames -> mapped boxes -> raster masks.

Honest comparison: neither COCO nor OIV7 was trained for warehouse classes.
  * COCO-80 has no floor/wall/ceiling/shelf/pallet/carton class -> no defensible mapping; only raw detections reported (mIoU not meaningful=0).
  * OIV7-601 mapped conservatively: Shelf/Bookcase/Cabinetry/Cupboard/Wardrobe/Bathroom cabinet -> shelf(3);
    Box -> carton(5); Door/Lamp/Light bulb/Light switch/Stop sign/Traffic sign -> other(6).
    floor(0)/wall(1)/ceiling(2)/pallet(4) have no OIV7 equivalent -> no prediction (IoU 0).
  * Uncovered pixels are assigned to class 6 "other" (unknown/other) for a complete prediction map; clearly optimistic for "other" but
    all other classes remain 0/tiny.
Writes results/zeroshot/{det_*.json,metrics.json,contact_sheet.jpg}.
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
XUNJING = os.path.dirname(RESEARCH)
sys.path.insert(0, os.path.join(SRC, "src"))
from dataset import load_labels, load_split, find_image, find_mask, load_mask  # noqa: E402

W, H = 640, 480
NUM = 7
FONT = r"C:\Windows\Fonts\msyh.ttc"


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


OIV_SHELF = {"shelf", "bookcase", "cabinetry", "cupboard", "wardrobe", "bathroom cabinet", "filing cabinet", "chest of drawers", "cabinet"}
OIV_CARTON = {"box", "carton"}
OIV_OTHER = {"door", "lamp", "light bulb", "light switch", "stop sign", "traffic sign", "door handle"}


def map_oiv(name):
    n = (name or "").strip().lower()
    if n in OIV_SHELF:
        return 3
    if n in OIV_CARTON:
        return 5
    if n in OIV_OTHER:
        return 6
    return None


def conf_iou(conf):
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp
    iou = np.where(conf.sum(1) > 0, tp / np.maximum(den, 1e-9), np.nan)
    return iou


def metrics(conf, names):
    iou = conf_iou(conf); present = conf.sum(1) > 0
    return {"pixel_accuracy": float(np.diag(conf).sum() / max(1, conf.sum())), "miou_present": float(np.nanmean(iou[present])) if present.any() else 0.0,
            "per_class": {names[c]: {"iou": None if np.isnan(iou[c]) else round(float(iou[c]), 4), "gt_pixels": int(conf[c].sum()), "pred_pixels": int(conf[:, c].sum())} for c in range(NUM)},
            "confusion_matrix": conf.astype(int).tolist(), "class_names": names}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-root", default=os.path.join(RESEARCH, "isaac_semantic"))
    ap.add_argument("--run-detections", action="store_true", help="run yolo_cli via WSL (otherwise reuse det_*.json)")
    args = ap.parse_args()
    out = os.path.join(SRC, "results", "zeroshot"); os.makedirs(out, exist_ok=True)
    labels = load_labels(args.data_root); names = [labels[c]["en"] for c in range(NUM)]; split = load_split(args.data_root)
    test_ids = split["test"]
    img_dir = os.path.join(args.data_root, "data", "images", "cam0")
    if not os.path.isdir(img_dir):
        img_dir = os.path.join(args.data_root, "images", "cam0")
    if args.run_detections:
        imgs = ",".join(os.path.join(img_dir, f"{i:06d}.png") for i in test_ids).replace("\\", "/")
        wsl_imgs = "/mnt/d/" + imgs[3:] if imgs.lower().startswith("d:/") else imgs
        v3 = "/mnt/d/视觉仓储/xunjing/slam-research/semantic_mvp_v3"
        cmd = (f"cd {v3} && ./build/yolo_cli predict --model ../semantic_mvp/models/yolov8n-320.onnx --size 320 --images '{wsl_imgs}' "
               f"--conf 0.35 --iou 0.45 --max-det 50 --filter all --out ../warehouse_semantic/results/zeroshot/det_coco320.json > ../warehouse_semantic/results/zeroshot/det_coco320.log 2>&1; "
               f"echo COCO_EXIT=$?; "
               f"./build/yolo_cli predict --model models/yolov8n-oiv7-416.onnx --size 416 --images '{wsl_imgs}' "
               f"--conf 0.25 --iou 0.45 --max-det 50 --filter all --out ../warehouse_semantic/results/zeroshot/det_oiv7416.json > ../warehouse_semantic/results/zeroshot/det_oiv7416.log 2>&1; echo OIV7_EXIT=$?")
        r = subprocess.run(["wsl.exe", "-d", "Codex-Calib-Noetic-20261109", "--", "bash", "-lc", cmd], capture_output=True, text=True, timeout=240)
        print(r.stdout[-300:], r.stderr[-300:])
    res = {"schema": "xunjing.warehouse_semantic.zeroshot/1", "data_root": args.data_root, "test_ids": test_ids, "class_names": names,
           "mapping": {"oiv7_to_warehouse": {"shelf": sorted(OIV_SHELF), "carton": sorted(OIV_CARTON), "other": sorted(OIV_OTHER), "no_equivalent": ["floor", "wall", "ceiling", "pallet"]},
                       "coco": "no COCO-80 class maps defensibly to warehouse classes (raw detections only; mIoU=0 by construction)",
                       "uncovered_pixels": "assigned to class 'other' (6) for a complete map"},
           "models": {}}
    conf_by_model = {}
    for model, fn, mapper in [("coco320", "det_coco320.json", lambda n: None), ("oiv7416", "det_oiv7416.json", map_oiv)]:
        p = os.path.join(out, fn)
        if not os.path.exists(p):
            print("missing", p); continue
        d = json.load(open(p, encoding="utf-8"))
        conf = np.zeros((NUM, NUM), dtype=np.int64); raw_counts = {}; mapped_counts = {}; saved_masks = {}
        for im in d["images"]:
            fr = int(os.path.basename(im["file"]).split(".")[0])
            if fr not in test_ids:
                continue
            pred = np.full((H, W), 6, dtype=np.uint8)  # uncovered -> other
            for det in im["detections"]:
                nm = det["label_en"]; raw_counts[nm] = raw_counts.get(nm, 0) + 1
                cls = mapper(nm)
                if cls is None:
                    continue
                mapped_counts[names[cls]] = mapped_counts.get(names[cls], 0) + 1
                x1, y1, x2, y2 = [int(round(float(det[k]))) for k in ("x1", "y1", "x2", "y2")]
                x1 = max(0, x1); y1 = max(0, y1); x2 = min(W, x2); y2 = min(H, y2)
                if x2 > x1 and y2 > y1:
                    pred[y1:y2, x1:x2] = cls
            gt = load_mask(find_mask(args.data_root, "test", fr))
            g = gt.reshape(-1).astype(np.int64); pr = pred.reshape(-1).astype(np.int64); valid = (g >= 0) & (g < NUM)
            conf += np.bincount(g[valid] * NUM + pr[valid], minlength=NUM * NUM).reshape(NUM, NUM)
            saved_masks[str(fr)] = pred
        m = metrics(conf, names)
        m.update({"raw_detection_counts": raw_counts, "mapped_detection_counts": mapped_counts, "test_frames": len(test_ids)})
        res["models"][model] = m
        conf_by_model[model] = saved_masks
        print(f"[zeroshot] {model}: raw={raw_counts}; mapped={mapped_counts}; mIoU={m['miou_present']:.4f}; per-class IoU=" +
              str({k: v["iou"] for k, v in m["per_class"].items()}))
    json.dump(res, open(os.path.join(out, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # contact sheet for oiv7416: RGB | GT | zero-shot pred (mapped boxes) for 4 frames
    picks = test_ids[::max(1, len(test_ids) // 4)][:4]
    pal = np.array([labels[c]["rgb"] for c in range(NUM)], dtype=np.uint8)
    rows = []
    for fr in picks:
        rgb = Image.open(find_image(args.data_root, fr)).convert("RGB")
        gtm = load_mask(find_mask(args.data_root, "test", fr)); gtm = np.where(gtm < NUM, gtm, 6)
        gt = np.array(Image.fromarray(pal[gtm].astype(np.uint8)))
        gt_im = Image.fromarray(gt)
        row = Image.new("RGB", (W * 3, H + 24), (11, 17, 24))
        row.paste(rgb, (0, 24)); row.paste(gt_im, (W, 24))
        if "oiv7416" in conf_by_model:
            row.paste(Image.fromarray(pal[conf_by_model["oiv7416"][str(fr)]].astype(np.uint8)), (2 * W, 24))
            caps = [f"test frame {fr:03d} RGB", "GT semantic mask", "zero-shot OIV7-416 mapped boxes (uncovered=other)"]
        else:
            caps = [f"test frame {fr:03d} RGB", "GT semantic mask", "no zero-shot data"]
        for j, c in enumerate(caps):
            ImageDraw.Draw(row).text((j * W + 6, 4), c, font=font(14), fill=(238, 243, 250))
        rows.append(row)
    sheet = Image.new("RGB", (W * 3, (H + 24) * len(rows)), (11, 17, 24))
    for i, r in enumerate(rows): sheet.paste(r, (0, i * (H + 24)))
    sheet.save(os.path.join(out, "contact_sheet.jpg"), quality=90)


if __name__ == "__main__":
    main()
