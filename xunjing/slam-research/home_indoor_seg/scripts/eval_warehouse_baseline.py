#!/usr/bin/env python3
"""Cross-domain baseline: warehouse UNet (Isaac P0 7-class: floor/wall/ceiling/shelf/pallet/carton/other)
evaluated zero-shot on the real COCO home-indoor test GT (25 classes: 24 targets + background 24; ignore 255).
Class spaces are disjoint, so the honest comparison is:
  (a) naive all-warehouse-classes -> background: target-class IoU = 0, bg IoU, mIoU_all25 = bgIoU/25;
  (b) generic binary "non-stuff foreground" (warehouse shelf/pallet/carton/other vs home any target class) IoU/acc;
  (c) raw warehouse prediction distribution on home pixels (shows domain mismatch).
Outputs results/eval/warehouse_unet_crossdomain.json.
"""
import json, os, sys, time
import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WS = os.path.join(os.path.dirname(SRC), "warehouse_semantic")
sys.path.insert(0, os.path.join(WS, "src")); sys.path.insert(0, os.path.join(SRC, "src"))
from models import build_model  # noqa: E402
from dataset import load_split, find_image, find_mask, load_mask, preprocess_image  # noqa: E402


@torch.no_grad()
def main():
    torch.set_num_threads(4)
    ck = torch.load(os.path.join(WS, "results", "unet_small_rl", "best.pt"), map_location="cpu", weights_only=False)
    net = build_model(ck["arch"], ck.get("num_classes", 7), base=ck["base"], pretrained=False); net.load_state_dict(ck["state_dict"]); net.eval()
    wnames = ck.get("class_names") or ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]
    size = tuple(ck.get("size", [320, 240]))
    files = load_split(SRC)["test"]
    conf_allbg = np.zeros((25, 25), dtype=np.int64)
    raw_counts = np.zeros(len(wnames), dtype=np.int64)
    bin_tp = bin_fp = bin_fn = bin_tn = 0
    t0 = time.time()
    for fn in files:
        ip = find_image(SRC, "test", fn); mp = find_mask(SRC, "test", fn)
        img = Image.open(ip).convert("RGB"); gt = load_mask(mp)
        x = torch.from_numpy(preprocess_image(img, size)).unsqueeze(0)
        logits = net(x); up = F.interpolate(logits, size=(gt.shape[0], gt.shape[1]), mode="bilinear", align_corners=False)
        wp = up[0].argmax(0).numpy().astype(np.int64)  # warehouse 7-class argmax
        valid = gt != 255
        # raw counts on labeled home pixels
        raw_counts += np.bincount(wp[valid], minlength=len(wnames))
        # (a) naive all warehouse classes -> background class 24
        pred_bg = np.full_like(gt, 24, dtype=np.uint8)
        conf_allbg += np.bincount(gt[valid].astype(np.int64) * 25 + pred_bg[valid].astype(np.int64), minlength=625).reshape(25, 25)
        # (b) binary non-stuff foreground: warehouse {shelf,pallet,carton,other} vs home target any (0..23)
        wf = wp >= 3; hf = (gt < 24)
        bin_tp += int((wf & hf & valid).sum()); bin_fp += int((wf & ~hf & valid).sum()); bin_fn += int((~wf & hf & valid).sum()); bin_tn += int((~wf & ~hf & valid).sum())
    tp = np.diag(conf_allbg).astype(float); den = conf_allbg.sum(0) + conf_allbg.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan)
    pres = conf_allbg.sum(1) > 0
    miou25 = float(np.nanmean(iou[pres])); bg_iou = float(iou[24]); acc = float(tp.sum() / max(1, conf_allbg.sum()))
    fg_iou = bin_tp / max(1, bin_tp + bin_fp + bin_fn); fg_prec = bin_tp / max(1, bin_tp + bin_fp); fg_rec = bin_tp / max(1, bin_tp + bin_fn)
    tot = int(raw_counts.sum())
    res = {"schema": "xunjing.home_indoor_seg.crossdomain_baseline/1", "task": "task-50",
           "baseline": "warehouse_semantic UNetSmall (trained on Isaac P0 synthetic 7 classes: floor/wall/ceiling/shelf/pallet/carton/other; best.pt from results/unet_small_rl)", "baseline_weights": os.path.join("warehouse_semantic", "results", "unet_small_rl", "best.pt"),
           "target": "COCO val2017 home-indoor test 106 images, 25-class GT (24 targets 0..23 + background 24; ignore 255)",
           "class_spaces_disjoint": True, "n_images": len(files), "seconds": round(time.time() - t0, 1),
           "naive_all_to_background": {"miou_all25": round(miou25, 4), "miou_target24": 0.0, "bg_iou": round(bg_iou, 4), "pixel_accuracy": round(acc, 4),
                                        "note": "all 7 warehouse class predictions mapped to background 24 (best-case background-only mapping); no home target class can be predicted -> target IoU = 0; mIoU_all25 = bgIoU/25"},
           "binary_nonstuff_foreground": {"warehouse_foreground_classes": ["shelf", "pallet", "carton", "other"], "home_foreground": "any of 24 target classes (gt<24), ignore 255 excluded", "iou": round(fg_iou, 4), "precision": round(fg_prec, 4), "recall": round(fg_rec, 4), "note": "generic object-vs-stuff cross-domain proxy; not a class-correct segmentation"},
           "warehouse_pred_distribution_on_home_labeled_pixels": {wnames[i]: round(float(raw_counts[i]) / max(1, tot), 4) for i in range(len(wnames))},
           "conclusion": "Warehouse UNet cannot produce the 24 home classes (disjoint label space): zero-shot target mIoU 0, naive all->bg mIoU25 ~0.027 (bg IoU ~0.666); binary non-stuff foreground IoU low. This is the expected cross-domain baseline; home UNet is trained on real COCO home GT."}
    os.makedirs(os.path.join(SRC, "results", "eval"), exist_ok=True)
    json.dump(res, open(os.path.join(SRC, "results", "eval", "warehouse_unet_crossdomain.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(json.dumps({k: res[k] for k in ["naive_all_to_background", "binary_nonstuff_foreground", "warehouse_pred_distribution_on_home_labeled_pixels", "seconds"]}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
