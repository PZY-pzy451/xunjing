#!/usr/bin/env python3
"""Train lightweight UNetSmall on real COCO val2017 home-indoor 24-class + background semantic GT (task-50).
Input 320x240 RGB, ImageNet mean/std; output 25 classes (0..23 target, 24 background); ignore 255.
Held-out test 106 images: full-res (original COCO image size, bilinear-upsampled probs -> argmax) metrics:
  - mIoU_all25 (incl background), mIoU_target24 (foreground only, average over 24 target classes), per-class IoU, pixel acc, per-frame.
CPU only; from scratch. Run: venv python scripts/train_seg_home.py --epochs 16 --threads 8
"""
import argparse, gc, json, os, random, sys, time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image
from torch.utils.data import DataLoader

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src"))
from models import build_model  # noqa: E402
from dataset import HomeSegDataset, load_labels, load_split, find_image, find_mask, load_mask, preprocess_image  # noqa: E402

NUM_CLASSES = 25
BG = 24
IGNORE = 255


def seed_all(seed):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)


def confusion_matrix(pred, gt, num_classes=NUM_CLASSES):
    p = pred.reshape(-1).astype(np.int64); g = gt.reshape(-1).astype(np.int64)
    valid = (g >= 0) & (g < num_classes)
    return np.bincount(g[valid] * num_classes + p[valid], minlength=num_classes * num_classes).reshape(num_classes, num_classes)


def iou_from_conf(conf):
    tp = np.diag(conf).astype(np.float64); fp = conf.sum(0) - tp; fn = conf.sum(1) - tp
    denom = tp + fp + fn; present = conf.sum(1) > 0
    return np.where(denom > 0, tp / np.maximum(denom, 1), np.nan), present


def metrics_from_conf(conf, class_names):
    iou, present = iou_from_conf(conf)
    target_present = present[:24]
    out = {"num_pixels": int(conf.sum()), "pixel_accuracy": float(np.diag(conf).sum() / max(1, conf.sum())),
           "miou_present_all25": float(np.nanmean(iou[present])) if present.any() else 0.0, "num_classes_present": int(present.sum()),
           "miou_target24": float(np.nanmean(iou[:24][target_present])) if target_present.any() else 0.0,
           "bg_iou": float(iou[BG]) if not np.isnan(iou[BG]) else None, "per_class": {}}
    for c in range(NUM_CLASSES):
        out["per_class"][class_names[c]] = {"iou": None if np.isnan(iou[c]) else float(iou[c]), "gt_pixels": int(conf[c].sum()), "pred_pixels": int(conf[:, c].sum()), "present": bool(present[c])}
    out["confusion_matrix"] = conf.astype(int).tolist(); out["class_names"] = class_names
    w = conf.sum(1).astype(np.float64); w = w / max(1.0, w.sum()); out["fwiou"] = float(np.nansum(iou * w))
    return out


def dice_loss(logits, target, num_classes=NUM_CLASSES, ignore=IGNORE):
    probs = torch.softmax(logits, dim=1); valid = target != ignore
    t = target.clone(); t[~valid] = 0
    onehot = F.one_hot(t, num_classes).permute(0, 3, 1, 2).float() * valid.unsqueeze(1).float()
    probs = probs * valid.unsqueeze(1).float(); dims = (0, 2, 3)
    inter = (probs * onehot).sum(dims); denom = probs.sum(dims) + onehot.sum(dims)
    dice = (2 * inter + 1.0) / (denom + 1.0); pres = onehot.sum(dims) > 0
    return (1.0 - dice[pres].mean()) if pres.any() else probs.sum() * 0.0


@torch.no_grad()
def eval_set(model, loader):
    model.eval(); conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64); n = 0
    for _, x, m in loader:
        pred = model(x).argmax(1).cpu().numpy().astype(np.uint8)
        conf += confusion_matrix(pred, m.numpy()); n += len(pred)
    return conf, n


@torch.no_grad()
def evaluate_full(model, data_root, files, size, save_preds=False, split="test"):
    model.eval(); conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64); recs = []; preds = {}
    for fn in files:
        ip = find_image(data_root, split, fn); mp = find_mask(data_root, split, fn)
        img = Image.open(ip).convert("RGB"); gt = load_mask(mp)
        x = torch.from_numpy(preprocess_image(img, size)).unsqueeze(0)
        up = F.interpolate(model(x), size=(gt.shape[0], gt.shape[1]), mode="bilinear", align_corners=False)
        pred = torch.softmax(up, dim=1)[0].argmax(0).numpy().astype(np.uint8)
        c = confusion_matrix(pred, gt); conf += c
        iou, present = iou_from_conf(c)
        recs.append({"file": fn, "h": int(gt.shape[0]), "w": int(gt.shape[1]), "pixel_accuracy": float(np.diag(c).sum() / max(1, c.sum())),
                     "miou_all_present": float(np.nanmean(iou[present])) if present.any() else None,
                     "miou_target24_present": float(np.nanmean(iou[:24][present[:24]])) if present[:24].any() else None})
        if save_preds: preds[fn] = pred
    return conf, recs, preds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-root", default=SRC)
    ap.add_argument("--out-dir", default=os.path.join(SRC, "results", "unet_small_home"))
    ap.add_argument("--arch", default="unet"); ap.add_argument("--base", type=int, default=16)
    ap.add_argument("--epochs", type=int, default=16); ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=2e-3); ap.add_argument("--weight-decay", type=float, default=1e-4)
    ap.add_argument("--seed", type=int, default=20261229); ap.add_argument("--size", nargs=2, type=int, default=[320, 240])
    ap.add_argument("--threads", type=int, default=8); ap.add_argument("--dice-weight", type=float, default=0.5)
    ap.add_argument("--bg-weight", type=float, default=0.15, help="CE class weight for background (default 0.15 to avoid all-background collapse)")
    ap.add_argument("--max-train", type=int, default=0); ap.add_argument("--max-val", type=int, default=0); ap.add_argument("--max-test", type=int, default=0)
    ap.add_argument("--smoke", action="store_true")
    args = ap.parse_args()
    torch.set_num_threads(args.threads if args.threads > 0 else min(8, os.cpu_count() or 4))
    seed_all(args.seed); os.makedirs(args.out_dir, exist_ok=True); size = (args.size[0], args.size[1])
    labels = load_labels(args.data_root); class_names = [labels[c]["en"] for c in range(NUM_CLASSES)]
    split = load_split(args.data_root)
    ds_tr = HomeSegDataset(args.data_root, "train", size=size, augment=True, seed=args.seed, max_items=args.max_train or None)
    ds_va = HomeSegDataset(args.data_root, "val", size=size, augment=False, seed=args.seed + 1, max_items=args.max_val or None)
    ds_te = HomeSegDataset(args.data_root, "test", size=size, augment=False, seed=args.seed + 2, max_items=args.max_test or None)
    if args.smoke:
        args.epochs = 1; ds_tr.samples = ds_tr.samples[:12]; ds_va.samples = ds_va.samples[:4]; ds_te.samples = ds_te.samples[:4]
    print(f"[data] root={args.data_root} sizes train={len(ds_tr)} val={len(ds_va)} test={len(ds_te)}; classes={len(class_names)} (24 target + background)")
    cnt = np.zeros(NUM_CLASSES, dtype=np.int64)
    for fn, _, mp in ds_tr.samples:
        m = load_mask(mp); cnt += np.bincount(m.reshape(-1), minlength=256)[:NUM_CLASSES]
    # target-class weights from target-only frequencies (so rare classes dominate), background weight set low (--bg-weight)
    tfreq = cnt[:24] / max(1, cnt[:24].sum()); wt = 1.0 / np.sqrt(tfreq + 1e-8); wt = wt / wt.mean(); wt = np.clip(wt, 0.5, 5.0)
    w = np.concatenate([wt, [float(args.bg_weight)]]).astype(np.float32)
    print("[data] train pixel counts:", {class_names[c]: int(cnt[c]) for c in range(NUM_CLASSES)})
    print("[data] class weights:", {class_names[c]: round(float(w[c]), 2) for c in range(NUM_CLASSES)})
    json.dump({"train": ds_tr.files, "val": ds_va.files, "test": ds_te.files}, open(os.path.join(args.out_dir, "split_used.json"), "w"), indent=1)
    g = torch.Generator(); g.manual_seed(args.seed)
    dl_tr = DataLoader(ds_tr, batch_size=args.batch, shuffle=True, num_workers=0, generator=g)
    dl_va = DataLoader(ds_va, batch_size=args.batch, shuffle=False, num_workers=0)
    dl_te = DataLoader(ds_te, batch_size=args.batch, shuffle=False, num_workers=0)
    model = build_model(args.arch, NUM_CLASSES, base=args.base, pretrained=False)
    nparams = sum(p.numel() for p in model.parameters()); print(f"[model] arch={args.arch} base={args.base} params={nparams:,} ({nparams*4/1e6:.2f} MB fp32)")
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs, eta_min=args.lr * 0.05)
    ce = nn.CrossEntropyLoss(weight=torch.tensor(w), label_smoothing=0.03, ignore_index=IGNORE)
    history = []; best = {"miou": -1.0, "epoch": -1}

    def save_best():
        ck = {"arch": args.arch, "base": args.base, "num_classes": NUM_CLASSES, "size": list(size), "class_names": class_names, "state_dict": best["state"], "best_epoch": best["epoch"], "best_val_miou": best["miou"], "args": vars(args)}
        torch.save(ck, os.path.join(args.out_dir, "best.pt"))
    t_start = time.time()
    for epoch in range(1, args.epochs + 1):
        model.train(); te = time.time(); loss_sum = 0.0; nb = 0
        for _, x, m in dl_tr:
            opt.zero_grad(); logits = model(x); loss = ce(logits, m)
            if args.dice_weight > 0: loss = loss + args.dice_weight * dice_loss(logits, m)
            loss.backward(); torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0); opt.step(); loss_sum += float(loss.item()); nb += 1
        sched.step(); conf_va, _ = eval_set(model, dl_va); m_va = metrics_from_conf(conf_va, class_names); dur = time.time() - te
        rec = {"epoch": epoch, "train_loss": round(loss_sum / max(1, nb), 4), "val_miou_all25": round(m_va["miou_present_all25"], 4), "val_miou_target24": round(m_va["miou_target24"], 4),
               "val_pixel_accuracy": round(m_va["pixel_accuracy"], 4), "val_bg_iou": None if m_va["bg_iou"] is None else round(m_va["bg_iou"], 4),
               "val_per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in m_va["per_class"].items()}, "lr": round(opt.param_groups[0]["lr"], 6), "epoch_s": round(dur, 2)}
        history.append(rec); improved = m_va["miou_target24"] > best["miou"]
        if improved:
            best = {"miou": m_va["miou_target24"], "epoch": epoch, "val": m_va, "state": {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}}; save_best()
        print(f"[epoch {epoch:02d}/{args.epochs}] loss={rec['train_loss']:.4f} val_mIoU_all25={rec['val_miou_all25']:.4f} val_mIoU_fg24={rec['val_miou_target24']:.4f} val_acc={rec['val_pixel_accuracy']:.4f} bgIoU={rec['val_bg_iou']} {'*' if improved else ''} ({dur:.1f}s)", flush=True)
        json.dump({"args": vars(args), "class_names": class_names, "class_weights": {class_names[c]: float(w[c]) for c in range(NUM_CLASSES)}, "history": history, "best_epoch": best["epoch"], "best_val_miou_target24": best["miou"]}, open(os.path.join(args.out_dir, "history.json"), "w"), indent=1)
        gc.collect()
    train_time = time.time() - t_start; print(f"[train] done in {train_time:.1f}s; best epoch {best['epoch']} val mIoU_target24 {best['miou']:.4f}", flush=True)
    ckpt = {"arch": args.arch, "base": args.base, "num_classes": NUM_CLASSES, "size": list(size), "class_names": class_names, "state_dict": best["state"], "best_epoch": best["epoch"], "best_val_miou": best["miou"], "args": vars(args)}
    torch.save(ckpt, os.path.join(args.out_dir, "best.pt"))
    model.load_state_dict(best["state"]); model.eval()
    conf_va, _ = eval_set(model, dl_va); val_resized = metrics_from_conf(conf_va, class_names)
    conf_te_resized, _ = eval_set(model, dl_te); test_resized = metrics_from_conf(conf_te_resized, class_names)
    conf_full, per_frame, preds = evaluate_full(model, args.data_root, ds_te.files, size, save_preds=True)
    test_full = metrics_from_conf(conf_full, class_names)
    conf_val_full, per_frame_val, _ = evaluate_full(model, args.data_root, ds_va.files, size, save_preds=False, split="val")
    val_full = metrics_from_conf(conf_val_full, class_names)
    t_lat = []
    with torch.no_grad():
        for _ in range(12):
            x = torch.randn(1, 3, size[1], size[0]); t0 = time.time(); model(x); t_lat.append((time.time() - t0) * 1000)
    lat = {"mean_ms": float(np.mean(t_lat)), "median_ms": float(np.median(t_lat)), "threads": torch.get_num_threads()}
    if preds:
        np.savez_compressed(os.path.join(args.out_dir, "test_predictions.npz"), **{f"pred_{i}": v for i, v in enumerate(preds.values())}, files=np.array(list(preds.keys())))
    metrics = {"schema": "xunjing.home_indoor_seg.metrics/1", "task": "task-50", "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
               "data_root": args.data_root, "data_source": "COCO val2017 instances segmentation polygons/RLE -> real semantic GT (24 home-indoor classes + background 24; ignore 255=crowd+non-target COCO objects); same 699 images & split as home_indoor_det",
               "arch": args.arch, "base": args.base, "params": nparams, "model_fp32_mb": round(nparams * 4 / 1e6, 2), "train_size_wh": list(size),
               "split_counts": {"train": len(ds_tr), "val": len(ds_va), "test": len(ds_te)}, "class_names": class_names,
               "class_weights": {class_names[c]: float(w[c]) for c in range(NUM_CLASSES)}, "class_pixel_counts_train_fullres": {class_names[c]: int(cnt[c]) for c in range(NUM_CLASSES)},
               "hyperparams": {"epochs": args.epochs, "batch": args.batch, "lr": args.lr, "weight_decay": args.weight_decay, "seed": args.seed, "threads": args.threads, "loss": f"CE(weight, label_smoothing .03, ignore 255) + {args.dice_weight} * soft multiclass Dice", "optimizer": "AdamW + cosine", "augment": "random crop-scale 0.82-1.0, hflip .5, color jitter, Gaussian noise(sigma2), resize 320x240", "pretrained": False},
               "train_time_s": round(train_time, 1), "best_epoch": best["epoch"], "best_val_miou_target24": round(best["miou"], 4),
               "val_resized": val_resized, "val_full": val_full, "test_resized": test_resized, "test_full": test_full, "test_per_frame_full": per_frame, "test_inference_torch_cpu_ms": lat,
               "notes": ["Real COCO val2017 segmentation polygons/RLE (not hand-drawn); 24-class subset + background; non-target COCO objects and crowd = ignore 255; background = pixels not covered by any COCO annotation (walls/floor/misc stuff).",
                         "mIoU_target24 averages IoU over the 24 target classes (all present in test); mIoU_present_all25 includes background; pixel_accuracy ignores 255. Background ~66.7% of labeled test pixels; target objects concentrated/small.",
                         "Same 699 images and split as home_indoor_det (COCO val2017 heuristic indoor subset; not a new home dataset; may include retail/display interiors); no person/pets/vehicles classes; no depth/3D; polygon GT not hand-refined; masks at original COCO image sizes."]}
    json.dump(metrics, open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[eval] TEST full: mIoU_all25={test_full['miou_present_all25']:.4f} mIoU_target24={test_full['miou_target24']:.4f} acc={test_full['pixel_accuracy']:.4f} bgIoU={test_full['bg_iou']:.4f}", flush=True)
    print("[eval] per-class IoU (full test):", {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in test_full["per_class"].items()}, flush=True)
    print(f"[eval] torch CPU latency {lat['mean_ms']:.1f} ms/img ({size[0]}x{size[1]}, {torch.get_num_threads()} threads)", flush=True); print("[done]", args.out_dir, flush=True)


if __name__ == "__main__":
    main()
