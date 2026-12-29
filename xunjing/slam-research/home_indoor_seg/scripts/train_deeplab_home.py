#!/usr/bin/env python3
"""Quick pretrained transfer attempt (lead suggestion): torchvision DeepLabV3-MobileNetV3-Large (COCO/VOC weights, 21 classes)
-> load encoder/ASPP/decoder into 25-class head (0..23 targets + 24 background; ignore 255); freeze backbone; fine-tune head
on real COCO home-indoor 24+background GT (same 489/104/106 split). CPU timebox; 320x240 or 256x192.
Saves results to results/deeplab_home (best.pt, history.json, metrics.json, test_predictions.npz).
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
from dataset import HomeSegDataset, load_labels, load_split, find_image, find_mask, load_mask, preprocess_image  # noqa: E402

NUM_CLASSES = 25; IGNORE = 255; BG = 24


def seed_all(seed):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)


def confusion_matrix(pred, gt, num_classes=NUM_CLASSES):
    p = pred.reshape(-1).astype(np.int64); g = gt.reshape(-1).astype(np.int64); valid = (g >= 0) & (g < num_classes)
    return np.bincount(g[valid] * num_classes + p[valid], minlength=num_classes * num_classes).reshape(num_classes, num_classes)


def metrics_from_conf(conf, cn):
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan); pres = conf.sum(1) > 0
    out = {"num_pixels": int(conf.sum()), "pixel_accuracy": float(tp.sum() / max(1, conf.sum())), "miou_present_all25": float(np.nanmean(iou[pres])) if pres.any() else 0.0,
           "miou_target24": float(np.nanmean(iou[:24][pres[:24]])) if pres[:24].any() else 0.0, "bg_iou": float(iou[24]) if not np.isnan(iou[24]) else None,
           "per_class": {cn[c]: {"iou": None if np.isnan(iou[c]) else float(iou[c]), "gt_pixels": int(conf[c].sum()), "pred_pixels": int(conf[:, c].sum()), "present": bool(pres[c])} for c in range(NUM_CLASSES)},
           "confusion_matrix": conf.astype(int).tolist(), "class_names": cn}
    w = conf.sum(1).astype(float); w = w / max(1.0, w.sum()); out["fwiou"] = float(np.nansum(iou * w)); return out


def dice_loss(logits, target, num_classes=NUM_CLASSES, ignore=IGNORE):
    probs = torch.softmax(logits, dim=1); valid = target != ignore; t = target.clone(); t[~valid] = 0
    onehot = F.one_hot(t, num_classes).permute(0, 3, 1, 2).float() * valid.unsqueeze(1).float(); probs = probs * valid.unsqueeze(1).float(); dims = (0, 2, 3)
    inter = (probs * onehot).sum(dims); denom = probs.sum(dims) + onehot.sum(dims); dice = (2 * inter + 1.0) / (denom + 1.0); pres = onehot.sum(dims) > 0
    return (1.0 - dice[pres].mean()) if pres.any() else probs.sum() * 0.0


def forward_logits(model, x):
    o = model(x); return o["out"] if isinstance(o, dict) else o


@torch.no_grad()
def eval_set(model, loader):
    model.eval(); conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    for _, x, m in loader:
        pred = forward_logits(model, x).argmax(1).cpu().numpy().astype(np.uint8); conf += confusion_matrix(pred, m.numpy())
    return conf


@torch.no_grad()
def evaluate_full(model, files, size, save_preds=False):
    model.eval(); conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64); recs = []; preds = {}
    for fn in files:
        img = Image.open(find_image(SRC, "test", fn)).convert("RGB"); gt = load_mask(find_mask(SRC, "test", fn))
        x = torch.from_numpy(preprocess_image(img, size)).unsqueeze(0); out = forward_logits(model, x)
        up = F.interpolate(out, size=(gt.shape[0], gt.shape[1]), mode="bilinear", align_corners=False)
        pred = torch.softmax(up, dim=1)[0].argmax(0).numpy().astype(np.uint8); c = confusion_matrix(pred, gt); conf += c
        tp = np.diag(c).astype(float); den = c.sum(0) + c.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan); pres = c.sum(1) > 0
        recs.append({"file": fn, "h": int(gt.shape[0]), "w": int(gt.shape[1]), "pixel_accuracy": float(tp.sum() / max(1, c.sum())), "miou_all_present": float(np.nanmean(iou[pres])) if pres.any() else None, "miou_target24_present": float(np.nanmean(iou[:24][pres[:24]])) if pres[:24].any() else None})
        if save_preds: preds[fn] = pred
    return conf, recs, preds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=os.path.join(SRC, "results", "deeplab_home"))
    ap.add_argument("--weights", default=os.path.join(SRC, "models", "pretrained", "deeplabv3_mobilenet_v3_large_coco_voc.pth"))
    ap.add_argument("--epochs", type=int, default=8); ap.add_argument("--batch", type=int, default=8); ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--size", nargs=2, type=int, default=[320, 240]); ap.add_argument("--threads", type=int, default=8); ap.add_argument("--seed", type=int, default=20261229)
    ap.add_argument("--freeze-backbone", type=int, default=1); ap.add_argument("--max-train", type=int, default=0); ap.add_argument("--max-val", type=int, default=0); ap.add_argument("--max-test", type=int, default=0)
    ap.add_argument("--smoke", action="store_true")
    args = ap.parse_args(); torch.set_num_threads(args.threads); seed_all(args.seed); os.makedirs(args.out_dir, exist_ok=True); size = tuple(args.size)
    from torchvision.models.segmentation import deeplabv3_mobilenet_v3_large
    model = deeplabv3_mobilenet_v3_large(weights=None, weights_backbone=None, num_classes=NUM_CLASSES, aux_loss=True)
    sd = torch.load(args.weights, map_location="cpu", weights_only=False)
    if isinstance(sd, dict) and "state_dict" in sd: sd = sd["state_dict"]
    own = model.state_dict()
    sd = {k: v for k, v in sd.items() if k in own and own[k].shape == v.shape}
    missing, unexpected = model.load_state_dict(sd, strict=False)
    print("[deeplab] pretrained loaded; missing keys:", [k for k in missing if "classifier" in k or "aux" in k][:6], "n_missing", len(missing), "n_unexpected", len(unexpected), flush=True)
    if args.freeze_backbone:
        for p in model.backbone.parameters(): p.requires_grad = False
    ntrain = sum(p.numel() for p in model.parameters() if p.requires_grad); nall = sum(p.numel() for p in model.parameters())
    print(f"[deeplab] params total {nall:,}; trainable {ntrain:,} (freeze_backbone={args.freeze_backbone})", flush=True)
    labels = load_labels(SRC); cn = [labels[c]["en"] for c in range(NUM_CLASSES)]
    ds_tr = HomeSegDataset(SRC, "train", size=size, augment=True, seed=args.seed, max_items=args.max_train or None)
    ds_va = HomeSegDataset(SRC, "val", size=size, augment=False, seed=args.seed + 1, max_items=args.max_val or None)
    ds_te = HomeSegDataset(SRC, "test", size=size, augment=False, seed=args.seed + 2, max_items=args.max_test or None)
    if args.smoke: args.epochs = 1; ds_tr.samples = ds_tr.samples[:16]; ds_va.samples = ds_va.samples[:8]; ds_te.samples = ds_te.samples[:8]
    cnt = np.zeros(NUM_CLASSES, dtype=np.int64)
    for _, _, mp in ds_tr.samples:
        cnt += np.bincount(load_mask(mp).reshape(-1), minlength=256)[:NUM_CLASSES]
    tfreq = cnt[:24] / max(1, cnt[:24].sum()); wt = 1.0 / np.sqrt(tfreq + 1e-8); wt = wt / wt.mean(); wt = np.clip(wt, 0.5, 5.0); w = np.concatenate([wt, [0.2]]).astype(np.float32)
    print("[deeplab] class weights:", {cn[c]: round(float(w[c]), 2) for c in range(NUM_CLASSES)}, flush=True)
    dl_tr = DataLoader(ds_tr, batch_size=args.batch, shuffle=True, num_workers=0, drop_last=True, generator=torch.Generator().manual_seed(args.seed)); dl_va = DataLoader(ds_va, batch_size=args.batch, shuffle=False, num_workers=0)
    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=args.lr, weight_decay=1e-4); sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs, eta_min=args.lr * 0.05)
    ce = nn.CrossEntropyLoss(weight=torch.tensor(w), label_smoothing=0.03, ignore_index=IGNORE)
    history = []; best = {"miou": -1.0, "epoch": -1}; t_start = time.time()
    for epoch in range(1, args.epochs + 1):
        model.train(); te = time.time(); ls = 0.0; nb = 0
        for _, x, m in dl_tr:
            opt.zero_grad()
            o = model(x); logits = o["out"]
            loss = ce(logits, m) + 0.5 * dice_loss(logits, m)
            aux = o.get("aux")
            if aux is not None:
                loss = loss + 0.4 * ce(aux, m)
            loss.backward(); torch.nn.utils.clip_grad_norm_([p for p in model.parameters() if p.requires_grad], 2.0); opt.step(); ls += float(loss.item()); nb += 1
        sched.step(); conf = eval_set(model, dl_va); mv = metrics_from_conf(conf, cn); dur = time.time() - te
        rec = {"epoch": epoch, "train_loss": round(ls / max(1, nb), 4), "val_miou_all25": round(mv["miou_present_all25"], 4), "val_miou_target24": round(mv["miou_target24"], 4), "val_pixel_accuracy": round(mv["pixel_accuracy"], 4), "val_bg_iou": None if mv["bg_iou"] is None else round(mv["bg_iou"], 4), "epoch_s": round(dur, 2)}
        history.append(rec); imp = mv["miou_target24"] > best["miou"]
        if imp:
            best = {"miou": mv["miou_target24"], "epoch": epoch, "state": {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}}
            torch.save({"arch": "deeplabv3_mobilenet_v3_large", "num_classes": NUM_CLASSES, "size": list(size), "class_names": cn, "state_dict": best["state"], "best_epoch": epoch, "best_val_miou_target24": best["miou"], "args": vars(args), "pretrained": args.weights}, os.path.join(args.out_dir, "best.pt"))
        print(f"[deeplab ep {epoch:02d}/{args.epochs}] loss={rec['train_loss']:.4f} val_target24={rec['val_miou_target24']:.4f} val_all25={rec['val_miou_all25']:.4f} acc={rec['val_pixel_accuracy']:.4f} bg={rec['val_bg_iou']} {'*' if imp else ''} ({dur:.1f}s)", flush=True)
        json.dump({"args": vars(args), "class_names": cn, "class_weights": {cn[c]: float(w[c]) for c in range(NUM_CLASSES)}, "history": history, "best_epoch": best["epoch"], "best_val_miou_target24": best["miou"]}, open(os.path.join(args.out_dir, "history.json"), "w"), indent=1); gc.collect()
    train_time = time.time() - t_start; model.load_state_dict(best["state"]); model.eval()
    conf_va = eval_set(model, dl_va); val_full = metrics_from_conf(conf_va, cn)
    conf_full, per_frame, preds = evaluate_full(model, ds_te.files, size, save_preds=True); test_full = metrics_from_conf(conf_full, cn)
    np.savez_compressed(os.path.join(args.out_dir, "test_predictions.npz"), **{f"pred_{i}": v for i, v in enumerate(preds.values())}, files=np.array(list(preds.keys())))
    metrics = {"schema": "xunjing.home_indoor_seg.metrics/1", "task": "task-50", "model": "torchvision deeplabv3_mobilenet_v3_large pretrained COCO/VOC -> 25-class head (24 targets + bg); freeze_backbone=%d" % args.freeze_backbone, "arch": "deeplabv3_mobilenet_v3_large", "params_total": nall, "params_trainable": ntrain,
               "train_size_wh": list(size), "split_counts": {"train": len(ds_tr), "val": len(ds_va), "test": len(ds_te)}, "class_names": cn, "class_weights": {cn[c]: float(w[c]) for c in range(NUM_CLASSES)},
               "hyperparams": {"epochs": args.epochs, "batch": args.batch, "lr": args.lr, "seed": args.seed, "threads": args.threads, "freeze_backbone": bool(args.freeze_backbone), "augment": "crop-scale .82-1, hflip .5, color jitter, noise sigma2", "pretrained": args.weights, "loss": "CE(weight, ignore255, ls.03)+0.5 Dice +0.4 aux CE"},
               "train_time_s": round(train_time, 1), "best_epoch": best["epoch"], "best_val_miou_target24": round(best["miou"], 4), "val_full": val_full, "test_full": test_full, "test_per_frame_full": per_frame,
               "notes": ["Pretrained transfer attempt: torchvision DeepLabV3-MobileNetV3-Large (COCO/VOC 21-class weights) loaded into 25-class model; encoder/backbone frozen; head/ASPP/decoder fine-tuned; real COCO val2017 home-indoor 24+background GT; same 699/489/104/106 images & split.", "mIoU_target24 primary; mIoU_all25 includes background; ignore 255 excluded."]}
    json.dump(metrics, open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[deeplab] done {train_time:.1f}s; best epoch {best['epoch']} val target24 {best['miou']:.4f}; TEST target24={test_full['miou_target24']:.4f} all25={test_full['miou_present_all25']:.4f} acc={test_full['pixel_accuracy']:.4f} bg={test_full['bg_iou']:.4f}", flush=True)
    print("[deeplab] per-class:", {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in test_full["per_class"].items()}, flush=True)


if __name__ == "__main__":
    main()
