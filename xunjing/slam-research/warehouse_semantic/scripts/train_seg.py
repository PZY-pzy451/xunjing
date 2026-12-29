#!/usr/bin/env python3
"""Train lightweight warehouse semantic segmentation on Isaac Sim P0 masks (task-39).

Real training, CPU PyTorch, held-out split from isaac_semantic/split.json (train 70 / val 15 / test 15).
Models: unet (UNetSmall from scratch, default) or mobunet (torchvision MobileNetV3-Large encoder + light decoder).
Evaluates at training size (384x288) and at full 640x480 (upsampled logits); reports pixel mIoU / class IoU / accuracy / confusion.
"""
import argparse
import gc
import json
import os
import sys
import time
from collections import Counter

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from PIL import Image
from torch.utils.data import DataLoader

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src"))
from models import build_model  # noqa: E402
from dataset import WarehouseSegDataset, load_labels, load_split, find_image, find_mask, load_mask, preprocess_image, IMAGENET_MEAN, IMAGENET_STD  # noqa: E402

NUM_CLASSES = 7
IGNORE = 255


def seed_all(seed):
    import random
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed)
    torch.use_deterministic_algorithms(False)


def confusion_matrix(pred, gt, num_classes=NUM_CLASSES):
    """pred/gt int arrays same shape; ignore IGNORE; returns CxC rows=GT cols=PRED."""
    p = pred.reshape(-1).astype(np.int64); g = gt.reshape(-1).astype(np.int64)
    valid = (g >= 0) & (g < num_classes)
    idx = g[valid] * num_classes + p[valid]
    return np.bincount(idx, minlength=num_classes * num_classes).reshape(num_classes, num_classes)


def iou_from_conf(conf):
    tp = np.diag(conf).astype(np.float64)
    fp = conf.sum(0) - tp
    fn = conf.sum(1) - tp
    denom = tp + fp + fn
    present = conf.sum(1) > 0
    iou = np.where(denom > 0, tp / np.maximum(denom, 1), np.nan)
    return iou, present


def metrics_from_conf(conf, class_names):
    iou, present = iou_from_conf(conf)
    out = {"num_pixels": int(conf.sum()), "pixel_accuracy": float(np.diag(conf).sum() / max(1, conf.sum())),
           "miou_present": float(np.nanmean(iou[present])) if present.any() else 0.0, "num_classes_present": int(present.sum())}
    per = {}
    for c in range(len(iou)):
        per[class_names[c]] = {"iou": None if np.isnan(iou[c]) else float(iou[c]), "gt_pixels": int(conf[c].sum()), "pred_pixels": int(conf[:, c].sum())}
    out["per_class"] = per
    out["confusion_matrix"] = conf.astype(int).tolist()
    out["class_names"] = class_names
    # frequency-weighted IoU (optional)
    w = conf.sum(1).astype(np.float64); w = w / max(1.0, w.sum())
    out["fwiou"] = float(np.nansum(iou * w))
    return out


def dice_loss(logits, target, num_classes=NUM_CLASSES, ignore=IGNORE):
    """Soft multiclass Dice averaged over classes present in target."""
    probs = torch.softmax(logits, dim=1)
    valid = target != ignore
    t = target.clone(); t[~valid] = 0
    onehot = F.one_hot(t, num_classes).permute(0, 3, 1, 2).float() * valid.unsqueeze(1).float()
    probs = probs * valid.unsqueeze(1).float()
    dims = (0, 2, 3)
    inter = (probs * onehot).sum(dims)
    denom = probs.sum(dims) + onehot.sum(dims)
    dice = (2 * inter + 1.0) / (denom + 1.0)
    present = onehot.sum(dims) > 0
    if present.any():
        return 1.0 - dice[present].mean()
    return probs.sum() * 0.0


@torch.no_grad()
def eval_set(model, loader, size, full_res=False):
    model.eval()
    conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    n = 0
    for _, x, m in loader:
        out = model(x)
        if full_res:
            # GT loaded at training size -> reload full res from dataset? handled by loader returning full mask separately if needed
            pass
        pred = out.argmax(1).cpu().numpy().astype(np.uint8)
        gt = m.numpy()
        conf += confusion_matrix(pred, gt)
        n += len(pred)
    return conf, n


@torch.no_grad()
def evaluate_full(model, data_root, ids, size, orig_wh=(640, 480), save_probs=False):
    """Evaluate at original resolution (upsample logits). Returns confusion, per-frame records, optional probs/preds."""
    model.eval()
    conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    recs = []; preds = {}; probs_save = {}
    for idx in ids:
        ip = find_image(data_root, idx); mp = find_mask(data_root, "test", idx)
        img = Image.open(ip).convert("RGB")
        gt = load_mask(mp)
        x = torch.from_numpy(preprocess_image(img, size)).unsqueeze(0)
        logits = model(x)
        up = F.interpolate(logits, size=(gt.shape[0], gt.shape[1]), mode="bilinear", align_corners=False)
        prob = torch.softmax(up, dim=1)[0].numpy()
        pred = prob.argmax(0).astype(np.uint8)
        c = confusion_matrix(pred, gt)
        conf += c
        iou, present = iou_from_conf(c)
        recs.append({"frame": int(idx), "pixel_accuracy": float(np.diag(c).sum() / max(1, c.sum())), "miou": float(np.nanmean(iou[present])) if present.any() else None})
        preds[str(idx)] = pred
        if save_probs:
            probs_save[str(idx)] = np.clip(prob * 255.0 + 0.5, 0, 255).astype(np.uint8)  # uint8 probs 0..255 for visualization only
    return conf, recs, preds, probs_save


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data-root", default=os.path.join(os.path.dirname(SRC), "isaac_semantic", "data_rl"))
    ap.add_argument("--out-dir", default=os.path.join(SRC, "results", "unet_small"))
    ap.add_argument("--arch", default="unet", choices=["unet", "mobunet"])
    ap.add_argument("--base", type=int, default=24)
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--weight-decay", type=float, default=1e-4)
    ap.add_argument("--seed", type=int, default=20261228)
    ap.add_argument("--size", nargs=2, type=int, default=[384, 288], help="W H")
    ap.add_argument("--threads", type=int, default=0)
    ap.add_argument("--dice-weight", type=float, default=0.5)
    ap.add_argument("--max-train", type=int, default=0)
    ap.add_argument("--max-val", type=int, default=0)
    ap.add_argument("--max-test", type=int, default=0)
    ap.add_argument("--pretrained", action="store_true", help="for mobunet: ImageNet pretrained encoder")
    ap.add_argument("--smoke", action="store_true", help="1 epoch, tiny subset, for pipeline debug")
    ap.add_argument("--save-preds", action="store_true", default=True)
    args = ap.parse_args()
    if args.threads > 0:
        torch.set_num_threads(args.threads)
    else:
        torch.set_num_threads(min(24, os.cpu_count() or 8))
    seed_all(args.seed)
    os.makedirs(args.out_dir, exist_ok=True)
    size = (args.size[0], args.size[1])

    labels = load_labels(args.data_root)
    class_names = [labels[c]["en"] for c in range(NUM_CLASSES)]
    split = load_split(args.data_root)
    print(f"[data] root={args.data_root} split train={len(split['train'])} val={len(split['val'])} test={len(split['test'])}; classes={class_names}")
    ds_tr = WarehouseSegDataset(args.data_root, "train", size=size, augment=True, seed=args.seed, max_items=args.max_train or None)
    ds_va = WarehouseSegDataset(args.data_root, "val", size=size, augment=False, seed=args.seed + 1, max_items=args.max_val or None)
    ds_te = WarehouseSegDataset(args.data_root, "test", size=size, augment=False, seed=args.seed + 2, max_items=args.max_test or None)
    if args.smoke:
        args.epochs = 1; ds_tr.samples = ds_tr.samples[:8]; ds_va.samples = ds_va.samples[:4]; ds_te.samples = ds_te.samples[:4]
        class_names = class_names
    print(f"[data] sizes train={len(ds_tr)} val={len(ds_va)} test={len(ds_te)}; train ids={ds_tr.ids[:5]}..{ds_tr.ids[-3:]} val={ds_va.ids} test={ds_te.ids}")

    # class weights from full-res train masks
    cnt = np.zeros(NUM_CLASSES, dtype=np.int64)
    for i in ds_tr.ids:
        p = find_mask(args.data_root, "train", i)
        if p is not None:
            cnt += np.bincount(load_mask(p).reshape(-1), minlength=NUM_CLASSES)[:NUM_CLASSES]
    freq = cnt / max(1, cnt.sum())
    w = 1.0 / np.sqrt(freq + 1e-6); w = w / w.mean(); w = np.clip(w, 0.25, 4.0).astype(np.float32)
    print("[data] train pixel counts:", {class_names[c]: int(cnt[c]) for c in range(NUM_CLASSES)})
    print("[data] class weights:", {class_names[c]: round(float(w[c]), 2) for c in range(NUM_CLASSES)})
    with open(os.path.join(args.out_dir, "split_used.json"), "w") as f:
        json.dump(split, f, indent=1)

    g = torch.Generator(); g.manual_seed(args.seed)
    dl_tr = DataLoader(ds_tr, batch_size=args.batch, shuffle=True, num_workers=0, generator=g)
    dl_va = DataLoader(ds_va, batch_size=args.batch, shuffle=False, num_workers=0)
    dl_te = DataLoader(ds_te, batch_size=args.batch, shuffle=False, num_workers=0)

    model = build_model(args.arch, NUM_CLASSES, base=args.base, pretrained=args.pretrained)
    nparams = sum(p.numel() for p in model.parameters())
    print(f"[model] arch={args.arch} base={args.base} params={nparams:,} ({nparams*4/1e6:.2f} MB fp32)")
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=args.epochs, eta_min=args.lr * 0.05)
    ce = nn.CrossEntropyLoss(weight=torch.tensor(w), label_smoothing=0.03, ignore_index=IGNORE)

    history = []
    best = {"miou": -1.0, "epoch": -1}
    def save_best():
        ck = {"arch": args.arch, "base": args.base, "num_classes": NUM_CLASSES, "size": list(size), "class_names": class_names,
              "state_dict": best["state"], "best_epoch": best["epoch"], "best_val_miou": best["miou"], "args": vars(args)}
        torch.save(ck, os.path.join(args.out_dir, "best.pt"))
    t_start = time.time()
    for epoch in range(1, args.epochs + 1):
        model.train(); te = time.time(); loss_sum = 0.0; nb = 0
        for _, x, m in dl_tr:
            opt.zero_grad()
            logits = model(x)
            loss = ce(logits, m)
            if args.dice_weight > 0:
                loss = loss + args.dice_weight * dice_loss(logits, m)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step(); loss_sum += float(loss.item()); nb += 1
        sched.step()
        conf_va, _ = eval_set(model, dl_va, size)
        m_va = metrics_from_conf(conf_va, class_names)
        dur = time.time() - te
        rec = {"epoch": epoch, "train_loss": round(loss_sum / max(1, nb), 4), "val_miou": round(m_va["miou_present"], 4), "val_pixel_accuracy": round(m_va["pixel_accuracy"], 4),
               "val_per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in m_va["per_class"].items()}, "lr": round(opt.param_groups[0]["lr"], 6), "epoch_s": round(dur, 2)}
        history.append(rec)
        improved = m_va["miou_present"] > best["miou"]
        if improved:
            best = {"miou": m_va["miou_present"], "epoch": epoch, "val": m_va, "state": {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}}
            save_best()
        print(f"[epoch {epoch:02d}/{args.epochs}] loss={rec['train_loss']:.4f} val_mIoU={rec['val_miou']:.4f} val_acc={rec['val_pixel_accuracy']:.4f} {'*' if improved else ''} ({dur:.1f}s)")
        with open(os.path.join(args.out_dir, "history.json"), "w") as f:
            json.dump({"args": vars(args), "class_names": class_names, "class_weights": {class_names[c]: float(w[c]) for c in range(NUM_CLASSES)}, "history": history, "best_epoch": best["epoch"], "best_val_miou": best["miou"]}, f, indent=1)
        gc.collect()
    train_time = time.time() - t_start
    print(f"[train] done in {train_time:.1f}s; best epoch {best['epoch']} val mIoU {best['miou']:.4f}")

    # save checkpoint
    ckpt = {"arch": args.arch, "base": args.base, "num_classes": NUM_CLASSES, "size": list(size), "class_names": class_names,
            "state_dict": best["state"], "best_epoch": best["epoch"], "best_val_miou": best["miou"], "args": vars(args)}
    torch.save(ckpt, os.path.join(args.out_dir, "best.pt"))

    # final evaluation: val & test at train size + full 640x480
    model.load_state_dict(best["state"]); model.eval()
    conf_va, _ = eval_set(model, dl_va, size)
    val_resized = metrics_from_conf(conf_va, class_names)
    conf_te_resized, _ = eval_set(model, dl_te, size)
    test_resized = metrics_from_conf(conf_te_resized, class_names)
    # full-res eval (original masks)
    test_ids = ds_te.ids
    t_inf = time.time()
    conf_full, per_frame, preds, probs = evaluate_full(model, args.data_root, test_ids, size, orig_wh=(640, 480), save_probs=True)
    inf_time = time.time() - t_inf
    test_full = metrics_from_conf(conf_full, class_names)
    val_ids = ds_va.ids
    conf_val_full, per_frame_val, _, _ = evaluate_full(model, args.data_root, val_ids, size, orig_wh=(640, 480), save_probs=False)
    val_full = metrics_from_conf(conf_val_full, class_names)
    # inference latency per image at train size (torch CPU, batch=1)
    t_lat = []
    with torch.no_grad():
        for _ in range(12):
            x = torch.randn(1, 3, size[1], size[0])
            t0 = time.time(); model(x); t_lat.append((time.time() - t0) * 1000)
    lat = {"mean_ms": float(np.mean(t_lat)), "median_ms": float(np.median(t_lat)), "min_ms": float(np.min(t_lat)), "max_ms": float(np.max(t_lat)), "threads": torch.get_num_threads()}

    # save predictions at 640x480 (uint8 class ids) + probs uint8 for visualization
    if args.save_preds and preds:
        np.savez_compressed(os.path.join(args.out_dir, "test_predictions.npz"),
                            **{f"pred_{k}": v for k, v in preds.items()}, **{f"prob_{k}": v for k, v in probs.items()},
                            frames=np.array(test_ids, dtype=np.int32))
    metrics = {
        "schema": "xunjing.warehouse_semantic.metrics/1", "task": "task-39", "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "data_root": args.data_root, "arch": args.arch, "base": args.base, "params": nparams, "model_fp32_mb": round(nparams * 4 / 1e6, 2),
        "train_size_wh": list(size), "eval_size": "full 640x480 (logits bilinear upsampled) + train size 384x288",
        "split": {"train": ds_tr.ids, "val": ds_va.ids, "test": ds_te.ids, "split_source": "isaac_semantic/split.json (temporal 70/15/15)"},
        "class_names": class_names, "class_weights": {class_names[c]: float(w[c]) for c in range(NUM_CLASSES)},
        "class_pixel_counts_train_fullres": {class_names[c]: int(cnt[c]) for c in range(NUM_CLASSES)},
        "hyperparams": {"epochs": args.epochs, "batch": args.batch, "lr": args.lr, "weight_decay": args.weight_decay, "seed": args.seed,
                        "loss": f"CE(weight, label_smoothing .03) + {args.dice_weight} * soft multiclass Dice", "optimizer": "AdamW + cosine", "augment": "random crop-scale 0.82-1.0, hflip .5, color jitter, Gaussian noise(sigma2), resize 384x288", "pretrained": bool(args.pretrained)},
        "train_time_s": round(train_time, 1), "best_epoch": best["epoch"], "best_val_miou_resized": best["miou"],
        "val_resized": val_resized, "val_full": val_full, "test_resized": test_resized, "test_full": test_full,
        "test_per_frame_full": per_frame, "test_inference_torch_cpu_ms": lat,
        "notes": ["Small synthetic single-scene dataset (Isaac Sim P0, one straight aisle, 100 frames); temporal split 70/15/15 -> near-domain held-out frames, optimistic vs real warehouse.", "Metrics are pixel semantic segmentation (mIoU over classes present in GT); no instance mAP for this segmentation model (see zeroshot baseline / derived instance note).", "No GT depth/labels from real warehouse; masks are synthetic GT from task-38 (isaac_semantic)."],
    }
    with open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=1)
    print(f"[eval] test full mIoU={test_full['miou_present']:.4f} acc={test_full['pixel_accuracy']:.4f}; resized mIoU={test_resized['miou_present']:.4f}; val full mIoU={val_full['miou_present']:.4f}")
    print("[eval] per-class IoU (full test):", {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in test_full["per_class"].items()})
    print(f"[eval] torch CPU latency {lat['mean_ms']:.1f} ms/img ({len(size) and size[0]}x{size[1]}, {torch.get_num_threads()} threads)")
    print("[done]", args.out_dir)


if __name__ == "__main__":
    main()
