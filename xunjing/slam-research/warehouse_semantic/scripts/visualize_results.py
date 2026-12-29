#!/usr/bin/env python3
"""Figures for a trained run: contact sheet (RGB | GT | pred | error/overlay), confusion matrix, per-class IoU, training curve."""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
sys.path.insert(0, os.path.join(SRC, "src"))
from dataset import load_labels, load_split, find_image, find_mask, load_mask  # noqa: E402

FONT = r"C:\Windows\Fonts\msyh.ttc"
DARK = (11, 17, 24); DARK01 = tuple(c / 255.0 for c in DARK)


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", default=os.path.join(SRC, "results", "unet_small"))
    ap.add_argument("--data-root", default=os.path.join(RESEARCH, "isaac_semantic"))
    ap.add_argument("--n-frames", type=int, default=6)
    args = ap.parse_args()
    rd = args.run_dir; fig_dir = os.path.join(rd, "figures"); os.makedirs(fig_dir, exist_ok=True)
    m = json.load(open(os.path.join(rd, "metrics.json"), encoding="utf-8"))
    names = m["class_names"]; C = len(names)
    labels = load_labels(args.data_root)
    pal = np.array([labels[c]["rgb"] for c in range(C)], dtype=np.uint8)
    split = load_split(args.data_root); test_ids = split["test"]
    z = np.load(os.path.join(rd, "test_predictions.npz"))
    picks = test_ids[::max(1, len(test_ids) // args.n_frames)][:args.n_frames]
    rows = []
    for fr in picks:
        rgb = Image.open(find_image(args.data_root, fr)).convert("RGB").resize((640, 480))
        gt = load_mask(find_mask(args.data_root, "test", fr))
        pred = z[f"pred_{fr}"].astype(np.uint8)
        gtm = np.where(gt < C, gt, C - 1)
        wrong = (pred != gtm) & (gt < C)
        # error map: correct pixels dimmed RGB, wrong pixels bright red
        a = (np.asarray(rgb, dtype=np.float32) * 0.35).astype(np.uint8)
        a[wrong] = [230, 60, 60]
        err_im = Image.fromarray(a)
        gt_im = Image.fromarray(pal[gtm]); pr_im = Image.fromarray(pal[pred])
        # overlay RGB+pred alpha .5
        ov = (np.asarray(rgb, dtype=np.float32) * 0.45 + pal[pred].astype(np.float32) * 0.55).clip(0, 255).astype(np.uint8)
        ov_im = Image.fromarray(ov)
        # per-frame IoU
        ious = []
        for c in range(C):
            inter = int(((pred == c) & (gt == c)).sum()); uni = int(((pred == c) | (gt == c)).sum())
            if uni > 0:
                ious.append(inter / uni)
        miou = float(np.mean(ious)) if ious else 0
        row = Image.new("RGB", (640 * 5, 480 + 26), DARK)
        for j, (im, cap) in enumerate([(rgb, f"RGB {fr:03d}"), (gt_im, "ground truth (task-38)"), (pr_im, "UNet prediction"), (ov_im, "prediction overlay"), (err_im, f"error map (red=wrong); frame mIoU {miou:.3f}")]):
            row.paste(im, (j * 640, 26)); ImageDraw.Draw(row).text((j * 640 + 6, 5), cap, font=font(14), fill=(238, 243, 250))
        rows.append(row)
    sheet = Image.new("RGB", (640 * 5, (480 + 26) * len(rows) + 44), DARK)
    ImageDraw.Draw(sheet).text((12, 8), f"Warehouse fine-tuning — {m['arch']} trained from scratch (CPU), test split frames {test_ids[0]}..{test_ids[-1]} (15 held-out); test full-res mIoU {m['test_full']['miou_present']:.4f}, acc {m['test_full']['pixel_accuracy']:.4f}", font=font(17), fill=(240, 244, 250))
    for i, r in enumerate(rows): sheet.paste(r, (0, 44 + i * (480 + 26)))
    sheet.save(os.path.join(fig_dir, "contact_sheet.jpg"), quality=88)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    # per-class IoU bar
    iou = [m["test_full"]["per_class"][n]["iou"] for n in names]
    fig, ax = plt.subplots(figsize=(8.2, 3.6)); xs = np.arange(C)
    ax.bar(xs, [0 if v is None else v for v in iou], color=["#" + "".join(f"{q:02X}" for q in pal[c]) for c in range(C)], edgecolor="#0B1118")
    for i, v in enumerate(iou):
        ax.text(i, (0 if v is None else v) + 0.02, "n/a" if v is None else f"{v:.2f}", ha="center", fontsize=8)
    ax.set_xticks(xs); ax.set_xticklabels(names, fontsize=8); ax.set_ylim(0, 1.05); ax.set_ylabel("IoU"); ax.set_title(f"Test (full 640x480) per-class IoU — mIoU {m['test_full']['miou_present']:.3f}; synthesis/single-scene, no real-warehouse test", fontsize=9)
    ax.grid(axis="y", alpha=0.3); fig.tight_layout(); fig.savefig(os.path.join(fig_dir, "per_class_iou.png"), dpi=140); plt.close(fig)
    # confusion matrix normalized by GT row
    conf = np.array(m["test_full"]["confusion_matrix"], dtype=float); norm = conf / np.maximum(conf.sum(1, keepdims=True), 1)
    fig, ax = plt.subplots(figsize=(6.6, 5.6)); im = ax.imshow(norm, cmap="Blues", vmin=0, vmax=1)
    ax.set_xticks(range(C)); ax.set_xticklabels(names, rotation=35, ha="right", fontsize=8); ax.set_yticks(range(C)); ax.set_yticklabels(names, fontsize=8)
    ax.set_xlabel("predicted"); ax.set_ylabel("ground truth"); ax.set_title("Test confusion matrix (row-normalized)", fontsize=10)
    for i in range(C):
        for j in range(C):
            if norm[i, j] >= 0.005:
                ax.text(j, i, f"{norm[i, j]:.2f}", ha="center", va="center", fontsize=6.5, color="white" if norm[i, j] > 0.55 else "black")
    fig.colorbar(im, ax=ax, fraction=0.046); fig.tight_layout(); fig.savefig(os.path.join(fig_dir, "confusion_matrix.png"), dpi=140); plt.close(fig)
    # training curve
    hist = json.load(open(os.path.join(rd, "history.json"), encoding="utf-8"))["history"]
    fig, ax = plt.subplots(figsize=(8, 3.4)); ep = [h["epoch"] for h in hist]
    ax.plot(ep, [h["train_loss"] for h in hist], color="#e45756", label="train loss")
    ax2 = ax.twinx(); ax2.plot(ep, [h["val_miou"] for h in hist], color="#4c78a8", label="val mIoU")
    ax.set_xlabel("epoch"); ax.set_ylabel("train loss", color="#e45756"); ax2.set_ylabel("val mIoU (384x288)", color="#4c78a8"); ax.grid(alpha=0.3)
    ax.set_title(f"Training curve — best epoch {m['best_epoch']} (val mIoU {m['best_val_miou_resized']:.3f})", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(fig_dir, "training_curve.png"), dpi=140); plt.close(fig)
    print("wrote figures to", fig_dir)


if __name__ == "__main__":
    main()
