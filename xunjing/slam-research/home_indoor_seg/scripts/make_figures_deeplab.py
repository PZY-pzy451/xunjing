#!/usr/bin/env python3
"""Figures for home_indoor_seg: training curve, per-class IoU, cross-domain comparison, [RGB|GT|pred|error] contact sheet.
Run with base Python (matplotlib): D:\\DevEnv\\TFT_Lens\\runtimes\\python313\\python.exe scripts/make_figures_home_seg.py
"""
import json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RUN = os.path.join(SRC, "results", "deeplab_home")
FIG = os.path.join(SRC, "figures"); os.makedirs(FIG, exist_ok=True); os.makedirs(os.path.join(RUN, "figures"), exist_ok=True)


def main():
    labels = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]; names = [c["en"] for c in labels]
    rgb = [tuple(int(c["color"][i:i + 2], 16) for i in (1, 3, 5)) for c in labels]
    m = json.load(open(os.path.join(RUN, "metrics.json"), encoding="utf-8")); hist = json.load(open(os.path.join(RUN, "history.json"), encoding="utf-8"))["history"]
    ep = [h["epoch"] for h in hist]; v24 = [h["val_miou_target24"] for h in hist]; v25 = [h["val_miou_all25"] for h in hist]; loss = [h["train_loss"] for h in hist]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), dpi=120)
    ax[0].plot(ep, v24, "-o", label="mIoU target24 (val)", color="#E08A2E"); ax[0].plot(ep, v25, "-o", label="mIoU all25 incl bg (val)", color="#5B7DB1")
    ax[0].set_xlabel("epoch"); ax[0].set_ylabel("mIoU"); ax[0].set_title("home_indoor_seg DeepLabV3-MobileNet (pretrained transfer; 320x240): val mIoU"); ax[0].grid(alpha=.3); ax[0].legend()
    ax[1].plot(ep, loss, color="#B23A48"); ax[1].set_xlabel("epoch"); ax[1].set_title("train loss (CE+0.5 Dice)"); ax[1].grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(RUN, "figures", "training_curve.png")); plt.close(fig)
    # per-class IoU
    pc = m["test_full"]["per_class"]; ks = names; vals = [pc[k]["iou"] or 0 for k in ks]
    fig, ax = plt.subplots(figsize=(13, 4.4), dpi=120); x = np.arange(len(ks)); cols = ["#7E8CA0" if k == "background" else "#5B7DB1" for k in ks]
    ax.bar(x, vals, color=cols)
    for i, v in enumerate(vals): ax.text(i, v + .01, f"{v:.2f}", ha="center", fontsize=7)
    ax.set_xticks(x); ax.set_xticklabels(ks, rotation=55, ha="right", fontsize=8); ax.set_ylim(0, 1.02); ax.set_ylabel("IoU"); ax.set_title("DeepLabV3-MobileNet test per-class IoU (held-out 106 COCO val2017 home images; 24 targets + background)")
    ax.grid(axis="y", alpha=.3); fig.tight_layout(); fig.savefig(os.path.join(RUN, "figures", "per_class_iou.png")); plt.close(fig)
    # cross-domain comparison
    base = json.load(open(os.path.join(SRC, "results", "eval", "warehouse_unet_crossdomain.json"), encoding="utf-8"))
    fig, ax = plt.subplots(figsize=(8.5, 4.2), dpi=120)
    keys = ["home DeepLab\nmIoU target24", "home DeepLab\nmIoU all25", "warehouse UNet\nzero-shot target24", "warehouse UNet\nnaive all→bg mIoU25", "warehouse UNet\nbinary foreground IoU"]
    vals2 = [m["test_full"]["miou_target24"], m["test_full"]["miou_present_all25"], base["naive_all_to_background"]["miou_target24"], base["naive_all_to_background"]["miou_all25"], base["binary_nonstuff_foreground"]["iou"]]
    bars = ax.bar(range(len(keys)), vals2, color=["#E08A2E", "#5B7DB1", "#9C6B3C", "#C7A77B", "#8A6FB0"])
    for i, v in enumerate(vals2): ax.text(i, v + .012, f"{v:.3f}", ha="center", fontsize=8)
    ax.set_xticks(range(len(keys))); ax.set_xticklabels(keys, fontsize=7.5); ax.set_ylim(0, 1.0); ax.set_ylabel("score"); ax.set_title("Real home-indoor COCO test: home DeepLab vs warehouse UNet cross-domain baseline"); ax.grid(axis="y", alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "crossdomain_comparison.png")); plt.close(fig)
    # contact sheet [RGB | GT | pred | error]
    z = np.load(os.path.join(RUN, "test_predictions.npz")); files = [str(x) for x in z["files"]]; idx = {f: i for i, f in enumerate(files)}
    picks = ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg", "000000543047.jpg", "000000316666.jpg", "000000340894.jpg"]
    picks = [f for f in picks if f in idx]
    W, H = 480, 360; rows = len(picks); sheet = Image.new("RGB", (4 * W, rows * (H + 24)), (18, 18, 18)); dr = ImageDraw.Draw(sheet)
    for r, fn in enumerate(picks):
        im = Image.open(os.path.join(SRC, "dataset", "images", "test", fn)).convert("RGB"); ow, oh = im.size
        gt = np.array(Image.open(os.path.join(SRC, "dataset", "masks", "test", os.path.splitext(fn)[0] + ".png"))); pred = z[f"pred_{idx[fn]}"]
        def colorize(mask):
            c = np.zeros((mask.shape[0], mask.shape[1], 3), np.uint8); c[:] = (32, 32, 32)
            for k in range(25): c[mask == k] = rgb[k]
            c[mask == 255] = (230, 30, 30); return c
        gtcol = colorize(gt); prcol = colorize(pred)
        err = np.zeros((gt.shape[0], gt.shape[1], 3), np.uint8); err[:] = (20, 20, 20); wrong = (pred != gt) & (gt < 25); err[wrong] = (230, 60, 60); err[(gt == 255)] = (70, 70, 70)
        y0 = r * (H + 24); dr.text((6, y0 + 5), f"COCO {fn} — test: RGB | GT (red=ignore) | pred | error (red=wrong; grey=ignore)", fill=(255, 255, 255))
        for c, arr in enumerate([im.resize((W, H)), Image.fromarray(gtcol).resize((W, H), Image.NEAREST), Image.fromarray(prcol).resize((W, H), Image.NEAREST), Image.fromarray(err).resize((W, H), Image.NEAREST)]):
            sheet.paste(arr, (c * W, y0 + 24))
    sheet.save(os.path.join(RUN, "figures", "contact_sheet.jpg"), quality=88); sheet.save(os.path.join(SRC, "contact_sheet_pred.jpg"), quality=86)
    print("figures written")


if __name__ == "__main__":
    main()
