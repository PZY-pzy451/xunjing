#!/usr/bin/env python3
"""Figures for home_indoor_det (base Python w/ matplotlib): training curve, per-class AP, FT vs zero-shot, sample renders."""
import csv, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(SRC, "figures")
NAME = "yolov8n_home24_480"


def main():
    os.makedirs(FIG, exist_ok=True)
    labels = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    names = [c["en"] for c in labels]
    # training curve
    rows = list(csv.DictReader(open(os.path.join(SRC, "results", "runs", NAME, "results.csv"), encoding="utf-8")))
    ep = np.array([int(r["epoch"]) for r in rows]); m50 = np.array([float(r["metrics/mAP50(B)"]) for r in rows]); m = np.array([float(r["metrics/mAP50-95(B)"]) for r in rows])
    tl = np.array([float(r["train/box_loss"]) + float(r["train/cls_loss"]) + float(r["train/dfl_loss"]) for r in rows])
    vl = np.array([float(r["val/box_loss"]) + float(r["val/cls_loss"]) + float(r["val/dfl_loss"]) for r in rows])
    outdir = os.path.join(SRC, "results", "runs", NAME, "figures"); os.makedirs(outdir, exist_ok=True)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), dpi=120)
    ax[0].plot(ep, m50, "-o", label="mAP50 (val)", color="#E08A2E"); ax[0].plot(ep, m, "-o", label="mAP50:95 (val)", color="#5B7DB1")
    ax[0].set_xlabel("epoch"); ax[0].set_ylabel("mAP"); ax[0].set_title(f"{NAME}: val mAP (24-class home indoor)"); ax[0].grid(alpha=.3); ax[0].legend()
    ax[1].plot(ep, tl, label="train total loss", color="#B23A48"); ax[1].plot(ep, vl, label="val total loss", color="#4B6B3C")
    ax[1].set_xlabel("epoch"); ax[1].set_title("box+cls+dfl loss"); ax[1].grid(alpha=.3); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "training_curve.png")); plt.close(fig)
    # per-class AP (official val)
    t = json.load(open(os.path.join(SRC, "results", f"test_{NAME}.json"), encoding="utf-8")); pc = t["per_class"]
    ks = [n for n in names if n in pc]; a50 = [pc[k]["ap50"] for k in ks]; a = [pc[k]["ap50_95"] for k in ks]
    fig, ax = plt.subplots(figsize=(13, 4.2), dpi=120); x = np.arange(len(ks)); w = .4
    ax.bar(x - w / 2, a50, w, label="AP50", color="#E08A2E"); ax.bar(x + w / 2, a, w, label="AP50:95", color="#5B7DB1")
    ax.set_xticks(x); ax.set_xticklabels(ks, rotation=55, ha="right", fontsize=8); ax.set_ylim(0, 1.05); ax.set_ylabel("AP"); ax.set_title(f"{NAME}: test per-class AP (official Ultralytics val, 106 held-out COCO val2017 imgs)"); ax.legend(); ax.grid(axis="y", alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "per_class_ap.png")); plt.close(fig)
    # FT vs zero-shot
    ftp = os.path.join(SRC, "results", "eval", "ft_home24_obj24.json"); zsp = os.path.join(SRC, "results", "eval", "zero_shot_coco_obj24.json")
    if os.path.exists(ftp) and os.path.exists(zsp):
        ft = json.load(open(ftp, encoding="utf-8")); zs = json.load(open(zsp, encoding="utf-8"))
        fig, ax = plt.subplots(1, 2, figsize=(13, 4.3), dpi=120)
        bar = ax[0].bar(["YOLOv8n fine-tuned\n(24-class, 489 train imgs)", "COCO-pretrained zero-shot\n(80→24 mapped)"], [ft["mAP50"], zs["mAP50"]], color=["#5B7DB1", "#9C6B3C"])
        bar2 = ax[0].bar(["YOLOv8n fine-tuned\n(24-class, 489 train imgs)", "COCO-pretrained zero-shot\n(80→24 mapped)"], [ft["mAP50_95"], zs["mAP50_95"]], color=["#9BB7D4", "#D9B58D"], width=.4)
        ax[0].set_ylim(0, 1); ax[0].set_ylabel("mAP"); ax[0].set_title("Held-out test (106 COCO val2017 home-indoor imgs, 920 inst)"); ax[0].legend(["mAP50", "mAP50:95"]); ax[0].grid(axis="y", alpha=.3)
        for i, v in enumerate([ft["mAP50"], zs["mAP50"]]): ax[0].text(i, v + .015, f"{v:.3f}", ha="center", fontsize=9)
        for i, v in enumerate([ft["mAP50_95"], zs["mAP50_95"]]): ax[0].text(i + .22, v + .015, f"{v:.3f}", ha="center", fontsize=8)
        x = np.arange(len(names)); w = .4
        ax[1].bar(x - w / 2, [ft["per_class"][k]["ap50"] or 0 for k in names], w, label="fine-tuned", color="#5B7DB1"); ax[1].bar(x + w / 2, [zs["per_class"][k]["ap50"] or 0 for k in names], w, label="zero-shot", color="#9C6B3C")
        ax[1].set_xticks(x); ax[1].set_xticklabels(names, rotation=55, ha="right", fontsize=7); ax[1].set_ylim(0, 1.05); ax[1].set_ylabel("AP50"); ax[1].set_title("per-class AP50: fine-tuned vs zero-shot"); ax[1].legend(); ax[1].grid(axis="y", alpha=.3)
        fig.tight_layout(); fig.savefig(os.path.join(FIG, "ft_vs_zeroshot.png")); plt.close(fig)
    # sample render contact sheet (from C++ t1 render, 5 sample files)
    sl = os.path.join(SRC, "samples", "sample_list.json")
    if os.path.exists(sl):
        files = [x["file"] for x in json.load(open(sl, encoding="utf-8"))]
        tiles = []
        for fn in files:
            rp = os.path.join(SRC, "results", "cpp_yolov8n_zeroshot24_480_t1", "render", fn.replace(".jpg", ".png"))
            if not os.path.exists(rp): continue
            im = Image.open(rp).convert("RGB"); im.thumbnail((960, 720), Image.LANCZOS)
            c = Image.new("RGB", (960, 754), (18, 18, 18)); c.paste(im, ((960 - im.width) // 2, 34)); ImageDraw.Draw(c).text((8, 8), f"yolov8n zeroshot24 (recommended) — {fn} (held-out COCO val2017; OpenCV 4.10 ONNX; conf .25 iou .45)", fill=(255, 255, 255)); tiles.append(c)
        if tiles:
            sheet = Image.new("RGB", (960, 754 * len(tiles)), (18, 18, 18))
            for i, t in enumerate(tiles): sheet.paste(t, (0, 754 * i))
            sheet.save(os.path.join(FIG, "finetune_samples_contact_sheet.jpg"), quality=88)
    print("figures written")


if __name__ == "__main__":
    main()
