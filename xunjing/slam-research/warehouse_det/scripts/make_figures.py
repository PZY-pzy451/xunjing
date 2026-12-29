#!/usr/bin/env python3
"""Figures for warehouse_det: training curves, per-class AP, comparison bar, detection contact sheets.
Run with base Python (matplotlib): D:\\DevEnv\\TFT_Lens\\runtimes\\python313\\python.exe scripts/make_figures.py
"""
import argparse, csv, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(SRC, "figures")
NAMES = ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]


def training_curve(name):
    p = os.path.join(SRC, "results", "runs", name, "results.csv")
    rows = list(csv.DictReader(open(p, encoding="utf-8")))
    if not rows:
        return
    cols = list(rows[0].keys())
    ep = np.array([int(r["epoch"]) for r in rows])
    m50 = np.array([float(r["metrics/mAP50(B)"]) for r in rows]); m = np.array([float(r["metrics/mAP50-95(B)"]) for r in rows])
    tl = np.array([float(r["train/box_loss"]) + float(r["train/cls_loss"]) + float(r["train/dfl_loss"]) for r in rows])
    vl = np.array([float(r["val/box_loss"]) + float(r["val/cls_loss"]) + float(r["val/dfl_loss"]) for r in rows])
    out = os.path.join(SRC, "results", "runs", name, "figures"); os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(1, 2, figsize=(11, 4), dpi=120)
    ax[0].plot(ep, m50, label="mAP50 (val)", color="#E08A2E"); ax[0].plot(ep, m, label="mAP50:95 (val)", color="#5B7DB1")
    ax[0].set_xlabel("epoch"); ax[0].set_ylabel("mAP"); ax[0].set_title(f"{name}: val mAP"); ax[0].grid(alpha=.3); ax[0].legend()
    ax[1].plot(ep, tl, label="train total loss", color="#B23A48"); ax[1].plot(ep, vl, label="val total loss", color="#4B6B3C")
    ax[1].set_xlabel("epoch"); ax[1].set_title("box+cls+dfl loss"); ax[1].grid(alpha=.3); ax[1].legend()
    fig.tight_layout(); fig.savefig(os.path.join(out, "training_curve.png")); plt.close(fig)


def per_class_ap(name):
    p = os.path.join(SRC, "results", f"test_{name}.json")
    if not os.path.exists(p):
        return
    t = json.load(open(p, encoding="utf-8")); pc = t.get("per_class", {})
    if not pc:
        return
    ks = list(pc.keys()); a50 = [pc[k]["ap50"] for k in ks]; a = [pc[k]["ap50_95"] for k in ks]
    out = os.path.join(SRC, "results", "runs", name, "figures"); os.makedirs(out, exist_ok=True)
    fig, ax = plt.subplots(figsize=(9, 4), dpi=120); x = np.arange(len(ks)); w = .38
    ax.bar(x - w / 2, a50, w, label="AP50", color="#E08A2E"); ax.bar(x + w / 2, a, w, label="AP50:95", color="#5B7DB1")
    for i, (v, v2) in enumerate(zip(a50, a)):
        ax.text(i - w / 2, v + .01, f"{v:.2f}", ha="center", fontsize=8); ax.text(i + w / 2, v2 + .01, f"{v2:.2f}", ha="center", fontsize=8)
    ax.set_xticks(x); ax.set_xticklabels(ks); ax.set_ylim(0, 1.08); ax.set_ylabel("AP"); ax.set_title(f"{name}: test per-class AP (Ultralytics val, 15 frames)"); ax.legend(); ax.grid(axis="y", alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(out, "per_class_ap.png")); plt.close(fig)


def comparison(runs):
    vals = {}
    for r in runs:
        p = os.path.join(SRC, "results", "eval", f"{r}__object4.json")
        if os.path.exists(p):
            vals[r] = json.load(open(p, encoding="utf-8"))["mAP50"]
    ws = os.path.join(os.path.dirname(SRC), "warehouse_semantic")
    try:
        d = json.load(open(os.path.join(ws, "results", "instance_metrics.json"), encoding="utf-8")); vals["UNet-derived (task-39)"] = d["derived_from_segmentation_mAP50"]
    except Exception: pass
    for nm, lab in [("zero_oiv7_obj.json", "OIV7 zero-shot"), ("zero_coco_obj.json", "COCO zero-shot")]:
        p = os.path.join(SRC, "results", "eval", nm)
        if os.path.exists(p): vals[lab] = json.load(open(p, encoding="utf-8"))["mAP50"]
    order = [k for k in vals if k.startswith("yolov8n_7c")] + [k for k in vals if k.startswith("yolov8n_4c")] + [k for k in vals if k.startswith("yolo11n")] + [k for k in vals if not (k.startswith("yolov8n") or k.startswith("yolo11n"))]
    labels = order; heights = [vals[k] for k in order]
    fig, ax = plt.subplots(figsize=(10, 4.2), dpi=120)
    colors = ["#5B7DB1"] * len(labels)
    for i, k in enumerate(labels):
        if "UNet" in k: colors[i] = "#E08A2E"
        if "zero-shot" in k: colors[i] = "#9C6B3C"
    bars = ax.bar(range(len(labels)), heights, color=colors)
    for i, v in enumerate(heights): ax.text(i, v + .012, f"{v:.3f}", ha="center", fontsize=9)
    ax.set_xticks(range(len(labels))); ax.set_xticklabels(labels, rotation=18, ha="right", fontsize=8); ax.set_ylim(0, 1.08); ax.set_ylabel("mAP50 (object classes, same GT filter)")
    ax.set_title("Object detection mAP50 — aligned eval: shelf/pallet/carton/other, GT pixel_count≥64, AP50 all-point")
    ax.grid(axis="y", alpha=.3); fig.tight_layout(); fig.savefig(os.path.join(FIG, "object_mAP50_comparison.png")); plt.close(fig)
    return vals


def contact_sheet(name):
    d = os.path.join(SRC, "results", f"cpp_{name}_t1", "render")
    if not os.path.isdir(d): return
    picks = ["000085.png", "000092.png", "000099.png"]
    imgs = []
    for i, fn in enumerate(picks):
        p = os.path.join(d, fn)
        if not os.path.exists(p): continue
        im = Image.open(p).convert("RGB"); im = im.resize((960, 720), Image.LANCZOS)
        canvas = Image.new("RGB", (960, 754), (20, 20, 20)); canvas.paste(im, (0, 34))
        dr = ImageDraw.Draw(canvas); dr.text((10, 9), f"{name} — test frame {fn[:6]} (OpenCV 4.10 ONNX, conf .25 iou .45) [synthetic held-out]", fill=(255, 255, 255))
        imgs.append(canvas)
    if imgs:
        out = Image.new("RGB", (960, 754 * len(imgs)), (20, 20, 20))
        for i, im in enumerate(imgs): out.paste(im, (0, 754 * i))
        out.save(os.path.join(FIG, f"{name}_contact_sheet.jpg"), quality=90)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--names", default="yolov8n_7c_480,yolov8n_4c_480,yolo11n_4c_480"); args = ap.parse_args()
    os.makedirs(FIG, exist_ok=True)
    runs = [n for n in args.names.split(",") if os.path.exists(os.path.join(SRC, "results", f"test_{n}.json"))]
    for n in runs:
        training_curve(n); per_class_ap(n); contact_sheet(n)
    vals = comparison(runs)
    print("figures written; comparison:", vals)


if __name__ == "__main__":
    main()
