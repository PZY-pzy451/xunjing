#!/usr/bin/env python3
"""Render Chinese-labelled detection visualizations from `yolo_cli predict` JSON.

Uses Pillow + a Windows CJK font (msyh.ttc / simhei.ttf) because cv::putText only
supports ASCII. The C++ CLI already writes English-labelled annotated JPEGs; this
script is for human-facing demo images with 中文类别 + 置信度.

Usage:
  python scripts/visualize_zh.py --detections results/bus_det_640.json \
      --detections results/bus_det_320.json --out-dir results/annotated \
      --grid results/annotated/bus_compare_640_vs_320_zh.jpg
"""
import argparse
import json
import os
import sys

from PIL import Image, ImageDraw, ImageFont

PALETTE = [
    (56, 190, 82), (255, 150, 40), (60, 120, 255), (214, 80, 214), (40, 210, 210),
    (255, 100, 100), (150, 235, 100), (250, 210, 70), (120, 140, 255), (235, 125, 195),
    (80, 235, 190), (200, 200, 60), (255, 90, 160), (90, 200, 255), (170, 160, 255),
]


def find_font(size: int):
    candidates = [
        r"C:\Windows\Fonts\msyh.ttc",
        r"C:\Windows\Fonts\msyhbd.ttc",
        r"C:\Windows\Fonts\simhei.ttf",
        r"C:\Windows\Fonts\Deng.ttf",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    ]
    for c in candidates:
        if os.path.exists(c):
            try:
                return ImageFont.truetype(c, size), c
            except Exception:
                continue
    return ImageFont.load_default(), None


def annotate(path: str, dets: list, font_path=None, min_score=0.0):
    img = Image.open(path).convert("RGB")
    overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    w, h = img.size
    fs = max(16, int(round(min(w, h) / 26.0)))
    font, fp = find_font(fs)
    small, _ = find_font(max(12, int(fs * 0.72)))
    lw = max(2, int(round(min(w, h) / 360.0)))
    for d in dets:
        if d["score"] < min_score:
            continue
        c = PALETTE[int(d["class_id"]) % len(PALETTE)]
        x1, y1, x2, y2 = d["x1"], d["y1"], d["x2"], d["y2"]
        draw.rectangle([x1, y1, x2, y2], outline=c + (255,), width=lw)
        label = f"{d['label_zh']} {d['label_en']} {d['score']:.2f}"
        tb = draw.textbbox((0, 0), label, font=small)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        tx = max(0, min(int(x1), w - tw - 12))
        ty = int(y1) - th - 12
        if ty < 0:
            ty = int(y1) + 3
        draw.rounded_rectangle([tx, ty, tx + tw + 12, ty + th + 10], radius=5, fill=c + (235,))
        lum = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
        draw.text((tx + 6, ty + 4), label, font=small, fill=(18, 18, 18, 255) if lum > 150 else (255, 255, 255, 255))
    out = Image.alpha_composite(img.convert("RGBA"), overlay).convert("RGB")
    return out, fp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--detections", action="append", required=True)
    ap.add_argument("--out-dir", default="results/annotated")
    ap.add_argument("--min-score", type=float, default=0.25)
    ap.add_argument("--grid", default=None)
    ap.add_argument("--suffix", default="zh")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    rows = []
    font_used = None
    for dend in args.detections:
        with open(dend, "r", encoding="utf-8") as f:
            data = json.load(f)
        tag = os.path.splitext(os.path.basename(dend))[0]
        for im in data["images"]:
            fp = im["file"]
            if not os.path.exists(fp):
                fp = os.path.join(os.path.dirname(os.path.dirname(dend)), fp)
            if not os.path.exists(fp):
                print("missing image", im["file"])
                continue
            out, font_used = annotate(fp, im["detections"], min_score=args.min_score)
            name = os.path.splitext(os.path.basename(im["file"]))[0]
            out_path = os.path.join(args.out_dir, f"{name}_{tag}.jpg")
            out.save(out_path, quality=92)
            print("wrote", out_path, "detections=", sum(1 for d in im["detections"] if d["score"] >= args.min_score),
                  "font=", font_used)
            rows.append((os.path.basename(out_path), out))
    if args.grid and rows:
        cols = 2
        nrows = (len(rows) + cols - 1) // cols
        cell_w = 640
        scaled = []
        for name, im in rows:
            ratio = cell_w / im.width
            scaled.append((name, im.resize((cell_w, int(round(im.height * ratio))), Image.LANCZOS)))
        cell_h = max(im.height for _, im in scaled) + 46
        grid = Image.new("RGB", (cols * cell_w, nrows * cell_h), (18, 20, 26))
        gd = ImageDraw.Draw(grid)
        fhead, _ = find_font(22)
        for i, (name, im) in enumerate(scaled):
            gx = (i % cols) * cell_w
            gy = (i // cols) * cell_h
            gd.text((gx + 14, gy + 10), name, font=fhead, fill=(235, 238, 245))
            grid.paste(im, (gx, gy + 46))
        grid.save(args.grid, quality=92)
        print("wrote grid", args.grid)


if __name__ == "__main__":
    sys.exit(main())
