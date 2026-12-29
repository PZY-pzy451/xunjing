#!/usr/bin/env python3
"""Render indoor comparison panels (COCO-320 vs OIV7-320/416 vs hybrid) and legend.

Uses the SAME fixed colors as class_colors.json for boxes, label chips and legend.
Run after scripts/run_samples_v3.sh and after rerunning OIV7 new-only at conf 0.20.
"""
import json
import os
import sys
from collections import defaultdict

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COL = json.load(open(os.path.join(ROOT, "class_colors.json"), encoding="utf-8"))
OIV = {c["id"]: c for c in COL["classes"]}
COCO = {c["id"]: c for c in COL["coco80_fallback"]["classes"]}
COCO_INDOOR = set(COL["coco80_fallback"]["indoor_allowlist"]["ids"])
DARK = (11, 17, 24)
FONT = r"C:\Windows\Fonts\msyh.ttc"


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


def hexrgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def annotate(img, dets, family, title, subtitle):
    """dets: list of dicts with class_id, score, x1..y2. family: 'coco'|'oiv7'."""
    W, H = img.size
    canvas = Image.new("RGB", (W, H + 62), DARK)
    canvas.paste(img, (0, 62))
    overlay = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    dr = ImageDraw.Draw(overlay)
    f_title, f_lab, f_sub = font(21), font(16), font(13)
    dr.text((12, 8), title, font=f_title, fill=(240, 244, 250, 255))
    dr.text((12, 36), subtitle, font=f_sub, fill=(160, 176, 194, 255))
    lw = 2
    for d in sorted(dets, key=lambda x: x["score"]):
        table = OIV if family == "oiv7" else COCO
        meta = table[int(d["class_id"])]
        c = hexrgb(meta["color"])
        x1, y1, x2, y2 = [float(d[k]) for k in ("x1", "y1", "x2", "y2")]
        dr.rectangle([x1, y1, x2, y2], outline=c + (255,), width=lw)
        label = f"{meta['zh']} {meta['en']} {d['score']:.2f}"
        tb = dr.textbbox((0, 0), label, font=f_lab)
        tw, th = tb[2] - tb[0], tb[3] - tb[1]
        tx = max(0, min(int(x1), W - tw - 12))
        ty = int(y1) - th - 12
        if ty < 0:
            ty = int(y1) + 3
        dr.rounded_rectangle([tx, ty, tx + tw + 12, ty + th + 9], radius=5, fill=c + (240,))
        lum = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
        dr.text((tx + 6, ty + 3), label, font=f_lab, fill=(15, 15, 15, 255) if lum > 150 else (255, 255, 255, 255))
    comp = Image.alpha_composite(canvas.crop((0, 62, W, H + 62)).convert("RGBA"), overlay).convert("RGB")
    canvas.paste(comp, (0, 62))
    return canvas


def load_pred(path):
    d = json.load(open(path, encoding="utf-8"))
    return d["images"][0]["detections"]


def make_compare(images):
    out_dir = os.path.join(ROOT, "results", "compare")
    os.makedirs(out_dir, exist_ok=True)
    for name in images:
        img = Image.open(os.path.join(ROOT, "samples", "indoor", name + ".jpg")).convert("RGB")
        W, H = img.size
        cell_w = 760
        ratio = cell_w / W
        img = img.resize((cell_w, int(round(H * ratio))), Image.LANCZOS)
        base = os.path.join(ROOT, "results", "samples_v3", name)
        coco = load_pred(base + "__coco320.json")
        o320 = load_pred(base + "__oiv7320.json")
        o416 = load_pred(base + "__oiv7416.json")
        new = load_pred(base + "__oiv7320_new.json")
        panels = [
            (coco, "coco", "A · COCO-320 基线 (conf 0.35)", "person/chair/couch/tv/laptop/bottle/cup/book/potted plant/bed/sink 等常见类；无柜/架/门窗"),
            (o320, "oiv7", "B · OIV7-320 core (conf 0.20)", "OIV7 601 类，core 107 类 allowlist；新室内类：Cabinetry/Bookcase/Desk/Door/Window..."),
            (o416, "oiv7", "C · OIV7-416 core (conf 0.20)", "OIV7 最佳单模型档（新类更稳）；常见类仍弱于 COCO"),
            (coco + new, "hybrid", "D · 混合：COCO-320 + OIV7-320 仅新类 (conf 0.20)", "推荐：COCO 主检 + OIV7 只补 OIV7 独有室内类（Bookcase/Cabinetry/Curtain...）"),
        ]
        rendered = []
        for dets, fam, title, sub in panels:
            if fam == "hybrid":
                # Draw COCO boxes with COCO colors and OIV7 new-class boxes with OIV7 colors.
                W2, H2 = img.size
                canvas = Image.new("RGB", (W2, H2 + 62), DARK)
                canvas.paste(img, (0, 62))
                overlay = Image.new("RGBA", (W2, H2), (0, 0, 0, 0))
                dr = ImageDraw.Draw(overlay)
                f_title, f_lab, f_sub = font(21), font(16), font(13)
                dr.text((12, 8), title, font=f_title, fill=(240, 244, 250, 255))
                dr.text((12, 36), sub, font=f_sub, fill=(160, 176, 194, 255))
                # draw COCO then new OIV7 (so new boxes on top)
                for fam2, sub_dets in [("coco", coco), ("oiv7", new)]:
                    for d in sorted(sub_dets, key=lambda x: x["score"]):
                        meta = (OIV if fam2 == "oiv7" else COCO)[int(d["class_id"])]
                        c = hexrgb(meta["color"])
                        x1, y1, x2, y2 = [float(d[k]) for k in ("x1", "y1", "x2", "y2")]
                        dr.rectangle([x1, y1, x2, y2], outline=c + (255,), width=2)
                        label = f"{meta['zh']} {meta['en']} {d['score']:.2f}"
                        tb = dr.textbbox((0, 0), label, font=f_lab)
                        tw, th = tb[2] - tb[0], tb[3] - tb[1]
                        tx = max(0, min(int(x1), W2 - tw - 12))
                        ty = int(y1) - th - 12
                        if ty < 0:
                            ty = int(y1) + 3
                        dr.rounded_rectangle([tx, ty, tx + tw + 12, ty + th + 9], radius=5, fill=c + (240,))
                        lum = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]
                        dr.text((tx + 6, ty + 3), label, font=f_lab, fill=(15, 15, 15, 255) if lum > 150 else (255, 255, 255, 255))
                comp = Image.alpha_composite(canvas.crop((0, 62, W2, H2 + 62)).convert("RGBA"), overlay).convert("RGB")
                canvas.paste(comp, (0, 62))
                rendered.append((canvas, fam2, len(coco) + len(new)))
            else:
                rendered.append((annotate(img, dets, fam, title, sub), fam, len(dets)))
        ph = max(r[0].height for r in rendered)
        grid = Image.new("RGB", (cell_w * 2, ph * 2), DARK)
        for i, (p, fam, n) in enumerate(rendered):
            grid.paste(p, ((i % 2) * cell_w, (i // 2) * ph))
        out = os.path.join(out_dir, name + "_compare.jpg")
        grid.save(out, quality=92)
        print("wrote", out, "detections:", [(r[1], r[2]) for r in rendered])


def make_legend():
    """Legend PNG on dark background, grouped by semantic family, extended allowlist."""
    out_dir = os.path.join(ROOT, "results", "legend")
    os.makedirs(out_dir, exist_ok=True)
    for tag, idset in [("core", COL["allowlists"]["core"]["ids"]),
                       ("extended", COL["allowlists"]["extended"]["ids"]),
                       ("new_only", COL["allowlists"]["new_indoor"]["ids"])]:
        by_group = defaultdict(list)
        for cid in idset:
            by_group[OIV[cid]["group"]].append(OIV[cid])
        W = 1500
        pad = 22
        f_head, f_grp, f_item = font(30), font(22), font(15)
        # layout: each group wraps 4 columns
        col_w = (W - pad * 2) // 4
        row_h = 32
        y = 66
        draw_ops = []
        for g in COL["groups"]:
            members = sorted(by_group.get(g["id"], []), key=lambda c: -c["contrast_vs_bg"])
            if not members:
                continue
            draw_ops.append(("group", y, g))
            y += 38
            rows = (len(members) + 3) // 4
            for i, c in enumerate(members):
                draw_ops.append(("item", pad + (i % 4) * col_w, y + (i // 4) * row_h + 8, c))
            y += rows * row_h + 14
        H = y + pad
        img = Image.new("RGB", (W, H), DARK)
        dr = ImageDraw.Draw(img)
        dr.text((pad, 8), f"寻径 · 室内语义固定配色图例 — {tag} ({len(idset)} 类, 颜色按 class_id 唯一固定)", font=f_head, fill=(240, 244, 250))
        for op in draw_ops:
            if op[0] == "group":
                _, yy, g = op
                sw = hexrgb(COL["groups"][[x["id"] for x in COL["groups"]].index(g["id"])]["color_samples"][0] if False else "#FFFFFF")
                dr.rectangle([pad, yy + 4, pad + 14, yy + 22], fill=(120, 140, 160))
                dr.text((pad + 22, yy), f"{g['zh']}  ·  {g['color_family']}  ·  {g['count']} 类", font=f_grp, fill=(226, 234, 244))
            else:
                _, xx, yy, c = op
                rgb = tuple(c["rgb"])
                dr.rounded_rectangle([xx, yy, xx + 18, yy + 18], radius=4, fill=rgb)
                lum = 0.299 * rgb[0] + 0.587 * rgb[1] + 0.114 * rgb[2]
                dr.text((xx + 25, yy - 1), f"{c['zh']} {c['en']}", font=f_item, fill=(225, 232, 242) if lum < 200 else (200, 208, 218))
        out = os.path.join(out_dir, f"legend_indoor_{tag}.png")
        img.save(out)
        print("wrote", out, img.size)


if __name__ == "__main__":
    images = sys.argv[1:] or ["living_room_tv_couch", "kitchen_cabinets_sink_fridge", "bookcase_person_books", "living_room_dog_tv"]
    make_compare(images)
    make_legend()
