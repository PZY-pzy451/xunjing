#!/usr/bin/env python3
"""SELF-BUILT geometric fallback semantic labels for Isaac P0 (NOT task-38 annotator masks).

Because task-38's Isaac Sim semantic annotator crashed (Optix context errors) and its real masks may be
delayed, this script derives masks from the exported P0 scene geometry + camera poses:
  * scene.usda: 463 axis-aligned Cube prims (translate + scale; no rotations on cubes)
  * camera_poses.csv: cam0 optical world pose (RDF, quaternion qx,qy,qz,qw) for frames 0..99
  * K = [[480,0,320],[0,480,240],[0,0,1]] (P0 pinhole, no distortion)
  * ray-AABB z-buffer per frame (exact box visibility; no learned model, no hand drawing)
  * validated against P0 GT z-depth (depth_gt/cam0/*.npy): |rendered z - GT z| percentiles.

Class mapping by prim name (from generate_warehouse_smoke.py):
  0 floor:   Floor, T* tiles, Dash*, SideLine*, StartStrip, StopStrip, StartHatch*
  1 wall:    Wall*
  2 ceiling: Ceiling
  3 shelf:   PostFront*, PostRear*, Beam*, Board*
  4 pallet:  P0..P4
  5 carton:  Carton* (+ carton label plates *_L; label plates are tiny and physically attached to cartons)
  6 other:   Sign*, StartBanner*, SignBlock*, SignBoard, Panel*, Slat*, Hazard*, Chassis, Mast, CameraBar, cam*_Housing, any unassigned
Outputs: warehouse_semantic/data_fallback/{images/cam0,masks/semantic/cam0,labels.json,split.json,stats.json,contact_sheet.jpg,README.md}
Run: python scripts/make_fallback_masks.py [--frames 100] [--out data_fallback]
"""
import argparse
import csv
import json
import os
import re
import shutil
import time
from collections import Counter

import numpy as np
from PIL import Image, ImageDraw, ImageFont

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
IS = os.path.join(RESEARCH, "isaac_sim", "out")
SCENE = os.path.join(IS, "warehouse_smoke_01", "scene.usda")
POSES = os.path.join(IS, "warehouse_smoke_01", "camera_poses.csv")
RGB_DIR = os.path.join(IS, "warehouse_smoke_01", "cam0")
DEPTH_DIR = os.path.join(IS, "warehouse_smoke_01_depth", "depth_gt", "cam0")
W, H = 640, 480
FX = FY = 480.0; CX, CY = 320.0, 240.0
CLASSES = [
    {"id": 0, "en": "floor", "zh": "地面", "color": "#6B7280", "rgb": [107, 114, 128]},
    {"id": 1, "en": "wall", "zh": "墙", "color": "#93A4B8", "rgb": [147, 164, 184]},
    {"id": 2, "en": "ceiling", "zh": "天花板", "color": "#D0D5DD", "rgb": [208, 213, 221]},
    {"id": 3, "en": "shelf", "zh": "货架", "color": "#3B82F6", "rgb": [59, 130, 246]},
    {"id": 4, "en": "pallet", "zh": "托盘", "color": "#D97706", "rgb": [217, 119, 6]},
    {"id": 5, "en": "carton", "zh": "纸箱", "color": "#DE5D4A", "rgb": [222, 93, 74]},
    {"id": 6, "en": "other", "zh": "其他", "color": "#9B7BC9", "rgb": [155, 123, 201]},
]
CLASS_NAMES = [c["en"] for c in CLASSES]


def quat_to_R(qx, qy, qz, qw):
    n = qx * qx + qy * qy + qz * qz + qw * qw
    s = 2.0 / n
    return np.array([
        [1 - s * (qy * qy + qz * qz), s * (qx * qy - qz * qw), s * (qx * qz + qy * qw)],
        [s * (qx * qy + qz * qw), 1 - s * (qx * qx + qz * qz), s * (qy * qz - qx * qw)],
        [s * (qx * qz - qy * qw), s * (qy * qz + qx * qw), 1 - s * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def classify(name):
    if name == "Floor" or re.match(r"^T\d+_\d+$", name) or name.startswith(("Dash", "SideLine", "StartStrip", "StopStrip", "StartHatch")):
        return 0
    if name.startswith("Wall"):
        return 1
    if name == "Ceiling":
        return 2
    if name.startswith(("PostFront", "PostRear", "Beam", "Board")):
        return 3
    if re.match(r"^P\d+$", name):
        return 4
    if name.startswith("Carton") or re.match(r"^P\d+_Carton", name):
        return 5
    return 6


def parse_boxes():
    s = open(SCENE, encoding="utf-8", errors="replace").read()
    boxes = []
    for m in re.finditer(r'def Cube "([^"]+)"[^{]*\{(.*?)\n\s*\}', s, re.S):
        name, body = m.group(1), m.group(2)
        tr = re.search(r"xformOp:translate = \(([^)]+)\)", body)
        sc = re.search(r"xformOp:scale = \(([^)]+)\)", body)
        if not tr or not sc:
            continue
        t = np.array([float(x) for x in tr.group(1).split(",")], dtype=np.float64)
        scl = np.array([float(x) for x in sc.group(1).split(",")], dtype=np.float64)
        if len(t) != 3 or len(scl) != 3:
            continue
        boxes.append({"name": name, "cls": classify(name), "bmin": t - scl / 2, "bmax": t + scl / 2})
    return boxes


def load_poses():
    rows = list(csv.DictReader(open(POSES, encoding="utf-8")))
    out = []
    for r in rows:
        t = np.array([float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])])
        R = quat_to_R(float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"]), float(r["cam0_qw"]))
        out.append((int(r["frame_index"]), R, t))
    return out


def render_frame(boxes, R, t, uu, vv, rays_world, boxes_proj):
    """Ray-AABB z-buffer. rays_world precomputed (H,W,3) unnormalized dirs (z_cam=1)."""
    best_t = np.full((H, W), np.inf, dtype=np.float32)
    label = np.full((H, W), 6, dtype=np.uint8)  # default other
    for b, bbox in zip(boxes, boxes_proj):
        u0, v0, u1, v1 = bbox
        if u1 < 0 or v1 < 0 or u0 > W - 1 or v0 > H - 1:
            continue
        x0 = max(0, int(np.floor(u0))); x1 = min(W - 1, int(np.ceil(u1)))
        y0 = max(0, int(np.floor(v0))); y1 = min(H - 1, int(np.ceil(v1)))
        if x1 < x0 or y1 < y0:
            continue
        d = rays_world[y0:y1 + 1, x0:x1 + 1, :]  # (h,w,3)
        bmin = b["bmin"]; bmax = b["bmax"]
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = 1.0 / d
            t1 = (bmin[None, None, :] - t[None, None, :]) * inv
            t2 = (bmax[None, None, :] - t[None, None, :]) * inv
        tmin = np.nanmax(np.minimum(t1, t2), axis=2)
        tmax = np.nanmin(np.maximum(t1, t2), axis=2)
        hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0) & np.isfinite(tmin)
        sub = best_t[y0:y1 + 1, x0:x1 + 1]
        upd = hit & (tmin < sub)
        if upd.any():
            sub[upd] = tmin[upd]
            label[y0:y1 + 1, x0:x1 + 1][upd] = b["cls"]
    return label, best_t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(SRC, "data_fallback"))
    ap.add_argument("--frames", type=int, default=100)
    args = ap.parse_args()
    t0 = time.time()
    boxes = parse_boxes(); poses = load_poses()
    print(f"[fallback] boxes={len(boxes)} classes={dict(Counter(b['cls'] for b in boxes))}; poses={len(poses)}")
    assert poses[0][0] == 0
    R0, t0v = poses[0][1], poses[0][2]
    print("[fallback] frame0 cam pos", np.round(t0v, 3), "forward(+Z_cam->world)", np.round(R0 @ np.array([0, 0, 1.0]), 3), "right", np.round(R0 @ np.array([1.0, 0, 0]), 3), "down", np.round(R0 @ np.array([0, 1.0, 0]), 3))
    assert (R0 @ np.array([0, 0, 1.0]))[0] > 0.95, "camera +Z should look +X at frame 0"
    out = args.out; os.makedirs(os.path.join(out, "images", "cam0"), exist_ok=True); os.makedirs(os.path.join(out, "masks", "semantic", "cam0"), exist_ok=True)
    # pixel rays in camera optical frame (z=1) -> world directions
    uu, vv = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    dirs_cam = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)], axis=-1)
    depth_diffs = []; depth_ok2 = []; depth_ok5 = []; class_counts = np.zeros(7, dtype=np.int64); depth_valid_cnt = 0; rendered_inf_gt = 0
    for fi, R, t in poses[:args.frames]:
        rays = dirs_cam @ R.T  # (H,W,3) world dirs with cam z=1
        # per-box projected bbox from 8 corners
        boxes_proj = []
        for b in boxes:
            corners = np.array([[x, y, z] for x in (b["bmin"][0], b["bmax"][0]) for y in (b["bmin"][1], b["bmax"][1]) for z in (b["bmin"][2], b["bmax"][2])], dtype=np.float64)
            pc = (corners - t[None, :]) @ R  # camera coords = R^T (p-t)
            z = pc[:, 2]
            if (z <= 0.02).any():
                # box crosses the camera plane (e.g., floor/walls/ceiling/long beams): projected
                # corners alone under-cover the image -> test the full image bbox (ray-AABB is exact).
                boxes_proj.append((-2, -2, W + 2, H + 2) if (z > 0.02).any() else (1, 1, 0, 0))
                continue
            sx = W / 2 + FX * pc[:, 0] / z + 0.5; sy = H / 2 + FY * pc[:, 1] / z + 0.5
            boxes_proj.append((sx.min() - 1, sy.min() - 1, sx.max() + 1, sy.max() + 1))
        label, best_t = render_frame(boxes, R, t, uu, vv, rays, boxes_proj)
        # validate depth vs GT z
        dp = os.path.join(DEPTH_DIR, f"{fi:06d}.npy")
        if os.path.exists(dp):
            gt = np.load(dp).astype(np.float64)
            valid = np.isfinite(gt) & (gt > 0)
            rv = np.isfinite(best_t) & (best_t > 0)
            both = valid & rv
            diff = np.abs(best_t[both] - gt[both])
            depth_diffs.append(float(np.median(diff))); depth_ok2.append(float((diff < 0.02).mean())); depth_ok5.append(float((diff < 0.05).mean())); depth_valid_cnt += int(both.sum()); rendered_inf_gt += int((valid & ~rv).sum())
        class_counts += np.bincount(label.reshape(-1), minlength=7)[:7]
        Image.fromarray(label, mode="L").save(os.path.join(out, "masks", "semantic", "cam0", f"{fi:06d}.png"))
        shutil.copy2(os.path.join(RGB_DIR, f"{fi:06d}.png"), os.path.join(out, "images", "cam0", f"{fi:06d}.png"))
        if (fi + 1) % 20 == 0:
            print(f"  frame {fi+1}/{min(args.frames, len(poses))} (t={time.time()-t0:.1f}s) medDepthDiff={np.median(depth_diffs[-20:])*1000:.2f}mm <2cm={np.mean(depth_ok2[-20:])*100:.1f}%")
    print(f"[fallback] done {min(args.frames, len(poses))} frames in {time.time()-t0:.1f}s; depth |render-GT| median={np.median(depth_diffs)*1000:.2f}mm; frac<2cm={np.mean(depth_ok2)*100:.2f}% frac<5cm={np.mean(depth_ok5)*100:.2f}%; rendered_inf_while_gt_valid={rendered_inf_gt}")
    split = {"train": list(range(0, 70)), "val": list(range(70, 85)), "test": list(range(85, 100))}
    json.dump({"schema": "xunjing.warehouse_semantic.fallback_labels/1", "note": "SELF-BUILT geometric fallback labels from scene.usda Cube AABB z-buffer + camera_poses + K; NOT isaac-data task-38 RL annotator masks; no hand drawing. Validated against P0 GT z-depth.", "classes": CLASSES}, open(os.path.join(out, "labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    json.dump(split, open(os.path.join(out, "split.json"), "w"), indent=1)
    stats = {"schema": "xunjing.warehouse_semantic.fallback_stats/1", "frames": min(args.frames, len(poses)), "width": W, "height": H,
             "class_pixels_total": {CLASS_NAMES[c]: int(class_counts[c]) for c in range(7)}, "class_pct_total": {CLASS_NAMES[c]: round(100.0 * class_counts[c] / max(1, class_counts.sum()), 3) for c in range(7)},
             "split": split, "depth_validation": {"median_abs_diff_mm": float(np.median(depth_diffs) * 1000), "p90_abs_diff_mm": float(np.percentile(depth_diffs, 90) * 1000), "frac_abs_diff_lt_2cm": float(np.mean(depth_ok2)), "frac_abs_diff_lt_5cm": float(np.mean(depth_ok5)), "note": "rendered z-buffer z vs P0 GT z-depth (distance_to_image_plane); mismatch can come from box-vs-mesh primitives, subpixel edges, RTX vs analytic camera convention"},
             "prim_count": len(boxes), "prim_class_counts": dict(Counter(CLASS_NAMES[b["cls"]] for b in boxes)),
             "source": {"scene_usda": SCENE, "camera_poses": POSES, "rgb": RGB_DIR, "depth_gt_validation_only": DEPTH_DIR},
             "caveat": "Fallback labels are exact for the axis-aligned USD Cube primitives (463 cubes), but Isaac Sim RL annotator may differ slightly at anti-aliased edges/subpixel; not from task-38. Use task-38 masks if/when delivered."}
    json.dump(stats, open(os.path.join(out, "stats.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # contact sheet: 4 frames RGB | GT-depth turbo | fallback mask | overlay
    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.cm as cm
        picks = [0, 33, 66, 99]
        cells = []
        for fi in picks:
            rgb = Image.open(os.path.join(RGB_DIR, f"{fi:06d}.png")).convert("RGB")
            gt = np.load(os.path.join(DEPTH_DIR, f"{fi:06d}.npy")).astype(np.float64)
            vis = np.where(np.isfinite(gt), np.clip((gt - 0.8) / (12 - 0.8), 0, 1), 1.0)
            dep = Image.fromarray((cm.turbo(vis)[:, :, :3] * 255).astype(np.uint8))
            mask = np.array(Image.open(os.path.join(out, "masks", "semantic", "cam0", f"{fi:06d}.png")))
            pal = np.array([c["rgb"] for c in CLASSES], dtype=np.uint8)
            mcol = Image.fromarray(pal[mask].astype(np.uint8))
            alpha = 0.55; ov = (np.asarray(rgb, dtype=np.float32) * (1 - alpha) + pal[mask].astype(np.float32) * alpha).clip(0, 255).astype(np.uint8); ov = Image.fromarray(ov)
            row = Image.new("RGB", (W * 4, H + 26), (11, 17, 24))
            for j, (im, cap) in enumerate([(rgb, f"RGB frame {fi:03d}"), (dep, "P0 GT z-depth (turbo 0.8-12m)"), (mcol, "fallback semantic mask (7 classes)"), (ov, "overlay")]):
                row.paste(im, (j * W, 26)); ImageDraw.Draw(row).text((j * W + 6, 6), cap, fill=(238, 243, 250))
            cells.append(row)
        sheet = Image.new("RGB", (W * 4, (H + 26) * len(cells)), (11, 17, 24))
        for i, r in enumerate(cells): sheet.paste(r, (0, i * (H + 26)))
        sheet.save(os.path.join(out, "contact_sheet.jpg"), quality=90)
    except Exception as e:
        print("[fallback] contact sheet warn:", e)
    print("[fallback] wrote", out)


if __name__ == "__main__":
    main()
