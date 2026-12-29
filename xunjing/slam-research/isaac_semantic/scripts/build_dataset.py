"""Post-process C1 raw semantic/instance masks into the final train-ready dataset (task-38).

Reads:  data/raw/render_manifest.json, data/raw/prim_semantics.json, data/raw/frames/*.json,
        data/images/cam0/*.png, data/masks/{semantic,instance}/cam0/*.{png,npy}
Writes: labels.json, split.json, instance_map.json, boxes2d.json, boxes3d.json, stats.json,
        semantic_meta.csv, coco_detection.json, labels_yolo_det/cam0/*.txt, labels_yolo_seg/cam0/*.txt,
        masks/semantic_vis/cam0/*.png, masks/instance_vis/cam0/*.png,
        contact_sheet.jpg, contact_sheet_all100_semantic.jpg, contact_sheet_all100_instance.jpg,
        camera_poses.csv / calib.json (copies from P0), manifest.json, SHA256SUMS.txt.

Works for either mask source (raw manifest `mask_source`):
  - prim_path_bbox_geometry_z_buffer_fallback  (P0 depth + poses + scene AABBs)
  - rtx_semantic_instance_annotators           (if the Isaac annotator render completes)
Run (from isaac_semantic/):  python scripts/build_dataset.py --data data
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import shutil
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 640, 480
MIN_BOX_PX = 16
SPLIT_DEF = {"train": list(range(0, 70)), "val": list(range(70, 85)), "test": list(range(85, 100))}
SELECT_FRAMES = [0, 25, 50, 75, 99]
SPLIT_OF = {k: s for s, ks in SPLIT_DEF.items() for k in ks}
HERE = Path(__file__).resolve().parent.parent
DEFAULT_DATA = HERE / "data"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def hex_to_rgb(h):
    h = h.lstrip("#")
    return [int(h[i:i + 2], 16) for i in (0, 2, 4)]


def inst_color(gid: int):
    if gid <= 0:
        return (0, 0, 0)
    x = (gid * 0.6180339887498949) % 1.0
    import colorsys
    r, g, b = colorsys.hsv_to_rgb(x, 0.62, 0.96)
    return (int(r * 255), int(g * 255), int(b * 255))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, default=DEFAULT_DATA)
    ap.add_argument("--p0", type=Path, default=None)
    args = ap.parse_args()
    data = args.data.resolve()
    p0 = (args.p0 or (data.parent.parent / "isaac_sim" / "out" / "warehouse_smoke_01")).resolve()
    t0 = time.perf_counter()
    log = lambda s: print(f"[BUILD {time.strftime('%H:%M:%S')}] {s}", flush=True)

    rman = json.loads((data / "raw" / "render_manifest.json").read_text(encoding="utf-8"))
    pmeta = json.loads((data / "raw" / "prim_semantics.json").read_text(encoding="utf-8"))
    classes = pmeta.get("classes") or rman.get("classes")
    assert [c["name"] for c in classes] == ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]
    instances = pmeta["instances"]
    instances = sorted(instances, key=lambda a: a["global_id"])
    gid_to_inst = {a["global_id"]: a for a in instances}
    raw_frames = []
    for f in sorted((data / "raw" / "frames").glob("*.json")):
        raw_frames.append(json.loads(f.read_text(encoding="utf-8")))
    raw_frames.sort(key=lambda r: r["frame"])
    frames = [r["frame"] for r in raw_frames]
    assert frames == list(range(100)), f"expected frames 0..99, got {frames[:3]}..{frames[-3:]}"
    mask_source = rman.get("mask_source", pmeta.get("mask_source", "unknown"))
    if mask_source in ("unknown", "", None):
        # RL render manifest created by render_semantics.py: detect from annotator list / frame audits
        if any("semantic_segmentation" in str(a) for a in rman.get("annotators", [])) or "depth_audit" in (raw_frames[0] if raw_frames else {}):
            mask_source = "rtx_semantic_instance_annotators"
            log("mask_source detected from manifest/annotators: rtx_semantic_instance_annotators")
    log(f"raw frames: {len(frames)}; instances: {len(instances)}; mask_source={mask_source}")

    # Recompute per-frame semantic/instance counts + bboxes DIRECTLY from the final masks (authoritative).
    # (raw frames retain audits/sdf; RL instance gap-fill in finalize_rl.py updates masks and raw; recomputing
    #  here guarantees boxes2d/instance_map/stats always describe the actual saved masks.)
    gid_class_lut = np.zeros(len(instances) + 1, dtype=np.uint8)
    for a in instances:
        gid_class_lut[a["global_id"]] = a["class_id"]
    mask_mismatch_total = 0
    for r in raw_frames:
        k = r["frame"]
        sem = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy").astype(np.int32)
        sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
        gids, counts = np.unique(inst, return_counts=True)
        _m = gids > 0
        gids = gids[_m]; counts = counts[_m]
        xmin = np.full(len(instances) + 1, W, dtype=np.int32); ymin = np.full(len(instances) + 1, H, dtype=np.int32)
        xmax = np.full(len(instances) + 1, -1, dtype=np.int32); ymax = np.full(len(instances) + 1, -1, dtype=np.int32)
        ys, xs = np.nonzero(inst > 0)
        if ys.size:
            g = inst[ys, xs]
            np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys)
            np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
        inst_counts = {int(a): int(b) for a, b in zip(gids, counts)}
        inst_bboxes = {int(a): [int(xmin[a]), int(ymin[a]), int(xmax[a]), int(ymax[a])] for a in gids}
        valid = sem != 255
        mm = int((gid_class_lut[inst[valid]] != sem[valid]).sum())
        mask_mismatch_total += mm
        r["sem_counts"] = [int(v) for v in sem_hist[:len(classes)]]
        r["unlabeled_px"] = int(sem_hist[255])
        r["instance_counts"] = {str(a): b for a, b in inst_counts.items()}
        r["instance_bboxes_xyxy"] = {str(a): b for a, b in inst_bboxes.items()}
        r["n_visible_instances"] = int(len(inst_counts))
        r["instance_pixels_total"] = int((inst > 0).sum())
        r["background_or_unmapped_px"] = int((inst == 0).sum())
        r["sem_inst_mismatch_px"] = mm
    log(f"masks recomputed from disk: mask semantic-vs-instance mismatch = {mask_mismatch_total} px")

    # For the RL-annotator run, the render pass saved re-rendered RGB (~1.5/255 from P0). Replace
    # images/cam0 with the P0 original RGB (identical pose/frame; masks are geometry ID passes, not
    # shading-dependent) so every dataset release has images/cam0 == P0 cam0 exactly.
    if "annotator" in mask_source or "rtx" in mask_source:
        for k in range(100):
            shutil.copyfile(p0 / "cam0" / f"{k:06d}.png", data / "images" / "cam0" / f"{k:06d}.png")
        log("RL run: images/cam0 replaced by P0 original RGB (same pose; masks from RL ID pass); re-rendered RGB diff was ~1/255 in raw/rgb_audit")

    # ---------------- copies: camera poses / calib (for 3D box projection & consumers) ----------------
    shutil.copyfile(p0 / "camera_poses.csv", data / "camera_poses.csv")
    shutil.copyfile(p0 / "calib.json", data / "calib.json")

    # ---------------- labels.json ----------------
    labels = {
        "schema": "xj-sim/warehouse_semantic_labels/1.0",
        "task": "task-38 C1 warehouse semantic/instance masks (P0 warehouse_smoke_01, cam0, 100 frames)",
        "taxonomy_version": "warehouse7-v1",
        "num_classes": len(classes),
        "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"], "rgb": c["rgb"]} for c in classes],
        "ignore_id_semantic": 255,
        "ignore_id_instance": 0,
        "semantic_mask": "uint8 PNG/NPY, 0..6 class id; 255 = unlabeled/invalid GT depth (bright band, ~0.13%)",
        "instance_mask": "uint16 PNG/NPY, 0 = unlabeled/invalid; 1..N = global logical instance ids (see instance_map.json); stable across frames in this release",
        "instance_grouping": "logical instances: cartons include their label plates; rack posts/beams/boards of a bay+side are one 'shelf' instance; floor includes tiles+marks; door parts, sign parts, each light panel, robot rig are separate logical instances",
        "subclass_note": "instance_map.json + boxes2d/3d carry subclass values (door/sign/light_fixture/robot/carton/rack_bay/pallet/wall/floor/ceiling) for optional finer grouping",
        "coarse_merge_options": {
            "coarse4": {
                "description": "optional coarser grouping (not used for saved masks)",
                "mapping": {"0": 0, "1": 0, "2": 0, "3": 0, "4": 1, "5": 2, "6": 3},
                "names": ["structure(floor+wall+ceiling+shelf)", "pallet", "carton", "other"],
            }
        },
        "color_note": "semantic_vis colors use class rgb; instance_vis colors use deterministic golden-ratio HSV per global instance id",
        "source_note": "GT-derived labels for offline training/eval. Mask source = " + mask_source + (" (semantic = RL RTX annotator; instance = RL + 0.473% geometric gap fill)" if "annotator" in mask_source else " (prim-path/AABB geometry z-buffer fallback, NOT RL annotator)"),
    }
    write_json(data / "labels.json", labels)

    # ---------------- split.json ----------------
    split = {
        "schema": "xj-sim/warehouse_semantic_split/1.0",
        "split_policy": "chronological by camera frame index (0..99); disjoint frames; same scene/continuous trajectory -> SMALL-DATA split, not cross-scene generalisation",
        "seed": 0,
        "counts": {s: len(ks) for s, ks in SPLIT_DEF.items()},
        "train": SPLIT_DEF["train"], "val": SPLIT_DEF["val"], "test": SPLIT_DEF["test"],
        "frame_to_split": {str(k): SPLIT_OF[k] for k in range(100)},
        "notes": [
            "P0 100 frames only (no augmentation): train 70 / val 15 / test 15.",
            "Chronological split: val/test are later views of the same 1.26 m camera trajectory; expected distribution shift (later frames move forward).",
            "No frames share across splits; no leakage by frame/time.",
            "If augmentation is added later, split by sequence/trajectory and never mix augmented copies of the same frame across splits.",
        ],
    }
    write_json(data / "split.json", split)

    # ---------------- instance_map.json ----------------
    inst_map = []
    total_px_all = 100 * W * H
    for a in instances:
        gid = a["global_id"]
        fames_vis = [r["frame"] for r in raw_frames if str(gid) in r["instance_counts"]]
        pix = [r["instance_counts"][str(gid)] for r in raw_frames if str(gid) in r["instance_counts"]]
        boxes = [r["instance_bboxes_xyxy"][str(gid)] for r in raw_frames if str(gid) in r["instance_bboxes_xyxy"]]
        aabb = None
        if a.get("aabb_min") is not None and a.get("aabb_max") is not None:
            mn = [float(v) for v in a["aabb_min"]]; mx = [float(v) for v in a["aabb_max"]]
            aabb = {"min": mn, "max": mx, "center": [(mn[i] + mx[i]) / 2 for i in range(3)], "size": [mx[i] - mn[i] for i in range(3)]}
        if a["uid"] == "robot_rig":
            # camera-locked rig: never observed; raw AABB is only its default pose and not meaningful for 3D boxes
            aabb = None
        inst_map.append({
            "global_id": gid, "instance_name": a.get("instance_name", f"{a['class_name']}_{gid:03d}"),
            "uid": a["uid"], "class_id": a["class_id"], "class_name": a["class_name"],
            "subclass": a["subclasses"][0] if len(a["subclasses"]) == 1 else "+".join(a["subclasses"]),
            "subclasses": a["subclasses"], "prim_paths": a["prim_paths"], "prim_count": len(a["prim_paths"]),
            "aabb_world_m": aabb, "yaw_rad": 0.0,
            "visible": bool(fames_vis), "n_visible_frames": len(fames_vis),
            "first_frame": int(min(fames_vis)) if fames_vis else None, "last_frame": int(max(fames_vis)) if fames_vis else None,
            "total_pixels": int(sum(pix)), "max_pixels_in_frame": int(max(pix)) if pix else 0,
            "pixel_fraction_of_all_frames": float(sum(pix) / total_px_all),
            "frames_visible": fames_vis,
        })
    write_json(data / "instance_map.json", {"schema": "xj-sim/warehouse_instance_map/1.0", "n_instances_total": len(inst_map),
                                             "n_instances_visible": sum(1 for a in inst_map if a["visible"]),
                                             "note": "global_id = stable instance id in masks/instance; visible=false instances (e.g. robot_rig) never observed from cam0",
                                             "instances": inst_map})
    log(f"instance_map: total={len(inst_map)} visible={sum(1 for a in inst_map if a['visible'])}")

    # ---------------- boxes2d.json + YOLO/COCO ----------------
    import cv2  # available in Isaac python; optional for YOLO-seg polygons
    yolo_det_dir = data / "labels_yolo_det" / "cam0"; yolo_seg_dir = data / "labels_yolo_seg" / "cam0"
    yolo_det_dir.mkdir(parents=True, exist_ok=True); yolo_seg_dir.mkdir(parents=True, exist_ok=True)
    boxes2d_frames = []
    n_boxes_total = 0; n_tiny = 0; boxes_by_class = {c["name"]: 0 for c in classes}
    coco_images, coco_anns = [], []
    ann_id = 1
    for r in raw_frames:
        k = r["frame"]
        sp = SPLIT_OF[k]
        boxes = []
        det_lines, seg_lines = [], []
        for gs, cnt in r["instance_counts"].items():
            gid = int(gs)
            if cnt < MIN_BOX_PX:
                n_tiny += 1
                continue
            x0, y0, x1, y1 = r["instance_bboxes_xyxy"][gs]
            inst = gid_to_inst[gid]
            bw, bh = x1 - x0 + 1, y1 - y0 + 1
            box = {
                "instance_id": gid, "uid": inst["uid"], "class_id": inst["class_id"], "class_name": inst["class_name"],
                "subclass": inst["subclasses"][0] if len(inst["subclasses"]) == 1 else "+".join(inst["subclasses"]),
                "bbox_xyxy": [int(x0), int(y0), int(x1), int(y1)], "bbox_xywh": [int(x0), int(y0), int(bw), int(bh)],
                "bbox_cxcywh_norm": [round((x0 + x1 + 1) / 2 / W, 6), round((y0 + y1 + 1) / 2 / H, 6), round(bw / W, 6), round(bh / H, 6)],
                "pixel_count": int(cnt), "bbox_area_px": int(bw * bh), "fill_ratio": round(cnt / (bw * bh), 4),
                "score": 1.0, "truncated": bool(x0 <= 0 or y0 <= 0 or x1 >= W - 1 or y1 >= H - 1),
                "occluded": False, "iscrowd": 0, "split": sp,
            }
            boxes.append(box)
            boxes_by_class[box["class_name"]] += 1
            det_lines.append(f"{box['class_id']} {box['bbox_cxcywh_norm'][0]:.6f} {box['bbox_cxcywh_norm'][1]:.6f} {box['bbox_cxcywh_norm'][2]:.6f} {box['bbox_cxcywh_norm'][3]:.6f}")
            # YOLO-seg polygon from instance mask (external contour(s); largest contour)
            try:
                m = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
                ys, xs = np.nonzero(m == gid)
                bx0, by0, bx1, by1 = max(0, x0 - 1), max(0, y0 - 1), min(W - 1, x1 + 1), min(H - 1, y1 + 1)
                sub = (m[by0:by1 + 1, bx0:bx1 + 1] == gid).astype(np.uint8)
                contours, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                if contours:
                    c = max(contours, key=cv2.contourArea)
                    if len(c) >= 3:
                        eps = 1.2
                        ap = cv2.approxPolyDP(c, eps, True).reshape(-1, 2)
                        if len(ap) >= 3:
                            pts = []
                            for px, py in ap:
                                pts.extend([round((px + bx0) / W, 6), round((py + by0) / H, 6)])
                            seg_lines.append(f"{box['class_id']} " + " ".join(f"{v:.6f}" for v in pts))
            except Exception as exc:  # noqa: BLE001
                if k == 0:
                    log(f"YOLO-seg polygon failed frame0: {exc}")
            # COCO detection annotation (bbox only)
            coco_anns.append({"id": ann_id, "image_id": k + 1, "category_id": box["class_id"], "bbox": [float(x0), float(y0), float(bw), float(bh)],
                              "area": float(cnt), "iscrowd": 0, "segmentation": [], "attributes": {"instance_id": gid, "split": sp, "truncated": box["truncated"]}})
            ann_id += 1
        boxes.sort(key=lambda b: (-b["pixel_count"], b["instance_id"]))
        n_boxes_total += len(boxes)
        (yolo_det_dir / f"{k:06d}.txt").write_text("\n".join(det_lines) + ("\n" if det_lines else ""), encoding="utf-8")
        (yolo_seg_dir / f"{k:06d}.txt").write_text("\n".join(seg_lines) + ("\n" if seg_lines else ""), encoding="utf-8")
        boxes2d_frames.append({"frame": k, "split": sp, "image": f"images/cam0/{k:06d}.png", "n_boxes": len(boxes),
                               "n_visible_instances": r["n_visible_instances"], "n_tiny_lt16px_dropped": r["n_visible_instances"] - len(boxes),
                               "boxes": boxes})
        coco_images.append({"id": k + 1, "file_name": f"images/cam0/{k:06d}.png", "width": W, "height": H, "split": sp})
    write_json(data / "boxes2d.json", {"schema": "xj-sim/warehouse_boxes2d/1.0", "image_size_wh": [W, H], "min_pixels": MIN_BOX_PX,
                                         "note": "2D boxes = tight bbox of VISIBLE instance pixels in masks/instance (not full 3D-projected bbox); score=1.0 (GT); class ids match labels.json; class 0=floor etc. are 'stuff' classes; for object detection consider classes 3..6 or merge.",
                                         "n_boxes_total": n_boxes_total, "boxes_by_class": boxes_by_class, "frames": boxes2d_frames})
    write_json(data / "coco_detection.json", {"info": {"description": "XJ warehouse P0 cam0 detection boxes (visible-mask bbox GT); categories = labels.json ids 0..6", "version": "1.0"},
                                               "licenses": [], "images": coco_images, "annotations": coco_anns,
                                               "categories": [{"id": c["id"], "name": c["name"], "supercategory": "warehouse"} for c in classes]})
    # tiny data.yaml to make YOLO consumers happy
    (data / "data_yolo.yaml").write_text(
        "path: .\ntrain: images/cam0\nval: images/cam0\ntest: images/cam0\nnc: 7\nnames:\n" +
        "".join(f"  {c['id']}: {c['name']}\n" for c in classes) +
        "# NOTE: use split.json for train/val/test frame ids; this yaml intentionally does not duplicate image folders.\n"
        "# labels_yolo_det/cam0/<frame>.txt = detection (cls cx cy w h); labels_yolo_seg/cam0/<frame>.txt = segmentation polygons (cls x1 y1 ...)\n",
        encoding="utf-8")
    log(f"boxes2d: total={n_boxes_total}, tiny_dropped={n_tiny}, by_class={json.dumps(boxes_by_class)}")

    # ---------------- boxes3d.json ----------------
    b3 = []
    for a in inst_map:
        aabb = a["aabb_world_m"]
        b3.append({"global_id": a["global_id"], "uid": a["uid"], "instance_name": a["instance_name"],
                   "class_id": a["class_id"], "class_name": a["class_name"], "subclass": a["subclass"],
                   "aabb_min": aabb["min"] if aabb else None, "aabb_max": aabb["max"] if aabb else None,
                   "center": aabb["center"] if aabb else None, "size": aabb["size"] if aabb else None,
                   "yaw_rad": 0.0, "box_format": "axis_aligned_aabb_world", "visible": a["visible"],
                   "n_visible_frames": a["n_visible_frames"],
                   "note": (None if aabb else "camera-locked robot rig (behind camera, never observed); AABB intentionally not provided")})
    write_json(data / "boxes3d.json", {
        "schema": "xj-sim/warehouse_boxes3d/1.0",
        "coordinate_system": "world: right-handed Z-up, metres; +X along aisle (initial camera forward), +Y left, +Z up; camera poses in camera_poses.csv (cam0 optical RDF -> world)",
        "box_format": "axis-aligned AABB in world; all P0 warehouse boxes are axis-aligned; yaw=0 for all boxes",
        "note": "3D boxes are STATIC world AABBs of the logical instance prim union (all prims, incl. occluded parts), computed from scene.usda Cube geometry (and validated against GT depth in validate_semantics.py). Per-frame visibility: boxes2d.json frames[].boxes[].instance_id / instance_map.json frames_visible. For 3D detection: project AABB corners with camera_poses.csv + K (calib.json). Robot rig is not observed (AABB null; not in rasterization).",
        "n_instances": len(b3), "instances": b3})

    # ---------------- stats.json + semantic_meta.csv + visualizations + contact sheets ----------------
    cls_rgb = {c["id"]: tuple(c["rgb"]) for c in classes}
    sem_tot = np.zeros(len(classes), dtype=np.int64)
    per_frame_rows = []
    per_split = {s: {"frames": len(ks), "pixels_total": len(ks) * W * H, "class_pixels": np.zeros(len(classes), dtype=np.int64), "class_pixels_labeled": 0} for s, ks in SPLIT_DEF.items()}
    vis_sem_dir = data / "masks" / "semantic_vis" / "cam0"; vis_sem_dir.mkdir(parents=True, exist_ok=True)
    vis_inst_dir = data / "masks" / "instance_vis" / "cam0"; vis_inst_dir.mkdir(parents=True, exist_ok=True)
    for r in raw_frames:
        k = r["frame"]; sp = SPLIT_OF[k]
        sem = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
        # sanity: masks agree with raw counts
        if sem.shape != (H, W) or inst.shape != (H, W):
            raise RuntimeError(f"frame {k}: bad mask shape {sem.shape} {inst.shape}")
        if int((sem == 255).sum()) != int(r["unlabeled_px"]):
            raise RuntimeError(f"frame {k}: unlabeled mismatch")
        counts = [int((sem == c["id"]).sum()) for c in classes]
        if counts != r["sem_counts"]:
            raise RuntimeError(f"frame {k}: sem counts mismatch {counts} vs {r['sem_counts']}")
        sem_tot += np.array(counts, dtype=np.int64)
        per_split[sp]["class_pixels"] += np.array(counts, dtype=np.int64)
        per_split[sp]["class_pixels_labeled"] += int((sem != 255).sum())
        # colorized masks
        sem_rgb = np.zeros((H, W, 3), dtype=np.uint8)
        for c in classes:
            sem_rgb[sem == c["id"]] = cls_rgb[c["id"]]
        sem_rgb[sem == 255] = (0, 0, 0)
        Image.fromarray(sem_rgb).save(vis_sem_dir / f"{k:06d}.png")
        inst_rgb = np.zeros((H, W, 3), dtype=np.uint8)
        for gid in np.unique(inst):
            if gid > 0:
                inst_rgb[inst == gid] = inst_color(int(gid))
        Image.fromarray(inst_rgb).save(vis_inst_dir / f"{k:06d}.png")
        sdf = r.get("sdf_stats") or {}
        row = {"frame": k, "split": sp, "timestamp_ns": r["timestamp_ns"],
               **{f"px_{c['name']}": counts[c["id"]] for c in classes},
               "px_unlabeled": int((sem == 255).sum()), "labeled_frac": round(float((sem != 255).mean()), 6),
               "n_visible_instances": r["n_visible_instances"],
               "n_boxes_ge16": sum(1 for gs, cnt in r["instance_counts"].items() if cnt >= MIN_BOX_PX),
               "sdf_median_mm": round(sdf["median_m"] * 1000, 3) if "median_m" in sdf else "",
               "sdf_p90_mm": round(sdf["p90_m"] * 1000, 3) if "p90_m" in sdf else "",
               "sdf_frac_le10mm": round(sdf["frac_le_10mm"], 5) if "frac_le_10mm" in sdf else "",
               "sdf_frac_gt30mm": round(sdf["frac_gt_30mm"], 5) if "frac_gt_30mm" in sdf else "",
               "rgb_mad_vs_p0": round(r["rgb_audit"]["mean_abs_diff_vs_p0"], 4),
               "usd_vs_p0_pose_err_m": round(r.get("usd_vs_p0_cam_pos_err_m", 0.0), 9)}
        per_frame_rows.append(row)

    # contact sheets
    try:
        font = ImageFont.truetype("arial.ttf", 15)
        font_small = ImageFont.truetype("arial.ttf", 11)
    except Exception:  # noqa: BLE001
        font = ImageFont.load_default(); font_small = font
    tw, th, pad, top = 400, 300, 6, 24
    sheet = Image.new("RGB", (3 * tw + 4 * pad, len(SELECT_FRAMES) * (th + top) + pad), (20, 20, 24))
    dr = ImageDraw.Draw(sheet)
    for ri, k in enumerate(SELECT_FRAMES):
        yy = pad + ri * (th + top)
        for ci, (title, path) in enumerate((("RGB (P0 cam0)", data / "images" / "cam0" / f"{k:06d}.png"),
                                           ("semantic mask (7 classes)", vis_sem_dir / f"{k:06d}.png"),
                                           ("instance mask (logical ids)", vis_inst_dir / f"{k:06d}.png"))):
            xx = pad + ci * (tw + pad)
            dr.text((xx, yy + 3), f"frame {k:03d} [{SPLIT_OF[k]}]  {title}", fill=(235, 235, 235), font=font)
            sheet.paste(Image.open(path).convert("RGB").resize((tw, th), Image.LANCZOS), (xx, yy + top))
    sheet.save(data / "contact_sheet.jpg", quality=90)

    def grid_sheet(paths, out_path, title, subdir):
        cols, rows = 10, 10
        tw_, th_ = 128, 96
        g = Image.new("RGB", (cols * tw_, rows * th_), (15, 15, 18))
        gd = ImageDraw.Draw(g)
        for i in range(100):
            im = Image.open(paths[i]).convert("RGB").resize((tw_, th_), Image.LANCZOS)
            x = (i % cols) * tw_; y = (i // cols) * th_
            g.paste(im, (x, y))
            gd.text((x + 3, y + 2), f"{i:03d}", fill=(255, 255, 255), font=font_small)
        g.save(out_path, quality=88)
    grid_sheet([vis_sem_dir / f"{k:06d}.png" for k in range(100)], data / "contact_sheet_all100_semantic.jpg", "semantic", "semantic")
    grid_sheet([vis_inst_dir / f"{k:06d}.png" for k in range(100)], data / "contact_sheet_all100_instance.jpg", "instance", "instance")
    # RGB grid all 100 too (quick visual)
    grid_sheet([data / "images" / "cam0" / f"{k:06d}.png" for k in range(100)], data / "contact_sheet_all100_rgb.jpg", "rgb", "rgb")
    log("contact sheets written")

    # semantic_meta.csv
    with open(data / "semantic_meta.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(per_frame_rows[0].keys()))
        w.writeheader(); w.writerows(per_frame_rows)

    # stats.json
    total_labeled = int(sem_tot.sum())
    inst_vis = [a for a in inst_map if a["visible"]]
    stats = {
        "schema": "xj-sim/warehouse_semantic_stats/1.0",
        "dataset": "isaac_p0_warehouse_semantic_cam0_v1",
        "mask_source": mask_source,
        "annotation_note": rman.get("annotation_note", ""),
        "instance_gap_fill": rman.get("instance_gap_fill"),
        "frames": 100, "cam": "cam0 (left, +Y)", "image_size_wh": [W, H], "rgb": "P0 original cam0 RGB (images/cam0 == isaac_sim/out/warehouse_smoke_01/cam0)",
        "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"],
                     "pixels_total": int(sem_tot[c["id"]]), "pixel_fraction_of_labeled": float(sem_tot[c["id"]] / total_labeled),
                     "pixel_fraction_of_all_pixels": float(sem_tot[c["id"]] / total_px_all),
                     "mean_pixels_per_frame": float(sem_tot[c["id"]] / 100),
                     "instances_total": int(sum(1 for a in inst_map if a["class_id"] == c["id"])),
                     "instances_visible": int(sum(1 for a in inst_vis if a["class_id"] == c["id"])),
                     "boxes2d_ge16px": int(boxes_by_class[c["name"]])} for c in classes],
        "coverage": {"total_pixels": total_px_all, "labeled_pixels": total_labeled, "unlabeled_pixels": int(total_px_all - total_labeled),
                     "labeled_fraction": float(total_labeled / total_px_all),
                     "unlabeled_fraction": float((total_px_all - total_labeled) / total_px_all),
                     "unlabeled_per_frame_min_max": [int(min(r["unlabeled_px"] for r in raw_frames)), int(max(r["unlabeled_px"] for r in raw_frames))],
                     "semantic_vs_instance_class_pixel_diff_max_abs": int(max(abs(d) for r in raw_frames for d in r["sem_vs_inst_class_diff"])),
                     "semantic_vs_instance_mismatch_pixels": int(mask_mismatch_total),
                     "semantic_vs_instance_mismatch_fraction": float(mask_mismatch_total / total_labeled),
                     "note": "unlabeled = P0 GT depth invalid (+inf bright band, 396-470 px/frame) -> semantic 255 / instance 0. No inpainting."},
        "instances": {"total": len(inst_map), "visible": len(inst_vis), "never_visible": len(inst_map) - len(inst_vis),
                      "visible_per_frame_min_median_max": [int(min(r["n_visible_instances"] for r in raw_frames)), float(np.median([r["n_visible_instances"] for r in raw_frames])), int(max(r["n_visible_instances"] for r in raw_frames))],
                      "never_visible_uids": [a["uid"] for a in inst_map if not a["visible"]],
                      "instance_pixel_coverage_fraction": float(sum(a["total_pixels"] for a in inst_vis) / total_labeled)},
        "boxes2d": {"min_pixels": MIN_BOX_PX, "total": int(n_boxes_total), "per_class": boxes_by_class,
                    "mean_per_frame": float(n_boxes_total / 100), "tiny_instances_dropped": int(n_tiny)},
        "boxes3d": {"format": "axis_aligned_aabb_world_metres", "instances": len(b3), "instances_with_aabb": sum(1 for b in b3 if b["aabb_min"] is not None)},
        "split": {"policy": split["split_policy"], "counts": split["counts"],
                  "per_split": {s: {"frames": v["frames"], "pixels_total": int(v["pixels_total"]), "labeled_pixels": int(v["class_pixels_labeled"]),
                                    "class_pixel_fractions_of_labeled": {c["name"]: float(v["class_pixels"][c["id"]] / max(1, v["class_pixels_labeled"])) for c in classes},
                                    "boxes2d": int(sum(len(fr["boxes"]) for fr in boxes2d_frames if fr["split"] == s))}
                                for s, v in per_split.items()}},
        "mask_depth_alignment": ({k: v for k, v in rman.get("summary", {}).get("sdf_stats_mean_over_frames", {}).items()} if "geometry" in mask_source else {
            "depth_audit": rman.get("summary", {}).get("depth_audit", {}), "rgb_vs_p0": rman.get("summary", {}).get("rgb_vs_p0_mean_abs_diff", {})}),
        "mask_source": mask_source,
        "annotation_note": rman.get("annotation_note", ""),
        "top10_visible_instances_by_pixels": [{"instance_id": a["global_id"], "uid": a["uid"], "class_name": a["class_name"], "total_pixels": a["total_pixels"], "n_visible_frames": a["n_visible_frames"]} for a in sorted(inst_vis, key=lambda x: -x["total_pixels"])[:10]],
    }
    write_json(data / "stats.json", stats)

    # ---------------- SHA256SUMS ----------------
    items = []
    for sub in ("images/cam0", "masks/semantic/cam0", "masks/instance/cam0", "masks/semantic_vis/cam0", "masks/instance_vis/cam0", "labels_yolo_det/cam0", "labels_yolo_seg/cam0", "raw/frames"):
        for p in sorted((data / sub).glob("*")):
            if p.is_file():
                items.append(p)
    for p in sorted((data / "raw").glob("*.json")):
        items.append(p)
    for nm in ("labels.json", "split.json", "instance_map.json", "boxes2d.json", "boxes3d.json", "coco_detection.json", "stats.json", "semantic_meta.csv", "data_yolo.yaml", "camera_poses.csv", "calib.json"):
        if (data / nm).is_file():
            items.append(data / nm)
    lines = [f"{sha256_file(p)}  {p.relative_to(data).as_posix()}" for p in items]
    (data / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")

    # ---------------- manifest.json ----------------
    manifest = {
        "schema": "xj-sim/warehouse_semantic_dataset/1.0",
        "dataset_id": "isaac_p0_warehouse_semantic_cam0_v1",
        "task": "task-38 C1: Isaac P0 warehouse semantic/instance masks + boxes for segmentation/detection fine-tuning",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "mask_source": mask_source,
        "annotation_note": rman.get("annotation_note", ""),
        "instance_gap_fill": rman.get("instance_gap_fill"),
        "source_dataset": {"p0": str(p0), "frames": 100, "cam": "cam0", "resolution": [W, H], "camera_poses": "camera_poses.csv (copied from P0; same as P0 camera_poses.csv)", "calib": "calib.json (copied from P0)", "depth": "isaac_sim/out/warehouse_smoke_01_depth/depth_gt/cam0/*.npy (P0 GT z-depth)"},
        "pose_reuse": "same as task-32: P0 camera_poses.csv (frame k = P0 timestamp 50ms*k, gt.csv row 10k); images are P0 original cam0 RGB (this release); masks: " + ("RL RTX semantic/instance annotators on P0 scene.usda with P0 GT poses (instance gaps 0.473% filled from geometry fallback)" if "annotator" in mask_source else "prim-path/AABB geometry z-buffer from P0 depth/pose/scene geometry (fallback)"),
        "taxonomy": {"version": "warehouse7-v1", "num_classes": 7, "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"]} for c in classes], "ignore_id_semantic": 255, "ignore_id_instance": 0, "subclasses_see": "instance_map.json"},
        "split": {"policy": split["split_policy"], "counts": split["counts"], "train": split["train"], "val": split["val"], "test": split["test"]},
        "counts": {"frames": 100, "images": 100, "semantic_masks": 100, "instance_masks": 100, "instances_total": len(inst_map), "instances_visible": len(inst_vis), "boxes2d": int(n_boxes_total), "boxes3d": len(b3), "labeled_fraction": float(total_labeled / total_px_all)},
        "files": {
            "images": "images/cam0/000000..000099.png (640x480 RGB8; P0 original RGB copied byte-identically; RL re-rendered RGB diff ~1.1-1.5/255 recorded in raw/rgb_audit)",
            "semantic_masks": "masks/semantic/cam0/000000..000099.png (uint8 class id; 255=ignore) + .npy",
            "instance_masks": "masks/instance/cam0/000000..000099.png (uint16 global logical instance id; 0=ignore) + .npy",
            "visualizations": "masks/semantic_vis/cam0/*.png, masks/instance_vis/cam0/*.png",
            "labels": "labels.json", "split": "split.json", "instance_registry": "instance_map.json",
            "boxes2d": "boxes2d.json", "boxes3d": "boxes3d.json", "coco_detection": "coco_detection.json",
            "yolo_det": "labels_yolo_det/cam0/*.txt (cls cx cy w h normalized)", "yolo_seg": "labels_yolo_seg/cam0/*.txt (cls x1 y1 ... normalized polygon; external contour)",
            "stats": "stats.json", "per_frame_meta": "semantic_meta.csv", "raw": "raw/prim_semantics.json, raw/frames/*.json, raw/render_manifest.json",
            "contact_sheet": "contact_sheet.jpg", "contact_sheet_all100": "contact_sheet_all100_{rgb,semantic,instance}.jpg",
            "hashes": "SHA256SUMS.txt",
        },
        "examples": {
            "load_semantic": "sem = np.array(Image.open('masks/semantic/cam0/000050.png'))  # uint8 0..6, 255 ignore",
            "load_instance": "inst = np.array(Image.open('masks/instance/cam0/000050.png'))  # uint16; map via instance_map.json",
        },
        "recommended_use": "Semantic segmentation: train on images split.train, evaluate split.val/test with ignore_index=255 / CrossEntropy; class weights optional. Detection/instance seg: boxes2d.json / labels_yolo_det / labels_yolo_seg (tiny <16px dropped); masks/instance for mask supervision.",
        "limitations": [
            "P0 only: 100 frames cam0, 70/15/15 chronological split, same scene/continuous trajectory; no augmentation/extra scenes (time-box).",
            ("Mask source: RTX semantic_segmentation + instance_segmentation annotators on prims with authored OpenUSD SemanticsLabelsAPI 'class' labels (463 cubes, 131 logical instances). semantic mask = pure RL annotator; instance mask = RL annotator + 0.473% (145,278 px, 72 frames) geometric fallback gap-fill where the RL instance pass returned BACKGROUND/UNLABELLED despite valid RL semantic labels; after fill semantic/instance mismatch = 0. See raw/rl_merge_report.json and results/cross_validation_rl_vs_fallback.json." if "annotator" in mask_source else "Mask source marked above; prim_path_bbox_geometry_z_buffer_fallback -> NOT an RL/RTX annotator: labels derived from P0 depth + GT camera poses + scene.usda prim AABBs; kept as independent geometric cross-check / fallback."),
            "1.0 mask covers only labeled pixels; invalid P0 depth band (~0.13%, 396-470 px/frame) is ignore 255/0; no inpainting.",
            "2D boxes are visible-pixel bboxes (occluded parts excluded); class 0 floor/1 wall/2 ceiling/3 shelf are large 'stuff' regions; instance segmentation of shelf is per bay+side; cartons merge label plates; not COCO-style 'things only'.",
            "3D boxes are static world AABBs; box yaw=0; robot rig not visible & has null AABB; 3D boxes validated against GT depth in validation_report.",
            "Single camera (cam0); cam1 not labelled. Lighting fixed to P0 render; domain is the procedural warehouse only.",
        ],
    }
    write_json(data / "manifest.json", manifest)
    log(f"DONE: {len(inst_map)} instances, {n_boxes_total} boxes2d, labeled={total_labeled}/{total_px_all} ({total_labeled / total_px_all * 100:.2f}%), wall={time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
