"""Build train-ready task-45 multi-view / OOD datasets from RL renders + finalize_multi outputs.

Usage:  python scripts/build_multi.py --data data_multi
        python scripts/build_multi.py --data data_multi_ood
Writes labels.json, split.json (sequence-level), instance_map.json, boxes2d.json, boxes3d.json,
coco_detection.json, labels_yolo_{det,seg}/cam0/*.txt, data_yolo.yaml, stats.json, semantic_meta.csv,
masks/{semantic_vis,instance_vis}/cam0/*.png, contact_sheet.jpg (+ all-frame grids),
manifest.json, SHA256SUMS.txt.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import shutil
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 640, 480
MIN_BOX_PX = 16
HERE = Path(__file__).resolve().parent.parent


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def inst_color(gid: int):
    if gid <= 0:
        return (0, 0, 0)
    import colorsys
    x = (gid * 0.6180339887498949) % 1.0
    r, g, b = colorsys.hsv_to_rgb(x, 0.62, 0.96)
    return (int(r * 255), int(g * 255), int(b * 255))


def depth_vis(depth: np.ndarray, vmin=0.8, vmax=9.0):
    """Simple turbo-like colormap for depth (invalid -> black)."""
    d = np.clip((depth - vmin) / (vmax - vmin), 0.0, 1.0)
    # polynomial approx of turbo: blue->cyan->green->yellow->red
    r = np.clip(1.5 - np.abs(4 * d - 3), 0, 1); g = np.clip(1.5 - np.abs(4 * d - 2), 0, 1); b = np.clip(1.5 - np.abs(4 * d - 1), 0, 1)
    rgb = (np.stack([b, g, r], axis=-1) * 255).astype(np.uint8)
    rgb[~np.isfinite(depth) | (depth <= 0)] = 0
    return rgb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, required=True)
    args = ap.parse_args()
    data = args.data.resolve()
    t0 = time.perf_counter()
    log = lambda s: print(f"[BUILDM {time.strftime('%H:%M:%S')}] {s}", flush=True)
    plan = json.loads((data / "raw" / "multi_plan.json").read_text(encoding="utf-8"))
    rman_path = data / "raw" / "render_manifest.json"
    rman = json.loads(rman_path.read_text(encoding="utf-8")) if rman_path.exists() else {}
    pmeta = json.loads((data / "raw" / "prim_semantics.json").read_text(encoding="utf-8"))
    merge_path = data / "raw" / "multi_merge_report.json"
    merge = json.loads(merge_path.read_text(encoding="utf-8")) if merge_path.exists() else None
    mask_source = (merge or {}).get("mask_source", "rtx_semantic_instance_annotators")
    mask_comp = None
    if merge:
        mask_comp = {"method": merge.get("method"), "semantic_source": merge.get("semantic_source"), "instance_source": merge.get("instance_source"),
                     "rl_semantic_valid_px": merge.get("rl_semantic_valid_px"), "semantic_vs_geometry_agreement": merge.get("semantic_vs_geometry_agreement"),
                     "semantic_mismatch_px": merge.get("semantic_mismatch_px"), "rl_instance_present_px": merge.get("rl_instance_present_px"),
                     "rl_instance_bg_px": merge.get("rl_instance_bg_px"), "rl_instance_bg_fraction_of_all": merge.get("rl_instance_bg_fraction_of_all"),
                     "rl_instance_bg_fraction_of_valid": merge.get("rl_instance_bg_fraction_of_valid"),
                     "rl_instance_agreement": merge.get("rl_instance_agreement"), "rl_instance_both_px": merge.get("rl_instance_both_px"),
                     "rl_instance_agree_px": merge.get("rl_instance_agree_px"), "consistent_px": merge.get("consistent_px"),
                     "consistency_dropped_px": merge.get("consistency_dropped_px"), "drop_class_mismatch_px": merge.get("drop_class_mismatch_px"),
                     "drop_unassigned_px": merge.get("drop_unassigned_px"), "rl_unlabeled_geom_px": merge.get("rl_unlabeled_geom_px"),
                     "consistent_fraction_of_all": merge.get("consistent_fraction_of_all"),
                     "consistent_fraction_of_rl_valid": merge.get("consistent_fraction_of_rl_valid"),
                     "frames_fully_rl_instance": merge.get("frames_fully_rl_instance"),
                     "note": "RL semantic annotator + full geometry-fallback instance mask (RL instance pass collapsed on new views); pixels where the two disagree in class or geometry unassigned are set ignore 255/0 -> masks consistent (0 semantic/instance mismatch)."}
    classes = pmeta["classes"]
    assert [c["name"] for c in classes] == ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]
    instances = sorted(pmeta["instances"], key=lambda a: a["global_id"])
    nG = len(instances)
    gid_to_inst = {a["global_id"]: a for a in instances}
    gid_class_lut = np.zeros(nG + 1, dtype=np.uint8)
    for a in instances:
        gid_class_lut[a["global_id"]] = a["class_id"]
    raw_frames = []
    for f in sorted((data / "raw" / "frames").glob("*.json")):
        raw_frames.append(json.loads(f.read_text(encoding="utf-8")))
    raw_frames.sort(key=lambda r: r["frame"])
    frames = [r["frame"] for r in raw_frames]
    assert frames == list(range(plan["frames"])), f"frames mismatch: {len(frames)} vs plan {plan['frames']}"
    split_names = [s for s in ("train", "val", "test", "ood_test") if s in plan["splits"] and plan["splits"][s]]
    split_of = {}
    for s in split_names:
        for k in plan["splits"][s]:
            assert k not in split_of, f"frame {k} in two splits"
            split_of[k] = s
    assert set(split_of) == set(frames), "split does not cover all frames"
    seq_of = {}
    for sq in plan["sequences"]:
        for k in sq["frames"]:
            seq_of[k] = sq["name"]
    is_ood = "ood_test" in split_names
    log(f"frames={len(frames)}; sequences={[sq['name'] for sq in plan['sequences']]}; splits={ {s: len(plan['splits'][s]) for s in split_names} }; is_ood={is_ood}")

    # ---------------- recompute counts/bboxes from final masks ----------------
    mask_mismatch = 0; depth_vs_sem = {"sem_valid": 0, "depth_valid": 0}
    for r in raw_frames:
        k = r["frame"]
        sem = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy").astype(np.int32)
        dep = np.load(data / "depth" / "cam0" / f"{k:06d}.npy")
        sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
        gids, counts = np.unique(inst, return_counts=True)
        _m = gids > 0; gids = gids[_m]; counts = counts[_m]
        xmin = np.full(nG + 1, W, dtype=np.int32); ymin = np.full(nG + 1, H, dtype=np.int32)
        xmax = np.full(nG + 1, -1, dtype=np.int32); ymax = np.full(nG + 1, -1, dtype=np.int32)
        ys, xs = np.nonzero(inst > 0)
        if ys.size:
            g = inst[ys, xs]
            np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys); np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
        inst_counts = {int(a): int(b) for a, b in zip(gids, counts)}
        inst_bboxes = {int(a): [int(xmin[a]), int(ymin[a]), int(xmax[a]), int(ymax[a])] for a in gids}
        valid = sem != 255
        mm = int((gid_class_lut[inst[valid]] != sem[valid]).sum())
        mask_mismatch += mm
        dv = np.isfinite(dep) & (dep > 0)
        depth_vs_sem["sem_valid"] += int(valid.sum()); depth_vs_sem["depth_valid"] += int(dv.sum())
        r["sem_counts"] = [int(v) for v in sem_hist[:len(classes)]]
        r["unlabeled_px"] = int(sem_hist[255])
        r["instance_counts"] = {str(a): b for a, b in inst_counts.items()}
        r["instance_bboxes_xyxy"] = {str(a): b for a, b in inst_bboxes.items()}
        r["n_visible_instances"] = int(len(inst_counts))
        r["depth_valid_px"] = int(dv.sum()); r["depth_invalid_px"] = int((~dv).sum())
        r["sem_inst_mismatch_px"] = mm
        r["seq"] = seq_of[k]; r["split"] = split_of[k]
    log(f"masks recomputed: semantic-vs-instance mismatch={mask_mismatch} px; sem_valid={depth_vs_sem['sem_valid']} depth_valid={depth_vs_sem['depth_valid']}")

    # ---------------- labels.json ----------------
    labels = {
        "schema": "xj-sim/warehouse_semantic_labels/1.0",
        "task": "task-45 C5 multi-view / OOD warehouse semantic/instance dataset (same 7-class taxonomy as data_rl)",
        "taxonomy_version": "warehouse7-v1",
        "num_classes": len(classes),
        "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"], "rgb": c["rgb"]} for c in classes],
        "ignore_id_semantic": 255, "ignore_id_instance": 0,
        "semantic_mask": "uint8 PNG/NPY, 0..6 class id; 255 = unlabeled (no semantic label; coincides with invalid GT depth where present, 0-418 px/frame)",
        "instance_mask": "uint16 PNG/NPY, 1..131 global logical instance ids (same registry/ordering as data_rl/data); 0 = unlabeled",
        "source_note": "GT-derived offline labels; " + ("OOD layout/appearance test-only" if is_ood else "same P0 warehouse layout, NEW camera trajectories") + "; mask source = " + mask_source + " (semantic = RL RTX annotator; instance = full geometry z-buffer fallback; conflict px ignore; see raw/multi_merge_report.json)",
        "coarse_merge_options": {"coarse4": {"mapping": {"0": 0, "1": 0, "2": 0, "3": 0, "4": 1, "5": 2, "6": 3}, "names": ["structure(floor+wall+ceiling+shelf)", "pallet", "carton", "other"]}},
    }
    write_json(data / "labels.json", labels)

    # ---------------- split.json ----------------
    split = {
        "schema": "xj-sim/warehouse_semantic_split/1.0",
        "level": "sequence",
        "split_policy": plan["split_policy"],
        "counts": {s: len(plan["splits"][s]) for s in split_names},
        "sequences": [{"name": sq["name"], "split": sq["split"], "traj": sq["traj"], "n": sq["n"], "frames": sq["frames"]} for sq in plan["sequences"]],
        "frames": {s: plan["splits"][s] for s in split_names},
        "frame_to_split": {str(k): split_of[k] for k in frames},
        "frame_to_seq": {str(k): seq_of[k] for k in frames},
        "notes": ([
            "OOD layout/appearance test set ONLY: ood_test (40 frames); NEVER use for training; layout changed (pallets/cartons/signs moved, 6 cartons moved to floor), materials recoloured, lights warmed/dimmed, filmIso 650.",
            "Same 7 classes and same 131 logical instances/prim paths; 3D AABBs are for the NEW layout (recomputed after edits).",
        ] if is_ood else [
            "SEQUENCE-level isolation: train = seqA_deep_forward(80) + seqB_lateral_forward(80); val = seqC_closeup_shelf(60); test = seqD_reverse_view(70).",
            "All 4 sequences are NEW trajectories inside the SAME P0 warehouse layout (not the P0 x0.22-1.5 path): x 0.6-7.6 m, |y|<=0.48 m, z 0.9-1.36 m, |yaw| up to 25 deg, |pitch| up to 7.5 deg, |roll| up to 3 deg.",
            "No frame or sequence is shared across splits. Camera look direction differs: train forward (looking +X), test seqD reverse (looking -X, toward start) with wider x coverage -> harder than P0 temporal split.",
            "Single scene, 290 frames total (160 train / 60 val / 70 test); no new objects added in this dataset (OOD layout set is separate, data_multi_ood).",
        ]),
    }
    write_json(data / "split.json", split)

    # ---------------- instance_map.json ----------------
    inst_map = []
    total_px_all = len(frames) * W * H
    for a in instances:
        gid = a["global_id"]
        fvis = [r["frame"] for r in raw_frames if str(gid) in r["instance_counts"]]
        pix = [r["instance_counts"][str(gid)] for r in raw_frames if str(gid) in r["instance_counts"]]
        aabb = None
        if a.get("aabb_min") is not None and a.get("aabb_max") is not None and a["uid"] != "robot_rig":
            mn = [float(v) for v in a["aabb_min"]]; mx = [float(v) for v in a["aabb_max"]]
            aabb = {"min": mn, "max": mx, "center": [(mn[i] + mx[i]) / 2 for i in range(3)], "size": [mx[i] - mn[i] for i in range(3)]}
        inst_map.append({"global_id": gid, "instance_name": a.get("instance_name", f"{a['class_name']}_{gid:03d}"), "uid": a["uid"],
                         "class_id": a["class_id"], "class_name": a["class_name"], "subclass": a["subclasses"][0] if len(a["subclasses"]) == 1 else "+".join(a["subclasses"]),
                         "subclasses": a["subclasses"], "prim_paths": a["prim_paths"], "prim_count": len(a["prim_paths"]),
                         "aabb_world_m": aabb, "yaw_rad": 0.0, "visible": bool(fvis), "n_visible_frames": len(fvis),
                         "first_frame": int(min(fvis)) if fvis else None, "last_frame": int(max(fvis)) if fvis else None,
                         "total_pixels": int(sum(pix)), "max_pixels_in_frame": int(max(pix)) if pix else 0,
                         "pixel_fraction_of_all_frames": float(sum(pix) / total_px_all), "frames_visible": fvis})
    write_json(data / "instance_map.json", {"schema": "xj-sim/warehouse_instance_map/1.0", "n_instances_total": len(inst_map),
                                             "n_instances_visible": sum(1 for a in inst_map if a["visible"]),
                                             "note": "same logical-instance registry as data_rl (131 instances, global_id 1..131; cartons merge label plates; shelf = side x bay; floor merges tiles/marks); visible=false instances never observed in these trajectories",
                                             "instances": inst_map})
    log(f"instance_map: total={len(inst_map)} visible={sum(1 for a in inst_map if a['visible'])}")

    # ---------------- boxes2d + YOLO/COCO ----------------
    import cv2
    yolo_det_dir = data / "labels_yolo_det" / "cam0"; yolo_seg_dir = data / "labels_yolo_seg" / "cam0"
    yolo_det_dir.mkdir(parents=True, exist_ok=True); yolo_seg_dir.mkdir(parents=True, exist_ok=True)
    boxes2d_frames = []; n_boxes_total = 0; n_tiny = 0; boxes_by_class = {c["name"]: 0 for c in classes}
    boxes_by_split = {s: 0 for s in split_names}
    coco_images, coco_anns = [], []; ann_id = 1
    for r in raw_frames:
        k = r["frame"]; sp = split_of[k]; sqn = seq_of[k]
        boxes = []; det_lines = []; seg_lines = []
        for gs, cnt in r["instance_counts"].items():
            gid = int(gs)
            if cnt < MIN_BOX_PX:
                n_tiny += 1; continue
            x0, y0, x1, y1 = r["instance_bboxes_xyxy"][gs]
            inst = gid_to_inst[gid]; bw, bh = x1 - x0 + 1, y1 - y0 + 1
            box = {"instance_id": gid, "uid": inst["uid"], "class_id": inst["class_id"], "class_name": inst["class_name"],
                   "subclass": inst["subclasses"][0] if len(inst["subclasses"]) == 1 else "+".join(inst["subclasses"]),
                   "bbox_xyxy": [int(x0), int(y0), int(x1), int(y1)], "bbox_xywh": [int(x0), int(y0), int(bw), int(bh)],
                   "bbox_cxcywh_norm": [round((x0 + x1 + 1) / 2 / W, 6), round((y0 + y1 + 1) / 2 / H, 6), round(bw / W, 6), round(bh / H, 6)],
                   "pixel_count": int(cnt), "bbox_area_px": int(bw * bh), "fill_ratio": round(cnt / (bw * bh), 4),
                   "score": 1.0, "truncated": bool(x0 <= 0 or y0 <= 0 or x1 >= W - 1 or y1 >= H - 1), "occluded": False, "iscrowd": 0,
                   "split": sp, "seq": sqn}
            boxes.append(box); boxes_by_class[box["class_name"]] += 1; boxes_by_split[sp] += 1
            det_lines.append(f"{box['class_id']} {box['bbox_cxcywh_norm'][0]:.6f} {box['bbox_cxcywh_norm'][1]:.6f} {box['bbox_cxcywh_norm'][2]:.6f} {box['bbox_cxcywh_norm'][3]:.6f}")
            try:
                m = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
                bx0, by0, bx1, by1 = max(0, x0 - 1), max(0, y0 - 1), min(W - 1, x1 + 1), min(H - 1, y1 + 1)
                sub = (m[by0:by1 + 1, bx0:bx1 + 1] == gid).astype(np.uint8)
                contours, _ = cv2.findContours(sub, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                if contours:
                    c = max(contours, key=cv2.contourArea)
                    if len(c) >= 3:
                        app_ = cv2.approxPolyDP(c, 1.2, True).reshape(-1, 2)
                        if len(app_) >= 3:
                            pts = []
                            for px, py in app_:
                                pts.extend([round((px + bx0) / W, 6), round((py + by0) / H, 6)])
                            seg_lines.append(f"{box['class_id']} " + " ".join(f"{v:.6f}" for v in pts))
            except Exception as exc:  # noqa: BLE001
                if k == frames[0]:
                    log(f"YOLO-seg failed: {exc}")
            coco_anns.append({"id": ann_id, "image_id": k + 1, "category_id": box["class_id"], "bbox": [float(x0), float(y0), float(bw), float(bh)],
                              "area": float(cnt), "iscrowd": 0, "segmentation": [], "attributes": {"instance_id": gid, "split": sp, "seq": sqn, "truncated": box["truncated"]}})
            ann_id += 1
        boxes.sort(key=lambda b: (-b["pixel_count"], b["instance_id"]))
        n_boxes_total += len(boxes)
        (yolo_det_dir / f"{k:06d}.txt").write_text("\n".join(det_lines) + ("\n" if det_lines else ""), encoding="utf-8")
        (yolo_seg_dir / f"{k:06d}.txt").write_text("\n".join(seg_lines) + ("\n" if seg_lines else ""), encoding="utf-8")
        boxes2d_frames.append({"frame": k, "seq": sqn, "split": sp, "image": f"images/cam0/{k:06d}.png", "n_boxes": len(boxes),
                               "n_visible_instances": r["n_visible_instances"], "n_tiny_lt16px_dropped": r["n_visible_instances"] - len(boxes), "boxes": boxes})
        coco_images.append({"id": k + 1, "file_name": f"images/cam0/{k:06d}.png", "width": W, "height": H, "split": sp, "seq": sqn})
    write_json(data / "boxes2d.json", {"schema": "xj-sim/warehouse_boxes2d/1.0", "image_size_wh": [W, H], "min_pixels": MIN_BOX_PX,
                                         "note": "2D boxes = tight bbox of VISIBLE instance pixels in masks/instance (not full 3D-projected bbox); score=1.0 GT; classes match labels.json; floor/wall/ceiling/shelf are large stuff classes",
                                         "n_boxes_total": n_boxes_total, "boxes_by_class": boxes_by_class, "boxes_by_split": boxes_by_split, "frames": boxes2d_frames})
    write_json(data / "coco_detection.json", {"info": {"description": f"XJ warehouse {'OOD layout' if is_ood else 'multi-view'} cam0 detection boxes (visible-mask bbox GT); categories = labels.json ids 0..6", "version": "1.0"},
                                               "licenses": [], "images": coco_images, "annotations": coco_anns,
                                               "categories": [{"id": c["id"], "name": c["name"], "supercategory": "warehouse"} for c in classes]})
    (data / "data_yolo.yaml").write_text("path: .\ntrain: images/cam0\nval: images/cam0\ntest: images/cam0\nnc: 7\nnames:\n" + "".join(f"  {c['id']}: {c['name']}\n" for c in classes) +
                                         "# NOTE: use split.json for train/val/test frame ids; labels_yolo_det/cam0/<frame>.txt = detection, labels_yolo_seg/cam0/<frame>.txt = segmentation polygons\n", encoding="utf-8")
    log(f"boxes2d total={n_boxes_total}, tiny_dropped={n_tiny}, by_class={json.dumps(boxes_by_class)}, by_split={boxes_by_split}")

    # ---------------- boxes3d.json ----------------
    b3 = []
    for a in inst_map:
        aabb = a["aabb_world_m"]
        b3.append({"global_id": a["global_id"], "uid": a["uid"], "instance_name": a["instance_name"], "class_id": a["class_id"], "class_name": a["class_name"],
                   "subclass": a["subclass"], "aabb_min": aabb["min"] if aabb else None, "aabb_max": aabb["max"] if aabb else None,
                   "center": aabb["center"] if aabb else None, "size": aabb["size"] if aabb else None, "yaw_rad": 0.0,
                   "box_format": "axis_aligned_aabb_world", "visible": a["visible"], "n_visible_frames": a["n_visible_frames"],
                   "note": (None if aabb else "camera-locked robot rig (never observed); AABB intentionally not provided")})
    write_json(data / "boxes3d.json", {"schema": "xj-sim/warehouse_boxes3d/1.0",
                                        "coordinate_system": "world: right-handed Z-up, metres; +X along aisle, +Y left, +Z up; camera poses in camera_poses.csv (cam0 optical RDF -> world)",
                                        "box_format": "axis-aligned AABB in world; yaw=0",
                                        "note": ("OOD layout: AABBs recomputed AFTER moving pallets/cartons/signs and 6 cartons to floor; same 131 logical instances/prim paths; robot_rig null." if is_ood else "Static P0 warehouse layout AABBs (same geometry as data_rl), validated against rendered GT depth in validation_report.json; robot_rig null."),
                                        "n_instances": len(b3), "instances": b3})

    # ---------------- stats + vis + contact sheets ----------------
    cls_rgb = {c["id"]: tuple(c["rgb"]) for c in classes}
    sem_tot = np.zeros(len(classes), dtype=np.int64); total_labeled = 0
    vis_sem_dir = data / "masks" / "semantic_vis" / "cam0"; vis_sem_dir.mkdir(parents=True, exist_ok=True)
    vis_inst_dir = data / "masks" / "instance_vis" / "cam0"; vis_inst_dir.mkdir(parents=True, exist_ok=True)
    vis_dep_dir = data / "depth_vis" / "cam0"; vis_dep_dir.mkdir(parents=True, exist_ok=True)
    per_frame_rows = []
    per_split = {s: {"frames": len(plan["splits"][s]), "pixels_total": len(plan["splits"][s]) * W * H, "class_pixels": np.zeros(len(classes), dtype=np.int64), "labeled": 0} for s in split_names}
    for r in raw_frames:
        k = r["frame"]; sp = split_of[k]; sqn = seq_of[k]
        sem = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
        dep = np.load(data / "depth" / "cam0" / f"{k:06d}.npy")
        if sem.shape != (H, W) or inst.shape != (H, W):
            raise RuntimeError(f"frame {k}: bad mask shape")
        counts = [int((sem == c["id"]).sum()) for c in classes]
        if counts != r["sem_counts"]:
            raise RuntimeError(f"frame {k}: sem counts mismatch")
        sem_tot += np.array(counts, dtype=np.int64); total_labeled += int((sem != 255).sum())
        per_split[sp]["class_pixels"] += np.array(counts, dtype=np.int64); per_split[sp]["labeled"] += int((sem != 255).sum())
        sem_rgb = np.zeros((H, W, 3), dtype=np.uint8)
        for c in classes:
            sem_rgb[sem == c["id"]] = cls_rgb[c["id"]]
        Image.fromarray(sem_rgb).save(vis_sem_dir / f"{k:06d}.png")
        inst_rgb = np.zeros((H, W, 3), dtype=np.uint8)
        for gid in np.unique(inst):
            if gid > 0:
                inst_rgb[inst == gid] = inst_color(int(gid))
        Image.fromarray(inst_rgb).save(vis_inst_dir / f"{k:06d}.png")
        dvis = depth_vis(dep.astype(np.float64)); Image.fromarray(dvis).save(vis_dep_dir / f"{k:06d}.png")
        per_frame_rows.append({"frame": k, "seq": sqn, "split": sp, "timestamp_ns": r["timestamp_ns"], "local_index": r["local_index"],
                               **{f"px_{c['name']}": counts[c["id"]] for c in classes},
                               "px_unlabeled": int((sem == 255).sum()), "labeled_frac": round(float((sem != 255).mean()), 6),
                               "depth_valid_px": int(r["depth_valid_px"]), "depth_invalid_px": int(r["depth_invalid_px"]),
                               "n_visible_instances": r["n_visible_instances"],
                               "n_boxes_ge16": sum(1 for gs, cnt in r["instance_counts"].items() if cnt >= MIN_BOX_PX),
                               "rgb_mean": round(float(r.get("rgb_mean", 0.0)), 2), "pose_err_m": round(float(r["usd_vs_target_cam_pos_err_m"]), 9),
                               "depth_min_m": round(float(r["depth_stats"]["min_m"]), 4) if r["depth_stats"].get("min_m") else "",
                               "depth_max_m": round(float(r["depth_stats"]["max_m"]), 4) if r["depth_stats"].get("max_m") else ""})

    try:
        font = ImageFont.truetype("arial.ttf", 15); font_small = ImageFont.truetype("arial.ttf", 11)
    except Exception:  # noqa: BLE001
        font = ImageFont.load_default(); font_small = font
    if is_ood:
        sel = [0, 10, 20, 30, 39]
    else:
        sel = [10, 50, 90, 130, 170, 200, 230, 270]
    tw, th, pad, top = 320, 240, 6, 24
    ncol = 4
    sheet = Image.new("RGB", (ncol * tw + (ncol + 1) * pad, len(sel) * (th + top) + pad), (20, 20, 24)); dr = ImageDraw.Draw(sheet)
    for ri, k in enumerate(sel):
        yy = pad + ri * (th + top)
        for ci, (title, path) in enumerate((("RGB (new view)", data / "images" / "cam0" / f"{k:06d}.png"),
                                           ("semantic mask", vis_sem_dir / f"{k:06d}.png"),
                                           ("instance mask", vis_inst_dir / f"{k:06d}.png"),
                                           ("depth (turbo 0.8-9m)", vis_dep_dir / f"{k:06d}.png"))):
            xx = pad + ci * (tw + pad)
            dr.text((xx, yy + 3), f"frame {k:03d} [{seq_of[k]} / {split_of[k]}]  {title}", fill=(235, 235, 235), font=font_small)
            sheet.paste(Image.open(path).convert("RGB").resize((tw, th), Image.LANCZOS), (xx, yy + top))
    sheet.save(data / "contact_sheet.jpg", quality=90)

    def grid_sheet(paths, out_path, cols, tw_=96, th_=72):
        rows_ = (len(paths) + cols - 1) // cols
        g = Image.new("RGB", (cols * tw_, rows_ * th_), (15, 15, 18)); gd = ImageDraw.Draw(g)
        for i, p in enumerate(paths):
            im = Image.open(p).convert("RGB").resize((tw_, th_), Image.LANCZOS)
            x = (i % cols) * tw_; y = (i // cols) * th_; g.paste(im, (x, y))
            gd.text((x + 2, y + 1), f"{i:03d}", fill=(255, 255, 255), font=font_small)
        g.save(out_path, quality=86)
    cols = 15 if len(frames) > 150 else (10 if len(frames) > 40 else 8)
    grid_sheet([vis_sem_dir / f"{k:06d}.png" for k in frames], data / "contact_sheet_all_semantic.jpg", cols)
    grid_sheet([vis_inst_dir / f"{k:06d}.png" for k in frames], data / "contact_sheet_all_instance.jpg", cols)
    grid_sheet([data / "images" / "cam0" / f"{k:06d}.png" for k in frames], data / "contact_sheet_all_rgb.jpg", cols)
    grid_sheet([vis_dep_dir / f"{k:06d}.png" for k in frames], data / "contact_sheet_all_depth.jpg", cols)
    log("contact sheets written")

    with open(data / "semantic_meta.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(per_frame_rows[0].keys())); w.writeheader(); w.writerows(per_frame_rows)

    inst_vis = [a for a in inst_map if a["visible"]]
    stats = {
        "schema": "xj-sim/warehouse_semantic_stats/1.0", "dataset": plan["dataset"],
        "mask_source": mask_source,
        "frames": len(frames), "cam": "cam0 (left, +Y)", "image_size_wh": [W, H],
        "rgb": "re-rendered RGB at NEW camera poses (not P0 RGB); saved in images/cam0",
        "depth": "float32 z-depth metres in depth/cam0/*.npy (invalid=+inf) + uint16 mm PNG in depth_png/cam0 (invalid 0); from same RL render pass (distance_to_image_plane)",
        "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"], "pixels_total": int(sem_tot[c["id"]]),
                     "pixel_fraction_of_labeled": float(sem_tot[c["id"]] / max(1, total_labeled)),
                     "pixel_fraction_of_all_pixels": float(sem_tot[c["id"]] / total_px_all),
                     "mean_pixels_per_frame": float(sem_tot[c["id"]] / len(frames)),
                     "instances_total": int(sum(1 for a in inst_map if a["class_id"] == c["id"])),
                     "instances_visible": int(sum(1 for a in inst_vis if a["class_id"] == c["id"])),
                     "boxes2d_ge16px": int(boxes_by_class[c["name"]])} for c in classes],
        "coverage": {"total_pixels": total_px_all, "labeled_pixels": int(total_labeled), "unlabeled_pixels": int(total_px_all - total_labeled),
                     "labeled_fraction": float(total_labeled / total_px_all), "unlabeled_fraction": float((total_px_all - total_labeled) / total_px_all),
                     "unlabeled_per_frame_min_max": [int(min(r["unlabeled_px"] for r in raw_frames)), int(max(r["unlabeled_px"] for r in raw_frames))],
                     "depth_valid_pixels": int(depth_vs_sem["depth_valid"]), "depth_valid_fraction": float(depth_vs_sem["depth_valid"] / total_px_all),
                     "semantic_vs_instance_mismatch_pixels": int(mask_mismatch),
                     "note": "unlabeled pixels = where RL semantic/invalid depth band occurs (0-418 px/frame); semantic valid = depth valid (same render pass); no inpainting"},
        "instances": {"total": len(inst_map), "visible": len(inst_vis), "never_visible": len(inst_map) - len(inst_vis),
                      "visible_per_frame_min_median_max": [int(min(r["n_visible_instances"] for r in raw_frames)), float(np.median([r["n_visible_instances"] for r in raw_frames])), int(max(r["n_visible_instances"] for r in raw_frames))],
                      "never_visible_uids": [a["uid"] for a in inst_map if not a["visible"]]},
        "boxes2d": {"min_pixels": MIN_BOX_PX, "total": int(n_boxes_total), "per_class": boxes_by_class, "per_split": boxes_by_split, "mean_per_frame": float(n_boxes_total / len(frames)), "tiny_instances_dropped": int(n_tiny)},
        "boxes3d": {"format": "axis_aligned_aabb_world_metres", "instances": len(b3), "instances_with_aabb": sum(1 for b in b3 if b["aabb_min"] is not None)},
        "split": {"policy": plan["split_policy"], "counts": split["counts"],
                  "per_split": {s: {"frames": v["frames"], "pixels_total": int(v["pixels_total"]), "labeled_pixels": int(v["labeled"]),
                                    "class_pixel_fractions_of_labeled": {c["name"]: float(v["class_pixels"][c["id"]] / max(1, v["labeled"])) for c in classes},
                                    "boxes2d": int(boxes_by_split[s])} for s, v in per_split.items()}},
        "sequences": [{"name": sq["name"], "split": sq["split"], "n": sq["n"], "traj": sq["traj"], "frames": sq["frames"]} for sq in plan["sequences"]],
        "pose_audit": {"usd_vs_target_cam_pos_err_m_max": float(max(r["usd_vs_target_cam_pos_err_m"] for r in raw_frames)),
                       "pose_source": "camera_poses.csv (cam0 optical RDF->world, wxyz); trajectory.csv has cam target pos/ypr/body pose"},
        "mask_depth_alignment": merge["cross_validation_vs_geometry_fallback"] if merge else None,
        "mask_composition": mask_comp,
        "geometry_sdf_audit": ({"median_mm_mean": merge.get("geometry_sdf_median_mm_mean"), "p90_mm_mean": merge.get("geometry_sdf_p90_mm_mean"),
                                "le10mm_mean": merge.get("geometry_sdf_le10mm_mean")} if merge else None),
        "top10_visible_instances_by_pixels": [{"instance_id": a["global_id"], "uid": a["uid"], "class_name": a["class_name"], "total_pixels": a["total_pixels"], "n_visible_frames": a["n_visible_frames"]} for a in sorted(inst_vis, key=lambda x: -x["total_pixels"])[:10]],
        "ood_layout": ("raw/ood_layout_changes.json" if is_ood else None),
    }
    write_json(data / "stats.json", stats)

    # ---------------- SHA256SUMS ----------------
    items = []
    for sub in ("images/cam0", "masks/semantic/cam0", "masks/instance/cam0", "masks/semantic_vis/cam0", "masks/instance_vis/cam0", "depth/cam0", "depth_png/cam0", "depth_vis/cam0", "labels_yolo_det/cam0", "labels_yolo_seg/cam0", "raw/frames"):
        for p in sorted((data / sub).glob("*")):
            if p.is_file():
                items.append(p)
    for p in sorted((data / "raw").glob("*.json")):
        items.append(p)
    for nm in ("labels.json", "split.json", "instance_map.json", "boxes2d.json", "boxes3d.json", "coco_detection.json", "stats.json", "semantic_meta.csv", "data_yolo.yaml", "camera_poses.csv", "trajectory.csv"):
        if (data / nm).is_file():
            items.append(data / nm)
    (data / "SHA256SUMS.txt").write_text("\n".join(f"{sha256_file(p)}  {p.relative_to(data).as_posix()}" for p in items) + "\n", encoding="utf-8")

    # ---------------- manifest.json ----------------
    manifest = {
        "schema": "xj-sim/warehouse_semantic_dataset/1.0",
        "dataset_id": plan["dataset"],
        "task": "task-45 C5: " + ("OOD layout/appearance test set (40 frames, never train)" if is_ood else "multi-view new-trajectory dataset (290 frames; sequence-level train/val/test)") + " for warehouse semantic/instance/detection",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "mask_source": mask_source,
        "annotation_note": ((rman.get("annotation_note", "") + " | task-45 finalize: hybrid masks - semantic = RL semantic annotator (conflict px ignore); instance = FULL geometric fallback (prim-path/AABB z-buffer) because RL instance pass collapsed on new views; see raw/multi_merge_report.json") if merge else rman.get("annotation_note", "")),
        "mask_composition": mask_comp,
        "source_dataset": {"scene": "isaac_sim/out/warehouse_smoke_01/scene.usda (P0 warehouse; unchanged)", "frames": len(frames), "cam": "cam0", "resolution": [W, H],
                           "rgb": "re-rendered (NEW poses; not P0 RGB)", "depth": "same-pass distance_to_image_plane -> depth/cam0/*.npy (float32 m, +inf invalid) + depth_png uint16 mm",
                           "poses": "camera_poses.csv / trajectory.csv (new trajectories generated by scripts/render_multi.py)"},
        "trajectory": {"type": "new trajectories, not P0 path", "P0_path_for_contrast": "x 0.22-1.5 m, y +-0.06, z 1.05, |yaw|<3.6 deg",
                       "new_multi": "x 0.6-7.6 m, |y|<=0.48 m, z 0.90-1.36 m, |yaw| up to 25 deg, |pitch| up to 7.5 deg, |roll| up to 3 deg; train/val forward + val close-up; test = reverse view (looking -X)",
                       "ood": "x 0.9-7.4 m, same style, after layout/appearance edits"},
        "ood_layout": ({"changes_file": "raw/ood_layout_changes.json", "summary": rman.get("ood_summary", {}),
                        "note": "test-only layout: 5 pallets+stacked cartons relocated (P1/P3 crossed sides), 3 hanging signs moved laterally, 6 shelf cartons (+labels) moved to aisle floor, materials recolor (floor/wall/ceiling/shelf/beam/wood), warmer/dimmer lights, filmIso 650; same 131 instances/prim paths, recomputed AABBs"} if is_ood else None),
        "taxonomy": {"version": "warehouse7-v1", "num_classes": 7, "classes": [{"id": c["id"], "name": c["name"], "zh": c["zh"], "color": c["color"]} for c in classes], "ignore_id_semantic": 255, "ignore_id_instance": 0},
        "split": {"level": "sequence", "policy": plan["split_policy"], "counts": split["counts"], "sequences": split["sequences"], "frames": split["frames"]},
        "counts": {"frames": len(frames), "images": len(frames), "semantic_masks": len(frames), "instance_masks": len(frames), "depth_npy": len(frames),
                   "instances_total": len(inst_map), "instances_visible": len(inst_vis), "boxes2d": int(n_boxes_total), "boxes3d": len(b3),
                   "labeled_fraction": float(total_labeled / total_px_all)},
        "files": {"images": "images/cam0/NNNNNN.png (640x480 RGB8, re-rendered new poses)",
                  "semantic_masks": "masks/semantic/cam0/NNNNNN.png (uint8 0..6; 255=ignore) + .npy",
                  "instance_masks": "masks/instance/cam0/NNNNNN.png (uint16 1..131) + .npy",
                  "depth": "depth/cam0/NNNNNN.npy (float32 metres, +inf invalid); depth_png/cam0/NNNNNN.png (uint16 mm, invalid 0)",
                  "visualizations": "masks/semantic_vis/cam0, masks/instance_vis/cam0, depth_vis/cam0",
                  "labels": "labels.json", "split": "split.json", "instance_registry": "instance_map.json",
                  "boxes2d": "boxes2d.json", "boxes3d": "boxes3d.json", "coco_detection": "coco_detection.json",
                  "yolo_det": "labels_yolo_det/cam0/*.txt", "yolo_seg": "labels_yolo_seg/cam0/*.txt",
                  "stats": "stats.json", "per_frame_meta": "semantic_meta.csv", "poses": "camera_poses.csv, trajectory.csv",
                  "raw": "raw/prim_semantics.json, raw/frames/*.json, raw/multi_plan.json, raw/render_manifest.json, raw/multi_merge_report.json" + (", raw/ood_layout_changes.json" if is_ood else ""),
                  "contact_sheet": "contact_sheet.jpg (RGB|semantic|instance|depth)", "all_frames": "contact_sheet_all_{rgb,semantic,instance,depth}.jpg",
                  "hashes": "SHA256SUMS.txt"},
        "recommended_use": ("OOD TEST ONLY: evaluate models trained on data_rl / data_multi (and detection models) for cross-layout generalisation; never train on it. Report as 'Isaac P0 OOD layout/appearance test (40 frames)'." if is_ood else
                            "Generalisation evaluation & optional retraining: use seqA+seqB (train) to train, seqC (val) for selection, seqD (reverse view) as held-out test; combine with data_rl for training but ALWAYS keep sequence-level split (do not mix seqD into train). Report new-view results separately from P0 temporal-split results."),
        "limitations": [
            "Same P0 procedural warehouse scene/layout for data_multi (only camera trajectories new); OOD set changes layout/appearance but is small (40 frames) and same prim set/taxonomy; single scene family, no real warehouse data.",
            "New-view trajectories were hand-designed smooth camera paths inside the aisle (no physics; camera target pos/yaw/pitch/roll); robot rig never visible; same K/640x480/no distortion.",
            "RL instance_segmentation pass collapsed on these new trajectories (returned BACKGROUND for large parts of the image: see mask_composition.rl_instance_bg_fraction_of_all; on P0 only 0.473% gap). Therefore final instance mask = FULL prim-path/AABB geometric z-buffer fallback (P0 scene.usda Cube AABBs + rendered GT depth + GT camera poses; P0 RL-vs-fallback agreement 99.915%). Final semantic mask = RL semantic_segmentation annotator; pixels where RL semantic and geometry-fallback instance class disagree (boundary-level) or geometry unassigned are set ignore 255/0 -> 0 semantic/instance mismatch. RL instance output is cross-validated where present (see mask_composition) but not used.",
            "No augmented copies; 290 frames multi-view (160/60/70 by sequence) + 40 OOD; class distribution shifts with view (e.g. reverse test sees start wall/banner; OOD sees relocated pallets/cartons). Use per-class metrics & object-class filtering.",
            "Camera poses are synthetic rig targets (not physics-simulated IMU trajectory); no IMU/GT for these new sequences; depth is rendered (no sensor noise).",
            "Unlabeled (255) = invalid GT depth band where present (0-418 px/frame); labels for pixels with invalid depth not available; no inpainting.",
            "Not human/sensor annotations: GT-derived offline labels from RTX semantic/instance annotators on procedural scene; not for online algorithm use.",
        ],
    }
    write_json(data / "manifest.json", manifest)
    log(f"DONE {plan['dataset']}: {len(inst_map)} instances, {n_boxes_total} boxes2d, labeled={total_labeled}/{total_px_all} ({total_labeled / total_px_all * 100:.2f}%), wall={time.perf_counter() - t0:.1f}s")


if __name__ == "__main__":
    main()
