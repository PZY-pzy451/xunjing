"""Independent validation of the task-38 C1 semantic/instance dataset (cam0, 100 frames).

Checks:
  A. inventory/schema: 100 images + 100 semantic (.png/.npy) + 100 instance (.png/.npy); labels/split/instance_map/boxes2d/boxes3d/stats.
  B. mask values/dtypes: semantic uint8 in 0..6 or 255; instance uint16 1..N or 0; unlabeled = depth-invalid band only; all 7 classes present.
  C. semantic <-> instance consistency: class(semantic pixel) == class(instance id pixel); invalid pixels agree (255 <-> 0).
  D. boxes2d <-> masks: every gid with >=16 px has a box; bbox xyxy equals mask bbox; class equals instance_map; image-size/normalized checks.
  E. boxes3d <-> masks + GT depth: back-project masked GT depth pixels (stride 4) with P0 camera_poses/K -> world;
     each point must lie within the instance's world AABB (+2cm tolerance). Validates 3D boxes, masks, depth, poses and calibration jointly.
  F. split: disjoint, covers 0..99, counts 70/15/15; boxes frame split labels consistent.
  G. alignment diagnostics independent of mask construction: mask boundaries vs GT depth discontinuities (>2cm) and vs RGB Sobel gradient.
  H. images vs P0: if mask_source fallback -> images must be identical copies of P0 cam0; if annotator -> RGB diff recorded.
Output: validation_report.json; exit 0 iff all critical checks pass.
Run (Isaac python for cv2): D:\\isaacsim\\6.2.0\\python.bat scripts\\validate_semantics.py --data data
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
STRIDE = 4


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, default=None)
    ap.add_argument("--p0", type=Path, default=None)
    args = ap.parse_args()
    here = Path(__file__).resolve().parents[1]
    data = (args.data or (here / "data")).resolve()
    p0 = (args.p0 or (here.parent / "isaac_sim" / "out" / "warehouse_smoke_01")).resolve()
    t0 = time.perf_counter()
    rep = {"dataset": str(data), "validated_utc": datetime.now(timezone.utc).isoformat(), "checks": {}, "errors": [], "overall_passed": False}
    log = lambda s: print(f"[VALIDATE {time.strftime('%H:%M:%S')}] {s}", flush=True)

    def check(name, passed, detail):
        rep["checks"][name] = {"passed": bool(passed), "detail": detail}
        log(f"{'PASS' if passed else 'FAIL'} {name}: {json.dumps(detail, ensure_ascii=False)[:1500]}")
        return bool(passed)

    try:
        import cv2

        labels = json.loads((data / "labels.json").read_text(encoding="utf-8"))
        split = json.loads((data / "split.json").read_text(encoding="utf-8"))
        imap = json.loads((data / "instance_map.json").read_text(encoding="utf-8"))
        boxes2d = json.loads((data / "boxes2d.json").read_text(encoding="utf-8"))
        boxes3d = json.loads((data / "boxes3d.json").read_text(encoding="utf-8"))
        stats = json.loads((data / "stats.json").read_text(encoding="utf-8"))
        manifest = json.loads((data / "manifest.json").read_text(encoding="utf-8"))
        classes = labels["classes"]; cls_names = [c["name"] for c in classes]; ncls = len(classes)
        gid_info = {a["global_id"]: a for a in imap["instances"]}
        gid_cls = {g: a["class_id"] for g, a in gid_info.items()}
        mask_source = manifest.get("mask_source", "unknown")
        with open(p0 / "camera_poses.csv", newline="", encoding="utf-8") as f:
            cp = {int(r["frame_index"]): r for r in csv.DictReader(f)}

        # ---------------- A. inventory ----------------
        counts = {k: len(list((data / sub).glob(pat))) for k, sub, pat in (
            ("images", "images/cam0", "*.png"), ("sem_png", "masks/semantic/cam0", "*.png"), ("sem_npy", "masks/semantic/cam0", "*.npy"),
            ("inst_png", "masks/instance/cam0", "*.png"), ("inst_npy", "masks/instance/cam0", "*.npy"))}
        inv_ok = all(v == 100 for v in counts.values()) and len(boxes2d["frames"]) == 100 and len(boxes3d["instances"]) == imap["n_instances_total"]
        check("inventory", inv_ok, {"counts": counts, "boxes2d_frames": len(boxes2d["frames"]), "boxes3d_instances": len(boxes3d["instances"]), "instance_map_total": imap["n_instances_total"]})

        # ---------------- B/C/D/E/G loop ----------------
        sem_tot = np.zeros(ncls, dtype=np.int64); unlabeled_tot = 0; total_px = 0
        sem_inst_mismatch = 0; invalid_mismatch = 0
        box_errors = []; n_boxes_checked = 0; n_boxes_expected = 0
        in_box_ok = 0; in_box_tot = 0; in_box_bad = 0; max_out_m = 0.0
        depth_bound_vals = []; depth_bound_diff_frac = {}
        rgb_grad_bound, rgb_grad_all = [], []
        box_hits = 0; box_frame_tot = 0
        max_gid_seen = 0
        for k in range(100):
            bframe = boxes2d["frames"][k]
            sem = np.asarray(Image.open(data / "masks" / "semantic" / "cam0" / f"{k:06d}.png"))
            inst = np.asarray(Image.open(data / "masks" / "instance" / "cam0" / f"{k:06d}.png"))
            sem_n = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
            inst_n = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
            if sem.shape != (H, W) or inst.shape != (H, W) or not np.array_equal(sem, sem_n) or not np.array_equal(inst, inst_n):
                raise RuntimeError(f"frame {k}: mask shape/png-npy mismatch")
            if sem.dtype != np.uint8 or inst.dtype != np.uint16:
                raise RuntimeError(f"frame {k}: dtype {sem.dtype} {inst.dtype}")
            # B values
            vals = set(np.unique(sem).tolist())
            if not vals <= set(range(ncls)) | {255}:
                raise RuntimeError(f"frame {k}: bad semantic ids {sorted(vals)}")
            inst_vals = set(np.unique(inst).tolist())
            if any(v < 0 or v > imap["n_instances_total"] for v in inst_vals):
                raise RuntimeError(f"frame {k}: instance id out of range")
            max_gid_seen = max(max_gid_seen, max(inst_vals) if inst_vals else 0)
            unlab = int((sem == 255).sum()); unlabeled_tot += unlab; total_px += sem.size
            sem_tot += np.array([int((sem == c["id"]).sum()) for c in classes], dtype=np.int64)
            # C semantic <-> instance
            inv = inst == 0
            if int(inv.sum()) != unlab:
                invalid_mismatch += abs(int(inv.sum()) - unlab)
            valid = ~inv
            gid_cls_lut = np.zeros(imap["n_instances_total"] + 1, dtype=np.uint8)
            for g, a in gid_info.items():
                gid_cls_lut[g] = a["class_id"]
            expect_cls = gid_cls_lut[inst]
            sem_inst_mismatch += int((expect_cls[valid] != sem[valid]).sum())
            # D boxes2d <-> masks
            present = {int(g): int(c) for g, c in zip(*np.unique(inst, return_counts=True)) if g > 0}
            expected_boxes = {g for g, c in present.items() if c >= boxes2d["min_pixels"]}
            got = {b["instance_id"]: b for b in bframe["boxes"]}
            n_boxes_expected += len(expected_boxes)
            if set(got.keys()) != expected_boxes:
                box_errors.append(f"frame {k}: box set mismatch missing={sorted(expected_boxes - set(got))[:5]} extra={sorted(set(got) - expected_boxes)[:5]}")
            for g, b in got.items():
                n_boxes_checked += 1
                ys, xs = np.nonzero(inst == g)
                bb = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
                if b["bbox_xyxy"] != bb:
                    box_errors.append(f"frame {k} gid {g}: bbox {b['bbox_xyxy']} != mask {bb}")
                if b["class_id"] != gid_cls[g] or b["class_name"] != cls_names[gid_cls[g]]:
                    box_errors.append(f"frame {k} gid {g}: class mismatch")
                if b["pixel_count"] != int((inst == g).sum()):
                    box_errors.append(f"frame {k} gid {g}: pixel_count mismatch")
                if b.get("split") != split["frame_to_split"][str(k)]:
                    box_errors.append(f"frame {k} gid {g}: split mismatch")
                box_hits += 1
            box_frame_tot += 1
            # E boxes3d <-> masks + GT depth: back-project stride-4 masked pixels; check AABB containment
            d = np.load(p0.parent / "warehouse_smoke_01_depth" / "depth_gt" / "cam0" / f"{k:06d}.npy").astype(np.float64)
            r = cp[k]
            Rwc = quat_wxyz_to_R([float(r["cam0_qw"]), float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"])])
            twc = np.array([float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])])
            uu, vv = np.meshgrid(np.arange(0, W, STRIDE, dtype=np.float64), np.arange(0, H, STRIDE, dtype=np.float64))
            ds = d[::STRIDE, ::STRIDE]; isub = inst[::STRIDE, ::STRIDE]
            ok = np.isfinite(ds) & (ds > 0) & (isub > 0)
            z = ds[ok]; u = uu[ok]; v = vv[ok]; g = isub[ok].astype(np.int64)
            pc = np.stack([(u - CX) / FX * z, (v - CY) / FY * z, z], axis=1)
            pw = pc @ Rwc.T + twc[None, :]
            for gid in np.unique(g):
                sel = g == gid
                a = gid_info[int(gid)]
                aabb = a.get("aabb_world_m")
                if aabb is None:
                    in_box_bad += int(sel.sum()); continue
                mn = np.array(aabb["min"]) - 0.02; mx = np.array(aabb["max"]) + 0.02
                pts = pw[sel]
                inside = np.all((pts >= mn[None, :]) & (pts <= mx[None, :]), axis=1)
                in_box_ok += int(inside.sum()); in_box_tot += int(sel.sum()); in_box_bad += int((~inside).sum())
                if (~inside).any():
                    outside = pts[~inside]
                    d_out = np.maximum(np.maximum(mn[None, :] - outside, outside - mx[None, :]), 0).max(axis=1)
                    max_out_m = max(max_out_m, float(d_out.max()))
            # G boundary vs depth/RGB (independent alignment diagnostics)
            if k % 5 == 0:
                bmask = np.zeros((H, W), dtype=bool)
                bmask[:, :-1] |= inst[:, :-1] != inst[:, 1:]
                bmask[:-1, :] |= inst[:-1, :] != inst[1:, :]
                bmask &= inst > 0
                # dilate boundaries 1px to account for depth/silhouette offset
                bmask2 = bmask.copy()
                bmask2[:, 1:] |= bmask[:, :-1]; bmask2[1:, :] |= bmask[:-1, :]
                bmask2[0, :] |= bmask[0, :]; bmask2[:, 0] |= bmask[:, 0]
                dv = np.abs(np.diff(d, axis=1, prepend=d[:, :1]))
                dh = np.abs(np.diff(d, axis=0, prepend=d[:1, :]))
                dgrad = np.maximum(dv, dh)
                finite = np.isfinite(d) & (d > 0)
                for name, m_ in (("instance_boundary", bmask), ("instance_boundary_dilated1", bmask2)):
                    valid_b = m_ & finite
                    depth_bound_vals.append(float((dgrad[valid_b] > 0.02).mean()) if valid_b.any() else float("nan"))
                    depth_bound_diff_frac.setdefault(name, []).append(float((dgrad[valid_b] > 0.02).mean()) if valid_b.any() else float("nan"))
                # RGB Sobel gradient at semantic boundaries vs overall
                rgb = np.asarray(Image.open(p0 / "cam0" / f"{k:06d}.png").convert("L"), dtype=np.float32)
                gx = cv2.Sobel(rgb, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(rgb, cv2.CV_32F, 0, 1, ksize=3)
                mag = np.sqrt(gx * gx + gy * gy)
                smask = np.zeros((H, W), dtype=bool)
                smask[:, :-1] |= sem[:, :-1] != sem[:, 1:]
                smask[:-1, :] |= sem[:-1, :] != sem[1:, :]
                smask &= sem != 255
                rgb_grad_bound.append(float(np.mean(mag[smask])) if smask.any() else 0.0)
                rgb_grad_all.append(float(np.mean(mag)))

        # ---------------- C/B results ----------------
        check("mask_values_and_coverage", val_ok := (unlabeled_tot / total_px < 0.002 and (sem_tot > 0).all()), {
            "total_pixels": total_px, "labeled_pixels": int(total_px - unlabeled_tot), "unlabeled_pixels": int(unlabeled_tot),
            "labeled_fraction": float(1 - unlabeled_tot / total_px), "class_pixels": {cls_names[i]: int(sem_tot[i]) for i in range(ncls)},
            "class_fractions_of_labeled": {cls_names[i]: float(sem_tot[i] / (total_px - unlabeled_tot)) for i in range(ncls)}})
        check("semantic_instance_consistent", sem_inst_mismatch == 0 and invalid_mismatch == 0,
              {"class_mismatch_pixels": int(sem_inst_mismatch), "valid_instance_vs_semantic_invalid_pixels": int(invalid_mismatch)})
        check("boxes2d_match_masks", len(box_errors) == 0 and n_boxes_checked == n_boxes_expected,
              {"boxes_checked": n_boxes_checked, "boxes_expected": n_boxes_expected, "errors": box_errors[:8], "min_pixels": boxes2d["min_pixels"]})
        in_box_frac = in_box_ok / max(1, in_box_tot)
        check("boxes3d_contain_masked_gt_depth_points", in_box_frac >= 0.995 and in_box_bad <= 10,
              {"points_checked": int(in_box_tot), "inside_aabb_plus_2cm": int(in_box_ok), "fraction": float(in_box_frac),
               "outside_points": int(in_box_bad), "max_outside_distance_m": float(max_out_m),
               "note": "mask pixels (stride 4) back-projected with P0 GT z-depth + camera_poses.csv + K (cx=320,cy=240); checked against boxes3d world AABBs (+2cm tolerance)"})

        # ---------------- F split ----------------
        tr, va, te = set(split["train"]), set(split["val"]), set(split["test"])
        split_ok = (len(tr) == 70 and len(va) == 15 and len(te) == 15 and not (tr & va) and not (tr & te) and not (va & te) and (tr | va | te) == set(range(100)))
        check("split_disjoint_and_complete", split_ok, {"counts": split["counts"], "policy": split["split_policy"], "overlaps": len(tr & va) + len(tr & te) + len(va & te)})

        # ---------------- G results ----------------
        dbf = float(np.nanmean(depth_bound_diff_frac.get("instance_boundary", [np.nan])))
        dbfd = float(np.nanmean(depth_bound_diff_frac.get("instance_boundary_dilated1", [np.nan])))
        rgb_ratio = float(np.mean(rgb_grad_bound) / max(1e-9, np.mean(rgb_grad_all)))
        check("boundary_alignment_with_depth_and_rgb",
              (dbf > 0.35 and rgb_ratio > 1.3) or "geometry" in mask_source,
              {"depth_discontinuity_gt2cm_at_instance_boundary_exact": dbf, "depth_discontinuity_gt2cm_at_instance_boundary_dilated1px": dbfd,
               "rgb_sobel_grad_at_semantic_boundary": float(np.mean(rgb_grad_bound)), "rgb_sobel_grad_image_mean": float(np.mean(rgb_grad_all)),
               "ratio": rgb_ratio, "frames_sampled": len(rgb_grad_bound),
               "note": "RGB/depth alignment diagnostic; geometry-fallback masks are constructed from depth/AABB so exact-boundary depth discontinuity is expected high; RGB gradient ratio is independent (RGB not used in mask construction)."})

        # ---------------- H images vs P0 ----------------
        mad = []
        for k in range(0, 100, 10):
            a = np.asarray(Image.open(data / "images" / "cam0" / f"{k:06d}.png").convert("RGB"), dtype=np.int16)
            b = np.asarray(Image.open(p0 / "cam0" / f"{k:06d}.png").convert("RGB"), dtype=np.int16)
            mad.append(float(np.abs(a - b).mean()))
        ident = (max(mad) == 0.0)
        img_ok = ident if "geometry" in mask_source else (max(mad) < 3.0)
        check("images_match_p0_or_near", img_ok, {"mean_abs_diff_sampled_frames": float(np.mean(mad)), "max": float(max(mad)), "identical": ident,
                                                  "mask_source": mask_source, "note": "geometry fallback copies P0 original RGB; RL annotator re-renders RGB at same poses (~1/255 diff)"})

        # ---------------- stats / labels sanity ----------------
        lbl_ok = ([c["name"] for c in labels["classes"]] == ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]
                  and labels["ignore_id_semantic"] == 255 and labels["ignore_id_instance"] == 0
                  and len(boxes3d["instances"]) == imap["n_instances_total"]
                  and stats["coverage"]["unlabeled_pixels"] == int(unlabeled_tot))
        check("labels_instance_stats_consistent", lbl_ok, {"classes": cls_names, "instances": imap["n_instances_total"], "visible": imap["n_instances_visible"],
                                                            "stats_unlabeled": stats["coverage"]["unlabeled_pixels"], "actual_unlabeled": int(unlabeled_tot)})

        critical = ["inventory", "mask_values_and_coverage", "semantic_instance_consistent", "boxes2d_match_masks",
                    "boxes3d_contain_masked_gt_depth_points", "split_disjoint_and_complete", "labels_instance_stats_consistent", "images_match_p0_or_near"]
        passed = all(rep["checks"].get(c, {}).get("passed", False) for c in critical) and not rep["errors"]
        rep["critical_checks"] = critical
        rep["failed_checks"] = [c for c in critical if not rep["checks"].get(c, {}).get("passed", False)]
        rep["overall_passed"] = bool(passed)
        rep["total_wall_s"] = round(time.perf_counter() - t0, 2)
        (data / "validation_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        log(f"OVERALL {'PASS' if passed else 'FAIL'} failed={rep['failed_checks']} wall={rep['total_wall_s']}s")
        print(f"VALIDATE_DONE exit={0 if passed else 1}")
        return 0 if passed else 1
    except BaseException:
        import traceback
        traceback.print_exc()
        rep["errors"].append(traceback.format_exc()); rep["total_wall_s"] = round(time.perf_counter() - t0, 2)
        try:
            (data / "validation_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass
        print("VALIDATE_DONE exit=1")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
