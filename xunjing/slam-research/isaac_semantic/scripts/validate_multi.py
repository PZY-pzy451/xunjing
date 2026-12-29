"""Validation for task-45 multi-view (data_multi) / OOD (data_multi_ood) datasets.

Checks: inventory, mask values/coverage, semantic<->instance consistency, depth npy/png<->semantic validity,
boxes2d<->masks, boxes3d<->masks+GT depth (AABB containment), sequence-level split isolation,
boundary alignment (depth discontinuity & RGB Sobel), image/pose audit, stats consistency, SHA256SUMS.
Run: D:\\isaacsim\\6.2.0\\python.bat scripts\\validate_multi.py --data data_multi
"""
from __future__ import annotations

import argparse
import csv
import hashlib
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
    n = math.sqrt(w * w + x * x + y * y + z * z); w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, required=True)
    args = ap.parse_args()
    data = args.data.resolve()
    t0 = time.perf_counter()
    rep = {"dataset": str(data), "validated_utc": datetime.now(timezone.utc).isoformat(), "checks": {}, "errors": [], "overall_passed": False}
    log = lambda s: print(f"[VALM {time.strftime('%H:%M:%S')}] {s}", flush=True)

    def check(name, passed, detail):
        rep["checks"][name] = {"passed": bool(passed), "detail": detail}
        log(f"{'PASS' if passed else 'FAIL'} {name}: {json.dumps(detail, ensure_ascii=False)[:1400]}")
        return bool(passed)

    try:
        import cv2
        plan = json.loads((data / "raw" / "multi_plan.json").read_text(encoding="utf-8"))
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
        lut = np.zeros(imap["n_instances_total"] + 1, dtype=np.uint8)
        for g, c in gid_cls.items():
            lut[g] = c
        with open(data / "camera_poses.csv", newline="", encoding="utf-8") as f:
            cp = {int(r["frame_index"]): r for r in csv.DictReader(f)}
        plan_frames = [k for s in ("train", "val", "test", "ood_test") for k in plan["splits"].get(s, [])]
        frames = sorted(int(f.stem) for f in (data / "raw" / "frames").glob("*.json"))
        is_ood = "ood_test" in plan["splits"] and len(plan["splits"].get("ood_test", [])) > 0 and not plan["splits"].get("train") and not plan["splits"].get("val") and not plan["splits"].get("test")

        # ---------------- inventory ----------------
        counts = {k: len(list((data / sub).glob(pat))) for k, sub, pat in (
            ("images", "images/cam0", "*.png"), ("sem_png", "masks/semantic/cam0", "*.png"), ("sem_npy", "masks/semantic/cam0", "*.npy"),
            ("inst_png", "masks/instance/cam0", "*.png"), ("inst_npy", "masks/instance/cam0", "*.npy"),
            ("depth_npy", "depth/cam0", "*.npy"), ("depth_png", "depth_png/cam0", "*.png"))}
        n = len(frames)
        inv_ok = all(v == n for v in counts.values()) and len(boxes2d["frames"]) == n and len(boxes3d["instances"]) == imap["n_instances_total"] and frames == list(range(n))
        check("inventory", inv_ok, {"frames": n, "counts": counts, "boxes2d_frames": len(boxes2d["frames"]), "boxes3d_instances": len(boxes3d["instances"])})

        # ---------------- loop ----------------
        sem_tot = np.zeros(ncls, dtype=np.int64); unlabeled_tot = 0; total_px = 0
        sem_inst_mismatch = 0; invalid_mismatch = 0
        box_errors = []; n_boxes_checked = 0; n_boxes_expected = 0
        in_box_ok = 0; in_box_tot = 0; in_box_bad = 0; max_out_m = 0.0
        depth_audit = {"npy_invalid": 0, "sem_unlabeled": 0, "png_vs_npy_max_abs_m": 0.0, "png_invalid_mismatch": 0, "raw_valid_mismatch": 0}
        db_exact, db_dil, rgb_bound, rgb_all = [], [], [], []
        max_pose_err = 0.0; max_seq_err = 0
        for k in frames:
            bframe = boxes2d["frames"][k]
            sp_expected = split["frame_to_split"][str(k)]
            sem = np.asarray(Image.open(data / "masks" / "semantic" / "cam0" / f"{k:06d}.png"))
            inst = np.asarray(Image.open(data / "masks" / "instance" / "cam0" / f"{k:06d}.png"))
            sem_n = np.load(data / "masks" / "semantic" / "cam0" / f"{k:06d}.npy"); inst_n = np.load(data / "masks" / "instance" / "cam0" / f"{k:06d}.npy")
            dep = np.load(data / "depth" / "cam0" / f"{k:06d}.npy"); dep_png = np.asarray(Image.open(data / "depth_png" / "cam0" / f"{k:06d}.png"))
            if sem.shape != (H, W) or inst.shape != (H, W) or not np.array_equal(sem, sem_n) or not np.array_equal(inst, inst_n):
                raise RuntimeError(f"frame {k}: mask shape/png-npy mismatch")
            if sem.dtype != np.uint8 or inst.dtype != np.uint16 or dep.dtype != np.float32:
                raise RuntimeError(f"frame {k}: dtype mismatch {sem.dtype} {inst.dtype} {dep.dtype}")
            vals = set(np.unique(sem).tolist())
            if not vals <= set(range(ncls)) | {255}:
                raise RuntimeError(f"frame {k}: bad semantic ids {sorted(vals)}")
            inst_vals = set(np.unique(inst).tolist())
            if any(v < 0 or v > imap["n_instances_total"] for v in inst_vals):
                raise RuntimeError(f"frame {k}: bad instance ids")
            rp = json.loads((data / "raw" / "frames" / f"{k:06d}.json").read_text(encoding="utf-8"))
            max_pose_err = max(max_pose_err, float(rp.get("usd_vs_target_cam_pos_err_m", 0.0)))
            if rp.get("seq") != split["frame_to_seq"][str(k)] or rp.get("split") != sp_expected:
                max_seq_err += 1
            unlab = int((sem == 255).sum()); unlabeled_tot += unlab; total_px += sem.size
            counts_k = np.array([int((sem == c["id"]).sum()) for c in classes], dtype=np.int64); sem_tot += counts_k
            # semantic <-> instance
            inv = inst == 0
            invalid_mismatch += abs(int(inv.sum()) - unlab)
            valid = ~inv
            sem_inst_mismatch += int((lut[inst[valid]] != sem[valid]).sum())
            # depth validity / png
            dvalid = np.isfinite(dep) & (dep > 0)
            depth_audit["npy_invalid"] += int((~dvalid).sum()); depth_audit["sem_unlabeled"] += unlab
            if int((~dvalid).sum()) != int((dep_png == 0).sum()):
                depth_audit["png_invalid_mismatch"] += 1
            both = dvalid & (dep_png > 0)
            if both.any():
                diff = np.abs(dep[both].astype(np.float64) - dep_png[both].astype(np.float64) / 1000.0)
                depth_audit["png_vs_npy_max_abs_m"] = max(depth_audit["png_vs_npy_max_abs_m"], float(diff.max()))
            if int(dvalid.sum()) != int(rp.get("depth_stats", {}).get("valid_px", -1)):
                depth_audit["raw_valid_mismatch"] += 1
            # boxes2d
            present = {int(g): int(c) for g, c in zip(*np.unique(inst, return_counts=True)) if g > 0}
            expected_boxes = {g for g, c in present.items() if c >= boxes2d["min_pixels"]}
            got = {b["instance_id"]: b for b in bframe["boxes"]}
            n_boxes_expected += len(expected_boxes)
            if set(got.keys()) != expected_boxes:
                box_errors.append(f"frame {k}: box set mismatch")
            for g, b in got.items():
                n_boxes_checked += 1
                ys, xs = np.nonzero(inst == g)
                bb = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
                if b["bbox_xyxy"] != bb:
                    box_errors.append(f"frame {k} gid {g}: bbox mismatch")
                if b["class_id"] != gid_cls[g] or b["class_name"] != cls_names[gid_cls[g]] or b["pixel_count"] != int((inst == g).sum()):
                    box_errors.append(f"frame {k} gid {g}: class/count mismatch")
                if b["split"] != sp_expected or bframe["split"] != sp_expected:
                    box_errors.append(f"frame {k} gid {g}: split mismatch")
            # boxes3d vs masks+depth
            r = cp[k]
            Rwc = quat_wxyz_to_R([float(r["cam0_qw"]), float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"])])
            twc = np.array([float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])])
            uu, vv = np.meshgrid(np.arange(0, W, STRIDE, dtype=np.float64), np.arange(0, H, STRIDE, dtype=np.float64))
            ds = dep[::STRIDE, ::STRIDE]; isub = inst[::STRIDE, ::STRIDE]
            ok = np.isfinite(ds) & (ds > 0) & (isub > 0)
            z = ds[ok].astype(np.float64); u = uu[ok]; v = vv[ok]; g = isub[ok].astype(np.int64)
            pc = np.stack([(u - CX) / FX * z, (v - CY) / FY * z, z], axis=1)
            pw = pc @ Rwc.T + twc[None, :]
            for gid in np.unique(g):
                sel = g == gid
                aabb = gid_info[int(gid)].get("aabb_world_m")
                if aabb is None:
                    in_box_bad += int(sel.sum()); continue
                mn = np.array(aabb["min"]) - 0.02; mx = np.array(aabb["max"]) + 0.02
                pts = pw[sel]
                inside = np.all((pts >= mn[None, :]) & (pts <= mx[None, :]), axis=1)
                in_box_ok += int(inside.sum()); in_box_tot += int(sel.sum()); in_box_bad += int((~inside).sum())
                if (~inside).any():
                    out = pts[~inside]
                    d_out = np.maximum(np.maximum(mn[None, :] - out, out - mx[None, :]), 0).max(axis=1)
                    max_out_m = max(max_out_m, float(d_out.max()))
            # boundary diagnostics on sampled frames
            if k % 10 == 0:
                bmask = np.zeros((H, W), dtype=bool)
                bmask[:, :-1] |= inst[:, :-1] != inst[:, 1:]
                bmask[:-1, :] |= inst[:-1, :] != inst[1:, :]
                bmask &= inst > 0
                bmask2 = bmask.copy(); bmask2[:, 1:] |= bmask[:, :-1]; bmask2[1:, :] |= bmask[:-1, :]; bmask2[0, :] |= bmask[0, :]; bmask2[:, 0] |= bmask[:, 0]
                dv = np.abs(np.diff(dep, axis=1, prepend=dep[:, :1])); dh = np.abs(np.diff(dep, axis=0, prepend=dep[:1, :]))
                dgrad = np.maximum(dv, dh); finite = np.isfinite(dep) & (dep > 0)
                for arr, m_ in ((db_exact, bmask), (db_dil, bmask2)):
                    vb = m_ & finite
                    arr.append(float((dgrad[vb] > 0.02).mean()) if vb.any() else float("nan"))
                rgb = np.asarray(Image.open(data / "images" / "cam0" / f"{k:06d}.png").convert("L"), dtype=np.float32)
                gx = cv2.Sobel(rgb, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(rgb, cv2.CV_32F, 0, 1, ksize=3)
                mag = np.sqrt(gx * gx + gy * gy)
                smask = np.zeros((H, W), dtype=bool)
                smask[:, :-1] |= sem[:, :-1] != sem[:, 1:]; smask[:-1, :] |= sem[:-1, :] != sem[1:, :]; smask &= sem != 255
                rgb_bound.append(float(np.mean(mag[smask])) if smask.any() else 0.0); rgb_all.append(float(np.mean(mag)))

        check("mask_values_and_coverage", (unlabeled_tot / total_px < 0.01) and (sem_tot > 0).all(),
              {"total_pixels": total_px, "labeled_pixels": int(total_px - unlabeled_tot), "unlabeled_pixels": int(unlabeled_tot), "labeled_fraction": float(1 - unlabeled_tot / total_px),
               "class_pixels": {cls_names[i]: int(sem_tot[i]) for i in range(ncls)}, "class_fractions_of_labeled": {cls_names[i]: round(float(sem_tot[i] / (total_px - unlabeled_tot)), 4) for i in range(ncls)}})
        check("semantic_instance_consistent", sem_inst_mismatch == 0 and invalid_mismatch == 0, {"class_mismatch_pixels": int(sem_inst_mismatch), "valid_instance_vs_semantic_invalid_pixels": int(invalid_mismatch)})
        da_ok = depth_audit["npy_invalid"] <= depth_audit["sem_unlabeled"] and depth_audit["png_vs_npy_max_abs_m"] <= 0.001 and depth_audit["png_invalid_mismatch"] == 0 and depth_audit["raw_valid_mismatch"] == 0
        depth_audit["note"] = "hybrid masks: semantic unlabeled is a superset of depth-invalid pixels (it also includes RL-semantic/geometry-class conflict pixels set to ignore); PNG(mm) vs NPY consistent; raw depth valid count matches."
        check("depth_npy_png_and_semantic_consistency", da_ok, depth_audit)
        check("boxes2d_match_masks", len(box_errors) == 0 and n_boxes_checked == n_boxes_expected, {"boxes_checked": n_boxes_checked, "boxes_expected": n_boxes_expected, "errors": box_errors[:6], "min_pixels": boxes2d["min_pixels"]})
        inb = in_box_ok / max(1, in_box_tot)
        check("boxes3d_contain_masked_gt_depth_points", inb >= 0.995 and in_box_bad <= 20, {"points_checked": int(in_box_tot), "inside_aabb_plus_2cm": int(in_box_ok), "fraction": float(inb), "outside_points": int(in_box_bad), "max_outside_distance_m": float(max_out_m)})
        # split / sequence isolation
        all_sp = {s: set(split["frames"].get(s, [])) for s in ("train", "val", "test", "ood_test")}
        nonempty = [s for s in all_sp if all_sp[s]]
        seq_ok = True; seq_detail = {}
        for sq in split["sequences"]:
            fs = set(sq["frames"]); in_splits = [s for s in nonempty if fs & all_sp[s]]
            seq_detail[sq["name"]] = {"split": sq["split"], "n": sq["n"], "in_splits": in_splits}
            if in_splits != [sq["split"]]:
                seq_ok = False
        union = set().union(*[all_sp[s] for s in nonempty]) if nonempty else set()
        overlaps = sum(len(all_sp[a] & all_sp[b]) for i, a in enumerate(nonempty) for b in nonempty[i + 1:])
        split_ok = seq_ok and overlaps == 0 and union == set(frames) and max_seq_err == 0
        if is_ood:
            split_ok = split_ok and nonempty == ["ood_test"] and all_sp["ood_test"] == set(frames)
        else:
            split_ok = split_ok and all(all_sp[s] for s in ("train", "val", "test")) and len(all_sp["test"]) >= 50
        check("split_sequence_isolated", split_ok, {"level": "sequence", "counts": {s: len(all_sp[s]) for s in nonempty}, "overlaps": overlaps, "union_ok": union == set(frames), "sequences": seq_detail, "is_ood": is_ood})
        dbx = float(np.nanmean(db_exact)); dbd = float(np.nanmean(db_dil)); ratio = float(np.mean(rgb_bound) / max(1e-9, np.mean(rgb_all)))
        check("boundary_alignment_with_depth_and_rgb", dbx > 0.30 and ratio > 1.3, {"depth_discontinuity_gt2cm_at_instance_boundary_exact": dbx, "depth_discontinuity_gt2cm_at_instance_boundary_dilated1px": dbd,
                                                                                 "rgb_sobel_grad_at_semantic_boundary": float(np.mean(rgb_bound)), "rgb_sobel_grad_image_mean": float(np.mean(rgb_all)), "ratio": ratio, "frames_sampled": len(rgb_bound)})
        pose_ok = max_pose_err < 1e-4
        check("images_and_pose_audit", pose_ok and n > 0, {"frames": n, "max_usd_vs_target_cam_pos_err_m": max_pose_err, "sequence_or_split_record_mismatches": int(max_seq_err)})
        lbl_ok = ([c["name"] for c in labels["classes"]] == ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]
                  and len(boxes3d["instances"]) == imap["n_instances_total"] and stats["coverage"]["unlabeled_pixels"] == int(unlabeled_tot)
                  and stats["coverage"]["semantic_vs_instance_mismatch_pixels"] == int(sem_inst_mismatch))
        check("labels_instance_stats_consistent", lbl_ok, {"classes": cls_names, "instances": imap["n_instances_total"], "visible": imap["n_instances_visible"], "stats_unlabeled": stats["coverage"]["unlabeled_pixels"], "actual_unlabeled": int(unlabeled_tot)})
        # SHA256SUMS verification
        sha_bad = []; nsha = 0
        sp = data / "SHA256SUMS.txt"
        if sp.exists():
            for line in sp.read_text(encoding="utf-8").splitlines():
                if not line.strip():
                    continue
                h, rel = line.split("  ", 1); p = data / rel; nsha += 1
                if not p.exists() or hashlib.sha256(p.read_bytes()).hexdigest() != h:
                    sha_bad.append(rel)
        check("sha256sums", sp.exists() and nsha > 0 and not sha_bad, {"files_checked": nsha, "bad": sha_bad[:5]})
        critical = ["inventory", "mask_values_and_coverage", "semantic_instance_consistent", "depth_npy_png_and_semantic_consistency", "boxes2d_match_masks",
                    "boxes3d_contain_masked_gt_depth_points", "split_sequence_isolated", "boundary_alignment_with_depth_and_rgb", "images_and_pose_audit",
                    "labels_instance_stats_consistent", "sha256sums"]
        failed = [c for c in critical if not rep["checks"].get(c, {}).get("passed", False)]
        rep["critical_checks"] = critical; rep["failed_checks"] = failed; rep["overall_passed"] = not failed; rep["total_wall_s"] = round(time.perf_counter() - t0, 2)
        (data / "validation_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        log(f"OVERALL {'PASS' if not failed else 'FAIL'} failed={failed} wall={rep['total_wall_s']}s")
        print(f"VALIDATE_MULTI_DONE exit={0 if not failed else 1}")
        return 0 if not failed else 1
    except BaseException:
        import traceback
        traceback.print_exc(); rep["errors"].append(traceback.format_exc()); rep["total_wall_s"] = round(time.perf_counter() - t0, 2)
        try:
            (data / "validation_report.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass
        print("VALIDATE_MULTI_DONE exit=1")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
