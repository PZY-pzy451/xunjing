"""Finalize the RL-annotator dataset `data_rl/` (task-38 C1 primary release).

Facts measured on the full 100-frame RL run (`logs/render_semantics_rl.log`):
  * semantic_segmentation: 9 raw ids = BACKGROUND + UNLABELLED + our 7 classes; 100% valid pixels labeled;
    unlabeled (255) = P0 GT depth invalid band only (396..470 px/frame); depth audit = 0.000m vs P0 GT depth;
    RGB re-render diff ~1.1-1.5/255; USD cam pose error 0.000-0.001mm.
  * instance_segmentation: raw idToLabels covered 348 ids (BACKGROUND, UNLABELLED + 346 prim ids), while 463
    Cube prims exist; from frame 27 onward some prims (shelf bays / light panels / a few cartons/pallets/floor)
    came back as background/UNLABELLED in the instance pass while the SEMANTIC annotator still labelled them
    (145,278 px = 0.473% of all pixels over 72 frames). Cause is in RTX instance-id pass coverage, not mapping:
    every idToLabels entry mapped; only ids 0/1 were unknown.
  * Fill rule: where RL instance==0 and RL semantic!=255, copy the instance id from the geometry-fallback
    dataset (`data/`). Measured: on 100% of those pixels the fallback class equals the RL semantic class.
After the fill, semantic vs instance-class mismatch = 0 pixels (verified), so the final release is internally
consistent: semantic mask = pure RL annotator; instance mask = RL annotator + 0.473% geometry-fallback gap fill.

Also computes the RL vs geometry-fallback cross-validation and writes:
  data_rl/raw/rl_merge_report.json, results/cross_validation_rl_vs_fallback.json
Run (system python; numpy+PIL):  python scripts/finalize_rl.py
"""
from __future__ import annotations

import json
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

W, H = 640, 480
HERE = Path(__file__).resolve().parent.parent
RL = HERE / "data_rl"
FB = HERE / "data"
RES = HERE / "results"


def write_json(path: Path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def main():
    t0 = time.perf_counter()
    log = lambda s: print(f"[RLFIN {time.strftime('%H:%M:%S')}] {s}", flush=True)
    RES.mkdir(parents=True, exist_ok=True)
    pm_rl = json.loads((RL / "raw" / "prim_semantics.json").read_text(encoding="utf-8"))
    pm_fb = json.loads((FB / "raw" / "prim_semantics.json").read_text(encoding="utf-8"))
    assert [a["global_id"] for a in pm_rl["instances"]] == [a["global_id"] for a in pm_fb["instances"]]
    assert [(a["uid"], a["class_id"]) for a in pm_rl["instances"]] == [(a["uid"], a["class_id"]) for a in pm_fb["instances"]]
    classes = pm_rl["classes"]; ncls = len(classes); nG = len(pm_rl["instances"])
    lut = np.zeros(nG + 1, dtype=np.uint8)
    for a in pm_rl["instances"]:
        lut[a["global_id"]] = a["class_id"]

    frames = []
    sums = {"valid": 0, "sem_agree": 0, "inst_both": 0, "inst_agree": 0, "gap": 0, "mismatch_after": 0}
    gap_cls = np.zeros(ncls, dtype=np.int64); fb_cls_on_gap = np.zeros(ncls, dtype=np.int64)
    gaps_per_frame = {}
    for k in range(100):
        sem = np.load(RL / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst = np.load(RL / "masks" / "instance" / "cam0" / f"{k:06d}.npy").astype(np.uint16)
        sem_fb = np.load(FB / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
        inst_fb = np.load(FB / "masks" / "instance" / "cam0" / f"{k:06d}.npy").astype(np.uint16)
        valid = sem != 255
        assert int((sem == 255).sum()) == int((sem_fb == 255).sum())
        # cross-validation
        both = valid & (sem_fb != 255)
        sums["valid"] += int(both.sum()); sums["sem_agree"] += int((sem[both] == sem_fb[both]).sum())
        vb = (inst > 0) & (inst_fb > 0) & valid
        sums["inst_both"] += int(vb.sum()); sums["inst_agree"] += int((inst[vb] == inst_fb[vb]).sum())
        # gap fill
        gap = (inst == 0) & valid
        ng = int(gap.sum()); gaps_per_frame[k] = ng; sums["gap"] += ng
        if ng:
            gap_cls += np.bincount(sem[gap], minlength=ncls)[:ncls]
            fb_cls_on_gap += np.bincount(sem_fb[gap], minlength=ncls)[:ncls]
            # assertion: fallback class on gap pixels == RL semantic class on gap pixels
            fb_cls = lut[inst_fb[gap]]
            bad = int((fb_cls != sem[gap]).sum())
            if bad:
                raise RuntimeError(f"frame {k}: {bad} gap pixels where fallback class != RL semantic class")
            inst[gap] = inst_fb[gap]
        # post-fill consistency
        mm = int((lut[inst[valid]] != sem[valid]).sum())
        sums["mismatch_after"] += mm
        if mm:
            raise RuntimeError(f"frame {k}: {mm} semantic/instance mismatch after fill")
        # save filled instance mask
        Image.fromarray(inst.astype(np.uint16)).save(RL / "masks" / "instance" / "cam0" / f"{k:06d}.png")
        np.save(RL / "masks" / "instance" / "cam0" / f"{k:06d}.npy", inst.astype(np.uint16))
        # update raw frame record from final masks (authoritative)
        rp = RL / "raw" / "frames" / f"{k:06d}.json"
        r = json.loads(rp.read_text(encoding="utf-8"))
        sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
        sem_counts = [int(v) for v in sem_hist[:ncls]]
        gids, counts = np.unique(inst, return_counts=True)
        _m = gids > 0
        gids = gids[_m]; counts = counts[_m]
        xmin = np.full(nG + 1, W, dtype=np.int32); ymin = np.full(nG + 1, H, dtype=np.int32)
        xmax = np.full(nG + 1, -1, dtype=np.int32); ymax = np.full(nG + 1, -1, dtype=np.int32)
        ys, xs = np.nonzero(inst > 0)
        g = inst[ys, xs].astype(np.int64)
        np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys)
        np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
        inst_counts = {int(a): int(b) for a, b in zip(gids, counts)}
        inst_bboxes = {int(a): [int(xmin[a]), int(ymin[a]), int(xmax[a]), int(ymax[a])] for a in gids}
        r.update({"sem_counts": sem_counts, "unlabeled_px": int(sem_hist[255]),
                  "instance_pixels_total": int((inst > 0).sum()), "background_or_unmapped_px": int((inst == 0).sum()),
                  "n_visible_instances": int(len(inst_counts)), "instance_counts": {str(a): b for a, b in inst_counts.items()},
                  "instance_bboxes_xyxy": {str(a): b for a, b in inst_bboxes.items()},
                  "sem_vs_inst_class_diff": [0] * ncls,
                  "instance_gap_filled_px": ng,
                  "instance_gap_fill_source": "prim_path_bbox_geometry_z_buffer_fallback" if ng else None,
                  "final_instance_mask_source": "rtx_instance_segmentation_annotator + geometric gap fill"})
        write_json(rp, r)
        frames.append({"frame": k, "gap_filled_px": ng})
        if k % 20 == 0 or k == 99:
            log(f"frame {k:3d}: gap_fill={ng} sem_agree={float((sem[both] == sem_fb[both]).mean()):.5f} inst_agree={float((inst_fb[vb] == inst[vb]).mean()) if vb.any() else float('nan'):.5f}")

    # update RL render manifest summary with fill/merge facts
    mp = RL / "raw" / "render_manifest.json"
    man = json.loads(mp.read_text(encoding="utf-8"))
    man["final_instance_mask_source"] = "rtx_instance_segmentation_annotator (99.527% of pixels) + prim_path_bbox_geometry_z_buffer_fallback fill (0.473% gap pixels where RL instance pass returned background/UNLABELLED while RL semantic was valid)"
    man["instance_gap_fill"] = {"gap_pixels": int(sums["gap"]), "gap_fraction_of_all_pixels": float(sums["gap"] / (100 * W * H)),
                                 "frames_with_gap": int(sum(1 for v in gaps_per_frame.values() if v > 0)),
                                 "first_frame_with_gap": int(min([k for k, v in gaps_per_frame.items() if v > 0], default=-1)),
                                 "by_rl_semantic_class": {classes[c]["name"]: int(gap_cls[c]) for c in range(ncls) if gap_cls[c] > 0},
                                 "fallback_class_equals_rl_semantic_on_gap_px": bool((gap_cls == fb_cls_on_gap).all()),
                                 "semantic_instance_mismatch_after_fill_px": int(sums["mismatch_after"]),
                                 "note": "RL instance_segmentation idToLabels covered 346/463 prim ids; from frame 27 on some shelf-bay/light-panel/carton/pallet pixels came back as BACKGROUND/UNLABELLED in the instance pass although semantic labels were valid. Filled from geometry fallback; fill pixels verified class==RL semantic; zero semantic/instance mismatch after fill."}
    man["status"] = "COMPLETE"
    write_json(mp, man)

    cross = {
        "schema": "xj-sim/warehouse_semantic_crosscheck/1.0",
        "task": "task-38 C1 cross-validation: RL annotator (data_rl) vs prim-path/AABB geometry z-buffer fallback (data)",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "frames": 100, "pixels_total": 100 * W * H,
        "semantic": {"valid_pixels_both": int(sums["valid"]), "agree_pixels": int(sums["sem_agree"]),
                     "agreement": float(sums["sem_agree"] / sums["valid"]), "mismatch_pixels": int(sums["valid"] - sums["sem_agree"]),
                     "note": "RL semantic_segmentation (RTX ID pass) vs geometry fallback semantic masks; both independently derived from scene geometry, different mechanisms (RL rasterization vs P0-depth backprojection + AABB SDF)"},
        "instance": {"pixels_both_instance_gt0": int(sums["inst_both"]), "agree_pixels": int(sums["inst_agree"]),
                     "agreement": float(sums["inst_agree"] / sums["inst_both"]), "mismatch_pixels": int(sums["inst_both"] - sums["inst_agree"]),
                     "rl_instance_gap_pixels": int(sums["gap"]), "rl_instance_gap_fraction_of_all_pixels": float(sums["gap"] / (100 * W * H)),
                     "gap_by_rl_semantic_class": {classes[c]["name"]: int(gap_cls[c]) for c in range(ncls) if gap_cls[c] > 0},
                     "fallback_class_equals_rl_semantic_on_gap_px": bool((gap_cls == fb_cls_on_gap).all()),
                     "final_instance_mask": "RL instance where available; geometric fallback instance for 145,278 gap px; after fill semantic<->instance mismatch = 0"},
        "rl_vs_fallback_class_pixel_deltas": None,
        "frames_with_instance_gap": int(sum(1 for v in gaps_per_frame.values() if v > 0)),
        "gaps_per_frame": gaps_per_frame,
        "final_rl_totals": {"semantic_instance_mismatch_px": int(sums["mismatch_after"])},
        "wall_s": round(time.perf_counter() - t0, 2),
    }
    write_json(RES / "cross_validation_rl_vs_fallback.json", cross)
    rep = {"schema": "xj-sim/warehouse_rl_merge_report/1.0", "created_utc": datetime.now(timezone.utc).isoformat(),
           "gap_pixels": int(sums["gap"]), "gap_fraction": float(sums["gap"] / (100 * W * H)),
           "frames_with_gap": int(sum(1 for v in gaps_per_frame.values() if v > 0)),
           "gap_by_class": {classes[c]["name"]: int(gap_cls[c]) for c in range(ncls) if gap_cls[c] > 0},
           "fallback_class_equals_rl_semantic_on_gap": bool((gap_cls == fb_cls_on_gap).all()),
           "semantic_instance_mismatch_after_fill": int(sums["mismatch_after"]),
           "semantic_agreement_rl_vs_fallback": cross["semantic"]["agreement"],
           "instance_agreement_rl_vs_fallback_where_both_gt0": cross["instance"]["agreement"],
           "gaps_per_frame": gaps_per_frame,
           "note": "semantic mask = pure RL annotator; instance mask = RL annotator + gap fill from geometry fallback (0.473% pixels); after fill semantic/instance class mismatch = 0."}
    write_json(RL / "raw" / "rl_merge_report.json", rep)
    log("DONE " + json.dumps({k: v for k, v in rep.items() if k != "gaps_per_frame"}, ensure_ascii=False))
    print("RLFIN_DONE")


if __name__ == "__main__":
    main()
