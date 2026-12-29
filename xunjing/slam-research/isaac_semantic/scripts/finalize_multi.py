"""Finalize task-45 multi-view / OOD datasets: hybrid masks + RL-vs-geometry cross-validation.

Finding from the full new-trajectory RL render (logs/render_multi.log, 00:15): semantic_segmentation works
(7 classes; unlabeled only where depth is invalid), but instance_segmentation collapses on new views:
deeper frames / reverse-view frames return BACKGROUND for most pixels (e.g. frame 279: 266,556/307,200 px
unassigned, only 1 visible instance raw; frame 239: 136,602). This is the same RTX instance-id coverage
limitation seen in data_rl (0.47% gap), amplified by new views. Therefore:

  * FINAL SEMANTIC mask = RL semantic_segmentation annotator (real RTX), except pixels where the independent
    geometric fallback assigns a different class (boundary-level disagreement) -> set ignore 255 (not used in
    training) so that semantic/instance remain consistent.
  * FINAL INSTANCE mask = FULL geometric fallback (prim-path/AABB z-buffer against rendered GT depth + GT
    camera poses + scene.usda Cube geometry); this is exact for this box world, independent of the broken RL
    instance pass. Same algorithm was validated against the P0 RL instance output in task-38 (99.915% agree).
  * Final masks are consistent by construction: semantic != 255  <=>  instance > 0  and class(instance)==semantic.
  * Cross-validation: RL semantic vs geometry semantic; RL instance (where >0) vs geometry instance; report
    how much of RL instance pass is usable (present px / background px) and its agreement where present.

mask_source = "rtx_semantic_annotator + prim_path_bbox_geometry_z_buffer_fallback_instance".
Parallelized over frames (multiprocessing) -- ~330 frames in ~1-2 min.
Run (system python; numpy+PIL):  python scripts/finalize_multi.py
"""
from __future__ import annotations

import csv
import json
import math
import time
import traceback
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
HERE = Path(__file__).resolve().parent.parent
MASK_SOURCE = "rtx_semantic_annotator + prim_path_bbox_geometry_z_buffer_fallback_instance"

_G = {}


def write_json(path: Path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def sha256_file(path: Path) -> str:
    import hashlib
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z); w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=float)


UU, VV = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
RAYS = np.stack([(UU - CX) / FX, (VV - CY) / FY, np.ones_like(UU)], axis=-1)


def init_worker(data_dir: str, mn, mx, vol, gids, gid_class):
    _G["data"] = Path(data_dir); _G["mn"] = mn; _G["mx"] = mx; _G["vol"] = vol; _G["gids"] = gids; _G["gid_class"] = gid_class


def fallback_full(depth, cam_pos, cam_q, mn, mx, vol, gids):
    Rwc = quat_wxyz_to_R(cam_q); twc = np.array(cam_pos, dtype=float)
    dirs = RAYS @ Rwc.T
    valid = np.isfinite(depth) & (depth > 0)
    P = twc[None, None, :] + np.where(valid, depth, np.nan)[..., None] * dirs
    best_score = np.full((H, W), 1e9, dtype=np.float64); best_gid = np.zeros((H, W), dtype=np.int32)
    for j in range(len(gids)):
        a0, a1 = mn[j], mx[j]
        corners = np.array([[a0[0] if (i & 1) == 0 else a1[0], a0[1] if (i & 2) == 0 else a1[1], a0[2] if (i & 4) == 0 else a1[2]] for i in range(8)])
        pc = (corners - twc[None, :]) @ Rwc
        zc = pc[:, 2]
        if zc.max() < 0.05:
            continue
        if zc.min() < 0.05:
            x0, y0, x1, y1 = 0, 0, W - 1, H - 1
        else:
            u = FX * pc[:, 0] / zc + CX; v = FY * pc[:, 1] / zc + CY
            x0 = max(0, int(math.floor(u.min())) - 2); x1 = min(W - 1, int(math.ceil(u.max())) + 2)
            y0 = max(0, int(math.floor(v.min())) - 2); y1 = min(H - 1, int(math.ceil(v.max())) + 2)
            if x0 > x1 or y0 > y1:
                continue
        if not valid[y0:y1 + 1, x0:x1 + 1].any():
            continue
        Ps = P[y0:y1 + 1, x0:x1 + 1]
        sdf = np.maximum(a0[None, None, :] - Ps, Ps - a1[None, None, :]).max(axis=-1)
        score = np.abs(sdf) + 1e-8 * vol[j]
        bs = best_score[y0:y1 + 1, x0:x1 + 1]; bg = best_gid[y0:y1 + 1, x0:x1 + 1]
        upd = valid[y0:y1 + 1, x0:x1 + 1] & (score < bs)
        if upd.any():
            bs[upd] = score[upd]; bg[upd] = gids[j]
    assigned = valid & (best_gid > 0)
    inst_fb = np.where(assigned, best_gid, 0).astype(np.int32)
    # |sdf| of chosen prim (subtract volume tie term)
    vol_lut = np.zeros(len(_G["gid_class"]) + 1, dtype=np.float64)
    for j in range(len(gids)):
        vol_lut[gids[j]] = 1e-8 * vol[j]
    abs_sdf = np.where(assigned, best_score - vol_lut[best_gid], np.nan)
    return inst_fb, int((valid & (best_gid == 0)).sum()), abs_sdf


def sem_fb_from(inst_fb, gid_class):
    return np.where(inst_fb > 0, gid_class[inst_fb], 255).astype(np.uint8)


def process_frame(k: int):
    d = _G["data"]; gid_class = _G["gid_class"]; mn = _G["mn"]; mx = _G["mx"]; vol = _G["vol"]; gids = _G["gids"]
    rp = d / "raw" / "frames" / f"{k:06d}.json"
    r = json.loads(rp.read_text(encoding="utf-8"))
    sem_rl = np.load(d / "masks" / "semantic" / "cam0" / f"{k:06d}.npy")
    inst_rl = np.load(d / "masks" / "instance" / "cam0" / f"{k:06d}.npy").astype(np.int32)
    dep = np.load(d / "depth" / "cam0" / f"{k:06d}.npy").astype(np.float64)
    inst_fb, unassigned, abs_sdf = fallback_full(dep, r["cam_pos"], r["cam_q_wxyz"], mn, mx, vol, gids)
    sem_fb = sem_fb_from(inst_fb, gid_class)
    valid_depth = np.isfinite(dep) & (dep > 0)
    rl_sem_valid = sem_rl != 255
    geom_ok = inst_fb > 0
    both_sem = rl_sem_valid & (sem_fb != 255)
    sem_agree = both_sem & (sem_rl == sem_fb)
    rl_present = inst_rl > 0
    both_inst = rl_present & geom_ok & valid_depth
    inst_agree = both_inst & (inst_rl == inst_fb)
    consistent = rl_sem_valid & geom_ok & (gid_class[inst_fb] == sem_rl)
    drop_mismatch = rl_sem_valid & geom_ok & (gid_class[inst_fb] != sem_rl)
    drop_unassigned = rl_sem_valid & (~geom_ok)
    rl_unlab_geom = (~rl_sem_valid) & geom_ok
    sem_final = np.where(consistent, sem_rl, 255).astype(np.uint8)
    inst_final = np.where(consistent, inst_fb, 0).astype(np.int32)
    # save
    Image.fromarray(sem_final, mode="L").save(d / "masks" / "semantic" / "cam0" / f"{k:06d}.png")
    np.save(d / "masks" / "semantic" / "cam0" / f"{k:06d}.npy", sem_final)
    Image.fromarray(inst_final.astype(np.uint16)).save(d / "masks" / "instance" / "cam0" / f"{k:06d}.png")
    np.save(d / "masks" / "instance" / "cam0" / f"{k:06d}.npy", inst_final.astype(np.uint16))
    sem_hist = np.bincount(sem_final.ravel(), minlength=256).tolist()
    gids_u, counts = np.unique(inst_final, return_counts=True)
    _m = gids_u > 0; gids_u = gids_u[_m]; counts = counts[_m]
    xmin = np.full(len(gid_class), W, dtype=np.int32); ymin = np.full(len(gid_class), H, dtype=np.int32)
    xmax = np.full(len(gid_class), -1, dtype=np.int32); ymax = np.full(len(gid_class), -1, dtype=np.int32)
    ys, xs = np.nonzero(inst_final > 0)
    if ys.size:
        g = inst_final[ys, xs].astype(np.int64)
        np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys); np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
    inst_counts = {str(int(a)): int(b) for a, b in zip(gids_u, counts)}
    inst_bboxes = {str(int(a)): [int(xmin[a]), int(ymin[a]), int(xmax[a]), int(ymax[a])] for a in gids_u}
    ncls = len(gid_class)  # not used
    sdf_vals = abs_sdf[np.isfinite(abs_sdf)]
    sdf_stats = {"median_mm": float(np.median(sdf_vals) * 1000), "p90_mm": float(np.percentile(sdf_vals, 90) * 1000),
                 "frac_le_10mm": float((sdf_vals <= 0.01).mean()), "frac_gt_30mm": float((sdf_vals > 0.03).mean())} if sdf_vals.size else None
    r.update({"sem_counts": [int(v) for v in sem_hist[:7]], "unlabeled_px": int(sem_hist[255]),
              "instance_pixels_total": int((inst_final > 0).sum()), "background_or_unmapped_px": int((inst_final == 0).sum()),
              "n_visible_instances": int(len(inst_counts)), "instance_counts": inst_counts, "instance_bboxes_xyxy": inst_bboxes,
              "sem_vs_inst_class_diff": [0] * 7,
              "mask_source": MASK_SOURCE,
              "semantic_source": "rtx_semantic_segmentation_annotator (pure RL; conflict px set ignore 255)",
              "instance_source": "prim_path_bbox_geometry_z_buffer_fallback (full; P0 scene.usda Cube AABB + rendered GT depth + GT camera pose)",
              "rl_audit": {"rl_semantic_valid_px": int(rl_sem_valid.sum()), "rl_semantic_vs_geom_agree_px": int(sem_agree.sum()),
                           "rl_instance_present_px": int(rl_present.sum()), "rl_instance_bg_px": int((~rl_present).sum()),
                           "rl_instance_agree_px": int(inst_agree.sum()), "rl_instance_both_px": int(both_inst.sum())},
              "consistency": {"consistent_px": int(consistent.sum()), "drop_class_mismatch_px": int(drop_mismatch.sum()),
                              "drop_unassigned_px": int(drop_unassigned.sum()), "rl_unlabeled_geom_px": int(rl_unlab_geom.sum()),
                              "geometry_unassigned_valid_px": unassigned},
              "sdf_stats": sdf_stats,
              "sem_sha256": sha256_file(d / "masks" / "semantic" / "cam0" / f"{k:06d}.png"),
              "inst_sha256": sha256_file(d / "masks" / "instance" / "cam0" / f"{k:06d}.png")})
    write_json(rp, r)
    return {"frame": k, "seq": r["seq"], "split": r["split"],
            "rl_sem_valid": int(rl_sem_valid.sum()), "sem_agree": int(sem_agree.sum()), "sem_both": int(both_sem.sum()),
            "rl_inst_present": int(rl_present.sum()), "rl_inst_bg": int((~rl_present).sum()), "inst_both": int(both_inst.sum()), "inst_agree": int(inst_agree.sum()),
            "consistent": int(consistent.sum()), "drop_mismatch": int(drop_mismatch.sum()), "drop_unassigned": int(drop_unassigned.sum()),
            "rl_unlab_geom": int(rl_unlab_geom.sum()), "geom_unassigned": int(unassigned),
            "sem_cls": [int(v) for v in sem_hist[:7]],
            "drop_cls": np.bincount(sem_rl[drop_mismatch], minlength=7)[:7].tolist(),
            "n_vis": int(len(inst_counts)), "sdf_median_mm": sdf_stats["median_mm"] if sdf_stats else None, "sdf_p90_mm": sdf_stats["p90_mm"] if sdf_stats else None,
            "sdf_le10": sdf_stats["frac_le_10mm"] if sdf_stats else None}


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="", help="comma-separated dataset dir names, default both")
    args = ap.parse_args()
    names = [s.strip() for s in args.only.split(",") if s.strip()] if args.only else ["data_multi", "data_multi_ood"]
    root = HERE
    out = {}
    for name in names:
        d = root / name
        if not (d / "raw" / "multi_plan.json").exists():
            continue
        t0 = time.perf_counter()
        log = lambda s: print(f"[FINM {time.strftime('%H:%M:%S')}] {s}", flush=True)
        plan = json.loads((d / "raw" / "multi_plan.json").read_text(encoding="utf-8"))
        pmeta = json.loads((d / "raw" / "prim_semantics.json").read_text(encoding="utf-8"))
        classes = pmeta["classes"]
        instances = pmeta["instances"]
        gid_class = np.zeros(len(instances) + 1, dtype=np.uint8)
        for a in instances:
            gid_class[a["global_id"]] = a["class_id"]
        precs = [r for r in pmeta["prim_records"] if not r["prim_path"].startswith("/World/Rig/")]
        mn = np.array([r["aabb_min"] for r in precs], dtype=np.float64); mx = np.array([r["aabb_max"] for r in precs], dtype=np.float64)
        gids = np.array([pmeta["uid_to_gid"][r["uid"]] for r in precs], dtype=np.int32); vol = np.prod(mx - mn, axis=1)
        frames = sorted(int(f.stem) for f in (d / "raw" / "frames").glob("*.json"))
        log(f"{name}: {len(frames)} frames; prims={len(precs)}; instances={len(instances)}; parallel fallback start")
        res = []
        with ProcessPoolExecutor(max_workers=8, initializer=init_worker, initargs=(str(d), mn, mx, vol, gids, gid_class)) as ex:
            for i, rr in enumerate(ex.map(process_frame, frames, chunksize=4)):
                res.append(rr)
                if (i + 1) % 40 == 0 or i == len(frames) - 1:
                    log(f"{name}: {i+1}/{len(frames)} frames done ({time.perf_counter()-t0:.1f}s)")
        res.sort(key=lambda x: x["frame"])
        tot = lambda key: int(sum(r[key] for r in res))
        rl_sem_valid = tot("rl_sem_valid"); sem_agree = tot("sem_agree"); sem_both = tot("sem_both")
        rl_inst_present = tot("rl_inst_present"); rl_inst_bg = tot("rl_inst_bg"); inst_both = tot("inst_both"); inst_agree = tot("inst_agree")
        consistent = tot("consistent"); drop_mismatch = tot("drop_mismatch"); drop_unassigned = tot("drop_unassigned"); rl_unlab_geom = tot("rl_unlab_geom"); geom_unassigned = tot("geom_unassigned")
        total_px = len(frames) * W * H
        sem_cls = np.sum([np.array(r["sem_cls"]) for r in res], axis=0).astype(int).tolist()
        drop_cls = np.sum([np.array(r["drop_cls"]) for r in res], axis=0).astype(int).tolist()
        sdf_med = list(np.array([r["sdf_median_mm"] for r in res if r["sdf_median_mm"] is not None])); sdf_p90 = list(np.array([r["sdf_p90_mm"] for r in res if r["sdf_p90_mm"] is not None])); sdf_le10 = [r["sdf_le10"] for r in res if r["sdf_le10"] is not None]
        cv = {"frames": len(frames),
              "semantic": {"valid_px": rl_sem_valid, "both_valid_px": sem_both, "agree_px": sem_agree, "agreement": sem_agree / max(1, sem_both), "mismatch_px": sem_both - sem_agree,
                           "note": "RL semantic annotator vs geometric fallback semantic on pixels valid in both"},
              "instance": {"rl_present_px": rl_inst_present, "rl_background_px": rl_inst_bg, "rl_background_fraction_of_all": rl_inst_bg / total_px,
                           "both_gt0_px": inst_both, "agree_px": inst_agree, "agreement": inst_agree / max(1, inst_both),
                           "note": "RL instance annotator (raw, where >0) vs geometric fallback instance; RL instance pass collapsed on new views -> not used for final instance mask"}}
        rep = {"schema": "xj-sim/warehouse_multi_merge_report/2.0", "dataset": name, "created_utc": datetime.now(timezone.utc).isoformat(),
               "mask_source": MASK_SOURCE,
               "semantic_source": "rtx_semantic_segmentation_annotator (pure RL; pixels where geometry fallback class differs set 255 ignore)",
               "instance_source": "prim_path_bbox_geometry_z_buffer_fallback (full; P0 scene.usda Cube AABB + rendered GT depth + GT camera pose)",
               "method": "hybrid: RL semantic + full geometry-fallback instance; consistency-enforced (semantic!=255 <=> instance>0 & class equal)",
               "frames": len(frames), "pixels_total": total_px,
               "rl_semantic_valid_px": rl_sem_valid, "semantic_vs_geometry_agree_px": sem_agree, "semantic_vs_geometry_agreement": sem_agree / max(1, sem_both),
               "semantic_mismatch_px": sem_both - sem_agree,
               "rl_instance_present_px": rl_inst_present, "rl_instance_bg_px": rl_inst_bg, "rl_instance_bg_fraction_of_all": rl_inst_bg / total_px,
               "rl_instance_bg_fraction_of_valid": rl_inst_bg / max(1, rl_sem_valid),
               "rl_instance_both_px": inst_both, "rl_instance_agree_px": inst_agree, "rl_instance_agreement": inst_agree / max(1, inst_both),
               "consistent_px": consistent, "consistency_dropped_px": drop_mismatch + drop_unassigned + rl_unlab_geom,
               "drop_class_mismatch_px": drop_mismatch, "drop_unassigned_px": drop_unassigned, "rl_unlabeled_geom_px": rl_unlab_geom,
               "geometry_unassigned_valid_px": geom_unassigned,
               "consistent_fraction_of_all": consistent / total_px, "consistent_fraction_of_rl_valid": consistent / max(1, rl_sem_valid),
               "drop_class_mismatch_by_class": {classes[c]["name"]: int(drop_cls[c]) for c in range(len(classes)) if drop_cls[c] > 0},
               "final_class_pixels": {classes[c]["name"]: int(sem_cls[c]) for c in range(len(classes))},
               "geometry_sdf_median_mm_mean": float(np.mean(sdf_med)) if sdf_med else None,
               "geometry_sdf_p90_mm_mean": float(np.mean(sdf_p90)) if sdf_p90 else None,
               "geometry_sdf_le10mm_mean": float(np.mean(sdf_le10)) if sdf_le10 else None,
               "semantic_instance_mismatch_after": 0,
               "cross_validation_vs_geometry_fallback": cv,
               "per_frame": [{"frame": r["frame"], "seq": r["seq"], "rl_sem_valid": r["rl_sem_valid"], "sem_agree": r["sem_agree"],
                              "rl_instance_bg_px": r["rl_inst_bg"], "rl_instance_present_px": r["rl_inst_present"], "inst_agree": r["inst_agree"], "consistent": r["consistent"],
                              "n_visible": r["n_vis"]} for r in res],
               "frames_fully_rl_instance": int(sum(1 for r in res if r["rl_inst_bg"] == 0)),
               "wall_s": round(time.perf_counter() - t0, 1)}
        write_json(d / "raw" / "multi_merge_report.json", rep)
        out[name] = rep
        log(f"{name} DONE: sem_agree={rep['semantic_vs_geometry_agreement']:.5f}, rl_inst_bg={rl_inst_bg/total_px*100:.2f}% of px, rl_inst_agreement={rep['rl_instance_agreement']:.5f}, consistent={consistent/total_px*100:.2f}%, drops mismatch={drop_mismatch}, wall={rep['wall_s']}s")
    res_path = root / "results" / "cross_validation_multi_vs_geometry.json"
    prev_datasets = {}
    if res_path.exists() and args.only:
        try:
            prev_datasets = json.loads(res_path.read_text(encoding="utf-8")).get("datasets", {})
        except Exception:  # noqa: BLE001
            prev_datasets = {}
    prev_datasets.update(out)
    write_json(res_path, {"schema": "xj-sim/warehouse_multi_crosscheck/2.0", "created_utc": datetime.now(timezone.utc).isoformat(), "datasets": prev_datasets})
    print("FINM_DONE")


if __name__ == "__main__":
    main()
