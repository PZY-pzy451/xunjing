"""FALLBACK (no-Isaac) semantic/instance mask generator for P0 warehouse cam0 (task-38 C1).

Why: Isaac Sim 6.2 startup crashed twice on this machine at 23:04-23:06 (OptiX/CUDA 201 / bad allocation,
then access violation inside open_stage) BEFORE reaching the semantic/instance annotator logic. To deliver
usable labels inside the time box, this script builds masks by **prim-path / exact AABB geometry z-buffer**
against the existing P0 camera poses + P0 GT z-depth (task-32):

  1. Parse `isaac_sim/out/warehouse_smoke_01/scene.usda` for every UsdGeom.Cube prim: full prim path,
     local translate/scale (all geometry in this procedural scene is axis-aligned unit cubes; only the
     /World/Rig subtree has a (dynamic) parent transform; other ancestors have no transform).
  2. Assign each prim the same 7-class taxonomy + logical-instance grouping as render_semantics.py
     (classify_cube / CLASSES imported from render_semantics.py). Logical instances: cartons merge their
     label plates; rack posts/beams/boards merge into shelf bay instances; floors merge tiles/marks; door
     parts; sign parts; light panels; robot rig.
  3. For every frame k=0..99 (cam0, 640x480): take P0 `camera_poses.csv` row k (T_WC = R_optical->world, t),
     P0 `depth_gt/cam0/k.npy` (z-depth in metres), back-project each valid pixel to world P.
     For every prim whose projected AABB covers the pixel, compute signed distance sdf = max(mn-P, P-mx)
     (|sdf| = distance to the box surface; 0 on the true surface). Assign the prim with the smallest
     |sdf| (ties broken by smaller box volume -> carton vs shelf board etc.), map prim -> logical instance.
     Valid pixels always get the nearest prim; record |sdf| distribution (expected mm-level) and low-confidence
     count (>3cm). Invalid depth pixels (+inf, ~0.13% bright band) remain unlabeled: semantic=255, instance=0.
  4. Save images/cam0 (P0 original RGB copied), masks/semantic/cam0 (.png/.npy), masks/instance/cam0, raw
     per-frame JSON + raw/prim_semantics.json + raw/render_manifest.json.

This is a GEOMETRIC FALLBACK, explicitly NOT the RTX semantic/instance annotator. It uses GT poses + GT depth
+ scene geometry, so it is exact-GT-derived only for offline data/eval (IDs are not sensor predictions).
It is deterministic & reproducible without Isaac startup. Note: P0 depth has +inf invalid pixels, so mask
coverage is ~99.86% (not 100%); Rig self-geometry (camera-locked, behind camera) is excluded from rasterization.

Run with system Python (numpy + PIL):
  python scripts/build_masks_geometry.py --out data --fallback
or with Isaac python.bat (numpy/PIL available too). No Isaac Sim import.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import shutil
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from render_semantics import CLASSES, classify_cube  # noqa: E402

W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
STEPS_PER_FRAME = 10
N = 100
SDF_TOL = 0.03  # metres; |sdf| above this counted as low-confidence but still assigned nearest prim


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def parse_scene_cubes(scene_path: Path):
    """Brace/stack parser for USDA: returns list of Cube prim dicts {path, translate, scale} and parent transforms."""
    lines = scene_path.read_text(encoding="utf-8").splitlines()
    stack = []  # {path, type, depth, attrs}
    cubes = []
    xforms = []
    depth = 0
    for line in lines:
        st = line.strip()
        if not st or st.startswith("#"):
            continue
        opens = line.count("{")
        closes = line.count("}")
        m = re.match(r'^def\s+(?:(?P<type>[A-Za-z_][\w]*)\s+)?"(?P<name>[^"]+)"', st)
        if m:
            typ = m.group("type") or "Scope"
            name = m.group("name")
            parent = stack[-1]["path"] if stack else ""
            path = parent + "/" + name
            entry = {"path": path, "type": typ, "depth": depth, "attrs": {}}
            stack.append(entry)
            if typ == "Cube":
                cubes.append(entry)
            if typ in ("Xform", "Scope", "Xformable"):
                xforms.append(entry)
        elif stack and not opens and not closes:
            top = stack[-1]
            if top["type"] == "Cube":
                for key in ("xformOp:translate", "xformOp:scale"):
                    if st.startswith(key) or re.match(r"^(double3|float3|double|float)\s+" + re.escape(key) + r"\s*=", st):
                        mm = re.search(r"=\s*\(([^)]*)\)", st)
                        if mm:
                            vals = [float(v) for v in mm.group(1).split(",")]
                            if len(vals) == 3:
                                top["attrs"][key] = vals
        depth += opens - closes
        if closes:
            # only pop on closing braces; header lines at the same brace depth must keep their parent
            while stack and stack[-1]["depth"] >= depth:
                stack.pop()
    return cubes, xforms


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--p0", type=Path, default=None)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--frames", type=int, default=0, help="0=all 100; else limit for probe")
    ap.add_argument("--fallback", action="store_true")
    args = ap.parse_args()
    here = HERE.parent  # isaac_semantic
    p0 = (args.p0 or (here.parent / "isaac_sim" / "out" / "warehouse_smoke_01")).resolve()
    out = (args.out or (here / "data_geometry")).resolve()
    for sub in ("images/cam0", "masks/semantic/cam0", "masks/instance/cam0", "raw/frames"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    t0 = time.perf_counter()
    log = lambda s: print(f"[GEOM {time.strftime('%H:%M:%S')}] {s}", flush=True)

    # ---------- 1. parse scene geometry ----------
    cubes, xforms = parse_scene_cubes(p0 / "scene.usda")
    log(f"parsed {len(cubes)} Cube prims from scene.usda")
    non_rig_transformed = [x["path"] for x in xforms if x["attrs"] and x["path"] != "/World/Rig"]
    if non_rig_transformed:
        log(f"WARNING parent xforms with transforms (not handled except Rig): {non_rig_transformed}")
    # primitive records + classification
    prims = []
    for c in cubes:
        path = c["path"]
        t = np.array(c["attrs"].get("xformOp:translate", [0.0, 0.0, 0.0]), dtype=np.float64)
        s = np.array(c["attrs"].get("xformOp:scale", [1.0, 1.0, 1.0]), dtype=np.float64)
        # all cubes have size=1; half extents = s/2
        cid, cname, uid, subclass, role = classify_cube(path)
        prims.append({"prim_path": path, "class_id": cid, "class_name": cname, "uid": uid, "subclass": subclass,
                      "prim_role": role, "translate": t.tolist(), "scale": s.tolist(),
                      "aabb_min": (t - s / 2).tolist(), "aabb_max": (t + s / 2).tolist()})
    # verify a few known boxes
    d = {p["prim_path"]: p for p in prims}
    for kp in ("/World/Structure/Floor", "/World/Structure/Ceiling", "/World/Rig/Chassis"):
        if kp in d:
            log(f"  check {kp}: {np.round(d[kp]['aabb_min'],3).tolist()} .. {np.round(d[kp]['aabb_max'],3).tolist()}")
    # logical instances (same rule as render_semantics.py: sorted by (class_id, uid))
    aggs = {}
    for p in prims:
        a = aggs.setdefault(p["uid"], {"uid": p["uid"], "class_id": p["class_id"], "class_name": p["class_name"],
                                      "subclasses": [], "prim_paths": [], "aabb_min": None, "aabb_max": None})
        a["prim_paths"].append(p["prim_path"])
        if p["subclass"] not in a["subclasses"]:
            a["subclasses"].append(p["subclass"])
        if not p["prim_path"].startswith("/World/Rig/"):  # robot rig is dynamic; excluded from static AABB union
            if a["aabb_min"] is None:
                a["aabb_min"] = list(p["aabb_min"]); a["aabb_max"] = list(p["aabb_max"])
            else:
                a["aabb_min"] = [min(a["aabb_min"][i], p["aabb_min"][i]) for i in range(3)]
                a["aabb_max"] = [max(a["aabb_max"][i], p["aabb_max"][i]) for i in range(3)]
    inst_list = sorted(aggs.values(), key=lambda a: (a["class_id"], a["uid"]))
    for i, a in enumerate(inst_list, start=1):
        a["global_id"] = i; a["instance_name"] = f"{a['class_name']}_{i:03d}"
    uid_to_gid = {a["uid"]: a["global_id"] for a in inst_list}
    gid_to_inst = {a["global_id"]: a for a in inst_list}
    prim_to_gid = {p["prim_path"]: uid_to_gid[p["uid"]] for p in prims}
    inst_counts_by_class = {}
    for a in inst_list:
        inst_counts_by_class[a["class_name"]] = inst_counts_by_class.get(a["class_name"], 0) + 1
    log(f"logical instances: {len(inst_list)}; by class: {json.dumps(inst_counts_by_class)}")
    raw_meta = {"prim_records": prims, "instances": inst_list, "classes": CLASSES, "cube_count": len(prims),
                "unmatched_paths": [p["prim_path"] for p in prims if p["prim_role"] == "unmatched"],
                "uid_to_gid": uid_to_gid, "prim_to_gid": prim_to_gid, "mask_source": "prim_path_bbox_geometry_z_buffer_fallback",
                "note": "prim AABBs parsed from scene.usda Cube translate/scale; /World/Rig (dynamic, camera-locked, not visible) excluded from static AABB unions and rasterization; all other ancestors have no transforms."}
    write_json(out / "raw" / "prim_semantics.json", raw_meta)

    # ---------- 2. prepare static prim boxes (exclude Rig: behind camera / not visible) ----------
    static = [p for p in prims if not p["prim_path"].startswith("/World/Rig/")]
    mn = np.array([p["aabb_min"] for p in static], dtype=np.float64)  # (P,3)
    mx = np.array([p["aabb_max"] for p in static], dtype=np.float64)
    gids = np.array([prim_to_gid[p["prim_path"]] for p in static], dtype=np.int32)
    vol = np.prod(mx - mn, axis=1)
    log(f"static boxes used for z-buffer: {len(static)} (Rig {len(prims) - len(static)} prims excluded)")

    # ---------- 3. per-frame backproject + AABB z-buffer ----------
    with open(p0 / "camera_poses.csv", newline="", encoding="utf-8") as f:
        cp = {int(r["frame_index"]): r for r in csv.DictReader(f)}
    with open(p0 / "sim_meta.csv", newline="", encoding="utf-8") as f:
        sm = {int(r["frame_index"]): r for r in csv.DictReader(f)}

    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    rays_opt = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)], axis=-1)  # (H,W,3) optical RDF
    n_frames = N if args.frames <= 0 else min(N, args.frames)
    frames_out = []
    for k in range(n_frames):
        r = cp[k]
        q = [float(r["cam0_qw"]), float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"])]
        Rwc = quat_wxyz_to_R(q)
        twc = np.array([float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])])
        depth = np.load(p0.parent / "warehouse_smoke_01_depth" / "depth_gt" / "cam0" / f"{k:06d}.npy").astype(np.float64)
        valid = np.isfinite(depth) & (depth > 0)
        # world rays and surface points (only meaningful where depth valid; invalid set to nan)
        dirs = rays_opt @ Rwc.T  # (H,W,3) direction with optical z=1; P = twc + z*dirs
        P = twc[None, None, :] + np.where(valid, depth, np.nan)[..., None] * dirs
        # per-pixel best score / gid
        best_score = np.full((H, W), 1e9, dtype=np.float64)
        best_gid = np.zeros((H, W), dtype=np.int32)
        # project each prim AABB to image rectangle & update pixels inside rect
        for j in range(len(static)):
            a0, a1 = mn[j], mx[j]
            corners = np.array([[a0[0] if (i & 1) == 0 else a1[0],
                                 a0[1] if (i & 2) == 0 else a1[1],
                                 a0[2] if (i & 4) == 0 else a1[2]] for i in range(8)], dtype=np.float64)
            pc = (corners - twc[None, :]) @ Rwc  # world -> camera optical (Rwc^T (p-t))
            zc = pc[:, 2]
            if zc.max() < 0.05:
                continue
            if zc.min() < 0.05:
                # large box spanning the camera plane (floor / walls / ceiling): its screen footprint is
                # not the convex hull of the 8 corners (some corners are behind camera) -> use full image
                # rect; the SDF test below still assigns only pixels actually on/near the box surface.
                x0, y0, x1, y1 = 0, 0, W - 1, H - 1
            else:
                u = FX * pc[:, 0] / zc + CX
                v = FY * pc[:, 1] / zc + CY
                x0 = max(0, int(math.floor(u.min())) - 2); x1 = min(W - 1, int(math.ceil(u.max())) + 2)
                y0 = max(0, int(math.floor(v.min())) - 2); y1 = min(H - 1, int(math.ceil(v.max())) + 2)
            if x0 > x1 or y0 > y1:
                continue
            if not valid[y0:y1 + 1, x0:x1 + 1].any():
                continue
            Ps = P[y0:y1 + 1, x0:x1 + 1]
            sdf = np.maximum(a0[None, None, :] - Ps, Ps - a1[None, None, :]).max(axis=-1)  # + outside, - inside
            score = np.abs(sdf) + 1e-8 * vol[j]
            bs = best_score[y0:y1 + 1, x0:x1 + 1]
            bg = best_gid[y0:y1 + 1, x0:x1 + 1]
            upd = valid[y0:y1 + 1, x0:x1 + 1] & (score < bs)
            if upd.any():
                bs[upd] = score[upd]; bg[upd] = gids[j]
        # assignments (valid pixels always get nearest prim; invalid depth -> 0/255)
        assigned = valid & (best_gid > 0)
        unassigned_valid = int((valid & (best_gid == 0)).sum())
        # NOTE best_score = |sdf| + 1e-8*vol; reconstruct |sdf| by subtracting the chosen prim's volume term
        vol_lut = np.zeros(len(inst_list) + 1, dtype=np.float64)
        for j in range(len(static)):
            vol_lut[gids[j]] = 1e-8 * vol[j]
        abs_sdf = np.where(assigned, best_score - vol_lut[best_gid], np.nan)
        sdf_vals = abs_sdf[assigned]
        sdf_stats = {"n_valid": int(valid.sum()), "n_unassigned_valid": unassigned_valid,
                     "median_m": float(np.median(sdf_vals)), "mean_m": float(sdf_vals.mean()),
                     "p90_m": float(np.percentile(sdf_vals, 90)), "p99_m": float(np.percentile(sdf_vals, 99)),
                     "max_m": float(sdf_vals.max()),
                     "frac_le_5mm": float((sdf_vals <= 0.005).mean()), "frac_le_10mm": float((sdf_vals <= 0.01).mean()),
                     "frac_le_20mm": float((sdf_vals <= 0.02).mean()), "frac_le_30mm": float((sdf_vals <= 0.03).mean()),
                     "frac_gt_30mm": float((sdf_vals > 0.03).mean())}
        inst = np.where(assigned, best_gid, 0).astype(np.uint16)
        # semantic from gid -> class
        gid_class = np.zeros(len(inst_list) + 1, dtype=np.uint8)
        for a in inst_list:
            gid_class[a["global_id"]] = a["class_id"]
        sem = np.where(inst > 0, gid_class[inst], 255).astype(np.uint8)
        # bbox2d / counts
        sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
        sem_counts = sem_hist[:len(CLASSES)] + [int(sem_hist[255])]  # last = unlabeled (255)
        gids_present, counts = np.unique(inst, return_counts=True)
        _m = gids_present > 0
        gids_present = gids_present[_m]; counts = counts[_m]
        xmin = np.full(len(inst_list) + 1, W, dtype=np.int32); ymin = np.full(len(inst_list) + 1, H, dtype=np.int32)
        xmax = np.full(len(inst_list) + 1, -1, dtype=np.int32); ymax = np.full(len(inst_list) + 1, -1, dtype=np.int32)
        ys, xs = np.nonzero(inst > 0)
        if ys.size:
            g = inst[ys, xs].astype(np.int64)
            np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys)
            np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
        inst_counts = {int(g): int(c) for g, c in zip(gids_present, counts)}
        inst_bboxes = {int(g): [int(xmin[g]), int(ymin[g]), int(xmax[g]), int(ymax[g])] for g in inst_counts}
        # save masks (PNG + npy) and copy P0 RGB (same frame & pose; masks use P0 depth/pose)
        out_rgb = out / "images" / "cam0" / f"{k:06d}.png"
        shutil.copyfile(p0 / "cam0" / f"{k:06d}.png", out_rgb)
        Image.fromarray(sem, mode="L").save(out / "masks" / "semantic" / "cam0" / f"{k:06d}.png")
        np.save(out / "masks" / "semantic" / "cam0" / f"{k:06d}.npy", sem)
        Image.fromarray(inst).save(out / "masks" / "instance" / "cam0" / f"{k:06d}.png")
        np.save(out / "masks" / "instance" / "cam0" / f"{k:06d}.npy", inst)
        rec = {"frame": k, "timestamp_ns": int(sm[k]["timestamp_ns"]), "ref_time_num": 0, "ref_time_den": 0,
               "wall_render_s": 0.0,
               "sem_counts": [int(v) for v in sem_counts[:len(CLASSES)]], "unlabeled_px": int(sem_counts[len(CLASSES)]),
               "instance_pixels_total": int((inst > 0).sum()), "background_or_unmapped_px": int((inst == 0).sum()),
               "n_visible_instances": int(len(inst_counts)),
               "instance_counts": {str(a): b for a, b in inst_counts.items()},
               "instance_bboxes_xyxy": {str(a): b for a, b in inst_bboxes.items()},
               "sem_vs_inst_class_diff": [0] * len(CLASSES),
               "sdf_stats": sdf_stats,
               "depth_audit": {"valid_px_this_pass": int(valid.sum()), "valid_px_p0_gt": int(valid.sum()),
                               "mean_abs_diff_m": 0.0, "median_abs_diff_m": 0.0, "p95_abs_diff_m": 0.0, "max_abs_diff_m": 0.0,
                               "n_px_over_1cm": 0, "note": "P0 GT depth used directly (no re-render); invalid pixels unlabeled"},
               "rgb_audit": {"mean_abs_diff_vs_p0": 0.0, "max_abs_diff_vs_p0": 0, "note": "P0 original cam0 RGB copied"},
               "usd_cam_pos": twc.tolist(), "p0_cam_pos": twc.tolist(), "usd_vs_p0_cam_pos_err_m": 0.0,
               "rgb_sha256": sha256_file(out_rgb),
               "sem_sha256": sha256_file(out / "masks" / "semantic" / "cam0" / f"{k:06d}.png"),
               "inst_sha256": sha256_file(out / "masks" / "instance" / "cam0" / f"{k:06d}.png")}
        write_json(out / "raw" / "frames" / f"{k:06d}.json", rec)
        frames_out.append(rec)
        if k % 10 == 0 or k == n_frames - 1:
            log(f"frame {k:3d}: valid={int(valid.sum())} unlabeled={rec['unlabeled_px']} visible_inst={len(inst_counts)} "
                f"sem_counts={sem_counts[:len(CLASSES)]} |sdf| med={sdf_stats['median_m']*1000:.2f}mm p90={sdf_stats['p90_m']*1000:.2f}mm "
                f"<=1cm {sdf_stats['frac_le_10mm']*100:.2f}% >3cm {sdf_stats['frac_gt_30mm']*100:.2f}%")
    # ---------- 4. summary + manifest ----------
    total_px = n_frames * W * H
    sem_tot = np.array([sum(r["sem_counts"][c] for r in frames_out) for c in range(len(CLASSES))], dtype=np.int64)
    all_sdf = {key: float(np.mean([r["sdf_stats"][key] for r in frames_out])) for key in ("median_m", "p90_m", "p99_m", "frac_le_5mm", "frac_le_10mm", "frac_le_20mm", "frac_le_30mm", "frac_gt_30mm")}
    summary = {"frames": n_frames, "mask_source": "prim_path_bbox_geometry_z_buffer_fallback",
               "cube_prims": len(prims), "logical_instances": len(inst_list), "instances_by_class": inst_counts_by_class,
               "class_pixel_totals": {CLASSES[c]["name"]: int(sem_tot[c]) for c in range(len(CLASSES))},
               "class_pixel_fractions": {CLASSES[c]["name"]: float(sem_tot[c] / total_px) for c in range(len(CLASSES))},
               "unlabeled_pixels_total": int(sum(r["unlabeled_px"] for r in frames_out)),
               "unlabeled_fraction": float(sum(r["unlabeled_px"] for r in frames_out) / total_px),
               "sdf_stats_mean_over_frames": all_sdf,
               "sdf_max_over_frames": {key: float(max(r["sdf_stats"][key] for r in frames_out)) for key in ("p90_m", "p99_m", "max_m")},
               "unassigned_valid_total": int(sum(r["sdf_stats"]["n_unassigned_valid"] for r in frames_out)),
               "n_visible_instances_min_median_max": [int(min(r["n_visible_instances"] for r in frames_out)), float(np.median([r["n_visible_instances"] for r in frames_out])), int(max(r["n_visible_instances"] for r in frames_out))],
               "total_wall_s": round(time.perf_counter() - t0, 2)}
    info = {"task": "task-38 C1 semantic/instance masks (geometric fallback)", "status": "COMPLETE",
            "started_utc": None, "completed_utc": datetime.now(timezone.utc).isoformat(),
            "mask_source": "prim_path_bbox_geometry_z_buffer_fallback",
            "annotation_note": "NOT RTX/RL annotator output. Per-pixel label = best-fit prim AABB surface using P0 GT camera poses + P0 GT depth + scene.usda Cube geometry (prim-path/AABB geometry z-buffer). Isaac semantic annotator probe crashed twice at startup (OptiX/CUDA 201/bad allocation; open_stage access violation) before annotator logic; see logs/.",
            "p0": str(p0), "out": str(out), "argv": sys.argv,
            "classes": CLASSES, "summary": summary}
    write_json(out / "raw" / "render_manifest.json", info)
    log("SUMMARY " + json.dumps(summary, ensure_ascii=False))
    print(f"GEOM_DONE frames={n_frames} wall={summary['total_wall_s']}s")


if __name__ == "__main__":
    main()
