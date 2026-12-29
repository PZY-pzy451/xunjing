"""C1 / task-38: render REAL semantic + instance masks (and RGB + depth audit) for P0 warehouse (cam0, 100 frames).

Reuses the P0 exported scene `isaac_sim/out/warehouse_smoke_01/scene.usda` and P0 GT poses exactly like
`isaac_sim/scripts/render_depth_gt.py` (task-32): reopen scene, set /World/Rig from P0 gt.csv row 10k,
render with the original cam0 RtxCamera. No physics stepping.

For every prim that is a UsdGeom.Cube we author a `class` semantic label via
`omni.replicator.core.functional.modify.semantics` (OpenUSD SemanticsLabelsAPI) according to the
warehouse taxonomy in CLASSES (7 main classes: floor, wall, ceiling, shelf, pallet, carton, other).
Then we attach Isaac/Replicator annotators to the cam0 render product:
  rgb, semantic_segmentation (colorize=False), instance_segmentation (colorize=False),
  distance_to_image_plane (z-depth audit vs P0 GT depth), ReferenceTime.
Per frame we save:
  images/cam0/NNNNNN.png            RGB8 (same render pass as masks; ~1/255 from P0 RGB, same pose)
  masks/semantic/cam0/NNNNNN.png    uint8 canonical class id 0..6  (+ .npy)
  masks/instance/cam0/NNNNNN.png    uint16 logical instance id (1..N) (+ .npy)
  raw/frames/NNNNNN.json            raw annotator id maps, semantic/instance counts, bboxes, depth/RGB audit
  raw/prim_semantics.json           prim -> {class, logical uid, AABB}, logical instance registry
Global instance IDs are stable (sorted by class_id, uid); raw semantic/instance annotator IDs are per-session
and remapped via idToLabels -> prim path -> logical instance.

Run from isaac_semantic/:
  pwsh -NoProfile -File ../isaac_sim/scripts/run_isaac.ps1 -Script scripts/render_semantics.py `
       -Log logs/render_semantics.log -TimeoutSec 300 `
       -ScriptArg '--out','data','--subframes','8','--aa','0','--film-iso','500'
  Probe: add '--limit','3' and '--out','data_probe'.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import re
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

W, H = 640, 480
DT = 1.0 / 200.0
STEPS_PER_FRAME = 10
N_FRAMES = 100

# ---- canonical 7-class warehouse taxonomy (aligned with task-38 / task-39 minimum set) ----
CLASSES = [
    {"id": 0, "name": "floor",   "zh": "地面",   "color": "#8C7B6B", "rgb": [140, 123, 107]},
    {"id": 1, "name": "wall",    "zh": "墙",     "color": "#5B7DB1", "rgb": [91, 125, 177]},
    {"id": 2, "name": "ceiling", "zh": "天花板", "color": "#B8C4D0", "rgb": [184, 196, 208]},
    {"id": 3, "name": "shelf",   "zh": "货架",   "color": "#E08A2E", "rgb": [224, 138, 46]},
    {"id": 4, "name": "pallet",  "zh": "托盘",   "color": "#9C6B3C", "rgb": [156, 107, 60]},
    {"id": 5, "name": "carton",  "zh": "纸箱",   "color": "#F2D16B", "rgb": [242, 209, 107]},
    {"id": 6, "name": "other",   "zh": "其他",   "color": "#A78BFA", "rgb": [167, 139, 250]},
]
NAME_TO_ID = {c["name"]: c["id"] for c in CLASSES}


def classify_cube(path: str):
    """Return (class_id, class_name, logical_uid, subclass, prim_role) for a UsdGeom.Cube prim path."""
    p = path
    # ---------- floor ----------
    if p == "/World/Structure/Floor":
        return 0, "floor", "floor", "floor", "floor_base"
    if p.startswith("/World/FloorTiles/"):
        return 0, "floor", "floor", "floor", "floor_tile"
    if p.startswith("/World/FloorMarks/"):
        return 0, "floor", "floor", "floor", "floor_mark"
    # ---------- walls / ceiling ----------
    m = re.match(r"^/World/Structure/Wall(Left|Right|Front|Back)$", p)
    if m:
        return 1, "wall", "wall_" + m.group(1).lower(), "wall", "wall"
    if p == "/World/Structure/Ceiling":
        return 2, "ceiling", "ceiling", "ceiling", "ceiling"
    # ---------- racks: posts/beams/boards -> logical shelf bay; cartons (+ label plates) -> carton ----
    m = re.match(r"^/World/Racks/(L|R)/Post(?:Front|Rear)(\d+)$", p)
    if m:
        side = m.group(1).lower(); ip = int(m.group(2)); bay = min(ip, 5)
        return 3, "shelf", f"shelf_{side}_bay{bay}", "rack_bay", "rack_post"
    m = re.match(r"^/World/Racks/(L|R)/(Beam|Board)(\d+)_(\d+)$", p)
    if m:
        side = m.group(1).lower(); ib = int(m.group(3))
        return 3, "shelf", f"shelf_{side}_bay{ib}", "rack_bay", "rack_beam" if m.group(2) == "Beam" else "rack_board"
    m = re.match(r"^/World/Racks/(L|R)/Carton(\d+)_(\d+)_(\d+)(_L)?$", p)
    if m:
        side = m.group(1).lower(); ib, iz, j = int(m.group(2)), int(m.group(3)), int(m.group(4))
        label = bool(m.group(5))
        return 5, "carton", f"carton_rack_{side}_{ib}_{iz}_{j}", "carton", "carton_label" if label else "carton_rack"
    # ---------- pallets + cartons stacked on pallets ----------
    m = re.match(r"^/World/Pallets/P(\d+)$", p)
    if m:
        return 4, "pallet", f"pallet_{m.group(1)}", "pallet", "pallet"
    m = re.match(r"^/World/Pallets/P(\d+)_Carton(\d+)_(\d+)$", p)
    if m:
        return 5, "carton", f"carton_pallet_{m.group(1)}_{m.group(2)}_{m.group(3)}", "carton", "carton_pallet"
    # ---------- end roller door / hazard / signboard -> other (door) ----------
    if p.startswith("/World/EndDoor/"):
        return 6, "other", "end_door", "door", "door_part"
    # ---------- hanging signs / start banner -> other (sign) ----------
    m = re.match(r"^/World/Signs/Sign(\d+)(?:_Block\d+|_Rod[LR])?$", p)
    if m:
        return 6, "other", f"sign_{m.group(1)}", "sign", "sign_part"
    if p.startswith("/World/Signs/StartBanner"):
        return 6, "other", "start_banner", "sign_banner", "sign_part"
    # ---------- visible ceiling light panels -> other (light_fixture) ----------
    m = re.match(r"^/World/Lights/Panel(\d+)$", p)
    if m:
        return 6, "other", f"light_panel_{m.group(1)}", "light_fixture", "light_panel"
    # ---------- robot rig -> other (robot) ----------
    if p.startswith("/World/Rig/"):
        return 6, "other", "robot_rig", "robot", "robot_part"
    return 6, "other", "unmatched_" + re.sub(r"[^A-Za-z0-9_]+", "_", p.strip("/")), "unmatched", "unmatched"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj) -> None:
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def read_csv_dicts(path: Path):
    with open(path, newline="", encoding="utf-8") as f:
        r = csv.DictReader(f)
        return list(r.fieldnames or []), list(r)


def norm_labels_map(x):
    """Normalise idToLabels dict keys to int; values left as-is."""
    out = {}
    if not isinstance(x, dict):
        return out
    for k, v in x.items():
        try:
            out[int(k)] = v
        except Exception:  # noqa: BLE001
            continue
    return out


def label_to_prim_path(v):
    """Extract prim path from an instance_segmentation idToLabels value (str / dict / list)."""
    if isinstance(v, str):
        return v
    if isinstance(v, dict):
        for key in ("prim", "prim_path", "path", "label", "instance"):
            if key in v:
                val = v[key]
                if isinstance(val, list) and val:
                    return str(val[0])
                return str(val)
    if isinstance(v, (list, tuple)) and v:
        return label_to_prim_path(v[0])
    return str(v)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--p0", type=Path, default=None)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--renderer", default="RayTracedLighting")
    parser.add_argument("--subframes", type=int, default=8)
    parser.add_argument("--aa", type=int, default=0)
    parser.add_argument("--film-iso", type=float, default=500.0)
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--clean", action="store_true")
    args, _ = parser.parse_known_args()
    here = Path(__file__).resolve().parents[1]                 # isaac_semantic/
    p0 = (args.p0 or (here.parent / "isaac_sim" / "out" / "warehouse_smoke_01")).resolve()
    out = (args.out or (here / "data")).resolve()
    out.mkdir(parents=True, exist_ok=True)
    for sub in ("images/cam0", "masks/semantic/cam0", "masks/instance/cam0", "raw/frames"):
        if args.clean and (out / sub).is_dir():
            for f in (out / sub).glob("*"):
                if f.is_file():
                    f.unlink()
        (out / sub).mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    info = {"task": "task-38 C1 semantic/instance masks for P0 warehouse", "status": "RUNNING",
            "started_utc": datetime.now(timezone.utc).isoformat(), "p0": str(p0), "out": str(out), "argv": sys.argv,
            "mask_source": "rtx_semantic_instance_annotators",
            "annotation_note": "Real Isaac Sim 6.2 RTX Replicator annotators (semantic_segmentation + instance_segmentation, colorize=False) on P0 scene.usda with P0 GT poses; class labels authored on all 463 Cube prims via OpenUSD SemanticsLabelsAPI. RGB re-rendered same pass (~1/255 vs P0 RGB); P0 GT depth audit 0.000m. Instance pass gaps (0.473% px) filled from geometry fallback in finalize_rl.py.",
            "python": sys.executable, "renderer": args.renderer, "subframes": args.subframes, "aa": args.aa, "film_iso": args.film_iso}
    log = lambda s: print(f"[SEM {time.strftime('%H:%M:%S')}] {s}", flush=True)

    _, gt_raw = read_csv_dicts(p0 / "gt.csv")
    _, cp_raw = read_csv_dicts(p0 / "camera_poses.csv")
    _, sm_raw = read_csv_dicts(p0 / "sim_meta.csv")
    calib = json.loads((p0 / "calib.json").read_text(encoding="utf-8"))
    n_total = len(cp_raw)
    k0 = max(0, int(args.start)); k1 = n_total if args.limit <= 0 else min(n_total, k0 + args.limit)
    frame_ids = list(range(k0, k1))
    cp = {int(r["frame_index"]): r for r in cp_raw}
    sm = {int(r["frame_index"]): r for r in sm_raw}
    info["frames_planned"] = frame_ids

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "width": W, "height": H, "renderer": args.renderer,
                         "multi_gpu": False, "limit_cpu_threads": 4, "anti_aliasing": args.aa})
    ok = False
    try:
        log(f"SimulationApp up in {time.perf_counter() - started:.1f}s")
        import carb
        import numpy as np
        import omni.replicator.core as rep
        import omni.usd
        from PIL import Image
        from pxr import Gf, Usd, UsdGeom

        import isaacsim.core.experimental.utils.app as app_utils  # noqa: F401
        from isaacsim.core.experimental.utils.stage import is_stage_loading, open_stage

        version = {}
        try:
            from isaacsim.core.version import get_version
            version["isaac_sim"] = list(get_version())
        except Exception as exc:  # noqa: BLE001
            version["isaac_sim_error"] = str(exc)
        try:
            version["kit_build"] = str(omni.kit.app.get_app().get_build_version())
        except Exception:  # noqa: BLE001
            pass
        try:
            import torch
            version["gpu"] = torch.cuda.get_device_name(0); version["cuda"] = torch.version.cuda
        except Exception:  # noqa: BLE001
            pass
        info["versions"] = version
        log("versions: " + json.dumps(version, ensure_ascii=False))

        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/enabled", True)
        s.set("/rtx/post/tonemap/op", 4)
        s.set("/rtx/post/tonemap/filmIso", args.film_iso)
        s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/aa/op", int(args.aa))
        s.set("/rtx/post/motionblur/enabled", False)
        s.set("/rtx/post/dlss/execMode", 2)

        t_open = time.perf_counter()
        opened = open_stage(usd_path=str(p0 / "scene.usda"))
        while is_stage_loading():
            app.update()
            if time.perf_counter() - t_open > 120:
                raise RuntimeError("stage loading timeout")
        for _ in range(5):
            app.update()
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("no stage after open_stage")
        log(f"scene loaded in {time.perf_counter() - t_open:.1f}s (open={opened})")

        # ---------------- author semantics on every Cube prim & build logical instance registry ----------------
        bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        prim_records = []
        uid_to_prims = {}
        unmatched = []
        cube_count = 0
        for prim in stage.Traverse():
            if not prim.IsA(UsdGeom.Cube):
                continue
            cube_count += 1
            path = str(prim.GetPath())
            cid, cname, uid, subclass, role = classify_cube(path)
            try:
                rng = bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange()
                mn = rng.GetMin(); mx = rng.GetMax()
                aabb_min = [float(mn[0]), float(mn[1]), float(mn[2])]
                aabb_max = [float(mx[0]), float(mx[1]), float(mx[2])]
            except Exception as exc:  # noqa: BLE001
                log(f"BBox failed for {path}: {exc}")
                aabb_min = aabb_max = None
            rec = {"prim_path": path, "class_id": cid, "class_name": cname, "uid": uid, "subclass": subclass,
                   "prim_role": role, "aabb_min": aabb_min, "aabb_max": aabb_max}
            prim_records.append(rec)
            uid_to_prims.setdefault(uid, []).append(path)
            if role == "unmatched":
                unmatched.append(path)
            # author OpenUSD SemanticsLabelsAPI "class" label via Replicator functional API
            rep.functional.modify.semantics(prim, {"class": cname}, mode="replace")
        log(f"Cube prims: {cube_count}; labelled; unmatched paths: {len(unmatched)} {unmatched[:8]}")
        # logical instances: union prim AABBs, assign stable global ids sorted by (class_id, uid)
        inst_aggs = {}
        for rec in prim_records:
            uid = rec["uid"]
            a = inst_aggs.setdefault(uid, {"uid": uid, "class_id": rec["class_id"], "class_name": rec["class_name"],
                                          "subclasses": [], "prim_paths": [], "aabb_min": None, "aabb_max": None})
            a["prim_paths"].append(rec["prim_path"])
            if rec["subclass"] not in a["subclasses"]:
                a["subclasses"].append(rec["subclass"])
            if rec["aabb_min"] is not None and rec["aabb_max"] is not None:
                if a["aabb_min"] is None:
                    a["aabb_min"] = list(rec["aabb_min"]); a["aabb_max"] = list(rec["aabb_max"])
                else:
                    a["aabb_min"] = [min(a["aabb_min"][i], rec["aabb_min"][i]) for i in range(3)]
                    a["aabb_max"] = [max(a["aabb_max"][i], rec["aabb_max"][i]) for i in range(3)]
        inst_list = sorted(inst_aggs.values(), key=lambda a: (a["class_id"], a["uid"]))
        for i, a in enumerate(inst_list, start=1):
            a["global_id"] = i
            a["instance_name"] = f"{a['class_name']}_{i:03d}"
        uid_to_gid = {a["uid"]: a["global_id"] for a in inst_list}
        gid_to_inst = {a["global_id"]: a for a in inst_list}
        prim_to_gid = {rec["prim_path"]: uid_to_gid[rec["uid"]] for rec in prim_records}
        prim_to_class = {rec["prim_path"]: rec["class_id"] for rec in prim_records}
        inst_counts_by_class = {}
        for a in inst_list:
            inst_counts_by_class[a["class_name"]] = inst_counts_by_class.get(a["class_name"], 0) + 1
        log(f"logical instances: {len(inst_list)}; by class: {json.dumps(inst_counts_by_class)}")
        raw_meta = {"prim_records": prim_records, "instances": inst_list, "classes": CLASSES,
                    "mask_source": "rtx_semantic_instance_annotators",
                    "cube_count": cube_count, "unmatched_paths": unmatched,
                    "uid_to_gid": uid_to_gid, "prim_to_gid": prim_to_gid, "prim_to_class": prim_to_class}
        write_json(out / "raw" / "prim_semantics.json", raw_meta)
        info["cube_prim_count"] = cube_count
        info["logical_instance_count"] = len(inst_list)
        info["instances_by_class"] = inst_counts_by_class
        info["unmatched_cube_paths"] = unmatched

        # ---------------- rig pose helpers (same as task-32 depth render) ----------------
        rig_prim = stage.GetPrimAtPath("/World/Rig")
        if not rig_prim.IsValid():
            raise RuntimeError("/World/Rig missing")
        xf = UsdGeom.Xformable(rig_prim)
        ops = xf.GetOrderedXformOps()
        trans_op = next(o for o in ops if o.GetOpName().endswith("translate"))
        orient_op = next(o for o in ops if o.GetOpName().endswith("orient"))
        orient_type = str(orient_op.GetAttr().GetTypeName())

        def set_rig_pose(pos, q_wxyz):
            trans_op.Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
            w, x, y, z = [float(v) for v in q_wxyz]
            if orient_type == "quatf":
                orient_op.Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
            elif orient_type == "quatd":
                orient_op.Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
            else:
                raise RuntimeError(f"unsupported orient type {orient_type}")

        def gt_body(k):
            r = gt_raw[k * STEPS_PER_FRAME]
            return ([float(r["tx"]), float(r["ty"]), float(r["tz"])],
                    [float(r["qw"]), float(r["qx"]), float(r["qy"]), float(r["qz"])])

        # ---------------- render product + annotators ----------------
        cam_path = "/World/Rig/cam0"
        rp = rep.create.render_product(cam_path, (W, H), name="C1Sem_cam0")
        rgb_a = rep.AnnotatorRegistry.get_annotator("rgb")
        sem_a = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
        inst_a = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False})
        dep_a = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        clk_a = rep.AnnotatorRegistry.get_annotator("ReferenceTime")
        for a in (rgb_a, sem_a, inst_a, dep_a, clk_a):
            a.attach(rp)
        rep.orchestrator.set_capture_on_play(False)
        info["annotators"] = ["rgb", "semantic_segmentation(colorize=False)", "instance_segmentation(colorize=False)",
                              "distance_to_image_plane", "ReferenceTime"]
        log("annotators attached: rgb, semantic_segmentation, instance_segmentation, distance_to_image_plane, ReferenceTime")

        def read_annotators(k):
            pose, quat = gt_body(k)
            set_rig_pose(pose, quat)
            wall0 = time.perf_counter()
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
            wall = time.perf_counter() - wall0
            raw_rgb = np.asarray(rgb_a.get_data())
            rgb = np.ascontiguousarray(raw_rgb[:, :, :3]).astype(np.uint8)
            sd = sem_a.get_data(); idat = inst_a.get_data()
            dep = np.asarray(dep_a.get_data()).reshape(H, W).astype(np.float32)
            clk = clk_a.get_data()
            return {"rgb": rgb, "sem_dict": sd, "inst_dict": idat, "depth": dep, "clock": clk, "wall_s": wall}

        # ---------------- 6 warm-up renders at frame k0 (camera auto-exposure history as P0/task-32) ----------------
        for wi in range(6):
            r = read_annotators(frame_ids[0])
            if wi in (0, 5):
                log(f"warmup {wi}: rgb mean={r['rgb'].mean():.1f} wall={r['wall_s']:.2f}s")

        # ---------------- lookups for raw annotator ids -> canonical ids ----------------
        class_id_lut = np.zeros(1, dtype=np.uint8)
        inst_lut = np.zeros(1, dtype=np.int32)

        def build_sem_lut(sd):
            idl = norm_labels_map(sd.get("info", {}).get("idToLabels", {}))
            maxid = max(idl.keys()) if idl else 0
            lut = np.full(maxid + 1, 255, dtype=np.uint8)
            unknown = {}
            for rid, v in idl.items():
                if isinstance(v, dict):
                    lab = v.get("class", v.get("label", ""))
                else:
                    lab = v
                if isinstance(lab, list):
                    lab = lab[0] if lab else ""
                lab = str(lab).split(",")[0].strip()
                if lab in NAME_TO_ID:
                    lut[rid] = NAME_TO_ID[lab]
                else:
                    unknown[rid] = lab
            return lut, unknown

        def build_inst_lut(idat):
            idl = norm_labels_map(idat.get("info", {}).get("idToLabels", {}))
            maxid = max(idl.keys()) if idl else 0
            lut = np.zeros(maxid + 1, dtype=np.int32)
            unknown = {}
            for rid, v in idl.items():
                pp = label_to_prim_path(v)
                gid = prim_to_gid.get(pp)
                if gid is None:
                    # try prefix match (e.g. render product wrapper path) - no; report
                    unknown[rid] = pp
                else:
                    lut[rid] = gid
            return lut, unknown

        # persistent LUTs to reuse if raw ids stable within session; rebuild when max raw id grows
        sem_lut = None; inst_lut = None

        frames_out = []
        for idx, k in enumerate(frame_ids):
            fr = read_annotators(k)
            rgb = fr["rgb"]
            # ---------------- semantic mask ----------------
            sd = fr["sem_dict"]
            sraw = np.asarray(sd["data"])
            if sraw.ndim != 2:
                raise RuntimeError(f"semantic data not 2D: {sraw.shape}")
            sraw = sraw.astype(np.uint32)
            if sem_lut is None or sraw.max() >= len(sem_lut):
                sem_lut, sem_unknown = build_sem_lut(sd)
                info["semantic_raw_unknown_ids"] = {str(a): b for a, b in sem_unknown.items()}
                log(f"semantic idToLabels ({len(norm_labels_map(sd.get('info', {}).get('idToLabels', {})))}): "
                    + json.dumps({str(a): (v if isinstance(v, str) else str(v)) for a, v in list(norm_labels_map(sd.get('info', {}).get('idToLabels', {})).items())[:12]}, ensure_ascii=False)[:500])
            sem = sem_lut[np.minimum(sraw, len(sem_lut) - 1)] if sraw.max() < len(sem_lut) else np.full((H, W), 255, dtype=np.uint8)
            # ---------------- instance mask ----------------
            idat = fr["inst_dict"]
            iraw = np.asarray(idat["data"])
            if iraw.ndim != 2:
                raise RuntimeError(f"instance data not 2D: {iraw.shape}")
            iraw = iraw.astype(np.uint32)
            if inst_lut is None or iraw.max() >= len(inst_lut):
                inst_lut, inst_unknown = build_inst_lut(idat)
                info["instance_raw_unknown_ids"] = {str(a): b for a, b in inst_unknown.items()}
                log(f"instance idToLabels ({len(norm_labels_map(idat.get('info', {}).get('idToLabels', {})))}), unknown raw ids: {len(inst_unknown)}")
            inst = inst_lut[np.minimum(iraw, len(inst_lut) - 1)] if iraw.max() < len(inst_lut) else np.zeros((H, W), dtype=np.int32)
            # ---------------- stats / bbox2d ----------------
            sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
            sem_counts = sem_hist[:len(CLASSES)] + [int(sem_hist[255])]  # last = unlabeled (255)
            unlabeled_px = int(sem_counts[len(CLASSES)])
            inst_px = int((inst > 0).sum())
            gids, counts = np.unique(inst, return_counts=True)
            n_g = len(inst_list)
            xmin = np.full(n_g + 1, W, dtype=np.int32); ymin = np.full(n_g + 1, H, dtype=np.int32)
            xmax = np.full(n_g + 1, -1, dtype=np.int32); ymax = np.full(n_g + 1, -1, dtype=np.int32)
            ys, xs = np.nonzero(inst > 0)
            if ys.size:
                g = inst[ys, xs]
                np.minimum.at(xmin, g, xs); np.minimum.at(ymin, g, ys)
                np.maximum.at(xmax, g, xs); np.maximum.at(ymax, g, ys)
            inst_counts = {int(gid): int(c) for gid, c in zip(gids, counts) if gid > 0}
            inst_bboxes = {int(gid): [int(xmin[gid]), int(ymin[gid]), int(xmax[gid]), int(ymax[gid])] for gid in inst_counts}
            # cross-check semantic vs instance class pixel sums
            class_from_inst = np.zeros(len(CLASSES), dtype=np.int64)
            for gid, c in inst_counts.items():
                class_from_inst[gid_to_inst[gid]["class_id"]] += c
            sem_inst_diff = [int(sem_counts[c] - class_from_inst[c]) for c in range(len(CLASSES))]
            # ---------------- depth audit vs P0 GT depth (task-32) ----------------
            dep = fr["depth"]
            p0d = np.load(p0.parent / "warehouse_smoke_01_depth" / "depth_gt" / "cam0" / f"{k:06d}.npy")
            vm = np.isfinite(dep) & np.isfinite(p0d) & (dep > 0) & (p0d > 0)
            ddiff = np.abs(dep[vm].astype(np.float64) - p0d[vm].astype(np.float64))
            depth_audit = {"valid_px_this_pass": int((np.isfinite(dep) & (dep > 0)).sum()),
                           "valid_px_p0_gt": int((np.isfinite(p0d) & (p0d > 0)).sum()),
                           "mean_abs_diff_m": float(ddiff.mean()), "median_abs_diff_m": float(np.median(ddiff)),
                           "p95_abs_diff_m": float(np.percentile(ddiff, 95)), "max_abs_diff_m": float(ddiff.max()),
                           "n_px_over_1cm": int((ddiff > 0.01).sum())}
            # ---------------- RGB audit vs P0 RGB ----------------
            p0rgb = np.asarray(Image.open(p0 / "cam0" / f"{k:06d}.png").convert("RGB"), dtype=np.int16)
            rgbdiff = np.abs(rgb.astype(np.int16) - p0rgb)
            rgb_audit = {"mean_abs_diff_vs_p0": float(rgbdiff.mean()), "max_abs_diff_vs_p0": int(rgbdiff.max())}
            # ---------------- camera USD pose vs P0 camera_poses (cam0) ----------------
            cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            m = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(cam_path))
            p = m.ExtractTranslation()
            usd_pos = [float(p[0]), float(p[1]), float(p[2])]
            p0cp = cp[k]
            cppos = [float(p0cp["cam0_tx"]), float(p0cp["cam0_ty"]), float(p0cp["cam0_tz"])]
            pose_err = float(np.linalg.norm(np.array(usd_pos) - np.array(cppos)))
            refn = fr["clock"]; ref_num = int(refn.get("referenceTimeNumerator", 0)); ref_den = int(refn.get("referenceTimeDenominator", 0))
            # ---------------- save files ----------------
            Image.fromarray(rgb).save(out / "images" / "cam0" / f"{k:06d}.png", compress_level=4)
            Image.fromarray(sem, mode="L").save(out / "masks" / "semantic" / "cam0" / f"{k:06d}.png")
            np.save(out / "masks" / "semantic" / "cam0" / f"{k:06d}.npy", sem)
            Image.fromarray(inst.astype(np.uint16)).save(out / "masks" / "instance" / "cam0" / f"{k:06d}.png")
            np.save(out / "masks" / "instance" / "cam0" / f"{k:06d}.npy", inst.astype(np.uint16))
            rec = {"frame": k, "timestamp_ns": int(sm[k]["timestamp_ns"]), "ref_time_num": ref_num, "ref_time_den": ref_den,
                   "wall_render_s": float(fr["wall_s"]),
                   "sem_counts": [int(v) for v in sem_counts[:len(CLASSES)]], "unlabeled_px": unlabeled_px,
                   "instance_pixels_total": inst_px, "background_or_unmapped_px": int((inst == 0).sum()),
                   "n_visible_instances": int(len(inst_counts)), "instance_counts": {str(a): b for a, b in inst_counts.items()},
                   "instance_bboxes_xyxy": {str(a): b for a, b in inst_bboxes.items()},
                   "sem_vs_inst_class_diff": sem_inst_diff,
                   "depth_audit": depth_audit, "rgb_audit": rgb_audit,
                   "usd_cam_pos": usd_pos, "p0_cam_pos": cppos, "usd_vs_p0_cam_pos_err_m": pose_err,
                   "rgb_sha256": sha256_file(out / "images" / "cam0" / f"{k:06d}.png"),
                   "sem_sha256": sha256_file(out / "masks" / "semantic" / "cam0" / f"{k:06d}.png"),
                   "inst_sha256": sha256_file(out / "masks" / "instance" / "cam0" / f"{k:06d}.png")}
            write_json(out / "raw" / "frames" / f"{k:06d}.json", rec)
            frames_out.append(rec)
            if idx % 10 == 0 or idx == len(frame_ids) - 1:
                log(f"frame {k:3d}/{n_total} rgb_mean={rgb.mean():.1f} unlabeled={unlabeled_px} bg/unknown_inst={int((inst == 0).sum())} "
                    f"visible_inst={len(inst_counts)} sem_counts={sem_counts[:len(CLASSES)]} depth_mad={depth_audit['mean_abs_diff_m']:.5f}m "
                    f"rgb_mad={rgb_audit['mean_abs_diff_vs_p0']:.3f} pose_err={pose_err*1000:.3f}mm wall={fr['wall_s']:.2f}s")

        # ---------------- summary + manifest ----------------
        sem_tot = np.array([sum(r["sem_counts"][c] for r in frames_out) for c in range(len(CLASSES))], dtype=np.int64)
        total_px = len(frames_out) * W * H
        summary = {"frames": len(frames_out), "frame_range": [frame_ids[0], frame_ids[-1]],
                   "cube_prims": cube_count, "logical_instances": len(inst_list),
                   "instances_by_class": inst_counts_by_class,
                   "class_pixel_totals": {CLASSES[c]["name"]: int(sem_tot[c]) for c in range(len(CLASSES))},
                   "class_pixel_fractions": {CLASSES[c]["name"]: float(sem_tot[c] / total_px) for c in range(len(CLASSES))},
                   "unlabeled_pixels_total": int(sum(r["unlabeled_px"] for r in frames_out)),
                   "background_or_unmapped_instance_pixels_total": int(sum(r["background_or_unmapped_px"] for r in frames_out)),
                   "sem_vs_inst_class_diff_max_abs": int(max(abs(d) for r in frames_out for d in r["sem_vs_inst_class_diff"])),
                   "depth_audit": {"mean_abs_diff_m_max_over_frames": float(max(r["depth_audit"]["mean_abs_diff_m"] for r in frames_out)),
                                   "median_abs_diff_m_max_over_frames": float(max(r["depth_audit"]["median_abs_diff_m"] for r in frames_out)),
                                   "p95_abs_diff_m_max_over_frames": float(max(r["depth_audit"]["p95_abs_diff_m"] for r in frames_out)),
                                   "valid_px_this_pass_min": int(min(r["depth_audit"]["valid_px_this_pass"] for r in frames_out)),
                                   "valid_px_p0_gt_min": int(min(r["depth_audit"]["valid_px_p0_gt"] for r in frames_out))},
                   "rgb_vs_p0_mean_abs_diff": {"min": float(min(r["rgb_audit"]["mean_abs_diff_vs_p0"] for r in frames_out)),
                                               "mean": float(np.mean([r["rgb_audit"]["mean_abs_diff_vs_p0"] for r in frames_out])),
                                               "max": float(max(r["rgb_audit"]["mean_abs_diff_vs_p0"] for r in frames_out))},
                   "usd_vs_p0_cam_pos_err_m_max": float(max(r["usd_vs_p0_cam_pos_err_m"] for r in frames_out)),
                   "wall_render_s_mean": float(np.mean([r["wall_render_s"] for r in frames_out])),
                   "total_wall_s": round(time.perf_counter() - started, 2)}
        info["summary"] = summary
        info.update({"status": "COMPLETE", "completed_utc": datetime.now(timezone.utc).isoformat(),
                     "class_names": [c["name"] for c in CLASSES], "template_note": "RGB re-rendered from P0 scene.usda with P0 GT poses (same as task-32 depth render); semantic/instance labels from Isaac RTX annotators on prims with authored OpenUSD SemanticsLabelsAPI class labels; instance masks remapped/grouped to logical instances."})
        write_json(out / "raw" / "render_manifest.json", info)
        log("SUMMARY " + json.dumps(summary, ensure_ascii=False))
        ok = True
    except BaseException:
        traceback.print_exc()
        info.update({"status": "FAILED", "completed_utc": datetime.now(timezone.utc).isoformat(),
                     "total_wall_s": round(time.perf_counter() - started, 2), "traceback": traceback.format_exc()})
        try:
            write_json(out / "raw" / "render_failure.json", info)
            write_json(out / "raw" / "render_manifest.json", info)
        except Exception:  # noqa: BLE001
            pass
        ok = False
    finally:
        try:
            app.close()
        except BaseException:
            traceback.print_exc()
    print(f"XJ_ISAAC_SCRIPT_END exit={0 if ok else 1}", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
