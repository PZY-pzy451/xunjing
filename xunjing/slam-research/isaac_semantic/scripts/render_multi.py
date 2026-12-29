"""task-45 C5: multi-view / multi-layout Isaac warehouse data (new trajectories, same scene + OOD layout).

Renders with the SAME real RTX annotators as data_rl (verified 23:33):
  rgb + semantic_segmentation(colorize=False) + instance_segmentation(colorize=False)
  + distance_to_image_plane (z-depth, saved) + ReferenceTime.
Reuses P0 `scene.usda` (P0 data untouched), authors the same 7-class OpenUSD semantics on all 463 Cube prims,
then drives `/World/Rig` along NEW camera trajectories (not the P0 path) inside the P0 aisle, and finally
applies deterministic layout/appearance changes (relocated pallets/cartons, moved signs, 6 shelf cartons moved
to the floor, recoloured materials, warmer/dimmer lights, higher filmIso) for the OOD test split.

Outputs (both new; data_rl/data untouched):
  <out_root>/data_multi/      290 frames, 4 sequences -> train: seqA_deep_forward(80)+seqB_lateral_forward(80),
                              val: seqC_closeup_shelf(60), test: seqD_reverse_view(70).  No sequence split across splits.
  <out_root>/data_multi_ood/  40 frames, ood_test only (new layout/appearance; never for training).
Each: images/cam0/*.png, masks/{semantic,instance}/cam0/*.{png,npy}, depth/cam0/*.npy (float32 z-depth metres,
invalid=+inf), depth_png/cam0/*.png (uint16 mm, invalid 0), raw/{frames,prim_semantics.json,render_manifest.json,
multi_plan.json}, camera_poses.csv (cam0 optical->world; same columns as P0 + seq/split), trajectory.csv.
Post-processing: finalize_multi.py (instance gap fill from geometry fallback + cross-check), build_multi.py
(boxes/stats/vis/contact), validate_multi.py.

Run (from isaac_semantic/):
  pwsh -NoProfile -File ..\isaac_sim\scripts\run_isaac.ps1 -Script scripts\render_multi.py -Log logs\render_multi.log `
       -TimeoutSec 600 -ScriptArg '--out-root','.','--clean','--subframes','8','--aa','0','--film-iso','500'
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
FX = FY = 480.0
CX, CY = 320.0, 240.0
T_BS = (0.22, 0.06, 0.50)                      # cam0 optical -> body FLU (P0 calib)
Q_BS = (0.5, -0.5, 0.5, -0.5)                  # wxyz, cam0 optical RDF -> body FLU (P0 calib)
P0_T_BS = (0.22, 0.06, 0.50)
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from render_semantics import CLASSES, classify_cube  # noqa: E402

# ---------------- sequence definitions (new trajectories; P0 path is x 0.22..~1.5, y +-0.06, z=1.05, yaw<=3.6deg) ----
SEQ_DEFS = [
    {"name": "seqA_deep_forward", "split": "train", "n": 80, "traj": "deep_forward"},
    {"name": "seqB_lateral_forward", "split": "train", "n": 80, "traj": "lateral_forward"},
    {"name": "seqC_closeup_shelf", "split": "val", "n": 60, "traj": "closeup"},
    {"name": "seqD_reverse_view", "split": "test", "n": 70, "traj": "reverse"},
]
OOD_SEQ_DEF = {"name": "ood_test", "split": "ood_test", "n": 40, "traj": "ood"}
FRAME_MS = 50_000_000


def sm(s):
    return 0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, s)))


def trajectory(traj: str, i: int, n: int):
    """Return camera target: pos (x,y,z) and yaw,pitch,roll (rad) for frame i of n. Inside aisle |y|<=0.48, z 0.9..1.36."""
    s = i / max(1, n - 1)
    e = sm(s)
    w = 2.0 * math.pi
    if traj == "deep_forward":
        x = 0.60 + (7.00 - 0.60) * e
        y = 0.38 * math.sin(w * 0.9 * s + 0.4)
        z = 1.05 + 0.16 * math.sin(w * 0.7 * s + 0.2)
        yaw = 0.26 * math.sin(w * 0.8 * s)
        pitch = 0.08 * math.sin(w * 1.1 * s + 0.6)
        roll = 0.035 * math.sin(w * 0.6 * s)
    elif traj == "lateral_forward":
        x = 1.00 + (7.20 - 1.00) * e
        y = 0.42 * math.sin(w * 1.15 * s + 0.8)
        z = 1.18 + 0.14 * math.sin(w * 0.9 * s + 1.4)
        yaw = -0.30 * math.sin(w * 1.15 * s + 0.3)
        pitch = 0.10 * math.sin(w * 1.4 * s + 0.2)
        roll = 0.04 * math.sin(w * 0.8 * s + 0.5)
    elif traj == "closeup":
        x = 2.00 + (6.80 - 2.00) * e
        y = 0.28 * math.sin(w * 1.4 * s + 0.2) + 0.06
        z = 1.12 + 0.20 * math.sin(w * 1.1 * s + 0.5)
        yaw = 0.44 * math.sin(w * 1.6 * s + 0.1)
        pitch = 0.13 * math.sin(w * 2.0 * s + 0.8)
        roll = 0.05 * math.sin(w * 1.0 * s)
    elif traj == "reverse":
        x = 7.60 + (1.25 - 7.60) * e
        y = 0.32 * math.sin(w * 1.0 * s + 0.3)
        z = 1.08 + 0.15 * math.sin(w * 0.8 * s + 0.7)
        yaw = math.pi + 0.24 * math.sin(w * 1.2 * s)
        pitch = 0.09 * math.sin(w * 1.3 * s)
        roll = 0.035 * math.sin(w * 0.9 * s + 0.4)
    elif traj == "ood":
        x = 0.90 + (7.40 - 0.90) * e
        y = 0.26 * math.sin(w * 1.0 * s + 0.5)
        z = 1.06 + 0.14 * math.sin(w * 0.9 * s + 0.3)
        yaw = 0.24 * math.sin(w * 1.0 * s)
        pitch = 0.08 * math.sin(w * 1.2 * s + 0.2)
        roll = 0.03 * math.sin(w * 0.7 * s)
    else:
        raise ValueError(traj)
    return (x, y, z), (yaw, pitch, roll)


# ---------------- quaternion helpers (wxyz) ----------------
def q_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q_axis(axis, ang):
    c, s = math.cos(ang / 2), math.sin(ang / 2)
    return {"x": (c, s, 0, 0), "y": (c, 0, s, 0), "z": (c, 0, 0, s)}[axis]


def q_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z); w, x, y, z = w / n, x / n, y / n, z / n
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def R_to_q(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S; x = (R[2][1] - R[1][2]) / S; y = (R[0][2] - R[2][0]) / S; z = (R[1][0] - R[0][1]) / S
    elif R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        S = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        w = (R[2][1] - R[1][2]) / S; x = 0.25 * S; y = (R[0][1] + R[1][0]) / S; z = (R[0][2] + R[2][0]) / S
    elif R[1][1] > R[2][2]:
        S = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        w = (R[0][2] - R[2][0]) / S; x = (R[0][1] + R[1][0]) / S; y = 0.25 * S; z = (R[1][2] + R[2][1]) / S
    else:
        S = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
        w = (R[1][0] - R[0][1]) / S; x = (R[0][2] + R[2][0]) / S; y = (R[1][2] + R[2][1]) / S; z = 0.25 * S
    n = math.sqrt(w * w + x * x + y * y + z * z)
    return (w / n, x / n, y / n, z / n)


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def matvec(A, v):
    return [sum(A[i][k] * v[k] for k in range(3)) for i in range(3)]


def camera_from_traj(traj, i, n):
    """Return (cam_pos, cam_q_wxyz, body_pos, body_q_wxyz, yaw,pitch,roll)."""
    cam_pos, (yaw, pitch, roll) = trajectory(traj, i, n)
    q_body = q_mul(q_mul(q_axis("z", yaw), q_axis("y", pitch)), q_axis("x", roll))
    R_body = q_to_R(q_body)
    t_off = matvec(R_body, T_BS)            # camera offset in world = R_body @ T_BS
    body_pos = [cam_pos[k] - t_off[k] for k in range(3)]
    q_wc = q_mul(q_body, Q_BS)
    return list(cam_pos), q_wc, body_pos, q_body, (yaw, pitch, roll)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj):
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


def norm_labels_map(x):
    out = {}
    if isinstance(x, dict):
        for k, v in x.items():
            try:
                out[int(k)] = v
            except Exception:  # noqa: BLE001
                pass
    return out


def label_to_prim_path(v):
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
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-root", type=Path, default=None)
    ap.add_argument("--p0", type=Path, default=None)
    ap.add_argument("--renderer", default="RayTracedLighting")
    ap.add_argument("--subframes", type=int, default=8)
    ap.add_argument("--aa", type=int, default=0)
    ap.add_argument("--film-iso", type=float, default=500.0)
    ap.add_argument("--limit-multi", type=int, default=0)
    ap.add_argument("--ood-frames", type=int, default=40)
    ap.add_argument("--skip-ood", action="store_true")
    ap.add_argument("--skip-multi", action="store_true")
    ap.add_argument("--clean", action="store_true")
    args, _ = ap.parse_known_args()
    here = HERE.parent
    root = (args.out_root or here).resolve()
    p0 = (args.p0 or (here.parent / "isaac_sim" / "out" / "warehouse_smoke_01")).resolve()
    multi = root / "data_multi"; ood = root / "data_multi_ood"
    started = time.perf_counter()
    log = lambda s: print(f"[MULTI {time.strftime('%H:%M:%S')}] {s}", flush=True)

    # ---------------- plan: multi sequences + OOD ----------------
    multi_seqs = []
    gid_frame = 0
    for sd in SEQ_DEFS:
        n = sd["n"]
        if args.skip_multi:
            n = 0
        elif args.limit_multi > 0:
            n = min(n, max(0, args.limit_multi - gid_frame))
        if n <= 0:
            break
        multi_seqs.append({"name": sd["name"], "split": sd["split"], "traj": sd["traj"], "n": n, "frames": list(range(gid_frame, gid_frame + n))})
        gid_frame += n
    multi_plan = {"dataset": "isaac_p0_warehouse_multi_view", "frames": gid_frame, "resolution": [W, H],
                  "sequences": multi_seqs, "splits": {s: [k for sq in multi_seqs if sq["split"] == s for k in sq["frames"]] for s in ("train", "val", "test")},
                  "split_policy": "SEQUENCE-level isolation: train=seqA+seqB, val=seqC, test=seqD; no frame/sequence spans splits; all same P0 warehouse layout; trajectories NEW (not P0 x0.22-1.5 path): x 0.6-8.6 m, |y|<=0.48 m, z 0.9-1.36 m, yaw up to +-25 deg, pitch +-7.5 deg, roll +-3 deg",
                  "pose_convention": "camera_poses.csv: cam0 optical RDF->world, wxyz; frame_index global; per-sequence timestamp_ns=50ms*local_i",
                  "camera_from_rig": "T_WC = T_WB * T_BS(cam0); new body pose computed for each camera target (pos,yaw,pitch,roll) inside P0 aisle; Rig not physics-stepped"}
    ood_plan = {"dataset": "isaac_p0_warehouse_ood_layout", "frames": 0, "resolution": [W, H], "sequences": [],
                "splits": {"ood_test": []}, "split_policy": "OOD layout/appearance test-only; NEVER for training; same 7-class taxonomy/131 logical instances (same prim paths) but relocated pallets/cartons/signs, 6 shelf cartons moved to floor, recoloured materials, warmer/dimmer lights (filmIso 500)"}
    if not args.skip_ood and args.ood_frames > 0 and (args.limit_multi == 0 or args.skip_multi):
        ood_plan["frames"] = args.ood_frames
        ood_plan["sequences"] = [{"name": "ood_test", "split": "ood_test", "traj": "ood", "n": args.ood_frames, "frames": list(range(args.ood_frames))}]
        ood_plan["splits"]["ood_test"] = list(range(args.ood_frames))

    def prep_dir(d: Path):
        for sub in ("images/cam0", "masks/semantic/cam0", "masks/instance/cam0", "depth/cam0", "depth_png/cam0", "raw/frames"):
            (d / sub).mkdir(parents=True, exist_ok=True)
            if args.clean:
                for f in (d / sub).glob("*"):
                    if f.is_file():
                        f.unlink()
    if multi_plan["frames"] > 0:
        prep_dir(multi)
    if ood_plan["frames"] > 0:
        prep_dir(ood)

    info = {"task": "task-45 C5 multi-view / multi-layout warehouse data", "status": "RUNNING",
            "started_utc": datetime.now(timezone.utc).isoformat(), "p0": str(p0), "root": str(root), "argv": sys.argv,
            "mask_source": "rtx_semantic_instance_annotators",
            "annotation_note": "Real Isaac Sim 6.2 RTX Replicator annotators (semantic_segmentation + instance_segmentation, colorize=False) on P0 scene.usda; new camera trajectories (not P0 path); 463 Cube prims labelled via OpenUSD SemanticsLabelsAPI class. OOD phase applies deterministic layout/appearance edits before rendering."}

    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True, "width": W, "height": H, "renderer": args.renderer, "multi_gpu": False,
                         "limit_cpu_threads": 4, "anti_aliasing": args.aa})
    ok = False
    try:
        log(f"SimulationApp up in {time.perf_counter() - started:.1f}s")
        import carb
        import numpy as np
        import omni.replicator.core as rep
        import omni.usd
        from PIL import Image
        from pxr import Gf, Usd, UsdGeom

        from isaacsim.core.experimental.utils.stage import is_stage_loading, open_stage

        try:
            from isaacsim.core.version import get_version
            info["isaac_sim"] = list(get_version())
        except Exception:  # noqa: BLE001
            pass
        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/enabled", True); s.set("/rtx/post/tonemap/op", 4)
        s.set("/rtx/post/tonemap/filmIso", args.film_iso); s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/aa/op", int(args.aa)); s.set("/rtx/post/motionblur/enabled", False); s.set("/rtx/post/dlss/execMode", 2)
        t0 = time.perf_counter()
        open_stage(usd_path=str(p0 / "scene.usda"))
        while is_stage_loading():
            app.update()
            if time.perf_counter() - t0 > 120:
                raise RuntimeError("stage loading timeout")
        for _ in range(5):
            app.update()
        stage = omni.usd.get_context().get_stage()
        log(f"scene loaded in {time.perf_counter() - t0:.1f}s")

        # ---------------- semantics authoring + AABB registry ----------------
        def author_semantics_and_registry():
            bbox_cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
            prim_records = []; aggs = {}; unmatched = []
            cube_count = 0
            for prim in stage.Traverse():
                if not prim.IsA(UsdGeom.Cube):
                    continue
                cube_count += 1
                path = str(prim.GetPath())
                cid, cname, uid, subclass, role = classify_cube(path)
                rng = bbox_cache.ComputeWorldBound(prim).ComputeAlignedRange()
                mn = rng.GetMin(); mx = rng.GetMax()
                rec = {"prim_path": path, "class_id": cid, "class_name": cname, "uid": uid, "subclass": subclass, "prim_role": role,
                       "aabb_min": [float(mn[0]), float(mn[1]), float(mn[2])], "aabb_max": [float(mx[0]), float(mx[1]), float(mx[2])]}
                prim_records.append(rec)
                if role == "unmatched":
                    unmatched.append(path)
                a = aggs.setdefault(uid, {"uid": uid, "class_id": cid, "class_name": cname, "subclasses": [], "prim_paths": [], "aabb_min": None, "aabb_max": None})
                a["prim_paths"].append(path)
                if subclass not in a["subclasses"]:
                    a["subclasses"].append(subclass)
                if not path.startswith("/World/Rig/"):
                    if a["aabb_min"] is None:
                        a["aabb_min"] = list(rec["aabb_min"]); a["aabb_max"] = list(rec["aabb_max"])
                    else:
                        a["aabb_min"] = [min(a["aabb_min"][i], rec["aabb_min"][i]) for i in range(3)]
                        a["aabb_max"] = [max(a["aabb_max"][i], rec["aabb_max"][i]) for i in range(3)]
            inst_list = sorted(aggs.values(), key=lambda a: (a["class_id"], a["uid"]))
            for i, a in enumerate(inst_list, start=1):
                a["global_id"] = i; a["instance_name"] = f"{a['class_name']}_{i:03d}"
            uid_to_gid = {a["uid"]: a["global_id"] for a in inst_list}
            prim_to_gid = {rec["prim_path"]: uid_to_gid[rec["uid"]] for rec in prim_records}
            return cube_count, prim_records, inst_list, uid_to_gid, prim_to_gid, unmatched

        cube_count, prim_records, inst_list, uid_to_gid, prim_to_gid, unmatched = author_semantics_and_registry()
        for rec in prim_records:
            prim = stage.GetPrimAtPath(rec["prim_path"])
            rep.functional.modify.semantics(prim, {"class": rec["class_name"]}, mode="replace")
        log(f"cube prims={cube_count}; semantic labels authored; unmatched={len(unmatched)}; logical instances={len(inst_list)}")
        inst_by_class = {}
        for a in inst_list:
            inst_by_class[a["class_name"]] = inst_by_class.get(a["class_name"], 0) + 1
        log("instances by class: " + json.dumps(inst_by_class))
        base_prim_records = [dict(r) for r in prim_records]
        base_instances = [dict(a) for a in inst_list]

        def save_registry(d: Path, plan):
            pm = {"prim_records": prim_records, "instances": inst_list, "classes": CLASSES, "cube_count": cube_count,
                  "unmatched_paths": unmatched, "uid_to_gid": uid_to_gid, "prim_to_gid": prim_to_gid,
                  "mask_source": "rtx_semantic_instance_annotators"}
            write_json(d / "raw" / "prim_semantics.json", pm)
            write_json(d / "raw" / "multi_plan.json", plan)

        # ---------------- rig pose + rendering ----------------
        rig_prim = stage.GetPrimAtPath("/World/Rig")
        xf = UsdGeom.Xformable(rig_prim)
        ops = xf.GetOrderedXformOps()
        trans_op = next(o for o in ops if o.GetOpName().endswith("translate"))
        orient_op = next(o for o in ops if o.GetOpName().endswith("orient"))
        orient_type = str(orient_op.GetAttr().GetTypeName())

        def set_rig_pose(pos, q):
            trans_op.Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
            w, x, y, z = [float(v) for v in q]
            if orient_type == "quatf":
                orient_op.Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
            else:
                orient_op.Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))

        cam_path = "/World/Rig/cam0"
        rp = rep.create.render_product(cam_path, (W, H), name="C5Multi_cam0")
        rgb_a = rep.AnnotatorRegistry.get_annotator("rgb")
        sem_a = rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})
        inst_a = rep.AnnotatorRegistry.get_annotator("instance_segmentation", init_params={"colorize": False})
        dep_a = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        clk_a = rep.AnnotatorRegistry.get_annotator("ReferenceTime")
        for a in (rgb_a, sem_a, inst_a, dep_a, clk_a):
            a.attach(rp)
        rep.orchestrator.set_capture_on_play(False)
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())

        # raw-id LUTs (session-scoped); rebuilt when max raw id grows
        sem_lut = None; inst_lut = None
        sem_unknown = {}; inst_unknown = {}

        def build_sem_lut(sd):
            idl = norm_labels_map(sd.get("info", {}).get("idToLabels", {}))
            lut = np.full((max(idl.keys()) if idl else 0) + 1, 255, dtype=np.uint8)
            unk = {}
            for rid, v in idl.items():
                lab = v.get("class", v.get("label", "")) if isinstance(v, dict) else v
                if isinstance(lab, list):
                    lab = lab[0] if lab else ""
                lab = str(lab).split(",")[0].strip()
                if lab in {c["name"]: c["id"] for c in CLASSES}:
                    lut[rid] = {c["name"]: c["id"] for c in CLASSES}[lab]
                else:
                    unk[rid] = lab
            return lut, unk

        def build_inst_lut(idat):
            idl = norm_labels_map(idat.get("info", {}).get("idToLabels", {}))
            lut = np.zeros((max(idl.keys()) if idl else 0) + 1, dtype=np.int32)
            unk = {}
            for rid, v in idl.items():
                pp = label_to_prim_path(v)
                gid = prim_to_gid.get(pp)
                if gid is None:
                    unk[rid] = pp
                else:
                    lut[rid] = gid
            return lut, unk

        def render_phase(name: str, d: Path, plan, start_frame: int):
            nonlocal sem_lut, inst_lut, sem_unknown, inst_unknown
            seqs = plan["sequences"]
            frame_meta = {}
            for sq in seqs:
                for i, f in enumerate(sq["frames"]):
                    frame_meta[f] = {"seq": sq["name"], "split": sq["split"], "traj": sq["traj"], "i": i, "n": sq["n"]}
            first = seqs[0]["frames"][0]
            def do_read(k):
                fm = frame_meta[k]
                cam_pos, cam_q, body_pos, body_q, ypr = camera_from_traj(fm["traj"], fm["i"], fm["n"])
                set_rig_pose(body_pos, body_q)
                wall0 = time.perf_counter()
                rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
                wall = time.perf_counter() - wall0
                raw_rgb = np.asarray(rgb_a.get_data()); rgb = np.ascontiguousarray(raw_rgb[:, :, :3]).astype(np.uint8)
                sd = sem_a.get_data(); idat = inst_a.get_data()
                dep = np.asarray(dep_a.get_data()).reshape(H, W).astype(np.float32)
                clk = clk_a.get_data()
                return {"fm": fm, "cam_pos": cam_pos, "cam_q": cam_q, "body_pos": body_pos, "body_q": body_q, "ypr": ypr,
                        "rgb": rgb, "sd": sd, "idat": idat, "dep": dep, "clk": clk, "wall_s": wall}
            # warmup 6 frames at first pose
            for wi in range(6):
                rr = do_read(first)
                if wi in (0, 5):
                    log(f"[{name}] warmup {wi}: rgb mean={rr['rgb'].mean():.1f} wall={rr['wall_s']:.2f}s")
            rows = []
            for k in sorted(frame_meta.keys()):
                fr = do_read(k); fm = fr["fm"]
                rgb = fr["rgb"]; dep = fr["dep"]
                valid_d = np.isfinite(dep) & (dep > 0)
                sd = fr["sd"]; sraw = np.asarray(sd["data"]).astype(np.uint32)
                if sem_lut is None or sraw.max() >= len(sem_lut):
                    sem_lut, sem_unknown = build_sem_lut(sd)
                sem = sem_lut[sraw] if sraw.max() < len(sem_lut) else np.full((H, W), 255, dtype=np.uint8)
                idat = fr["idat"]; iraw = np.asarray(idat["data"]).astype(np.uint32)
                if inst_lut is None or iraw.max() >= len(inst_lut):
                    inst_lut, inst_unknown = build_inst_lut(idat)
                inst = inst_lut[iraw] if iraw.max() < len(inst_lut) else np.zeros((H, W), dtype=np.int32)
                sem_hist = np.bincount(sem.ravel(), minlength=256).tolist()
                sem_counts = [int(v) for v in sem_hist[:len(CLASSES)]] + [int(sem_hist[255])]
                # save rgb
                Image.fromarray(rgb).save(d / "images" / "cam0" / f"{k:06d}.png", compress_level=4)
                # semantic
                Image.fromarray(sem, mode="L").save(d / "masks" / "semantic" / "cam0" / f"{k:06d}.png")
                np.save(d / "masks" / "semantic" / "cam0" / f"{k:06d}.npy", sem)
                # depth npy float32 metres; invalid -> +inf
                dep_out = np.where(valid_d, dep, np.float32(np.inf)).astype(np.float32)
                np.save(d / "depth" / "cam0" / f"{k:06d}.npy", dep_out)
                dep_mm = np.where(valid_d, np.clip(np.round(dep.astype(np.float64) * 1000.0), 0, 65535), 0).astype(np.uint16)
                Image.fromarray(dep_mm).save(d / "depth_png" / "cam0" / f"{k:06d}.png")
                # instance (RL raw; gaps filled later)
                Image.fromarray(inst.astype(np.uint16)).save(d / "masks" / "instance" / "cam0" / f"{k:06d}.png")
                np.save(d / "masks" / "instance" / "cam0" / f"{k:06d}.npy", inst.astype(np.uint16))
                # camera pose audit
                m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(cam_path))
                p = m.ExtractTranslation()
                usd_pos = [float(p[0]), float(p[1]), float(p[2])]
                pose_err = float(np.linalg.norm(np.array(usd_pos) - np.array(fr["cam_pos"])))
                refn = fr["clk"]; ref_num = int(refn.get("referenceTimeNumerator", 0)); ref_den = int(refn.get("referenceTimeDenominator", 0))
                ts_ns = int(fm["i"] * FRAME_MS)
                rec = {"frame": k, "seq": fm["seq"], "split": fm["split"], "local_index": fm["i"], "seq_len": fm["n"],
                       "timestamp_ns": ts_ns,
                       "cam_pos": [float(v) for v in fr["cam_pos"]], "cam_q_wxyz": [float(v) for v in fr["cam_q"]],
                       "body_pos": [float(v) for v in fr["body_pos"]], "body_q_wxyz": [float(v) for v in fr["body_q"]],
                       "yaw_pitch_roll_rad": [float(v) for v in fr["ypr"]],
                       "usd_cam_pos": usd_pos, "usd_vs_target_cam_pos_err_m": pose_err,
                       "ref_time_num": ref_num, "ref_time_den": ref_den,
                       "render_wall_s": float(fr["wall_s"]), "rgb_mean": float(rgb.mean()),
                       "depth_stats": {"valid_px": int(valid_d.sum()), "invalid_px": int((~valid_d).sum()),
                                       "min_m": float(dep[valid_d].min()) if valid_d.any() else None,
                                       "max_m": float(dep[valid_d].max()) if valid_d.any() else None,
                                       "p50_m": float(np.median(dep[valid_d])) if valid_d.any() else None},
                       "sem_counts": sem_counts, "unlabeled_px": int(sem_hist[255]),
                       "bg_or_unknown_inst_px": int((inst == 0).sum()),
                       "n_visible_instances_raw": int(len(set(np.unique(inst).tolist()) - {0})),
                       "rgb_sha256": sha256_file(d / "images" / "cam0" / f"{k:06d}.png"),
                       "sem_sha256": sha256_file(d / "masks" / "semantic" / "cam0" / f"{k:06d}.png"),
                       "inst_sha256": sha256_file(d / "masks" / "instance" / "cam0" / f"{k:06d}.png"),
                       "depth_sha256": sha256_file(d / "depth" / "cam0" / f"{k:06d}.npy")}
                write_json(d / "raw" / "frames" / f"{k:06d}.json", rec)
                rows.append(rec)
                if len(rows) % 20 == 0 or len(rows) == len(frame_meta):
                    log(f"[{name}] frame {k:3d} {fm['seq']}/{fm['split']} rgb={rgb.mean():.1f} unlabeled={rec['unlabeled_px']} "
                        f"bg_inst={rec['bg_or_unknown_inst_px']} visible_raw={rec['n_visible_instances_raw']} depth[{rec['depth_stats']['min_m']:.2f},{rec['depth_stats']['max_m']:.2f}] "
                        f"pose_err={pose_err*1000:.3f}mm wall={fr['wall_s']:.2f}s")
            # camera poses / trajectory csv
            with open(d / "camera_poses.csv", "w", newline="", encoding="utf-8") as f:
                wtr = csv.writer(f)
                wtr.writerow(["frame_index", "timestamp_ns", "seq", "split", "cam0_tx", "cam0_ty", "cam0_tz", "cam0_qx", "cam0_qy", "cam0_qz", "cam0_qw"])
                for r in rows:
                    q = r["cam_q_wxyz"]; p = r["cam_pos"]
                    wtr.writerow([r["frame"], r["timestamp_ns"], r["seq"], r["split"], f"{p[0]:.9f}", f"{p[1]:.9f}", f"{p[2]:.9f}", f"{q[1]:.9f}", f"{q[2]:.9f}", f"{q[3]:.9f}", f"{q[0]:.9f}"])
            with open(d / "trajectory.csv", "w", newline="", encoding="utf-8") as f:
                wtr = csv.writer(f)
                wtr.writerow(["frame_index", "seq", "split", "local_index", "timestamp_ns", "cam_x", "cam_y", "cam_z", "yaw_rad", "pitch_rad", "roll_rad", "body_x", "body_y", "body_z"])
                for r in rows:
                    p = r["cam_pos"]; bp = r["body_pos"]; yp = r["yaw_pitch_roll_rad"]
                    wtr.writerow([r["frame"], r["seq"], r["split"], r["local_index"], r["timestamp_ns"], f"{p[0]:.6f}", f"{p[1]:.6f}", f"{p[2]:.6f}", f"{yp[0]:.6f}", f"{yp[1]:.6f}", f"{yp[2]:.6f}", f"{bp[0]:.6f}", f"{bp[1]:.6f}", f"{bp[2]:.6f}"])
            return rows

        # ================= phase 1: data_multi (same P0 layout, new trajectories) =================
        if multi_plan["frames"] > 0:
            save_registry(multi, multi_plan)
            rows_multi = render_phase("data_multi", multi, multi_plan, 0)
            info["multi_summary"] = {"frames": len(rows_multi), "sequences": [{k: sq[k] for k in ("name", "split", "n", "traj")} for sq in multi_seqs],
                                     "poses": "cam x 0.60-7.60 m, |y|<=0.48, z 0.90-1.36, |yaw|<=25.2deg, |pitch|<=7.4deg, |roll|<=3deg",
                                     "unlabeled_px_total": int(sum(r["unlabeled_px"] for r in rows_multi)),
                                     "bg_or_unknown_inst_px_total": int(sum(r["bg_or_unknown_inst_px"] for r in rows_multi)),
                                     "depth_valid_min_max": [int(min(r["depth_stats"]["valid_px"] for r in rows_multi)), int(max(r["depth_stats"]["valid_px"] for r in rows_multi))],
                                     "max_pose_err_m": float(max(r["usd_vs_target_cam_pos_err_m"] for r in rows_multi))}
            write_json(multi / "raw" / "render_manifest.json", {**info, "phase": "data_multi", "summary": info["multi_summary"], "status": "PARTIAL_RENDERED"})
            log("data_multi rendered: " + json.dumps(info["multi_summary"]))

        # ================= phase 2: OOD layout / appearance =================
        if ood_plan["frames"] > 0:
            changes = {"pallet_moves": {"P0": [0.85, 0.0, 0.0], "P1": [0.30, 2.00, 0.0], "P2": [0.40, 0.0, 0.0], "P3": [-0.10, 1.98, 0.0], "P4": [-0.20, -2.00, 0.0]},
                       "sign_moves": {"Sign0": [0.70, 0.50, 0.0], "Sign1": [0.20, -0.45, 0.0], "Sign2": [-0.50, 0.35, 0.0]},
                       "material_colors": {}, "light_changes": {}, "cartons_to_floor": [], "film_iso": 500.0}

            def get_translate(prim):
                for o in UsdGeom.Xformable(prim).GetOrderedXformOps():
                    if o.GetOpName().endswith("translate"):
                        v = o.Get(); return [float(v[0]), float(v[1]), float(v[2])]
                return [0.0, 0.0, 0.0]

            def set_translate(path, new_t):
                prim = stage.GetPrimAtPath(path)
                if not prim.IsValid():
                    return False
                for o in UsdGeom.Xformable(prim).GetOrderedXformOps():
                    if o.GetOpName().endswith("translate"):
                        o.Set(Gf.Vec3d(float(new_t[0]), float(new_t[1]), float(new_t[2]))); return True
                return False

            def add_translate(path, d):
                prim = stage.GetPrimAtPath(path)
                if not prim.IsValid():
                    return False
                cur = get_translate(prim)
                return set_translate(path, [cur[i] + d[i] for i in range(3)])

            existing_cube_paths = {r["prim_path"] for r in base_prim_records}
            # pallets + their stacked cartons
            for key, d in changes["pallet_moves"].items():
                pref = f"/World/Pallets/{key}"
                touched = [p for p in existing_cube_paths if p == pref or p.startswith(pref + "_Carton")]
                for p in touched:
                    add_translate(p, d)
                changes.setdefault("applied_pallets", []).append({"key": key, "delta": d, "prim_count": len(touched)})
            # hanging signs + blocks + rods
            for key, d in changes["sign_moves"].items():
                touched = [p for p in existing_cube_paths if p.startswith(f"/World/Signs/{key}")]
                for p in touched:
                    add_translate(p, d)
                changes.setdefault("applied_signs", []).append({"key": key, "delta": d, "prim_count": len(touched)})
            # move 6 shelf cartons (+ their label plate) onto the floor at new aisle-edge positions
            targets = [("L", 1, 0, 0, (1.55, -0.66)), ("L", 2, 0, 0, (3.70, -0.66)), ("L", 3, 0, 0, (5.70, 0.66)),
                       ("L", 4, 0, 1, (7.35, -0.68)), ("R", 2, 0, 1, (3.70, 0.66)), ("R", 5, 0, 0, (8.35, -0.64))]
            for side, ib, iz, j, (tx, ty) in targets:
                path = f"/World/Racks/{side}/Carton{ib}_{iz}_{j}"
                if path not in existing_cube_paths:
                    changes["cartons_to_floor"].append({"path": path, "applied": False, "reason": "prim not found"})
                    continue
                prim = stage.GetPrimAtPath(path)
                cur = get_translate(prim)
                # scale from bbox of this prim in base records
                rec = next(r for r in base_prim_records if r["prim_path"] == path)
                h = rec["aabb_max"][2] - rec["aabb_min"][2]
                new_t = [tx, ty, h / 2.0]
                delta = [new_t[i] - cur[i] for i in range(3)]
                set_translate(path, new_t)
                lab = path + "_L"
                moved_label = False
                if lab in existing_cube_paths:
                    add_translate(lab, delta); moved_label = True
                changes["cartons_to_floor"].append({"path": path, "label": lab if moved_label else None, "from": [round(v, 3) for v in cur], "to": [round(v, 3) for v in new_t], "applied": True})
            # recolour materials
            mat_new = {"Floor": (0.40, 0.35, 0.30), "Wall": (0.58, 0.50, 0.43), "Ceiling": (0.72, 0.72, 0.68),
                       "Shelf": (0.16, 0.34, 0.30), "Beam": (0.80, 0.25, 0.12), "Wood": (0.42, 0.30, 0.20)}
            for mname, col in mat_new.items():
                for sp in (f"/World/Materials/{mname}/Surface", f"/World/Materials/{mname}"):
                    prim = stage.GetPrimAtPath(sp)
                    if prim.IsValid():
                        attr = prim.GetAttribute("inputs:diffuseColor")
                        if attr and attr.IsValid():
                            old = attr.Get(); attr.Set(Gf.Vec3f(*col))
                            changes["material_colors"][mname] = {"from": [round(float(old[i]), 3) for i in range(3)], "to": list(col)}
                            break
            # lights: warmer & slightly dimmer ceiling lamps, dimmer dome/sun; filmIso 650
            for prim in stage.Traverse():
                tn = prim.GetTypeName()
                if "Light" not in tn:
                    continue
                path = str(prim.GetPath()); nm = path.split("/")[-1]
                ia = prim.GetAttribute("inputs:intensity"); ca = prim.GetAttribute("inputs:color")
                if not (ia and ia.IsValid()):
                    continue
                old_i = float(ia.Get())
                if nm.startswith("Lamp"):
                    ia.Set(old_i * 1.00)
                    if ca and ca.IsValid():
                        ca.Set(Gf.Vec3f(1.0, 0.92, 0.80))
                    changes["light_changes"][path] = {"intensity": [old_i, round(old_i * 1.00, 1)], "color": [1.0, 0.92, 0.80]}
                elif nm.startswith("Fill"):
                    ia.Set(old_i * 0.85); changes["light_changes"][path] = {"intensity": [old_i, round(old_i * 0.85, 1)]}
                elif nm == "Dome":
                    ia.Set(old_i * 0.75); changes["light_changes"][path] = {"intensity": [old_i, round(old_i * 0.75, 1)]}
                elif nm == "Sun":
                    ia.Set(old_i * 0.90); changes["light_changes"][path] = {"intensity": [old_i, round(old_i * 0.90, 1)]}
            s.set("/rtx/post/tonemap/filmIso", 500.0)
            for _ in range(4):
                app.update()
            # recompute AABBs / registry after layout edits
            cube_count2, prim_records2, inst_list2, uid_to_gid2, prim_to_gid2, unmatched2 = author_semantics_and_registry()
            assert [(a["uid"], a["global_id"], a["class_id"]) for a in inst_list2] == [(a["uid"], a["global_id"], a["class_id"]) for a in base_instances], "instance registry changed after OOD edits!"
            assert [r["prim_path"] for r in prim_records2] == [r["prim_path"] for r in base_prim_records], "prim order changed after OOD edits!"
            prim_records, inst_list, uid_to_gid, prim_to_gid = prim_records2, inst_list2, uid_to_gid2, prim_to_gid2
            changes["applied"] = {"pallets": len(changes.get("applied_pallets", [])), "signs": len(changes.get("applied_signs", [])),
                                  "cartons_to_floor": sum(1 for c in changes["cartons_to_floor"] if c.get("applied")),
                                  "materials_recoloured": list(changes["material_colors"].keys()),
                                  "lights_changed": len(changes["light_changes"]), "film_iso": 500.0}
            write_json(ood / "raw" / "ood_layout_changes.json", changes)
            save_registry(ood, ood_plan)
            # reset raw id LUTs (semantics/instances may get new raw ids in this phase after transforms/updates)
            sem_lut = None; inst_lut = None
            rows_ood = render_phase("data_multi_ood", ood, ood_plan, 0)
            info["ood_summary"] = {"frames": len(rows_ood), "layout_changes": changes["applied"],
                                   "material_colors": changes["material_colors"],
                                   "unlabeled_px_total": int(sum(r["unlabeled_px"] for r in rows_ood)),
                                   "bg_or_unknown_inst_px_total": int(sum(r["bg_or_unknown_inst_px"] for r in rows_ood)),
                                   "max_pose_err_m": float(max(r["usd_vs_target_cam_pos_err_m"] for r in rows_ood))}
            write_json(ood / "raw" / "render_manifest.json", {**info, "phase": "data_multi_ood", "summary": info["ood_summary"], "status": "PARTIAL_RENDERED"})
            log("data_multi_ood rendered: " + json.dumps(info["ood_summary"]))

        info["status"] = "RENDER_COMPLETE"
        info["completed_utc"] = datetime.now(timezone.utc).isoformat()
        info["total_wall_s"] = round(time.perf_counter() - started, 2)
        for d in (([multi] if multi_plan["frames"] > 0 else []) + ([ood] if ood_plan["frames"] > 0 else [])):
            mp = d / "raw" / "render_manifest.json"
            old = json.loads(mp.read_text(encoding="utf-8")) if mp.exists() else {}
            old.update({k: v for k, v in info.items() if k != "phase"})
            write_json(mp, old)
        log(f"RENDER DONE wall={info['total_wall_s']}s")
        ok = True
    except BaseException:
        traceback.print_exc()
        info.update({"status": "FAILED", "completed_utc": datetime.now(timezone.utc).isoformat(), "total_wall_s": round(time.perf_counter() - started, 2), "traceback": traceback.format_exc()})
        try:
            write_json(root / "logs" / "render_multi_failure.json", info)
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
