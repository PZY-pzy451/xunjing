"""Render GT depth for the EXISTING XJ-Sim P0 `warehouse_smoke_01` dataset (task-32, B量化).

Method (reuse, no full re-simulation):
  1. Open the exact exported P0 scene `out/warehouse_smoke_01/scene.usda` in a fresh headless
     Isaac Sim 6.2.0 RTX session (RayTracedLighting, same 640x480, ACES filmIso=500, aa=0,
     rt_subframes=8).
  2. For each P0 camera frame k=0..99, set the `/World/Rig` world pose to the P0 measured
     `gt.csv` row 10*k (body->world position + quaternion). Camera local mounts in the scene
     are the original ones, so the rendered camera is at the EXACT P0 pose
     (cross-checked against `camera_poses.csv`, max pos error recorded).
  3. Render both cameras with Replicator annotators:
       rgb                    -> re-rendered RGB (pixel-compared to the P0 PNGs)
       distance_to_image_plane -> GT z-depth along the optical axis (+Z optical, metres)
       distance_to_camera     -> radial distance (optional consistency check)
       ReferenceTime          -> frame timestamp (cross-checked against P0 sim_meta.csv)
  4. Save per frame/camera:
       out/rgb/cam{0,1}/0000xx.png           re-rendered RGB8 (for exact RGB<->depth pairing)
       out/depth_gt/cam{0,1}/0000xx.npy      float32 (480,640) z-depth in metres (raw, lossless)
       out/depth_png/cam{0,1}/0000xx.png     uint16 PNG, depth_mm = round(depth_m*1000)
       out/depth_radial_npy/cam{0,1}/...npy  optional radial distance for z-vs-radial audit
       out/depth_meta.csv, out/depth_gt_manifest.json
  No simulation stepping, no physics: poses are authored from P0 GT; depth is rendered by Isaac.

Run:
  pwsh -NoProfile -File scripts/run_isaac.ps1 -Script scripts/render_depth_gt.py `
       -Log logs/warehouse_smoke_01_depth.log -TimeoutSec 300 `
       -ScriptArg '--out','out\warehouse_smoke_01_depth','--subframes','8','--aa','0','--film-iso','500'
  Quick probe: add '--limit','2' and '--out','out/_depth_probe'
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import platform
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image

WIDTH = 640
HEIGHT = 480
DT = 1.0 / 200.0
STEPS_PER_FRAME = 10
N_FRAMES = 100
BASELINE = 0.12
FX = 480.0
FY = 480.0
CX = 320.0
CY = 240.0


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


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--p0", type=Path, default=None, help="P0 dataset dir (default <this>/../out/warehouse_smoke_01)")
    parser.add_argument("--out", type=Path, default=None, help="output dir (default <p0>/../warehouse_smoke_01_depth)")
    parser.add_argument("--renderer", default="RayTracedLighting")
    parser.add_argument("--subframes", type=int, default=8)
    parser.add_argument("--aa", type=int, default=0)
    parser.add_argument("--film-iso", type=float, default=500.0)
    parser.add_argument("--limit", type=int, default=0, help="only render first N frames (probe)")
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--clean", action="store_true")
    parser.add_argument("--no-radial", action="store_true", help="do not request distance_to_camera")
    args, _unknown = parser.parse_known_args()

    here = Path(__file__).resolve().parents[1]
    p0: Path = (args.p0 or (here / "out" / "warehouse_smoke_01")).resolve()
    out_dir: Path = (args.out or (p0.parent / "warehouse_smoke_01_depth")).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    scene_path = p0 / "scene.usda"
    started = time.perf_counter()
    t_wall0 = time.time()
    info: dict = {
        "task": "task-32 render depth GT from existing P0",
        "status": "RUNNING",
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "p0_dataset": str(p0),
        "scene_path": str(scene_path),
        "out_dir": str(out_dir),
        "argv": sys.argv,
        "python": sys.executable,
        "host": platform.node(),
        "renderer": args.renderer,
        "subframes": args.subframes,
        "anti_aliasing": args.aa,
        "film_iso": args.film_iso,
    }

    def log(msg: str) -> None:
        print(f"[DEPTH-GT {time.strftime('%H:%M:%S')}] {msg}", flush=True)

    # ---- load P0 data (pure Python, before starting Kit) ----
    gt_cols, gt_raw = read_csv_dicts(p0 / "gt.csv")
    cp_cols, cp_raw = read_csv_dicts(p0 / "camera_poses.csv")
    meta_cols, meta_raw = read_csv_dicts(p0 / "sim_meta.csv")
    calib = json.loads((p0 / "calib.json").read_text(encoding="utf-8"))
    t0_sim = float(calib["time"]["t0_sim_s"])
    n_total = int(len(cp_raw))
    k0 = max(0, int(args.start))
    k1 = n_total if args.limit <= 0 else min(n_total, k0 + args.limit)
    frame_ids = list(range(k0, k1))
    p0_cp = {int(r["frame_index"]): r for r in cp_raw}
    p0_meta = {int(r["frame_index"]): r for r in meta_raw}
    # P0 gt row for each frame: row index 10*k in 0-based DATA rows (header excluded)
    def gt_row(k: int):
        r = gt_raw[k * STEPS_PER_FRAME]
        return [float(r[c]) for c in ("tx", "ty", "tz", "qx", "qy", "qz", "qw")]
    info["frames_planned"] = frame_ids

    for sub in ("rgb/cam0", "rgb/cam1", "depth_gt/cam0", "depth_gt/cam1", "depth_png/cam0", "depth_png/cam1",
                "depth_radial_npy/cam0", "depth_radial_npy/cam1"):
        if args.clean and (out_dir / sub).is_dir():
            for f in (out_dir / sub).glob("*"):
                f.unlink()
        (out_dir / sub).mkdir(parents=True, exist_ok=True)

    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "width": WIDTH,
            "height": HEIGHT,
            "renderer": args.renderer,
            "multi_gpu": False,
            "limit_cpu_threads": 4,
            "anti_aliasing": args.aa,
        }
    )
    ok = False
    try:
        log(f"SimulationApp up in {time.perf_counter() - started:.1f}s")
        import carb
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, Usd, UsdGeom, UsdShade

        import isaacsim.core.experimental.utils.app as app_utils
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

            version["gpu"] = torch.cuda.get_device_name(0)
            version["cuda"] = torch.version.cuda
        except Exception:  # noqa: BLE001
            pass
        info["versions"] = version
        log("versions: " + json.dumps(version, ensure_ascii=False))

        # ---- same render settings as the P0 generator ----
        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/enabled", True)
        s.set("/rtx/post/tonemap/op", 4)  # ACES
        s.set("/rtx/post/tonemap/filmIso", args.film_iso)
        s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/aa/op", int(args.aa))
        s.set("/rtx/post/motionblur/enabled", False)
        s.set("/rtx/post/dlss/execMode", 2)

        # ---- open the exported P0 scene ----
        t_open = time.perf_counter()
        opened = open_stage(usd_path=str(scene_path))
        log(f"open_stage({scene_path.name}) -> {opened}")
        while is_stage_loading():
            app.update()
            if time.perf_counter() - t_open > 120:
                raise RuntimeError("stage loading timeout (120s)")
        for _ in range(5):
            app.update()
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise RuntimeError("no stage after open_stage")
        log(f"scene loaded in {time.perf_counter() - t_open:.1f}s")
        rig_prim = stage.GetPrimAtPath("/World/Rig")
        if not rig_prim.IsValid():
            raise RuntimeError("/World/Rig not found in scene")
        xf = UsdGeom.Xformable(rig_prim)
        ops = xf.GetOrderedXformOps()
        op_names = [(o.GetOpName(), str(o.GetAttr().GetTypeName())) for o in ops]
        info["rig_xform_ops"] = op_names
        log("rig xform ops: " + json.dumps(op_names))
        trans_op = next(o for o in ops if o.GetOpName().endswith("translate"))
        orient_op = next(o for o in ops if o.GetOpName().endswith("orient"))
        orient_type = str(orient_op.GetAttr().GetTypeName())
        cam_paths = {"cam0": "/World/Rig/cam0", "cam1": "/World/Rig/cam1"}
        cam_prim_info = {}
        for side, path in cam_paths.items():
            prim = stage.GetPrimAtPath(path)
            if not prim.IsValid():
                raise RuntimeError(f"missing camera {path}")
            cu = UsdGeom.Camera(prim)
            cam_prim_info[side] = {
                "focalLength": float(cu.GetFocalLengthAttr().Get()),
                "horizontalAperture": float(cu.GetHorizontalApertureAttr().Get()),
                "verticalAperture": float(cu.GetVerticalApertureAttr().Get()),
                "clippingRange": [float(v) for v in cu.GetClippingRangeAttr().Get()],
                "world_xform_initial_translate": [float(v) for v in trans_op.Get()],
            }
        info["camera_prim_info"] = cam_prim_info
        # verify lighting survived USD export
        n_lights = sum(1 for p in stage.Traverse() if p.IsA(Usd.DrivenLight) if hasattr(Usd, "DrivenLight")) if hasattr(Usd, "DrivenLight") else -1
        light_types = {}
        for p in stage.Traverse():
            tn = p.GetTypeName()
            if "Light" in tn:
                light_types[tn] = light_types.get(tn, 0) + 1
        info["lights_in_scene"] = light_types
        info["materials_in_scene"] = sum(1 for p in stage.Traverse() if p.IsA(UsdShade.Material))
        log(f"scene prims: lights={light_types}, materials={info['materials_in_scene']}")

        def set_rig_pose(pos, quat_wxyz):
            trans_op.Set(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
            w, x, y, z = [float(v) for v in quat_wxyz]
            if orient_type == "quatf":
                orient_op.Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
            elif orient_type == "quatd":
                orient_op.Set(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
            else:
                raise RuntimeError(f"unsupported orient type {orient_type}")

        # ---- render products + annotators ----
        streams = {}
        annotators_seen = {}
        for side, path in cam_paths.items():
            rp = rep.create.render_product(path, (WIDTH, HEIGHT), name="DepthGT_" + side)
            rgb_a = rep.annotators.get("rgb")
            dep_a = rep.annotators.get("distance_to_image_plane")
            clk_a = rep.annotators.get("ReferenceTime")
            if dep_a is None:
                raise RuntimeError("annotator distance_to_image_plane is not available")
            rgb_a.attach(rp)
            dep_a.attach(rp)
            clk_a.attach(rp)
            rad_a = None
            if not args.no_radial:
                try:
                    rad_a = rep.annotators.get("distance_to_camera")
                    if rad_a is not None:
                        rad_a.attach(rp)
                except Exception as exc:  # noqa: BLE001
                    log(f"distance_to_camera unavailable: {exc}")
                    rad_a = None
            streams[side] = {"rp": rp, "rgb": rgb_a, "depth": dep_a, "clock": clk_a, "radial": rad_a}
        rep.orchestrator.set_capture_on_play(False)
        info["annotators"] = {"rgb": True, "distance_to_image_plane": True, "ReferenceTime": True,
                              "distance_to_camera": bool(streams["cam0"]["radial"] is not None)}

        def quat_wxyz_to_R(q):
            w, x, y, z = q
            n = math.sqrt(w * w + x * x + y * y + z * z)
            w, x, y, z = w / n, x / n, y / n, z / n
            return np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ], dtype=float)

        def read_cam_world():
            cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            out = {}
            for side, path in cam_paths.items():
                m = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
                p = m.ExtractTranslation()
                fwd = m.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))  # USD camera local -Z view dir
                up = m.TransformDir(Gf.Vec3d(0.0, 1.0, 0.0))
                out[side] = {"pos": [float(p[0]), float(p[1]), float(p[2])],
                             "forward_usd": [float(fwd[0]), float(fwd[1]), float(fwd[2])],
                             "up_usd": [float(up[0]), float(up[1]), float(up[2])]}
            return out

        # 2D pixel ray table for floor-plane / radial checks
        uu, vv = np.meshgrid(np.arange(WIDTH, dtype=np.float64), np.arange(HEIGHT, dtype=np.float64))
        rays_opt = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)], axis=-1)  # RDF: z forward
        r_norm = np.sqrt(1.0 + rays_opt[..., 0] ** 2 + rays_opt[..., 1] ** 2)  # radial/z ratio

        def render_and_read(k: int):
            gx, gy, gz, qx, qy, qz, qw = gt_row(k)
            set_rig_pose((gx, gy, gz), (qw, qx, qy, qz))
            wall0 = time.perf_counter()
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
            wall = time.perf_counter() - wall0
            usd_cams = read_cam_world()
            out = {"k": k, "wall_s": wall, "usd_cams": usd_cams}
            for side in ("cam0", "cam1"):
                st = streams[side]
                raw_rgb = np.asarray(st["rgb"].get_data())
                raw_d = np.asarray(st["depth"].get_data())
                clk = st["clock"].get_data()
                if raw_rgb.ndim != 3 or raw_rgb.shape[:2] != (HEIGHT, WIDTH):
                    raise RuntimeError(f"frame {k} {side}: rgb shape {raw_rgb.shape}")
                rgb = np.ascontiguousarray(raw_rgb[:, :, :3])
                if raw_d.size != HEIGHT * WIDTH:
                    raise RuntimeError(f"frame {k} {side}: depth shape {raw_d.shape} size {raw_d.size}")
                depth = np.asarray(raw_d, dtype=np.float32).reshape(HEIGHT, WIDTH).copy()
                radial = None
                if st["radial"] is not None:
                    raw_r = np.asarray(st["radial"].get_data())
                    if raw_r.size == HEIGHT * WIDTH:
                        radial = np.asarray(raw_r, dtype=np.float32).reshape(HEIGHT, WIDTH).copy()
                num = int(clk.get("referenceTimeNumerator", 0))
                den = int(clk.get("referenceTimeDenominator", 0))
                out[side] = {"rgb": rgb, "depth": depth, "radial": radial, "ref_num": num, "ref_den": den}
            return out

        # ---- warm-up renders at frame k0 pose (do NOT advance simulation) ----
        # The P0 generator did exactly 6 warm-up rep.orchestrator.step() calls before capturing
        # frame 0 (7th render). Camera auto-exposure is history dependent, so mirror that count.
        warmup_rgb_means = []
        for wi in range(6):
            first = render_and_read(frame_ids[0])
            dv = first["cam0"]["depth"]
            dv = dv[np.isfinite(dv) & (dv > 0)]
            warmup_rgb_means.append(float(first["cam0"]["rgb"].mean()))
            log(f"warmup {wi}: cam0 depth valid min={float(dv.min()):.3f} max={float(dv.max()):.3f} "
                f"mean={float(dv.mean()):.3f} valid_frac={float(dv.size / (HEIGHT * WIDTH)):.5f} rgb_mean={warmup_rgb_means[-1]:.2f} wall={first['wall_s']:.2f}s")
        info["warmup_rgb_means_cam0"] = warmup_rgb_means

        # ---- main loop ----
        depth_rows = []
        pose_checks = []
        rgb_diffs = []
        radial_checks = []
        ref_checks = []
        floor_checks = []
        wall_by_frame = {}
        invalid_bbox_union = [WIDTH, HEIGHT, -1, -1]
        invalid_rgb_samples = []
        for idx, k in enumerate(frame_ids):
            fr = render_and_read(k)
            wall_by_frame[k] = float(fr["wall_s"])
            cp = p0_cp[k]
            meta = p0_meta[k]
            gx, gy, gz, qx, qy, qz, qw = gt_row(k)
            # expected camera world from P0 camera_poses.csv (optical q -> matrix)
            exp = {}
            for side in ("cam0", "cam1"):
                twc = np.array([float(cp[f"{side}_tx"]), float(cp[f"{side}_ty"]), float(cp[f"{side}_tz"])])
                q = [float(cp[f"{side}_qw"]), float(cp[f"{side}_qx"]), float(cp[f"{side}_qy"]), float(cp[f"{side}_qz"])]
                Rwc = quat_wxyz_to_R(q)
                exp[side] = {"twc": twc, "Rwc": Rwc}
            # pose checks: USD camera center + forward vs P0 camera_poses
            pos_err = 0.0
            fwd_err = 0.0
            for side in ("cam0", "cam1"):
                u = np.array(fr["usd_cams"][side]["pos"])
                pos_err = max(pos_err, float(np.linalg.norm(u - exp[side]["twc"])))
                usd_fwd = np.array(fr["usd_cams"][side]["forward_usd"])
                opt_fwd = exp[side]["Rwc"] @ np.array([0.0, 0.0, 1.0])
                fwd_err = max(fwd_err, float(np.linalg.norm(usd_fwd - opt_fwd)))
            pose_checks.append({"frame": k, "usd_cam_vs_p0_camera_poses_max_pos_err_m": pos_err,
                                "usd_forward_vs_optical_fwd_max_err": fwd_err})
            # per camera: RGB diff vs P0 PNG, depth checks, save files
            for side in ("cam0", "cam1"):
                d = fr[side]["depth"]
                rgb = fr[side]["rgb"]
                valid_mask = np.isfinite(d) & (d > 0)
                n_valid = int(valid_mask.sum())
                n_invalid = int(d.size - n_valid)
                n_nan = int(np.isnan(d).sum())
                n_inf = int(np.isinf(d).sum())
                n_nonpos = int((np.isfinite(d) & (d <= 0)).sum())
                finite_d = d[valid_mask]
                dmin = float(finite_d.min()) if finite_d.size else float("nan")
                dmax = float(finite_d.max()) if finite_d.size else float("nan")
                if n_valid / d.size < 0.98:
                    raise RuntimeError(f"frame {k} {side}: too few valid depth pixels valid={n_valid}/{d.size} (nan={n_nan}, inf={n_inf}, nonpos={n_nonpos})")
                if dmin < 0.05:
                    raise RuntimeError(f"frame {k} {side}: suspicious depth min={dmin}")
                if n_invalid:
                    yy, xx = np.nonzero(~valid_mask)
                    invalid_bbox_union = [min(invalid_bbox_union[0], int(xx.min())), min(invalid_bbox_union[1], int(yy.min())),
                                          max(invalid_bbox_union[2], int(xx.max())), max(invalid_bbox_union[3], int(yy.max()))]
                    if len(invalid_rgb_samples) < 400:
                        invalid_rgb_samples.extend(rgb[~valid_mask][:400].astype(int).tolist())
                # save RGB
                rgb_path = out_dir / "rgb" / side / f"{k:06d}.png"
                Image.fromarray(rgb).save(rgb_path, compress_level=4)
                # save float32 npy (raw)
                npy_path = out_dir / "depth_gt" / side / f"{k:06d}.npy"
                np.save(npy_path, d)
                # save uint16 PNG depth_mm
                dm = np.zeros((HEIGHT, WIDTH), dtype=np.uint16)
                dm[valid_mask] = np.clip(np.rint(d[valid_mask].astype(np.float64) * 1000.0), 1, 65535).astype(np.uint16)
                png_path = out_dir / "depth_png" / side / f"{k:06d}.png"
                Image.fromarray(dm).save(png_path)
                # reload check of uint16 png (exact roundtrip)
                dm_reload = np.asarray(Image.open(png_path))
                if dm_reload.shape != (HEIGHT, WIDTH) or not np.array_equal(dm_reload.astype(np.uint16), dm):
                    raise RuntimeError(f"frame {k} {side}: uint16 PNG roundtrip mismatch")
                radial_err = None
                if fr[side]["radial"] is not None:
                    rad = fr[side]["radial"]
                    rp = out_dir / "depth_radial_npy" / side / f"{k:06d}.npy"
                    np.save(rp, rad)
                    ok_px = valid_mask & np.isfinite(rad) & (d > 0.05) & (rad > 0.05)
                    rel = np.abs(rad[ok_px] / d[ok_px] - r_norm[ok_px]) / r_norm[ok_px]
                    radial_err = float(np.median(rel))
                    radial_checks.append(radial_err)
                # compare RGB with P0 original
                p0_rgb = np.asarray(Image.open(p0 / side / f"{k:06d}.png").convert("RGB"))
                if p0_rgb.shape != rgb.shape:
                    raise RuntimeError(f"frame {k} {side}: P0 RGB shape mismatch")
                diff = np.abs(rgb.astype(np.int16) - p0_rgb.astype(np.int16))
                mad = float(diff.mean())
                maxd = int(diff.max())
                mse = float((diff.astype(np.float64) ** 2).mean())
                psnr = float(10.0 * math.log10((255.0 ** 2) / mse)) if mse > 0 else float("inf")
                identical_frac = float((diff == 0).all(axis=2).mean())
                rgb_diffs.append({"frame": k, "side": side, "mean_abs_diff": mad, "max_abs_diff": maxd,
                                  "mse": mse, "psnr_db": psnr,
                                  "identical_pixel_frac": identical_frac})
                # ReferenceTime vs P0
                ref_ns = int(round(fr[side]["ref_num"] * 1e9 / fr[side]["ref_den"])) if fr[side]["ref_den"] else -1
                p0_ref_ns = int(float(meta["ref_time_abs_ns"]))
                ref_checks.append({"frame": k, "side": side, "ref_ns": ref_ns, "p0_ref_ns": p0_ref_ns,
                                   "diff_ns": ref_ns - p0_ref_ns})
                # floor-plane z-depth check for this side/frame
                twc = exp[side]["twc"]
                Rwc = exp[side]["Rwc"]
                ray_world = np.einsum("ij,hwj->hwi", Rwc, rays_opt)
                dz = ray_world[..., 2]
                valid_floor = dz < -1e-3
                z_floor = np.full((HEIGHT, WIDTH), np.nan, dtype=np.float64)
                z_floor[valid_floor] = (0.0 - twc[2]) / dz[valid_floor]
                on_floor = valid_mask & np.isfinite(z_floor) & (np.abs(d - z_floor) < 0.02)
                near_floor = valid_mask & np.isfinite(z_floor) & (d <= z_floor + 0.02)
                viol = valid_mask & np.isfinite(z_floor) & (d > z_floor + 0.02)
                # visual floor top: checker tiles at z=0.005 (base slab top=0); marks at 0.0085.
                z_floor_tiles = np.full((HEIGHT, WIDTH), np.nan, dtype=np.float64)
                z_floor_tiles[valid_floor] = (0.005 - twc[2]) / dz[valid_floor]
                on_floor_tiles = valid_mask & np.isfinite(z_floor_tiles) & (np.abs(d - z_floor_tiles) < 0.02)
                floor_checks.append({
                    "frame": k, "side": side,
                    "pixels_with_floor_ray": int(valid_floor.sum()),
                    "valid_pixels": n_valid,
                    "floor_hit_pixels_absdiff_lt_2cm": int(on_floor.sum()),
                    "floor_hit_frac_of_valid_floor_rays": float(on_floor.sum() / max(1, int(valid_floor.sum()))),
                    "median_abs_diff_on_floor_m": float(np.median(np.abs(d[on_floor] - z_floor[on_floor]))) if on_floor.sum() else None,
                    "p90_abs_diff_on_floor_m": float(np.percentile(np.abs(d[on_floor] - z_floor[on_floor]), 90)) if on_floor.sum() else None,
                    "tile_top_pixels_absdiff_lt_2cm": int(on_floor_tiles.sum()),
                    "median_abs_diff_on_tile_top_m": float(np.median(np.abs(d[on_floor_tiles] - z_floor_tiles[on_floor_tiles]))) if on_floor_tiles.sum() else None,
                    "p90_abs_diff_on_tile_top_m": float(np.percentile(np.abs(d[on_floor_tiles] - z_floor_tiles[on_floor_tiles]), 90)) if on_floor_tiles.sum() else None,
                    "not_in_front_of_floor_frac": float(near_floor.sum() / max(1, int(valid_floor.sum()))),
                    "violations_depth_beyond_floor": int(viol.sum()),
                })
            depth_rows.append({
                "frame": k,
                "cam0_npy": f"depth_gt/cam0/{k:06d}.npy", "cam1_npy": f"depth_gt/cam1/{k:06d}.npy",
                "cam0_png": f"depth_png/cam0/{k:06d}.png", "cam1_png": f"depth_png/cam1/{k:06d}.png",
                "cam0_rgb": f"rgb/cam0/{k:06d}.png", "cam1_rgb": f"rgb/cam1/{k:06d}.png",
            })
            if idx % 10 == 0 or idx == len(frame_ids) - 1:
                rc0 = [r for r in rgb_diffs if r["frame"] == k and r["side"] == "cam0"][0]
                dv0 = fr["cam0"]["depth"]
                dv0 = dv0[np.isfinite(dv0) & (dv0 > 0)]
                log(f"frame {k:3d}/{n_total} depth0 mean={float(dv0.mean()):.3f}m range=[{float(dv0.min()):.3f},{float(dv0.max()):.3f}] valid={dv0.size}/{HEIGHT*WIDTH} "
                    f"rgb_mad0={rc0['mean_abs_diff']:.4f} wall={fr['wall_s']:.3f}s")

        # ---- aggregate / write outputs ----
        rgb_mad0 = [r["mean_abs_diff"] for r in rgb_diffs if r["side"] == "cam0"]
        rgb_mad1 = [r["mean_abs_diff"] for r in rgb_diffs if r["side"] == "cam1"]
        # valid fraction + depth range per frame (recomputed from files; inf/nan counted as invalid)
        valid_fracs0, valid_fracs1 = [], []
        valid_frac_by_frame = {}
        depth_global_min, depth_global_max = float("inf"), float("-inf")
        for k in frame_ids:
            d0 = np.load(out_dir / "depth_gt" / "cam0" / f"{k:06d}.npy")
            d1 = np.load(out_dir / "depth_gt" / "cam1" / f"{k:06d}.npy")
            v0 = d0[np.isfinite(d0) & (d0 > 0)]
            v1 = d1[np.isfinite(d1) & (d1 > 0)]
            valid_fracs0.append(float(v0.size / d0.size))
            valid_fracs1.append(float(v1.size / d1.size))
            valid_frac_by_frame[k] = (float(v0.size / d0.size), float(v1.size / d1.size))
            depth_global_min = min(depth_global_min, float(v0.min()), float(v1.min()))
            depth_global_max = max(depth_global_max, float(v0.max()), float(v1.max()))
        invalid_px0 = [int(round((1 - v) * HEIGHT * WIDTH)) for v in valid_fracs0]
        invalid_px1 = [int(round((1 - v) * HEIGHT * WIDTH)) for v in valid_fracs1]
        summary = {
            "frames_rendered": len(frame_ids), "frame_range": [frame_ids[0], frame_ids[-1]],
            "annotators": info["annotators"],
            "depth_semantics": "distance_to_image_plane = z-depth along the camera optical +Z axis in metres (stage metersPerUnit=1); stored raw as float32 npy; PNG = uint16 depth_mm=round(z*1000)",
            "depth_valid_semantics": "valid = isfinite(depth) & depth>0. Invalid pixels are +inf (rays that hit no surface: tiny ceiling/wall slit/background); PNG stores 0 for invalid. npy keeps raw values (inf).",
            "depth_valid_frac_cam0": {"min": float(min(valid_fracs0)), "mean": float(np.mean(valid_fracs0)), "max": float(max(valid_fracs0))},
            "depth_valid_frac_cam1": {"min": float(min(valid_fracs1)), "mean": float(np.mean(valid_fracs1)), "max": float(max(valid_fracs1))},
            "invalid_pixel_count_cam0_range": [int(min(invalid_px0)), int(max(invalid_px0))],
            "invalid_pixel_count_cam1_range": [int(min(invalid_px1)), int(max(invalid_px1))],
            "invalid_pixel_bbox_union_xyxy_cam0cam1": invalid_bbox_union,
            "invalid_rgb_mean_sampled": [float(v) for v in np.array(invalid_rgb_samples).mean(axis=0)] if invalid_rgb_samples else None,
            "depth_valid_range_all_m": [depth_global_min, depth_global_max],
            "warmup_rgb_means_cam0": warmup_rgb_means,
            "rgb_vs_p0_cam0_mean_abs_diff": {"min": float(min(rgb_mad0)), "mean": float(np.mean(rgb_mad0)), "max": float(max(rgb_mad0)), "all_zero": bool(max(rgb_mad0) == 0.0)},
            "rgb_vs_p0_cam1_mean_abs_diff": {"min": float(min(rgb_mad1)), "mean": float(np.mean(rgb_mad1)), "max": float(max(rgb_mad1)), "all_zero": bool(max(rgb_mad1) == 0.0)},
            "rgb_vs_p0_cam0_psnr_db": {"min": float(min(r["psnr_db"] for r in rgb_diffs if r["side"] == "cam0")), "mean": float(np.mean([r["psnr_db"] for r in rgb_diffs if r["side"] == "cam0"]))},
            "rgb_vs_p0_cam1_psnr_db": {"min": float(min(r["psnr_db"] for r in rgb_diffs if r["side"] == "cam1")), "mean": float(np.mean([r["psnr_db"] for r in rgb_diffs if r["side"] == "cam1"]))},
            "rgb_identical_pixel_frac_min": float(min(r["identical_pixel_frac"] for r in rgb_diffs)),
            "pose_usd_vs_p0_camera_poses_max_pos_err_m": float(max(p["usd_cam_vs_p0_camera_poses_max_pos_err_m"] for p in pose_checks)),
            "pose_usd_forward_vs_p0_optical_max_err": float(max(p["usd_forward_vs_optical_fwd_max_err"] for p in pose_checks)),
            "new_render_reftime_note": "The re-opened scene has its own local timeline clock, so the NEW render's ReferenceTime is NOT the P0 timestamp and must not be used for frame timestamps. Frame k <-> P0 timestamp_ns is taken from P0 sim_meta.csv/gt.csv (row 10k). This block only audits the new clock.",
            "new_render_reftime_cam0_first_last_ns": [int(next(r["ref_ns"] for r in ref_checks if r["frame"] == frame_ids[0] and r["side"] == "cam0")), int(next(r["ref_ns"] for r in ref_checks if r["frame"] == frame_ids[-1] and r["side"] == "cam0"))],
            "new_render_reftime_step_between_frames_ns": [int(ref_checks[i + 2]["ref_ns"] - ref_checks[i]["ref_ns"]) for i in range(min(2, max(0, len(ref_checks) - 2)))],
            "new_render_reftime_cam0_cam1_equal_all": bool(all(next(r for r in ref_checks if r["frame"] == k and r["side"] == "cam0")["ref_ns"] == next(r for r in ref_checks if r["frame"] == k and r["side"] == "cam1")["ref_ns"] for k in frame_ids)),
            "new_vs_p0_reftime_diff_first_last_ns": [int(next(r["diff_ns"] for r in ref_checks if r["frame"] == frame_ids[0] and r["side"] == "cam0")), int(next(r["diff_ns"] for r in ref_checks if r["frame"] == frame_ids[-1] and r["side"] == "cam0"))],
            "radial_over_z_vs_ray_expected_median_rel_err": float(np.median(radial_checks)) if radial_checks else None,
            "radial_over_z_vs_ray_expected_max_rel_err": float(np.max(radial_checks)) if radial_checks else None,
            "floor_plane_check": {
                "frames_checked": len(floor_checks),
                "floor_hit_pixels_min_median_max": [int(min(f["floor_hit_pixels_absdiff_lt_2cm"] for f in floor_checks)),
                                                    float(np.median([f["floor_hit_pixels_absdiff_lt_2cm"] for f in floor_checks])),
                                                    int(max(f["floor_hit_pixels_absdiff_lt_2cm"] for f in floor_checks))],
                "median_abs_diff_on_floor_m_max_over_frames": float(max(f["median_abs_diff_on_floor_m"] for f in floor_checks if f["median_abs_diff_on_floor_m"] is not None)),
                "p90_abs_diff_on_floor_m_max_over_frames": float(max(f["p90_abs_diff_on_floor_m"] for f in floor_checks if f["p90_abs_diff_on_floor_m"] is not None)),
                "tile_top_pixels_absdiff_lt_2cm_min_median_max": [int(min(f["tile_top_pixels_absdiff_lt_2cm"] for f in floor_checks)), float(np.median([f["tile_top_pixels_absdiff_lt_2cm"] for f in floor_checks])), int(max(f["tile_top_pixels_absdiff_lt_2cm"] for f in floor_checks))],
                "median_abs_diff_on_tile_top_m_max_over_frames": float(max(f["median_abs_diff_on_tile_top_m"] for f in floor_checks if f["median_abs_diff_on_tile_top_m"] is not None)),
                "p90_abs_diff_on_tile_top_m_max_over_frames": float(max(f["p90_abs_diff_on_tile_top_m"] for f in floor_checks if f["p90_abs_diff_on_tile_top_m"] is not None)),
                "note": "floor geometry: base slab top z=0, checker tiles top z=0.005, yellow marks top z=0.0085. Residual vs z=0 plane is ~1-1.7cm at far floor because the visible floor is 5-8.5mm above z=0; residual vs tile-top plane is smaller. No pixel is behind the z=0 plane (violations=0).",
                "violations_depth_beyond_floor_total": int(sum(f["violations_depth_beyond_floor"] for f in floor_checks)),
                "not_in_front_of_floor_frac_min": float(min(f["not_in_front_of_floor_frac"] for f in floor_checks)),
            },
            "total_wall_s": round(time.perf_counter() - started, 2),
        }
        info["status"] = "COMPLETE"
        info["summary"] = summary
        info["completed_utc"] = datetime.now(timezone.utc).isoformat()
        info["scripts_sha256"] = {"render_depth_gt.py": sha256_file(Path(__file__).resolve())}
        write_json(out_dir / "depth_gt_manifest.json", info)

        # per-frame CSV
        with open(out_dir / "depth_meta.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["frame_index", "timestamp_ns", "p0_ref_time_abs_ns_cam0", "cam0_ref_time_abs_ns", "cam1_ref_time_abs_ns",
                        "cam0_depth_min_m", "cam0_depth_median_m", "cam0_depth_mean_m", "cam0_depth_max_m", "cam0_depth_valid_frac",
                        "cam1_depth_min_m", "cam1_depth_median_m", "cam1_depth_mean_m", "cam1_depth_max_m", "cam1_depth_valid_frac",
                        "cam0_rgb_mean_abs_diff_vs_p0", "cam1_rgb_mean_abs_diff_vs_p0",
                        "cam0_rgb_sha256", "cam1_rgb_sha256", "cam0_depth_npy_sha256", "cam1_depth_npy_sha256",
                        "cam0_depth_png_sha256", "cam1_depth_png_sha256",
                        "cam0_rgb_path", "cam1_rgb_path", "cam0_depth_npy_path", "cam1_depth_npy_path",
                        "cam0_depth_png_path", "cam1_depth_png_path",
                        "usd_cam_vs_p0_pose_err_m", "render_wall_s"])
        # re-open arrays for CSV stats (keeps memory low)
        with open(out_dir / "depth_meta.csv", "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            for k in frame_ids:
                d0 = np.load(out_dir / "depth_gt" / "cam0" / f"{k:06d}.npy")
                d1 = np.load(out_dir / "depth_gt" / "cam1" / f"{k:06d}.npy")
                v0 = d0[np.isfinite(d0) & (d0 > 0)]
                v1 = d1[np.isfinite(d1) & (d1 > 0)]
                vf0, vf1 = valid_frac_by_frame[k]
                rc0 = next(r for r in rgb_diffs if r["frame"] == k and r["side"] == "cam0")
                rc1 = next(r for r in rgb_diffs if r["frame"] == k and r["side"] == "cam1")
                ref0 = next(r for r in ref_checks if r["frame"] == k and r["side"] == "cam0")
                ref1 = next(r for r in ref_checks if r["frame"] == k and r["side"] == "cam1")
                pc = next(p for p in pose_checks if p["frame"] == k)
                meta = p0_meta[k]
                w.writerow([k, meta["timestamp_ns"], meta["ref_time_abs_ns"], ref0["ref_ns"], ref1["ref_ns"],
                            f"{v0.min():.6f}", f"{np.median(v0):.6f}", f"{v0.mean():.6f}", f"{v0.max():.6f}", f"{vf0:.6f}",
                            f"{v1.min():.6f}", f"{np.median(v1):.6f}", f"{v1.mean():.6f}", f"{v1.max():.6f}", f"{vf1:.6f}",
                            f"{rc0['mean_abs_diff']:.6f}", f"{rc1['mean_abs_diff']:.6f}",
                            sha256_file(out_dir / "rgb" / "cam0" / f"{k:06d}.png"), sha256_file(out_dir / "rgb" / "cam1" / f"{k:06d}.png"),
                            sha256_file(out_dir / "depth_gt" / "cam0" / f"{k:06d}.npy"), sha256_file(out_dir / "depth_gt" / "cam1" / f"{k:06d}.npy"),
                            sha256_file(out_dir / "depth_png" / "cam0" / f"{k:06d}.png"), sha256_file(out_dir / "depth_png" / "cam1" / f"{k:06d}.png"),
                            f"rgb/cam0/{k:06d}.png", f"rgb/cam1/{k:06d}.png", f"depth_gt/cam0/{k:06d}.npy", f"depth_gt/cam1/{k:06d}.npy",
                            f"depth_png/cam0/{k:06d}.png", f"depth_png/cam1/{k:06d}.png",
                            f"{pc['usd_cam_vs_p0_camera_poses_max_pos_err_m']:.9f}", f"{wall_by_frame[k]:.3f}"])
        log("DEPTH SUMMARY " + json.dumps(summary, ensure_ascii=False))
        ok = True
    except BaseException:
        traceback.print_exc()
        info.update({"status": "FAILED", "completed_utc": datetime.now(timezone.utc).isoformat(),
                     "total_wall_s": round(time.perf_counter() - started, 2), "traceback": traceback.format_exc()})
        try:
            write_json(out_dir / "depth_gt_failure.json", info)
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
