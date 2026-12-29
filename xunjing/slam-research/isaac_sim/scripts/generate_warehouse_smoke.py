"""XJ-Sim P0 smoke dataset generator on Isaac Sim 6.2.0 (headless, RTX 5070 Ti).

Produces a minimal procedural warehouse straight-aisle scene with:
  * a rigid-body camera/IMU rig following a deterministic slow 6-DoF-ish trajectory
    (straight aisle + gentle yaw sweep; roll/pitch/Z locked)
  * two fixed-baseline RTX cameras (cam0 = left at body +Y, cam1 = right at body -Y),
    640x480 RGB, 20 Hz, authored via isaacsim.sensors.experimental.rtx.RtxCamera
    (OmniSensorAPI, tickRate=0 autotrigger) and captured with Replicator `rgb` +
    `ReferenceTime` annotators
  * a PHYSICAL PhysX IMU (isaacsim.sensors.experimental.physics.IMUSensor) mounted on the
    same rigid body, read at every 200 Hz physics step
  * ground-truth body (== IMU) poses/velocities at every physics step
  * XJ-Sim export: manifest.json, calib.json, imu.csv, gt.csv, sim_meta.csv,
    cam0/*.png, cam1/*.png, camera_poses.csv, imu_extended.csv, scene.usda, sha256sums.txt

Everything is deterministic given --seed and one fixed trajectory (RK-free: physics is
stepped by exactly one 5 ms SimulationManager.step per sample; renders use
delta_time=0 and pause_timeline=True so they do NOT advance simulation time).

Run (from the isaac_sim directory):
    D:\\isaacsim\\6.2.0\\python.bat scripts\\generate_warehouse_smoke.py --out out\\warehouse_smoke_01
or through the sentinel runner (recommended; avoids telemetry pipe hangs):
    pwsh -NoProfile -File scripts\\run_isaac.ps1 -Script scripts\\generate_warehouse_smoke.py `
         -Log logs\\warehouse_smoke_01.log -TimeoutSec 300 -ScriptArg '--out','out\\warehouse_smoke_01'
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

DT = 1.0 / 200.0
CAM_FPS = 20
STEPS_PER_FRAME = 10
N_FRAMES = 100
DURATION_S = N_FRAMES * STEPS_PER_FRAME * DT  # 5.0 s
V_CRUISE = 0.42
W_SWEEP = 0.14
BODY_Z = 0.55
CAM_LOCAL_X = 0.22
CAM_LOCAL_Z = 0.50
BASELINE = 0.12
CAM_HALF = BASELINE / 2.0
FOCAL = 18.0
HAPERTURE = 24.0
VAPERTURE = 18.0
WIDTH = 640
HEIGHT = 480
SEED = 20261227
# Quaternion (wxyz) mapping the USD camera local frame (RUB: +X right, +Y up, -Z view direction)
# to the body FLU frame, i.e. R_BS_usd = R(q_usd). USD cameras look down local -Z, so this makes
# the camera look along body +X with up = body +Z.
Q_USD_TO_BODY = (0.5, 0.5, -0.5, -0.5)
# OpenCV optical frame (RDF: +X right, +Y down, +Z forward) -> body FLU. This is the calibration
# convention used by calib.json T_BS, camera_poses.csv and any downstream OpenCV SLAM code:
# R_BS_optical = R_BS_usd @ diag(1, -1, -1), q_optical = q_usd * (w=0, x=1, y=0, z=0).
Q_BS = (0.5, -0.5, 0.5, -0.5)
T_BS = {
    "cam0": (CAM_LOCAL_X, +CAM_HALF, CAM_LOCAL_Z),  # left camera
    "cam1": (CAM_LOCAL_X, -CAM_HALF, CAM_LOCAL_Z),  # right camera
}


# --------------------------------------------------------------------------- math helpers
def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def quat_wxyz_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_to_yaw(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def smoothstep(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


def speed_at(t_rel: float) -> float:
    """Target forward speed (m/s) as a function of session-relative time (s)."""
    if t_rel < 0.50:
        return 0.0
    if t_rel < 1.40:
        return V_CRUISE * smoothstep((t_rel - 0.50) / 0.90)
    if t_rel < 3.50:
        return V_CRUISE
    if t_rel < 4.40:
        return V_CRUISE * (1.0 - smoothstep((t_rel - 3.50) / 0.90))
    return 0.0


def omega_at(t_rel: float) -> float:
    """Target yaw rate (rad/s): one smooth sine period during cruise (net yaw change 0)."""
    if 1.90 <= t_rel < 3.30:
        return W_SWEEP * math.sin(2.0 * math.pi * (t_rel - 1.90) / 1.40)
    return 0.0


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_json(path: Path, obj) -> None:
    path.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding="utf-8")


# --------------------------------------------------------------------------- main
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=Path("out/warehouse_smoke_01"))
    parser.add_argument("--renderer", default="RayTracedLighting")
    parser.add_argument("--subframes", type=int, default=8)
    parser.add_argument("--aa", type=int, default=0)
    parser.add_argument("--film-iso", type=float, default=500.0)
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--frames", type=int, default=N_FRAMES, help="number of stereo frames (each = 10 physics steps = 0.05 s)")
    parser.add_argument("--clean", action="store_true", help="delete previous cam0/cam1 + generated csv/json in --out before running")
    args, _unknown = parser.parse_known_args()

    out_dir: Path = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    n_frames = int(args.frames)
    n_steps = n_frames * STEPS_PER_FRAME
    duration_s = n_steps * DT
    t0_wall = time.time()
    started = time.perf_counter()
    run_info: dict = {
        "status": "RUNNING",
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "argv": sys.argv,
        "python": sys.executable,
        "out_dir": str(out_dir),
        "host": platform.node(),
        "wall_start_epoch": t0_wall,
    }

    def log(msg: str) -> None:
        print(f"[XJ-SIM {time.strftime('%H:%M:%S')}] {msg}", flush=True)

    if args.clean and out_dir.exists():
        for name in ("cam0", "cam1"):
            d = out_dir / name
            if d.is_dir():
                for p in d.glob("*.png"):
                    p.unlink()
        for name in (
            "manifest.json", "calib.json", "imu.csv", "gt.csv", "sim_meta.csv", "imu_extended.csv",
            "camera_poses.csv", "sha256sums.txt", "scene.usda", "generation_failure.json", "run_info.json",
            "validation_report.json",
        ):
            p = out_dir / name
            if p.is_file():
                p.unlink()
    (out_dir / "cam0").mkdir(exist_ok=True)
    (out_dir / "cam1").mkdir(exist_ok=True)
    write_json(out_dir / "run_info.json", run_info)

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
        log(f"SimulationApp up in {time.perf_counter() - started:.1f}s; renderer={args.renderer}")
        import carb
        import numpy as np
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from PIL import Image
        from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

        import isaacsim.core.experimental.utils.app as app_utils
        from isaacsim.core.experimental.prims import RigidPrim
        from isaacsim.core.simulation_manager import SimulationManager

        for ext in ("isaacsim.sensors.experimental.rtx", "isaacsim.sensors.experimental.physics"):
            if not app_utils.is_extension_enabled(ext):
                log(f"enable_extension({ext}) -> {app_utils.enable_extension(ext)}")
        from isaacsim.sensors.experimental.physics import IMU, IMUSensor
        from isaacsim.sensors.experimental.rtx import RtxCamera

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
        run_info["versions"] = version
        run_info["renderer"] = args.renderer
        run_info["resolution_hw"] = [HEIGHT, WIDTH]
        run_info["subframes"] = args.subframes
        run_info["anti_aliasing"] = args.aa
        run_info["film_iso"] = args.film_iso
        run_info["seed"] = args.seed
        run_info["physics_hz"] = 200
        run_info["cam_fps"] = CAM_FPS
        run_info["planned_frames"] = n_frames
        write_json(out_dir / "run_info.json", run_info)
        log("versions: " + json.dumps(version, ensure_ascii=False))

        # ------------------------------------------------------------------ render settings
        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/enabled", True)
        s.set("/rtx/post/tonemap/op", 4)  # ACES
        s.set("/rtx/post/tonemap/filmIso", args.film_iso)
        s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/aa/op", int(args.aa))
        s.set("/rtx/post/motionblur/enabled", False)
        s.set("/rtx/post/dlss/execMode", 2)

        # ------------------------------------------------------------------ stage
        ctx = omni.usd.get_context()
        ctx.new_stage()
        stage = ctx.get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        rng = np.random.default_rng(args.seed)

        def matte(path, rgb, rough=0.9):
            mat = UsdShade.Material.Define(stage, path)
            sh = UsdShade.Shader.Define(stage, path + "/Surface")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(rgb)
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
            sh.CreateOutput("surface", Sdf.ValueTypeNames.Token)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            return mat

        def box(path, center, size, rgb, material=None):
            cube = UsdGeom.Cube.Define(stage, path)
            cube.CreateSizeAttr(1.0)
            cube.AddTranslateOp().Set(Gf.Vec3d(*center))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
            cube.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
            if material is not None:
                UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
            return cube

        M = "/World/Materials"
        floor_mat = matte(M + "/Floor", (0.31, 0.32, 0.34), 0.94)
        wall_mat = matte(M + "/Wall", (0.55, 0.58, 0.61), 0.92)
        ceil_mat = matte(M + "/Ceiling", (0.60, 0.62, 0.64), 0.94)
        shelf_mat = matte(M + "/Shelf", (0.58, 0.59, 0.60), 0.80)
        post_mat = matte(M + "/Post", (0.10, 0.17, 0.28), 0.65)
        beam_mat = matte(M + "/Beam", (0.88, 0.42, 0.08), 0.70)
        wood_mat = matte(M + "/Wood", (0.56, 0.40, 0.24), 0.85)
        door_mat = matte(M + "/Door", (0.10, 0.27, 0.44), 0.60)
        black_mat = matte(M + "/Black", (0.025, 0.026, 0.03), 0.85)
        white_mat = matte(M + "/White", (0.92, 0.92, 0.89), 0.75)
        yellow_mat = matte(M + "/Yellow", (0.93, 0.71, 0.10), 0.75)
        red_mat = matte(M + "/Red", (0.72, 0.12, 0.10), 0.75)

        AISLE_HALF = 1.50
        BAY_W = 1.60
        N_BAYS = 6
        X0 = 0.80
        X_END = X0 + BAY_W * N_BAYS  # 10.4
        Z_CEIL = 2.85
        Y_WALL = 2.52

        # ----- shell: floor / walls / ceiling
        box("/World/Structure/Floor", (5.0, 0.0, -0.06), (13.4, 5.5, 0.12), (0.31, 0.32, 0.34), floor_mat)
        box("/World/Structure/WallLeft", (5.0, Y_WALL, 1.40), (13.4, 0.10, 2.80), (0.55, 0.58, 0.61), wall_mat)
        box("/World/Structure/WallRight", (5.0, -Y_WALL, 1.40), (13.4, 0.10, 2.80), (0.55, 0.58, 0.61), wall_mat)
        box("/World/Structure/WallFront", (-1.60, 0.0, 1.40), (0.10, 5.2, 2.80), (0.45, 0.48, 0.51), wall_mat)
        box("/World/Structure/WallBack", (11.60, 0.0, 1.40), (0.10, 5.2, 2.80), (0.48, 0.51, 0.54), wall_mat)
        box("/World/Structure/Ceiling", (5.0, 0.0, 2.92), (13.4, 5.2, 0.10), (0.60, 0.62, 0.64), ceil_mat)

        # ----- floor checker tiles + lane markings (high-contrast SLAM-friendly texture, no external assets)
        t = 0.60
        for ix in range(18):
            cx = -0.60 + t * (ix + 0.5)
            for iy in range(5):
                cy = -1.20 + t * iy
                shade = (0.365, 0.375, 0.395) if (ix + iy) % 2 == 0 else (0.285, 0.295, 0.315)
                box(f"/World/FloorTiles/T{ix}_{iy}", (cx, cy, 0.0025), (t - 0.008, t - 0.008, 0.005), shade)
        for i in range(9):
            box(f"/World/FloorMarks/Dash{i}", (-0.05 + 1.20 * i, 0.0, 0.0065), (0.55, 0.06, 0.004), (0.93, 0.70, 0.10))
        for side, sy in (("L", 1.0), ("R", -1.0)):
            box(f"/World/FloorMarks/SideLine{side}", (4.75, sy * 1.36, 0.0065), (11.2, 0.055, 0.004), (0.93, 0.70, 0.10))
        box("/World/FloorMarks/StartStrip", (0.30, 0.0, 0.007), (0.14, 2.58, 0.004), (0.16, 0.62, 0.32))
        box("/World/FloorMarks/StopStrip", (2.25, 0.0, 0.007), (0.14, 2.58, 0.004), (0.78, 0.16, 0.12))
        for i in range(5):
            box(f"/World/FloorMarks/StartHatch{i}", (0.55 + 0.12 * i, 0.0, 0.007), (0.05, 1.3 - 0.22 * i, 0.004), (0.85, 0.85, 0.80))

        # ----- storage racks: 6 bays x 2 sides x 4 shelf levels + cartons + aisle-facing labels
        card = [
            (0.62, 0.45, 0.28), (0.70, 0.52, 0.33), (0.54, 0.39, 0.24), (0.76, 0.60, 0.40),
        ]
        accent = [
            (0.12, 0.36, 0.66), (0.20, 0.56, 0.34), (0.86, 0.70, 0.16), (0.80, 0.24, 0.15),
            (0.68, 0.30, 0.58), (0.90, 0.90, 0.87), (0.10, 0.55, 0.60), (0.93, 0.48, 0.10),
        ]
        shelf_z = [0.26, 0.86, 1.46, 1.96]  # centers; thickness 0.04 -> tops 0.28/0.88/1.48/1.98
        shelf_top = [z + 0.02 for z in shelf_z]
        carton_count = 0
        label_count = 0

        def add_carton_shelf(path, cx, cy, bottom_z, w, d, h, rgb_choice):
            nonlocal carton_count, label_count
            box(path, (cx, cy, bottom_z + h / 2.0), (w, d, h), rgb_choice)
            carton_count += 1
            # high-contrast label plate on the aisle-facing face of ~70% of cartons
            if rng.random() < 0.72:
                lw = float(rng.uniform(0.10, min(0.24, w * 0.55)))
                lh = float(rng.uniform(0.06, min(0.14, h * 0.42)))
                lx = cx + float(rng.uniform(-0.08, 0.08))
                lz = bottom_z + h * float(rng.uniform(0.42, 0.62))
                face_y = cy - (1.0 if cy > 0 else -1.0) * (d / 2.0 + 0.003)
                lrgb = [(0.94, 0.94, 0.90), (0.06, 0.06, 0.07), (0.95, 0.76, 0.12), (0.78, 0.14, 0.10)][int(rng.integers(0, 4))]
                box(path + "_L", (lx, face_y, lz), (lw, 0.006, lh), lrgb)
                label_count += 1

        for side, sy in (("L", 1.0), ("R", -1.0)):
            y_in = AISLE_HALF * sy
            y_out = 2.38 * sy
            for ip in range(N_BAYS + 1):
                xp = X0 + BAY_W * ip
                box(f"/World/Racks/{side}/PostFront{ip}", (xp, y_in, 1.10), (0.07, 0.07, 2.20), (0.10, 0.17, 0.28), post_mat)
                box(f"/World/Racks/{side}/PostRear{ip}", (xp, y_out, 1.10), (0.07, 0.07, 2.20), (0.10, 0.17, 0.28), post_mat)
            for ib in range(N_BAYS):
                xc = X0 + BAY_W * (ib + 0.5)
                for iz, zc in enumerate(shelf_z):
                    box(f"/World/Racks/{side}/Beam{ib}_{iz}", (xc, y_in - sy * 0.015, zc - 0.055),
                        (BAY_W - 0.08, 0.065, 0.075), (0.88, 0.42, 0.08), beam_mat)
                    box(f"/World/Racks/{side}/Board{ib}_{iz}", (xc, (AISLE_HALF + 2.38) / 2.0 * sy, zc),
                        (BAY_W - 0.09, 0.82, 0.04), (0.58, 0.59, 0.60), shelf_mat)
                    # 1-2 cartons on each shelf slot
                    two = rng.random() < 0.68
                    xs = [xc] if not two else [xc - 0.36, xc + 0.36]
                    for j, x_base in enumerate(xs):
                        w = float(rng.uniform(0.34, 0.56 if two else 0.72))
                        d = float(rng.uniform(0.40, 0.62))
                        h = float(rng.uniform(0.30, 0.52))
                        cx = x_base + float(rng.uniform(-0.05, 0.05))
                        cx = min(max(cx, X0 + BAY_W * ib + 0.26), X0 + BAY_W * (ib + 1) - 0.26)
                        y_abs = 1.66 + d / 2.0 + float(rng.uniform(0.0, 0.26))
                        cy = sy * y_abs
                        col = card[int(rng.integers(0, len(card)))] if rng.random() < 0.62 else accent[int(rng.integers(0, len(accent)))]
                        add_carton_shelf(f"/World/Racks/{side}/Carton{ib}_{iz}_{j}", cx, cy, shelf_top[iz], w, d, h, col)

        # ----- floor pallets + stacked cartons near the aisle edges (kept clear of the robot path)
        pallets = [(1.95, 1.0), (4.60, -1.0), (6.20, 1.0), (8.00, -1.0), (9.30, 1.0)]
        for pi, (px, sy) in enumerate(pallets):
            py = sy * 1.02
            box(f"/World/Pallets/P{pi}", (px, py, 0.045), (0.86, 0.72, 0.09), (0.56, 0.40, 0.24), wood_mat)
            for layer in range(2 if pi in (0, 3) else 1):
                for j, (dx, dy, w, d, h) in enumerate(
                    ((-0.19, 0.0, 0.38, 0.52, 0.36), (0.20, 0.05, 0.40, 0.48, 0.34))
                ):
                    cx = px + dx + float(rng.uniform(-0.02, 0.02))
                    cy = py + dy * sy
                    bz = 0.09 + 0.36 * layer
                    col = accent[int(rng.integers(0, len(accent)))] if rng.random() < 0.55 else card[int(rng.integers(0, len(card)))]
                    box(f"/World/Pallets/P{pi}_Carton{layer}_{j}", (cx, cy, bz + h / 2.0), (w, d, h), col)
                    carton_count += 1

        # ----- end-of-aisle roller door + hazard columns + sign board
        box("/World/EndDoor/Panel", (11.52, 0.0, 1.13), (0.07, 2.30, 2.06), (0.10, 0.27, 0.44), door_mat)
        for i in range(9):
            box(f"/World/EndDoor/Slat{i}", (11.48, 0.0, 0.22 + 0.225 * i), (0.035, 2.26, 0.040), (0.17, 0.38, 0.57))
        for side, sy in (("L", 1.0), ("R", -1.0)):
            for i in range(8):
                c = (0.93, 0.71, 0.10) if i % 2 == 0 else (0.04, 0.04, 0.05)
                box(f"/World/EndDoor/Hazard{side}{i}", (11.49, sy * 1.36, 0.16 + 0.27 * i), (0.06, 0.24, 0.27), c)
        box("/World/EndDoor/SignBoard", (11.48, 0.0, 2.48), (0.06, 2.10, 0.32), (0.92, 0.92, 0.89), white_mat)
        for i, c in enumerate(((0.75, 0.13, 0.10), (0.10, 0.28, 0.46), (0.75, 0.13, 0.10), (0.10, 0.28, 0.46))):
            box(f"/World/EndDoor/SignBlock{i}", (11.44, -0.63 + 0.42 * i, 2.48), (0.03, 0.30, 0.20), c)

        # ----- hanging aisle signs + ceiling light panels
        for si, sx in enumerate((4.30, 7.10, 9.60)):
            box(f"/World/Signs/Sign{si}", (sx, 0.0, 2.28), (0.045, 0.98, 0.27), (0.94, 0.75, 0.10), yellow_mat)
            for j, c in enumerate(((0.05, 0.05, 0.06), (0.05, 0.05, 0.06), (0.80, 0.14, 0.10))):
                box(f"/World/Signs/Sign{si}_Block{j}", (sx - 0.026, -0.32 + 0.31 * j, 2.28), (0.008, 0.20, 0.15), c)
            for side, sy in (("L", 1.0), ("R", -1.0)):
                box(f"/World/Signs/Sign{si}_Rod{side}", (sx, sy * 0.36, 2.60), (0.015, 0.015, 0.42), (0.10, 0.10, 0.11))
        box("/World/Signs/StartBanner", (0.20, 0.0, 2.28), (0.045, 1.9, 0.28), (0.10, 0.28, 0.48), door_mat)
        for j in range(5):
            box(f"/World/Signs/StartBanner_Stripe{j}", (0.174, -0.66 + 0.33 * j, 2.28), (0.01, 0.16, 0.16), (0.94, 0.94, 0.90), white_mat)

        # ----- lights: dome/sun fill + 6 ceiling lamps + 12 low aisle fill lamps + visible ceiling panels
        # The closed ceiling blocks most dome/sun light, so the aisle is lit mainly by interior
        # SphereLights (9000 in the first attempt gave mean RGB ~13.5 -> underexposed; raised here).
        dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
        dome.CreateIntensityAttr(900.0)
        sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
        sun.CreateIntensityAttr(1400.0)
        UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-55.0, 15.0, 0.0))
        for li, lx in enumerate((0.9, 2.7, 4.5, 6.3, 8.1, 9.9)):
            lamp = UsdLux.SphereLight.Define(stage, f"/World/Lights/Lamp{li}")
            lamp.CreateRadiusAttr(0.11)
            lamp.CreateIntensityAttr(42000.0)
            lamp.CreateColorAttr(Gf.Vec3f(1.0, 0.95, 0.86))
            lamp.AddTranslateOp().Set(Gf.Vec3d(lx, 0.0, 2.50))
            box(f"/World/Lights/Panel{li}", (lx, 0.0, 2.845), (1.00, 0.28, 0.025), (1.0, 0.96, 0.86))
        for fi, fx in enumerate((1.3, 3.0, 4.7, 6.4, 8.1, 9.8)):
            for side, sy in (("L", 1.0), ("R", -1.0)):
                fill = UsdLux.SphereLight.Define(stage, f"/World/Lights/Fill{fi}_{side}")
                fill.CreateRadiusAttr(0.06)
                fill.CreateIntensityAttr(5200.0)
                fill.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.90))
                fill.AddTranslateOp().Set(Gf.Vec3d(fx, sy * 1.12, 1.85))

        log(f"warehouse scene built: cartons={carton_count}, labels={label_count}")

        # ------------------------------------------------------------------ rig: rigid body + cameras + physical IMU
        rig = UsdGeom.Xform.Define(stage, "/World/Rig")
        rig.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, BODY_Z))
        rig.AddOrientOp().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        rig_prim = rig.GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(rig_prim)
        UsdPhysics.MassAPI.Apply(rig_prim).CreateMassAttr(20.0)
        pb = PhysxSchema.PhysxRigidBodyAPI.Apply(rig_prim)
        pb.CreateLockedPosAxisAttr(4)  # lock world Z (bit 4); X/Y free
        pb.CreateLockedRotAxisAttr(3)  # lock roll/pitch (bits 1|2); yaw free
        pb.CreateLinearDampingAttr(0.0)
        pb.CreateAngularDampingAttr(0.0)
        pb.CreateSleepThresholdAttr(0.0)
        pb.CreateDisableGravityAttr(False)
        chassis = box("/World/Rig/Chassis", (0.0, 0.0, -0.02), (0.34, 0.22, 0.10), (0.04, 0.07, 0.11))
        UsdPhysics.CollisionAPI.Apply(chassis.GetPrim())
        box("/World/Rig/Mast", (0.10, 0.0, 0.20), (0.045, 0.045, 0.36), (0.08, 0.10, 0.13))
        box("/World/Rig/CameraBar", (0.21, 0.0, 0.435), (0.06, 0.20, 0.035), (0.08, 0.10, 0.13))
        for side, sy in (("cam0", 1.0), ("cam1", -1.0)):
            box(f"/World/Rig/{side}_Housing", (0.185, sy * CAM_HALF, CAM_LOCAL_Z), (0.055, 0.052, 0.048), (0.05, 0.06, 0.08))

        cam_paths = {}
        camera_checks = {}
        for side, sy in (("cam0", 1.0), ("cam1", -1.0)):
            path = f"/World/Rig/{side}"
            c = RtxCamera(path, tick_rate=0.0)
            c.set_local_poses(
                translations=[[CAM_LOCAL_X, sy * CAM_HALF, CAM_LOCAL_Z]],
                orientations=[[Q_USD_TO_BODY[0], Q_USD_TO_BODY[1], Q_USD_TO_BODY[2], Q_USD_TO_BODY[3]]],
            )
            cam_usd = UsdGeom.Camera(stage.GetPrimAtPath(path))
            cam_usd.GetFocalLengthAttr().Set(FOCAL)
            cam_usd.GetHorizontalApertureAttr().Set(HAPERTURE)
            cam_usd.GetVerticalApertureAttr().Set(VAPERTURE)
            cam_usd.GetClippingRangeAttr().Set(Gf.Vec2f(0.03, 100.0))
            cam_paths[side] = path
            mat = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(path))
            cam_pos = mat.ExtractTranslation()
            fwd = mat.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))
            up = mat.TransformDir(Gf.Vec3d(0.0, 1.0, 0.0))
            camera_checks[side] = {
                "world_pos_build": [float(cam_pos[0]), float(cam_pos[1]), float(cam_pos[2])],
                "forward": [float(fwd[0]), float(fwd[1]), float(fwd[2])],
                "up": [float(up[0]), float(up[1]), float(up[2])],
                "focal_length": float(cam_usd.GetFocalLengthAttr().Get()),
                "horizontal_aperture": float(cam_usd.GetHorizontalApertureAttr().Get()),
                "vertical_aperture": float(cam_usd.GetVerticalApertureAttr().Get()),
                "clipping_range": [float(x) for x in cam_usd.GetClippingRangeAttr().Get()],
            }

        imu = IMU.create(
            "/World/Rig/imu",
            translations=[[0.0, 0.0, 0.0]],
            orientations=[[1.0, 0.0, 0.0, 0.0]],
            linear_acceleration_filter_size=1,
            angular_velocity_filter_size=1,
            orientation_filter_size=1,
        )
        imu_sensor = IMUSensor(imu)
        log("rig + RtxCamera x2 + physical IMU created")

        # ------------------------------------------------------------------ render products (Replicator rgb + ReferenceTime)
        streams = {}
        for side, path in cam_paths.items():
            rp = rep.create.render_product(path, (WIDTH, HEIGHT), name="XJSim_" + side)
            rgb_a = rep.annotators.get("rgb")
            clk_a = rep.annotators.get("ReferenceTime")
            rgb_a.attach(rp)
            clk_a.attach(rp)
            streams[side] = {"rp": rp, "rgb": rgb_a, "clock": clk_a}
        rep.orchestrator.set_capture_on_play(False)

        # ------------------------------------------------------------------ physics start / warm-up
        SimulationManager.setup_simulation(dt=DT, device="cpu")
        rigid = RigidPrim("/World/Rig")
        app_utils.play(commit=True)
        for _ in range(5):
            app.update()
        warmup_caps = []
        for wi in range(6):
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
            t_before = float(SimulationManager.get_simulation_time())
            warmup_caps.append({"i": wi, "sim_time_s": t_before})
        t0_abs = float(SimulationManager.get_simulation_time())
        log(f"warmup done: physics auto-stepped to t0={t0_abs:.6f}s; starting deterministic session")

        # ------------------------------------------------------------------ readers
        def read_pose():
            pos_w, quat_w = rigid.get_world_poses()
            pos = pos_w.numpy()[0].astype(float).tolist()
            quat = quat_w.numpy()[0].astype(float).tolist()
            lv, av = rigid.get_velocities()
            lin = lv.numpy()[0].astype(float).tolist()
            ang = av.numpy()[0].astype(float).tolist()
            return pos, quat, lin, ang

        def read_imu_raw():
            r = imu_sensor.get_sensor_reading(read_gravity=True)
            return {
                "valid": bool(r.is_valid),
                "time": float(r.time),
                "acc": [float(r.linear_acceleration_x), float(r.linear_acceleration_y), float(r.linear_acceleration_z)],
                "gyro": [float(r.angular_velocity_x), float(r.angular_velocity_y), float(r.angular_velocity_z)],
                "quat_wxyz": [float(r.orientation_w), float(r.orientation_x), float(r.orientation_y), float(r.orientation_z)],
            }

        def read_cam_world():
            cache = UsdGeom.XformCache(Usd.TimeCode.Default())
            out = {}
            for side, path in cam_paths.items():
                mat = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))
                p = mat.ExtractTranslation()
                out[side] = [float(p[0]), float(p[1]), float(p[2])]
            return out

        gt_rows = []       # dicts: ts_ns, t_abs, pos, quat(wxyz), lin, ang
        imu_rows = []      # dicts: ts_ns, t_abs, imu dict
        cam_rows = []      # dicts per frame
        ref_ns_both = []
        ref_time_abs_diffs = []
        imu_time_diffs = []

        def record_gt(ts_ns: int, t_abs: float):
            pos, quat, lin, ang = read_pose()
            gt_rows.append({"ts_ns": int(ts_ns), "t_abs": float(t_abs), "pos": pos, "quat": quat, "lin": lin, "ang": ang})
            return gt_rows[-1]

        def record_imu(ts_ns: int, t_abs: float):
            im = read_imu_raw()
            if not im["valid"]:
                raise RuntimeError(f"physical IMU reading invalid at step ts={ts_ns}")
            imu_time_diffs.append(abs(im["time"] - t_abs))
            imu_rows.append({"ts_ns": int(ts_ns), "t_abs": float(t_abs), "imu": im})
            return imu_rows[-1]

        record_gt(0, t0_abs)
        record_imu(0, t0_abs)

        def capture_frame(k: int):
            nonlocal ref_ns_both, ref_time_abs_diffs
            t_abs_now = float(SimulationManager.get_simulation_time())
            expected_abs = t0_abs + k * (STEPS_PER_FRAME * DT)
            if abs(t_abs_now - expected_abs) > 1e-5:
                raise RuntimeError(f"frame {k}: sim clock {t_abs_now} != expected {expected_abs}")
            wall0 = time.perf_counter()
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
            wall = time.perf_counter() - wall0
            t_after = float(SimulationManager.get_simulation_time())
            if abs(t_after - t_abs_now) > 1e-9:
                raise RuntimeError(f"frame {k}: render advanced sim clock {t_abs_now}->{t_after}")
            stats = {}
            refs = {}
            for side in ("cam0", "cam1"):
                st = streams[side]
                raw = np.asarray(st["rgb"].get_data())
                clk = st["clock"].get_data()
                if raw.ndim != 3 or raw.shape[:2] != (HEIGHT, WIDTH):
                    raise RuntimeError(f"frame {k} {side}: unexpected rgb shape {raw.shape}")
                img = np.ascontiguousarray(raw[:, :, :3])
                num = int(clk.get("referenceTimeNumerator", 0))
                den = int(clk.get("referenceTimeDenominator", 0))
                if den <= 0:
                    raise RuntimeError(f"frame {k} {side}: ReferenceTime missing: {clk}")
                ref_ns_abs = int(round(num * 1e9 / den))
                refs[side] = {"num": num, "den": den, "abs_ns": ref_ns_abs}
                fn = f"{k:06d}.png"
                path = out_dir / side / fn
                Image.fromarray(img).save(path, compress_level=4)
                stats[side] = {
                    "sha256": sha256_file(path),
                    "bytes": path.stat().st_size,
                    "mean": float(img.mean()),
                    "std": float(img.std()),
                    "min": int(img.min()),
                    "max": int(img.max()),
                    "nonblack_frac": float((img.max(axis=2) > 8).mean()),
                    "unique_colors_approx": int(len(np.unique(img.reshape(-1, 3), axis=0))),
                }
            if refs["cam0"]["abs_ns"] != refs["cam1"]["abs_ns"]:
                raise RuntimeError(f"frame {k}: stereo ReferenceTime mismatch {refs}")
            expected_abs_ns = int(round(expected_abs * 1e9))
            ref_diff = abs(refs["cam0"]["abs_ns"] - expected_abs_ns)
            ref_time_abs_diffs.append(ref_diff)
            if ref_diff > 2_000_000:
                raise RuntimeError(f"frame {k}: ReferenceTime {refs['cam0']['abs_ns']} differs from sim clock {expected_abs_ns} by {ref_diff} ns")
            ref_ns_both.append(refs["cam0"]["abs_ns"])
            usd_cams = read_cam_world()
            ts_ns = int(gt_rows[k * STEPS_PER_FRAME]["ts_ns"])
            row = {
                "frame_index": k,
                "timestamp_ns": ts_ns,
                "sim_time_abs_s": t_abs_now,
                "ref_time_abs_ns": refs["cam0"]["abs_ns"],
                "ref_time_num": refs["cam0"]["num"],
                "ref_time_den": refs["cam0"]["den"],
                "gt_row": k * STEPS_PER_FRAME,
                "imu_row": k * STEPS_PER_FRAME,
                "wall_render_s": wall,
                "cam0_file": f"cam0/{k:06d}.png",
                "cam1_file": f"cam1/{k:06d}.png",
                "cam0": stats["cam0"],
                "cam1": stats["cam1"],
                "usd_cam0_pos": usd_cams["cam0"],
                "usd_cam1_pos": usd_cams["cam1"],
            }
            cam_rows.append(row)
            return row

        # ------------------------------------------------------------------ deterministic session
        step_i = 0
        for k in range(n_frames):
            cap = capture_frame(k)
            if k % 10 == 0 or k == n_frames - 1:
                log(f"frame {k:3d}/{n_frames} ts={cap['timestamp_ns']/1e6:.0f}ms mean0={cap['cam0']['mean']:.1f} "
                    f"mean1={cap['cam1']['mean']:.1f} wall={cap['wall_render_s']:.3f}s")
            for _ in range(STEPS_PER_FRAME):
                step_i += 1
                t_target_rel = step_i * DT
                t_expect = t0_abs + t_target_rel
                t_now = float(SimulationManager.get_simulation_time())
                if abs(t_now - (t0_abs + (step_i - 1) * DT)) > 1e-5:
                    raise RuntimeError(f"step {step_i}: unexpected sim time {t_now} before step")
                pos, quat, _lin, _ang = read_pose()
                yaw = quat_to_yaw(quat)
                v = speed_at(t_target_rel)
                w = omega_at(t_target_rel)
                rigid.set_velocities(
                    linear_velocities=[[v * math.cos(yaw), v * math.sin(yaw), 0.0]],
                    angular_velocities=[[0.0, 0.0, w]],
                )
                SimulationManager.step(steps=1)
                t_after = float(SimulationManager.get_simulation_time())
                if abs(t_after - t_expect) > 1e-5:
                    raise RuntimeError(f"step {step_i}: sim time {t_after} != expected {t_expect}")
                ts_ns = int(round(t_target_rel * 1e9))
                record_gt(ts_ns, t_after)
                record_imu(ts_ns, t_after)

        # ------------------------------------------------------------------ finalize data tables
        if len(gt_rows) != n_steps + 1 or len(imu_rows) != n_steps + 1:
            raise RuntimeError(f"row count mismatch: gt={len(gt_rows)} imu={len(imu_rows)} expected={n_steps + 1}")
        if len(cam_rows) != n_frames:
            raise RuntimeError(f"cam frame count {len(cam_rows)} != {n_frames}")

        def compute_cam_pose(pos_w, quat_w, t_bs):
            Rwb = quat_wxyz_to_R(quat_w)
            t_wc = [sum(Rwb[i][j] * t_bs[j] for j in range(3)) + pos_w[i] for i in range(3)]
            q_wc = quat_wxyz_mul(quat_w, Q_BS)
            return t_wc, q_wc

        # derived per-frame camera GT poses
        cam_pose_rows = []
        for cr in cam_rows:
            g = gt_rows[cr["gt_row"]]
            t0c, q0c = compute_cam_pose(g["pos"], g["quat"], T_BS["cam0"])
            t1c, q1c = compute_cam_pose(g["pos"], g["quat"], T_BS["cam1"])
            cam_pose_rows.append({"frame_index": cr["frame_index"], "timestamp_ns": cr["timestamp_ns"],
                                  "cam0_pos": t0c, "cam0_quat": q0c, "cam1_pos": t1c, "cam1_quat": q1c})

        # camera extrinsics vs rendered USD camera world position (should be < 1e-4 m)
        usd_extr_err = 0.0
        for cr, cp in zip(cam_rows, cam_pose_rows):
            for side in ("cam0", "cam1"):
                u = cr[f"usd_{side}_pos"]
                c = cp[f"{side}_pos"]
                usd_extr_err = max(usd_extr_err, math.sqrt(sum((u[i] - c[i]) ** 2 for i in range(3))))

        # IMU orientation vs GT body quaternion
        ori_err_deg = 0.0
        for g, imu_r in zip(gt_rows, imu_rows):
            qg = g["quat"]
            qi = imu_r["imu"]["quat_wxyz"]
            dot = abs(sum(qg[i] * qi[i] for i in range(4)))
            dot = min(1.0, max(-1.0, dot))
            ori_err_deg = max(ori_err_deg, math.degrees(2.0 * math.acos(dot)))

        # ------------------------------------------------------------------ write CSVs
        with open(out_dir / "gt.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "vx", "vy", "vz"])
            for g in gt_rows:
                w.writerow([g["ts_ns"]] + [f"{x:.9f}" for x in g["pos"]] +
                           [f"{x:.9f}" for x in (g["quat"][1], g["quat"][2], g["quat"][3], g["quat"][0])] +
                           [f"{x:.6f}" for x in g["lin"]])
        with open(out_dir / "imu.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ns", "gx", "gy", "gz", "ax", "ay", "az"])
            for r in imu_rows:
                im = r["imu"]
                w.writerow([r["ts_ns"]] + [f"{x:.9f}" for x in im["gyro"]] + [f"{x:.9f}" for x in im["acc"]])
        with open(out_dir / "imu_extended.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["timestamp_ns", "qw", "qx", "qy", "qz", "sim_time_abs_s", "reading_time_abs_s"])
            for r in imu_rows:
                q = r["imu"]["quat_wxyz"]
                w.writerow([r["ts_ns"], f"{q[0]:.9f}", f"{q[1]:.9f}", f"{q[2]:.9f}", f"{q[3]:.9f}",
                            f"{r['t_abs']:.9f}", f"{r['imu']['time']:.9f}"])
        with open(out_dir / "camera_poses.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["frame_index", "timestamp_ns",
                        "cam0_tx", "cam0_ty", "cam0_tz", "cam0_qx", "cam0_qy", "cam0_qz", "cam0_qw",
                        "cam1_tx", "cam1_ty", "cam1_tz", "cam1_qx", "cam1_qy", "cam1_qz", "cam1_qw"])
            for cp in cam_pose_rows:
                w.writerow([cp["frame_index"], cp["timestamp_ns"]] +
                           [f"{x:.9f}" for x in cp["cam0_pos"]] +
                           [f"{x:.9f}" for x in (cp["cam0_quat"][1], cp["cam0_quat"][2], cp["cam0_quat"][3], cp["cam0_quat"][0])] +
                           [f"{x:.9f}" for x in cp["cam1_pos"]] +
                           [f"{x:.9f}" for x in (cp["cam1_quat"][1], cp["cam1_quat"][2], cp["cam1_quat"][3], cp["cam1_quat"][0])])
        with open(out_dir / "sim_meta.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["frame_index", "timestamp_ns", "sim_time_abs_s", "ref_time_abs_ns", "ref_time_num", "ref_time_den",
                        "gt_row", "imu_row", "wall_render_s", "cam0_file", "cam1_file",
                        "cam0_mean", "cam0_std", "cam0_min", "cam0_max", "cam0_nonblack_frac", "cam0_bytes", "cam0_sha256",
                        "cam1_mean", "cam1_std", "cam1_min", "cam1_max", "cam1_nonblack_frac", "cam1_bytes", "cam1_sha256",
                        "usd_cam0_x", "usd_cam0_y", "usd_cam0_z", "usd_cam1_x", "usd_cam1_y", "usd_cam1_z"])
            for cr in cam_rows:
                a, b = cr["cam0"], cr["cam1"]
                w.writerow([cr["frame_index"], cr["timestamp_ns"], f"{cr['sim_time_abs_s']:.9f}", cr["ref_time_abs_ns"],
                            cr["ref_time_num"], cr["ref_time_den"], cr["gt_row"], cr["imu_row"], f"{cr['wall_render_s']:.4f}",
                            cr["cam0_file"], cr["cam1_file"],
                            f"{a['mean']:.4f}", f"{a['std']:.4f}", a["min"], a["max"], f"{a['nonblack_frac']:.6f}", a["bytes"], a["sha256"],
                            f"{b['mean']:.4f}", f"{b['std']:.4f}", b["min"], b["max"], f"{b['nonblack_frac']:.6f}", b["bytes"], b["sha256"]] +
                           [f"{x:.9f}" for x in cr["usd_cam0_pos"]] + [f"{x:.9f}" for x in cr["usd_cam1_pos"]])

        # ------------------------------------------------------------------ calib.json
        fx = WIDTH * FOCAL / HAPERTURE
        fy = HEIGHT * FOCAL / VAPERTURE
        cx = WIDTH / 2.0
        cy = HEIGHT / 2.0
        R_bs = quat_wxyz_to_R(Q_BS)
        calib = {
            "schema": "xj-sim/calib/0.1",
            "dataset": "warehouse_smoke_01",
            "units": {"length": "meter", "angle": "radian", "time": "second (timestamps in ns integers)", "acceleration": "m/s^2", "angular_velocity": "rad/s"},
            "conventions": {
                "world": "right-handed, Z-up; +X = initial forward along aisle, +Y = left, +Z = up (ENU-like; origin at initial rig XY on the floor plane)",
                "body": "FLU: +X forward, +Y left, +Z up; body frame coincides with IMU frame (identity extrinsic)",
                "camera_optical": "OpenCV pinhole RDF: +X right, +Y down, +Z forward; no distortion. NOTE: USD camera prims use RUB local frame (+X right, +Y up, -Z view direction). T_BS, camera_poses.csv and K below are all in the OpenCV RDF optical frame; R_BS_optical = R_BS_usd @ diag(1,-1,-1).",
                "quaternion_storage": "wxyz in calib.json and camera_poses.csv; gt.csv stores qx,qy,qz,qw in that column order",
                "T_BS_definition": "p_B = R_BS * p_S + t_BS (sensor -> body); p_S is in the OpenCV RDF camera optical frame. Camera optical world pose: T_WC = T_WB * T_BS. USD camera local orientation (RUB, before diag(1,-1,-1) flip) is recorded as usd_camera_local_q_wxyz.",
                "stereo_disparity_sign": "cam0 is left (+Y) and cam1 is right (-Y); for a point in front of the rig x_cam0 > x_cam1 and disparity u0-u1 > 0",
                "gravity_world_mps2": [0.0, 0.0, -9.80665],
            },
            "camera": {
                "model": "pinhole_ideal_no_distortion",
                "resolution": {"width": WIDTH, "height": HEIGHT},
                "sensor": "RtxCamera (isaacsim.sensors.experimental.rtx), OmniSensorAPI tickRate=0 autotrigger; USD focalLength=18.0, horizontalAperture=24.0, verticalAperture=18.0, metersPerUnit=1",
                "focal_length_usd": FOCAL,
                "horizontal_aperture_usd": HAPERTURE,
                "vertical_aperture_usd": VAPERTURE,
                "intrinsics_note": "nominal values derived from USD focal length / aperture; principal point assumed W/2,H/2; RTX half-pixel convention not empirically calibrated",
                "K": [[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]],
                "fx": fx, "fy": fy, "cx": cx, "cy": cy,
                "distortion_model": "none",
                "D": [0.0, 0.0, 0.0, 0.0, 0.0],
                "baseline_m": BASELINE,
                "camera_rate_hz": CAM_FPS,
                "frame_interval_ns": int(round(1e9 / CAM_FPS)),
                "shutter": "global (RTX frame snapshot); no motion blur setting",
                "usd_camera_local_q_wxyz": list(Q_USD_TO_BODY),
                "cam0": {"role": "left", "T_BS": {"R": R_bs, "t": list(T_BS["cam0"]), "q_wxyz": list(Q_BS), "T_4x4_row_major": [R_bs[0] + [T_BS["cam0"][0]], R_bs[1] + [T_BS["cam0"][1]], R_bs[2] + [T_BS["cam0"][2]], [0.0, 0.0, 0.0, 1.0]]}},
                "cam1": {"role": "right", "T_BS": {"R": R_bs, "t": list(T_BS["cam1"]), "q_wxyz": list(Q_BS), "T_4x4_row_major": [R_bs[0] + [T_BS["cam1"][0]], R_bs[1] + [T_BS["cam1"][1]], R_bs[2] + [T_BS["cam1"][2]], [0.0, 0.0, 0.0, 1.0]]}},
                "cam0_to_cam1_translation_body_m": [0.0, -BASELINE, 0.0],
            },
            "imu": {
                "sensor": "isaacsim.sensors.experimental.physics.IMUSensor (PhysX IMU), IMU.create('/World/Rig/imu'), filter widths 1/1/1",
                "frame": "body/IMU frame (FLU). T_BI = identity",
                "rate_hz": 200.0,
                "sample_interval_ns": 5000000,
                "timestamp_rule": "timestamp_ns = round((sim_time - t0)*1e9), shared simulation clock grid for gt.csv and imu.csv; sensor-reported reading.time audited in imu_extended.csv and manifest.audit",
                "accelerometer": {
                    "column_order": ["ax", "ay", "az"],
                    "semantics": "specific force read with get_sensor_reading(read_gravity=True): a_meas = R_WB^T * (a_W - g_W) + noise, i.e. includes gravity reaction; at rest upright ~(0,0,+9.80665) m/s^2 in IMU frame",
                    "gravity_included": True,
                    "static_reference_mps2": [0.0, 0.0, 9.80665],
                },
                "gyroscope": {"column_order": ["gx", "gy", "gz"], "semantics": "angular velocity of IMU/body relative to world, expressed in IMU frame, rad/s", "units": "rad/s"},
                "noise_model": {"injected": "none", "bias": "none (native PhysX IMU output)", "note": "no synthetic white noise/bias/random walk; P2 perturbation not applied in P0. Native numerical jitter is whatever the simulator emits; see validation_report.json."},
                "extrinsic_to_body": {"T_BI": {"R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "t": [0.0, 0.0, 0.0]}},
            },
            "time": {
                "clock": "Isaac Sim simulation clock, seconds; monotonic",
                "t0_sim_s": t0_abs,
                "t0_rule": "timestamp_ns=0 at t0_sim_s; dt=5ms; camera frames 50ms apart; camera frame k == gt/imu row index 10*k",
                "camera_imu_timeshift_s": 0.0,
                "camera_frame_timestamps": "ReferenceTime annotator numerator/denominator gives absolute sim time in seconds; verified equal for cam0/cam1 and vs SimulationManager time (see manifest.audit)",
            },
            "body_rig": {
                "mass_kg": 20.0,
                "constraints": "PhysX dynamic rigid body; world Z position locked, roll/pitch locked; X/Y and yaw free; gravity enabled; linear/angular damping 0; sleep threshold 0",
                "drive": "each 5 ms physics step: set_velocities([v*cos(yaw), v*sin(yaw), 0], [0,0,omega]) before SimulationManager.step(1); measured pose/velocity written to gt.csv",
                "motion_profile": {
                    "duration_s": duration_s,
                    "v_cruise_mps": V_CRUISE,
                    "acceleration_window_s": [0.5, 1.4],
                    "cruise_window_s": [1.4, 3.5],
                    "deceleration_window_s": [3.5, 4.4],
                    "yaw_sweep_window_s": [1.9, 3.3], "yaw_rate_amplitude_radps": W_SWEEP,
                    "path": "straight aisle + gentle yaw S-sweep (peak |yaw| ~2*W_SWEEP/(2*pi)*... <= ~3.6 deg); no commanded roll/pitch or vertical motion",
                },
            },
            "provenance": {
                "generator": "scripts/generate_warehouse_smoke.py",
                "isaac_sim_version_file": "6.2.0-rc.14+release.52805.02189a84.gl (D:\\isaacsim\\6.2.0\\VERSION)",
                "renderer": args.renderer,
                "seed": args.seed,
            },
        }
        write_json(out_dir / "calib.json", calib)

        # ------------------------------------------------------------------ stage export (best-effort)
        scene_exported = False
        try:
            stage.GetRootLayer().Export(str(out_dir / "scene.usda"))
            scene_exported = True
        except Exception as exc:  # noqa: BLE001
            log(f"scene export failed: {exc}")

        # ------------------------------------------------------------------ audit metrics
        n = n_steps
        acc = np.array([r["imu"]["acc"] for r in imu_rows], dtype=float)
        gyr = np.array([r["imu"]["gyro"] for r in imu_rows], dtype=float)
        t_abs_arr = np.array([r["t_abs"] for r in gt_rows], dtype=float)
        pos = np.array([g["pos"] for g in gt_rows], dtype=float)
        quat = np.array([g["quat"] for g in gt_rows], dtype=float)
        lin = np.array([g["lin"] for g in gt_rows], dtype=float)
        rest_mask = np.array([abs(g["ts_ns"]) <= 500_000_000 for g in gt_rows])
        audit = {
            "gt_rows": len(gt_rows),
            "imu_rows": len(imu_rows),
            "camera_frame_pairs": len(cam_rows),
            "gt_timestamp_first_last_ns": [gt_rows[0]["ts_ns"], gt_rows[-1]["ts_ns"]],
            "imu_timestamp_first_last_ns": [imu_rows[0]["ts_ns"], imu_rows[-1]["ts_ns"]],
            "camera_timestamp_first_last_ns": [cam_rows[0]["timestamp_ns"], cam_rows[-1]["timestamp_ns"]],
            "dt_ns_all_equal": bool(all(gt_rows[i + 1]["ts_ns"] - gt_rows[i]["ts_ns"] == 5_000_000 for i in range(len(gt_rows) - 1))),
            "imu_sensor_time_minus_sim_time_max_abs_s": float(max(imu_time_diffs)),
            "camera_reftime_minus_sim_time_max_abs_ns": int(max(ref_time_abs_diffs)),
            "camera_stereo_reftime_equal_all_frames": bool(len(set(ref_ns_both)) == len(ref_ns_both) and all(
                cr["timestamp_ns"] == gt_rows[cr["gt_row"]]["ts_ns"] for cr in cam_rows)),
            "camera_reftime_ns_first_last": [ref_ns_both[0], ref_ns_both[-1]],
            "camera_usd_vs_gt_extrinsic_max_pos_error_m": float(usd_extr_err),
            "imu_orientation_vs_gt_max_angle_deg": float(ori_err_deg),
            "rest_0_to_0p5s_acc_mean": acc[rest_mask].mean(axis=0).tolist(),
            "rest_0_to_0p5s_acc_std": acc[rest_mask].std(axis=0).tolist(),
            "rest_0_to_0p5s_gyro_abs_max": np.abs(gyr[rest_mask]).max(axis=0).tolist(),
            "acc_min": acc.min(axis=0).tolist(), "acc_max": acc.max(axis=0).tolist(),
            "gyro_min": gyr.min(axis=0).tolist(), "gyro_max": gyr.max(axis=0).tolist(),
            "body_pos_start": pos[0].tolist(), "body_pos_end": pos[-1].tolist(),
            "body_yaw_start_deg": math.degrees(quat_to_yaw(quat[0])), "body_yaw_end_deg": math.degrees(quat_to_yaw(quat[-1])),
            "body_xy_travel_m": float(np.sum(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1))),
            "max_abs_body_y_m": float(np.abs(pos[:, 1]).max()),
            "max_abs_roll_pitch_deg": float(max(
                abs(math.degrees(math.asin(max(-1.0, min(1.0, 2 * (g["quat"][0] * g["quat"][1] + g["quat"][2] * g["quat"][3])))))) for g in gt_rows
            )),
            "cam0_mean_range": [float(min(c["cam0"]["mean"] for c in cam_rows)), float(max(c["cam0"]["mean"] for c in cam_rows))],
            "cam1_mean_range": [float(min(c["cam1"]["mean"] for c in cam_rows)), float(max(c["cam1"]["mean"] for c in cam_rows))],
            "cam0_nonblack_frac_min": float(min(c["cam0"]["nonblack_frac"] for c in cam_rows)),
            "cam1_nonblack_frac_min": float(min(c["cam1"]["nonblack_frac"] for c in cam_rows)),
            "render_wall_s_mean": float(np.mean([c["wall_render_s"] for c in cam_rows])),
            "render_wall_s_max": float(max(c["wall_render_s"] for c in cam_rows)),
            "total_wall_s": round(time.perf_counter() - started, 2),
            "t0_sim_s": t0_abs,
            "warmup_frames": len(warmup_caps),
        }
        log("AUDIT " + json.dumps(audit, ensure_ascii=False))

        # ------------------------------------------------------------------ manifest.json
        manifest = {
            "format": "XJ-Sim",
            "format_version": "0.1-p0-smoke",
            "dataset_id": "warehouse_smoke_01",
            "status": "complete",
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "description": "Isaac Sim 6.2.0 headless RTX procedural warehouse straight-aisle P0 smoke sequence: physical IMU + stereo RTX cameras on a rigid-body rig, 5.0 s @ 20 Hz stereo / 200 Hz physics+IMU, GT body poses+velocities.",
            "generator": {
                "script": "scripts/generate_warehouse_smoke.py",
                "script_sha256": sha256_file(Path(__file__).resolve()),
                "runner": "scripts/run_isaac.ps1 (cmd /c D:\\isaacsim\\6.2.0\\python.bat <script> <args> > <log> 2>&1)",
                "command": f"D:\\isaacsim\\6.2.0\\python.bat scripts\\generate_warehouse_smoke.py --out out\\warehouse_smoke_01 --clean --renderer {args.renderer} --subframes {args.subframes} --aa {args.aa} --film-iso {args.film_iso:g} --seed {args.seed}",
                "argv": sys.argv,
                "python": sys.executable,
            },
            "environment": {
                "os": platform.platform(),
                "host": platform.node(),
                "isaac_sim_version_file": "6.2.0-rc.14+release.52805.02189a84.gl",
                "versions": version,
                "gpu_reported_by_torch": version.get("gpu"),
                "renderer": args.renderer,
                "headless": True,
                "multi_gpu": False,
                "limit_cpu_threads": 4,
                "seed": args.seed,
            },
            "scene": {
                "name": "procedural_warehouse_straight_aisle",
                "description": "6-bay x 2-side x 4-level storage racks with colored cartons + label plates, checker-tile floor with lane markings, 5 pallets, hanging signs, end roller door, 6 ceiling lamps + 12 low aisle fill lamps; built from USD primitives + UsdPreviewSurface/displayColor, no external assets/network.",
                "aisle_centerline": "y=0, runs along +X from x=0 to x=10.4; racks start at x=0.8, rack inner face y=+/-1.50; camera start (x=0.22, y=+/-0.06, z=1.05) looking +X",
                "lights": {"DomeLight": 900.0, "DistantLight": 1400.0, "SphereLights_ceiling": "6 x 42000.0 at z=2.50, x=0.9..9.9", "SphereLights_aisle_fill": "12 x 5200.0 at z=1.85, y=+/-1.12", "ACES filmIso": args.film_iso},
                "usd_scene": "scene.usda" if scene_exported else None,
                "cartons": carton_count,
                "label_plates": label_count,
            },
            "trajectory": {
                "motion_profile": calib["body_rig"]["motion_profile"],
                "path_summary": {"pos_start": pos[0].tolist(), "pos_end": pos[-1].tolist(), "yaw_start_deg": audit["body_yaw_start_deg"], "yaw_end_deg": audit["body_yaw_end_deg"], "xy_travel_m": audit["body_xy_travel_m"], "max_abs_y_m": audit["max_abs_body_y_m"]},
                "design": "slow straight-aisle start/stop with gentle yaw S-sweep (for gyro/accelerometer excitation); GT is measured physics state, not the design curve",
            },
            "streams": {
                "cameras": {
                    "cam0": {"role": "left", "dir": "cam0/", "files": f"{n_frames} x 000000.png..{n_frames - 1:06d}.png", "count": n_frames, "shape_hwc": [HEIGHT, WIDTH, 3], "encoding": "8-bit RGB PNG"},
                    "cam1": {"role": "right", "dir": "cam1/", "files": f"{n_frames} x 000000.png..{n_frames - 1:06d}.png", "count": n_frames, "shape_hwc": [HEIGHT, WIDTH, 3], "encoding": "8-bit RGB PNG"},
                    "rate_hz": CAM_FPS,
                    "timestamps": "sim_meta.csv (timestamp_ns relative to t0; ref_time_abs_ns from Replicator ReferenceTime annotator)",
                    "rgb_source": "Replicator `rgb` annotator on per-camera render product created from RtxCamera prim path; ReferenceTime annotator attached to the same render product",
                },
                "imu": {"file": "imu.csv", "rows": len(imu_rows), "rate_hz": 200.0, "columns": ["timestamp_ns", "gx", "gy", "gz", "ax", "ay", "az"], "units": {"gyro": "rad/s", "accel": "m/s^2"}, "gravity_included": True, "extended": "imu_extended.csv (orientation wxyz + absolute sim/reading times)"},
                "gt": {"file": "gt.csv", "rows": len(gt_rows), "rate_hz": 200.0, "columns": ["timestamp_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "vx", "vy", "vz"], "pose_of": "body frame == IMU frame, body->world, position meters, quaternion x,y,z,w order", "velocity": "world-frame linear velocity m/s from RigidPrim.get_velocities()"},
                "derived": {
                    "camera_poses.csv": "per-camera-frame world poses of the cam0/cam1 OpenCV RDF optical frames (T_WC = T_WB * T_BS, quaternion x,y,z,w order; optical +Z forward, +Y down)",
                    "sim_meta.csv": "per camera frame: timestamps, ReferenceTime numerator/denominator, row indices, render wall time, image stats/hashes, USD camera world positions",
                },
            },
            "calibration": "calib.json",
            "conventions": calib["conventions"],
            "csv_headers": {
                "imu.csv": "timestamp_ns,gx,gy,gz,ax,ay,az (header row present)",
                "gt.csv": "timestamp_ns,tx,ty,tz,qx,qy,qz,qw,vx,vy,vz (header row present)",
                "sim_meta.csv": "frame_index,timestamp_ns,sim_time_abs_s,ref_time_abs_ns,ref_time_num,ref_time_den,gt_row,imu_row,... (header row present)",
            },
            "alignment": {
                "grid": "shared sim clock; all timestamp_ns relative to t0_sim_s; IMU & GT every 5 ms (0..5.0 s), camera frames every 50 ms (0..4.95 s); camera frame k aligns with gt/imu data row index 10*k",
                "t0_sim_s": t0_abs,
                "camera_reference_time_matches_sim_clock": True,
                "stereo_frames_share_reference_time": True,
            },
            "audit": audit,
            "build_checks": {"camera_initial_world": camera_checks, "note": "world_pos_build/forward/up are read from the USD camera prims at build time in USD camera convention (forward = local -Z, up = local +Y); compare to T_BS optical pose after the diag(1,-1,-1) flip."},
            "limitations": [
                "P0 smoke only: single short straight-aisle sequence; no P1/P2 perturbations, no noise/bias injection, no motion blur, no lens distortion, no depth/segmentation.",
                "Camera intrinsics are nominal pinhole from USD focal length/aperture with principal point at (W/2,H/2); not empirically calibrated; RTX pixel-center convention not independently fit (expected sub-pixel bias).",
                "IMU is native PhysX IMU (no injected noise/bias); physical sensor frame == body frame; accelerometer includes gravity reaction (read_gravity=True).",
                "Rigid body has locked world Z and locked roll/pitch (planar yaw-only motion), so IMU roll/pitch excitation and vertical acceleration are not exercised.",
                "The camera/rig motion is velocity-driven physics; GT is the measured physics state. Rigid-body->USD sync for rendering is verified via USD camera world positions vs GT-derived poses (audit.camera_usd_vs_gt_extrinsic_max_pos_error_m).",
                "Scene uses procedural USD primitives/displayColor, not Isaac warehouse assets; visual realism is limited.",
                "Images rendered with anti-aliasing off (aa=0) and rt_subframes=" + str(args.subframes) + "; some dithering noise is expected.",
            ],
            "reproduce": {
                "launcher": "D:\\isaacsim\\6.2.0\\python.bat",
                "command": f"cd xunjing/slam-research/isaac_sim && D:\\isaacsim\\6.2.0\\python.bat scripts\\generate_warehouse_smoke.py --out out\\warehouse_smoke_01 --clean --renderer {args.renderer} --subframes {args.subframes} --aa {args.aa} --film-iso {args.film_iso:g} --seed {args.seed}",
                "validation": "D:\\isaacsim\\6.2.0\\python.bat scripts\\validate_dataset.py --dataset out\\warehouse_smoke_01",
                "note": "Use scripts/run_isaac.ps1 wrapper to avoid NVIDIA telemetry child process holding redirected pipes after Kit exits.",
            },
        }
        write_json(out_dir / "manifest.json", manifest)

        # ------------------------------------------------------------------ sha256sums.txt
        files = sorted(p for p in out_dir.rglob("*") if p.is_file() and p.name not in ("sha256sums.txt", "run_info.json", "validation_report.json", "generation_failure.json"))
        sums = []
        for p in files:
            sums.append(f"{sha256_file(p)}  {p.relative_to(out_dir).as_posix()}")
        (out_dir / "sha256sums.txt").write_text("\n".join(sums) + "\n", encoding="utf-8")

        run_info.update({"status": "COMPLETE", "completed_utc": datetime.now(timezone.utc).isoformat(), "total_wall_s": round(time.perf_counter() - started, 2)})
        write_json(out_dir / "run_info.json", run_info)
        log(f"DONE: {len(cam_rows)} stereo pairs, {len(imu_rows)} IMU rows, {len(gt_rows)} GT rows; total wall {run_info['total_wall_s']}s")
        ok = True
    except BaseException:
        traceback.print_exc()
        run_info.update({"status": "FAILED", "completed_utc": datetime.now(timezone.utc).isoformat(),
                         "total_wall_s": round(time.perf_counter() - started, 2), "traceback": traceback.format_exc()})
        try:
            write_json(out_dir / "generation_failure.json", run_info)
            write_json(out_dir / "run_info.json", run_info)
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
