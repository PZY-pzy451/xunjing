"""Probe: can this machine (RTX 5070 Ti + Isaac Sim 6.2.0) do ALL of the following in one headless run?

  1. launch headless RTX (RayTracedLighting / RealTimePathTracing)
  2. author a camera via isaacsim.sensors.experimental.rtx.RtxCamera and capture RGB with Replicator
  3. step physics deterministically with SimulationManager.step() (physics dt = 1/200)
  4. mount the PHYSICAL IMU (isaacsim.sensors.experimental.physics.IMUSensor) on a RigidPrim
     that is driven with set_velocities() while Z position / roll / pitch are locked
  5. render with timeline paused (delta_time=0, pause_timeline=True) without advancing sim time
  6. read ReferenceTime from both cameras and IMU reading.time vs SimulationManager time

This is a low-level probe. It is NOT the dataset generator; it only produces diagnostics + a few PNGs
under --out. Run with:
    D:\\isaacsim\\6.2.0\\python.bat <this file> --out <out dir> [--renderer RayTracedLighting]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
import traceback
from pathlib import Path


def quat_wxyz_to_yaw(q):
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--renderer", default="RayTracedLighting")
    parser.add_argument("--subframes", type=int, default=2)
    parser.add_argument("--film-iso", type=float, default=350.0)
    parser.add_argument("--physics-hz", type=int, default=200)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    args, unknown = parser.parse_known_args()

    out_dir: Path = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    report: dict = {
        "probe": "render_imu",
        "argv": sys.argv,
        "renderer": args.renderer,
        "physics_hz": args.physics_hz,
        "resolution_hw": [args.height, args.width],
        "events": [],
    }
    t_start_wall = time.time()
    started = time.perf_counter()

    from isaacsim import SimulationApp

    app = SimulationApp(
        {
            "headless": True,
            "width": args.width,
            "height": args.height,
            "renderer": args.renderer,
            "multi_gpu": False,
            "limit_cpu_threads": 4,
            "anti_aliasing": 0,
        }
    )

    def log(msg: str) -> None:
        print(f"[PROBE {time.strftime('%H:%M:%S')}] {msg}", flush=True)

    try:
        log(f"SimulationApp up in {time.perf_counter() - started:.1f}s")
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
                ok = app_utils.enable_extension(ext)
                log(f"enable_extension({ext}) -> {ok}")
        from isaacsim.sensors.experimental.physics import IMU, IMUSensor
        from isaacsim.sensors.experimental.rtx import RtxCamera

        report["extensions"] = {
            "rtx": bool(app_utils.is_extension_enabled("isaacsim.sensors.experimental.rtx")),
            "physics": bool(app_utils.is_extension_enabled("isaacsim.sensors.experimental.physics")),
        }
        report["events"].append({"t": round(time.perf_counter() - started, 2), "event": "app_up_and_imports"})

        # ------------------------------------------------------------------ settings
        s = carb.settings.get_settings()
        s.set("/rtx/post/tonemap/enabled", True)
        s.set("/rtx/post/tonemap/op", 4)  # ACES
        s.set("/rtx/post/tonemap/filmIso", args.film_iso)
        s.set("/rtx/post/tonemap/whitepoint", 6500.0)
        s.set("/rtx/post/aa/op", 0)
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

        floor_mat = matte("/World/Materials/Floor", (0.42, 0.43, 0.44), 0.95)
        wall_mat = matte("/World/Materials/Wall", (0.62, 0.65, 0.68), 0.9)
        box("/World/Floor", (2.0, 0.0, -0.05), (8.0, 4.0, 0.10), (0.42, 0.43, 0.44), floor_mat)
        box("/World/BackWall", (5.0, 0.0, 1.2), (0.12, 5.0, 2.4), (0.62, 0.65, 0.68), wall_mat)
        box("/World/LeftWall", (2.0, 2.0, 1.2), (7.0, 0.12, 2.4), (0.52, 0.55, 0.58), wall_mat)
        box("/World/RightWall", (2.0, -2.0, 1.2), (7.0, 0.12, 2.4), (0.52, 0.55, 0.58), wall_mat)

        palette = [
            (0.80, 0.24, 0.16),
            (0.13, 0.42, 0.72),
            (0.92, 0.68, 0.16),
            (0.20, 0.58, 0.32),
            (0.72, 0.34, 0.62),
            (0.90, 0.90, 0.88),
        ]
        idx = 0
        for row, x in enumerate((1.4, 2.2, 3.2, 4.4)):
            for col, (y, z, sx, sy, sz) in enumerate(
                ((0.75, 0.35, 0.55, 0.45, 0.70), (-0.80, 0.65, 0.50, 0.50, 0.80),
                 (0.85, 1.15, 0.60, 0.45, 0.60), (-0.70, 1.45, 0.55, 0.55, 0.55))
            ):
                box(f"/World/Cartons/C{idx}", (x + 0.25 * ((idx % 3) - 1), y, z), (sx, sy, sz), palette[idx % len(palette)])
                idx += 1

        dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
        dome.CreateIntensityAttr(500.0)
        sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
        sun.CreateIntensityAttr(1200.0)
        UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-55.0, 20.0, 0.0))
        for i, x in enumerate((1.0, 3.0, 5.0)):
            lamp = UsdLux.SphereLight.Define(stage, f"/World/Lights/Lamp{i}")
            lamp.CreateRadiusAttr(0.08)
            lamp.CreateIntensityAttr(9000.0)
            lamp.AddTranslateOp().Set(Gf.Vec3d(x, 0.0, 2.25))
        log("scene built")

        # ------------------------------------------------------------------ rig + physical IMU
        body_z = 0.55
        rig = UsdGeom.Xform.Define(stage, "/World/Rig")
        rig.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, body_z))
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
        chassis = box("/World/Rig/Chassis", (0.0, 0.0, 0.0), (0.32, 0.22, 0.10), (0.05, 0.08, 0.12))
        UsdPhysics.CollisionAPI.Apply(chassis.GetPrim())

        cam_paths = {}
        camera_checks = {}
        for side, y in (("cam0", 0.06), ("cam1", -0.06)):
            path = f"/World/Rig/{side}"
            # RtxCamera creates the UsdGeom.Camera prim with OmniSensorAPI applied and
            # standard (double precision) xform ops. set_local_poses() then authors the
            # rigid mount relative to /World/Rig.
            c = RtxCamera(path, tick_rate=0.0)
            c.set_local_poses(translations=[[0.22, y, 0.50]], orientations=[[0.5, 0.5, -0.5, -0.5]])
            cam_usd = UsdGeom.Camera(stage.GetPrimAtPath(path))
            cam_usd.GetFocalLengthAttr().Set(18.0)
            cam_usd.GetHorizontalApertureAttr().Set(24.0)
            cam_usd.GetVerticalApertureAttr().Set(18.0)
            cam_usd.GetClippingRangeAttr().Set(Gf.Vec2f(0.03, 100.0))
            cam_paths[side] = path
            M = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(path))
            cam_pos = M.ExtractTranslation()
            fwd = M.TransformDir(Gf.Vec3d(0.0, 0.0, -1.0))
            up = M.TransformDir(Gf.Vec3d(0.0, 1.0, 0.0))
            camera_checks[side] = {
                "world_pos": [float(cam_pos[0]), float(cam_pos[1]), float(cam_pos[2])],
                "forward": [float(fwd[0]), float(fwd[1]), float(fwd[2])],
                "up": [float(up[0]), float(up[1]), float(up[2])],
                "focal": float(cam_usd.GetFocalLengthAttr().Get()),
                "haperture": float(cam_usd.GetHorizontalApertureAttr().Get()),
                "vaperture": float(cam_usd.GetVerticalApertureAttr().Get()),
            }
        report["camera_checks"] = camera_checks
        log("camera checks: " + json.dumps(camera_checks))

        imu = IMU.create(
            "/World/Rig/imu",
            translations=[[0.0, 0.0, 0.0]],
            orientations=[[1.0, 0.0, 0.0, 0.0]],
            linear_acceleration_filter_size=1,
            angular_velocity_filter_size=1,
            orientation_filter_size=1,
        )
        imu_sensor = IMUSensor(imu)
        log("rig, cameras, IMU created")

        # ------------------------------------------------------------------ render products
        streams = {}
        for side, path in cam_paths.items():
            rp = rep.create.render_product(path, (args.width, args.height), name="Probe_" + side)
            rgb = rep.annotators.get("rgb")
            clk = rep.annotators.get("ReferenceTime")
            rgb.attach(rp)
            clk.attach(rp)
            streams[side] = {"rp": rp, "rgb": rgb, "clock": clk}
        rep.orchestrator.set_capture_on_play(False)

        # ------------------------------------------------------------------ physics start
        dt = 1.0 / args.physics_hz
        SimulationManager.setup_simulation(dt=dt, device="cpu")
        rigid = RigidPrim("/World/Rig")
        log(f"physics dt set to {dt}; calling app_utils.play()")
        app_utils.play(commit=True)
        for _ in range(3):
            app.update()
        t_after_play = float(SimulationManager.get_simulation_time())
        report["sim_time_after_play_s"] = t_after_play
        log(f"after play+3 updates: sim_time={t_after_play:.6f}s")

        def read_imu():
            r = imu_sensor.get_sensor_reading(read_gravity=True)
            return {
                "valid": bool(r.is_valid),
                "time": float(r.time),
                "acc": [float(r.linear_acceleration_x), float(r.linear_acceleration_y), float(r.linear_acceleration_z)],
                "gyro": [float(r.angular_velocity_x), float(r.angular_velocity_y), float(r.angular_velocity_z)],
                "quat_wxyz": [float(r.orientation_w), float(r.orientation_x), float(r.orientation_y), float(r.orientation_z)],
            }

        def read_pose():
            p, q = rigid.get_world_poses()
            p = p.numpy()[0].astype(float)
            q = q.numpy()[0].astype(float)
            lv, av = rigid.get_velocities()
            return {
                "pos": p.tolist(),
                "quat_wxyz": q.tolist(),
                "yaw_rad": quat_wxyz_to_yaw(q),
                "vel_lin": lv.numpy()[0].astype(float).tolist(),
                "vel_ang": av.numpy()[0].astype(float).tolist(),
            }

        def render(tag):
            t_before = float(SimulationManager.get_simulation_time())
            wall0 = time.perf_counter()
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=True, wait_for_render=True)
            wall = time.perf_counter() - wall0
            t_after = float(SimulationManager.get_simulation_time())
            frames = {}
            for side, st in streams.items():
                raw = np.asarray(st["rgb"].get_data())
                clock = st["clock"].get_data()
                if raw.ndim != 3 or raw.shape[:2] != (args.height, args.width):
                    raise RuntimeError(f"{side} rgb bad shape {raw.shape}")
                img = np.ascontiguousarray(raw[:, :, :3])
                Image.fromarray(img).save(out_dir / f"{tag}_{side}.png")
                frames[side] = {
                    "shape": list(img.shape),
                    "dtype": str(img.dtype),
                    "mean": float(img.mean()),
                    "std": float(img.std()),
                    "min": int(img.min()),
                    "max": int(img.max()),
                    "nonblack_frac": float((img.max(axis=2) > 8).mean()),
                    "ref_time": [int(clock.get("referenceTimeNumerator", 0)), int(clock.get("referenceTimeDenominator", 0))],
                }
            return {"tag": tag, "sim_time_before": t_before, "sim_time_after": t_after, "wall_s": wall, "frames": frames}

        # ------------------------------------------------------------------ warm-up renders
        warmups = []
        for i in range(4):
            w = render(f"warmup_{i}")
            warmups.append(w)
            log(f"warmup {i}: wall={w['wall_s']:.2f}s sim {w['sim_time_before']:.4f}->{w['sim_time_after']:.4f} "
                f"cam0 mean={w['frames']['cam0']['mean']:.1f} nonblack={w['frames']['cam0']['nonblack_frac']:.2f}")
        report["warmups"] = warmups
        report["imu_at_start"] = read_imu()
        report["pose_at_start"] = read_pose()
        log(f"IMU start: {report['imu_at_start']}")

        # ------------------------------------------------------------------ deterministic manual loop
        n_steps = 180
        samples = []
        captures = []
        v_cruise = 0.40
        render_every = 45
        for i in range(1, n_steps + 1):
            t = i * dt
            pose = read_pose()
            yaw = pose["yaw_rad"]
            # speed profile for the probe: static, ramp, cruise, ramp down, static
            if i < 20:
                v = 0.0
            elif i < 60:
                u = (i - 20) / 40.0
                v = v_cruise * (u * u * (3.0 - 2.0 * u))
            elif i < 120:
                v = v_cruise
            elif i < 160:
                u = (i - 120) / 40.0
                v = v_cruise * (1.0 - u * u * (3.0 - 2.0 * u))
            else:
                v = 0.0
            omega = 0.0
            if 70 <= i < 110:
                omega = 0.20
            elif 110 <= i < 150:
                omega = -0.20
            rigid.set_velocities(
                linear_velocities=[[v * math.cos(yaw), v * math.sin(yaw), 0.0]],
                angular_velocities=[[0.0, 0.0, omega]],
            )
            SimulationManager.step(steps=1)
            t_sim = float(SimulationManager.get_simulation_time())
            pose_after = read_pose()
            imu_after = read_imu()
            samples.append({"i": i, "t_sim": t_sim, "cmd_v": v, "cmd_omega": omega, "pose": pose_after, "imu": imu_after})
            if i == 1 or i % 30 == 0:
                log(f"step {i:3d} t={t_sim:.4f} pos=({pose_after['pos'][0]:.3f},{pose_after['pos'][1]:.3f},{pose_after['pos'][2]:.3f}) "
                    f"yaw={math.degrees(pose_after['yaw_rad']):.2f}deg imu_valid={imu_after['valid']} "
                    f"acc=({imu_after['acc'][0]:.2f},{imu_after['acc'][1]:.2f},{imu_after['acc'][2]:.2f}) "
                    f"gyro=({imu_after['gyro'][0]:.3f},{imu_after['gyro'][1]:.3f},{imu_after['gyro'][2]:.3f})")
            if i % render_every == 0:
                c = render(f"step_{i:03d}")
                c["i"] = i
                c["t_sim_recorded"] = t_sim
                captures.append(c)
                log(f"render at step {i}: wall={c['wall_s']:.2f}s sim {c['sim_time_before']:.6f}->{c['sim_time_after']:.6f} "
                    f"cam0 mean={c['frames']['cam0']['mean']:.1f} std={c['frames']['cam0']['std']:.1f} "
                    f"cam1 mean={c['frames']['cam1']['mean']:.1f} ref={c['frames']['cam0']['ref_time']}/{c['frames']['cam1']['ref_time']}")

        report["samples"] = samples
        report["captures"] = captures
        report["dt"] = dt
        report["n_steps"] = n_steps

        # ------------------------------------------------------------------ summary
        accs = np.array([s["imu"]["acc"] for s in samples])
        gyros = np.array([s["imu"]["gyro"] for s in samples])
        times = np.array([s["imu"]["time"] for s in samples])
        tsims = np.array([s["t_sim"] for s in samples])
        valids = [s["imu"]["valid"] for s in samples]
        report["summary"] = {
            "imu_valid_count": int(sum(valids)),
            "imu_invalid_indices": [s["i"] for s in samples if not s["imu"]["valid"]],
            "imu_time_min": float(times.min()),
            "imu_time_max": float(times.max()),
            "imu_time_unique": int(len(np.unique(np.round(times, 6)))),
            "sim_time_min": float(tsims.min()),
            "sim_time_max": float(tsims.max()),
            "imu_time_minus_sim_time_max_abs": float(np.abs(times - tsims).max()),
            "acc_mean": accs.mean(axis=0).tolist(),
            "acc_std": accs.std(axis=0).tolist(),
            "acc_max_abs": np.abs(accs).max(axis=0).tolist(),
            "gyro_mean": gyros.mean(axis=0).tolist(),
            "gyro_std": gyros.std(axis=0).tolist(),
            "gyro_max_abs": np.abs(gyros).max(axis=0).tolist(),
            "pos_start": samples[0]["pose"]["pos"],
            "pos_end": samples[-1]["pose"]["pos"],
            "yaw_start_deg": math.degrees(samples[0]["pose"]["yaw_rad"]),
            "yaw_end_deg": math.degrees(samples[-1]["pose"]["yaw_rad"]),
        }
        # did any render advance time?
        render_time_drift = [abs(c["sim_time_after"] - c["sim_time_before"]) for c in captures + warmups]
        report["summary"]["render_sim_time_drift_max_s"] = float(max(render_time_drift) if render_time_drift else 0.0)
        report["summary"]["render_wall_s_mean"] = float(np.mean([c["wall_s"] for c in captures]))
        report["summary"]["total_wall_s"] = round(time.perf_counter() - started, 2)
        report["summary"]["events"] = report["events"]
        report["status"] = "OK"
        log("SUMMARY " + json.dumps(report["summary"], ensure_ascii=False))
        try:
            stage.GetRootLayer().Export(str(out_dir / "probe_scene.usda"))
        except Exception as exc:  # noqa: BLE001
            log(f"stage export failed: {exc}")
        (out_dir / "probe_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        log(f"probe report written: {out_dir / 'probe_report.json'}")
        ok = True
    except BaseException:
        traceback.print_exc()
        report["status"] = "FAILED"
        report["traceback"] = traceback.format_exc()
        report["total_wall_s"] = round(time.perf_counter() - started, 2)
        try:
            (out_dir / "probe_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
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
