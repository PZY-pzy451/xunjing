#!/usr/bin/env python3
"""Build a SYNTHETIC dynamic camera-IMU capture package in the Android v10 layout from EuRoC MH01.

NOT real Android/Mi8SE data. Purpose: validate `calibrate_dynamic_capture.py` parsing/QC/calibration
against a known ground truth (EuRoC T_BS + GT body trajectory).

Layout (docs/DYNAMIC_CAPTURE_FORMAT.md):
  xunjing_dynamic_calib_synthetic_euroc_40s/
    frames/frame_000001.jpg ... (640x480 JPEG q82, from EuRoC cam0 752x480 first 40 s @20 Hz)
    frames.csv    frame_index,filename,image_timestamp_ns,sensor_timestamp_ns,capture_elapsed_ns,exposure_ns,iso
    imu.csv       timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy   (long; accel+gyro downsample 200->50 Hz to mimic phone)
    meta.json     full v10 meta + explicit synthetic markers + scaled EuRoC K/D
    README.txt    synthetic notice
Also writes (outside package): body_gt_oracle.tum (rebased EuRoC GT body T_wb, oracle only), imu_200hz_support.csv.
"""
import argparse, csv, json, zipfile
from pathlib import Path
import numpy as np
from PIL import Image

WS = Path(__file__).resolve().parents[1].parent
MAV0 = WS / "datasets" / "Euroc" / "MH_01_easy" / "mav0"
OUT = Path(__file__).resolve().parents[1] / "results" / "dynamic_capture_test" / "fixture"
SID = "xunjing_dynamic_calib_synthetic_euroc_40s"
BASE_NS = 92_150_000_000_000  # pseudo elapsedRealtime ns (~25.6 h since boot); same base for camera & IMU


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n-frames", type=int, default=800, help="800 frames @20Hz = 40 s")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--jpeg-quality", type=int, default=82)
    ap.add_argument("--imu-decim", type=int, default=4, help="200Hz / 4 = 50Hz (mimic phone)")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    root = OUT / SID
    (root / "frames").mkdir(parents=True, exist_ok=True)

    # ---- camera frames ----
    cam = []
    for line in (MAV0 / "cam0" / "data.csv").read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        a, b = line.split(",")[:2]
        cam.append((int(a), b))
    cam = cam[: args.n_frames]
    ts0 = cam[0][0]
    ts_last = cam[-1][0]
    W, H = 752, 480
    sx, sy = args.width / W, args.height / H
    K = {"fx": 458.654 * sx, "fy": 457.296 * sy, "cx": 367.215 * sx, "cy": 248.375 * sy}
    D = [-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05, 0.0]
    rng = np.random.default_rng(20261229)
    rows = []
    for i, (t_ns, fn) in enumerate(cam):
        im = Image.open(MAV0 / "cam0" / "data" / fn).convert("RGB").resize((args.width, args.height), Image.LANCZOS)
        out_name = f"frame_{i+1:06d}.jpg"
        im.save(root / "frames" / out_name, "JPEG", quality=args.jpeg_quality)
        rel = t_ns - ts0
        ts_rebased = BASE_NS + rel
        cap = ts_rebased + int(rng.integers(25_000_000, 60_000_000))  # 25-60 ms callback latency
        rows.append([i + 1, f"frames/{out_name}", ts_rebased, ts_rebased, cap,
                     int(rng.integers(8_000_000, 15_000_000)), int(rng.choice([100, 200, 400]))])
    with open(root / "frames.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame_index", "filename", "image_timestamp_ns", "sensor_timestamp_ns",
                    "capture_elapsed_ns", "exposure_ns", "iso"])
        w.writerows(rows)

    # ---- IMU ----
    imu = []
    for line in (MAV0 / "imu0" / "data.csv").read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        v = [float(x) for x in line.split(",")]
        imu.append(v)
    imu = np.array(imu)
    m = (imu[:, 0] >= ts0 - 0.6e9) & (imu[:, 0] <= ts_last + 0.6e9)
    imu = imu[m]
    idx_keep = np.arange(0, len(imu), args.imu_decim)
    first_ts = BASE_NS + int(imu[idx_keep[0], 0] - ts0)
    imu_rows = []
    for k in idx_keep:
        t = BASE_NS + int(imu[k, 0] - ts0)
        elapsed = t - first_ts
        w = imu[k, 1:4]
        a = imu[k, 4:7]
        imu_rows.append([t, elapsed, "accel", f"{a[0]:.9f}", f"{a[1]:.9f}", f"{a[2]:.9f}", 3])
        imu_rows.append([t, elapsed, "gyro", f"{w[0]:.9f}", f"{w[1]:.9f}", f"{w[2]:.9f}", 3])
    imu_rows.sort(key=lambda r: (r[0], 0 if r[2] == "accel" else 1))
    with open(root / "imu.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_ns", "elapsed_ns", "sensor", "x", "y", "z", "accuracy"])
        w.writerows(imu_rows)
    # 200 Hz support copy (outside package) for rate-sensitivity comparison
    sup = []
    for k in range(len(imu)):
        t = BASE_NS + int(imu[k, 0] - ts0)
        elapsed = t - first_ts
        w_ = imu[k, 1:4]
        a_ = imu[k, 4:7]
        sup.append([t, elapsed, "accel", f"{a_[0]:.9f}", f"{a_[1]:.9f}", f"{a_[2]:.9f}", 3])
        sup.append([t, elapsed, "gyro", f"{w_[0]:.9f}", f"{w_[1]:.9f}", f"{w_[2]:.9f}", 3])
    sup.sort(key=lambda r: (r[0], 0 if r[2] == "accel" else 1))
    with open(OUT / "imu_200hz_support.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["timestamp_ns", "elapsed_ns", "sensor", "x", "y", "z", "accuracy"])
        w.writerows(sup)

    # ---- GT body TUM (oracle for t exploration; rebased to same epoch, seconds) ----
    gt_rows = []
    for line in (MAV0 / "state_groundtruth_estimate0" / "data.csv").read_text(encoding="utf-8").splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        v = [float(x) for x in line.split(",")]
        if v[0] < ts0 - 0.3e9 or v[0] > ts_last + 0.3e9:
            continue
        tsec = BASE_NS * 1e-9 + (v[0] - ts0) * 1e-9
        p = v[1:4]
        qw, qx, qy, qz = v[4:8]
        gt_rows.append([tsec, p[0], p[1], p[2], qx, qy, qz, qw])
    with open(OUT / "body_gt_oracle.tum", "w", encoding="utf-8") as f:
        f.write("# Oracle only: EuRoC MH01 GT body T_wb, rebased to fixture elapsed epoch (s). NOT usable on a phone.\n")
        for r in gt_rows:
            f.write(" ".join(f"{x:.9f}" for x in r) + "\n")

    # ---- meta ----
    ts_arr = np.array([r[2] for r in rows], dtype=np.float64) * 1e-9  # r[2]=sensor_timestamp_ns
    dts = np.diff(ts_arr)
    imu_ts = np.array([r[0] for r in imu_rows if r[2] == "gyro"], dtype=np.float64) * 1e-9
    gyro_vals = np.array([[float(r[3]), float(r[4]), float(r[5])] for r in imu_rows if r[2] == "gyro"])
    gn = np.linalg.norm(gyro_vals, axis=1)
    cap_delta = np.array([r[4] - r[3] for r in rows], dtype=np.float64) * 1e-6
    n_gyro = sum(1 for r in imu_rows if r[2] == "gyro")
    n_acc = sum(1 for r in imu_rows if r[2] == "accel")
    meta = {
        "schema": "xunjing.dynamic_calib.v1",
        "data_origin": "synthetic_from_EuRoC_MH01",
        "is_real_mobile_capture": False,
        "created_utc": "2026-12-29T02:00:00Z",
        "notes": "SYNTHETIC FIXTURE — NOT real Android/Mi8SE capture. EuRoC MH01 cam0 first 40s resized 640x480 JPEG q82; "
                 "imu0 downsampled 200Hz->50Hz (every 4th) to mimic phone; rebased to pseudo elapsedRealtime ns (same base camera/IMU). "
                 "Camera K/D = EuRoC cam0 scaled to 640x480. GT reference = EuRoC T_BS + GT body (oracle).",
        "app": {"version": "fixture-builder-1.0", "version_code": 0, "package": "synthetic.fixture"},
        "device": {"manufacturer": "synthetic", "model": "EuRoC MH01 fixture (NOT Android)", "device": "fixture",
                   "android_release": "n/a", "sdk_int": 0, "fingerprint": "synthetic", "is_emulator": False},
        "camera": {
            "camera_id": "0", "lens_facing": "back", "width": args.width, "height": args.height,
            "jpeg_quality": args.jpeg_quality, "target_fps": 20.0, "actual_fps": float(1.0 / np.median(dts)),
            "sensor_orientation_deg": 90, "display_rotation_deg": 0, "rotation_applied_deg": 0,
            "frames_saved_raw": True, "exif_orientation": 1,
            "timestamp_source": 1, "timestamp_source_name": "REALTIME",
            "rolling_shutter": "rolling_shutter", "ae_mode": "ON", "awb_mode": "ON", "af_mode": "CONTINUOUS",
            "ae_locked": False, "awb_locked": False, "af_locked": False,
            "exposure_ns_median": 11000000, "iso_median": 200,
            "intrinsics": {"fx": K["fx"], "fy": K["fy"], "cx": K["cx"], "cy": K["cy"],
                           "distortion_model": "pinhole_radtan", "distortion_coeffs": D,
                           "source": "EuRoC_cam0_GT_scaled_752x480_to_640x480"},
            "focal_length_mm": 4.0, "sensor_physical_size_mm": [5.6448, 4.2336],
            "active_array_size": [args.width, args.height], "pixel_array_size": [args.width, args.height],
            "timestamp_note": "sensor_timestamp_ns and image_timestamp_ns are synthetic and identical; capture_elapsed_ns adds 25-60ms simulated callback latency"
        },
        "imu": {
            "requested_delay": "SENSOR_DELAY_FASTEST", "requested_delay_us": 0,
            "accel": {"name": "EuRoC ADIS16448 accel (fixture, 50Hz decimated)", "vendor": "synthetic", "actual_rate_hz": n_acc / ((imu_ts[-1] - imu_ts[0]))},
            "gyro": {"name": "EuRoC ADIS16448 gyro (fixture, 50Hz decimated)", "vendor": "synthetic", "actual_rate_hz": n_gyro / ((imu_ts[-1] - imu_ts[0]))},
            "actual_rate_hz": {"accel": n_acc / ((imu_ts[-1] - imu_ts[0])), "gyro": n_gyro / ((imu_ts[-1] - imu_ts[0]))},
            "note": "downsampled 200Hz->50Hz; raw values, accel includes gravity, Android-like device frame = EuRoC IMU frame"
        },
        "capture": {
            "duration_requested_s": 40, "duration_actual_s": float(ts_arr[-1] - ts_arr[0]),
            "n_frames": len(rows), "n_imu_accel": n_acc, "n_imu_gyro": n_gyro,
            "start_elapsed_ns": int(BASE_NS), "end_elapsed_ns": int(ts_arr[-1] * 1e9),
            "started_utc": "2026-12-29T02:00:00Z", "ended_utc": "2026-12-29T02:00:40Z",
            "motion_guide_version": "fixture-MH01",
        },
        "calibration_profile": {"profile_id": "fixture_euroc_scaled", "state": "FIXTURE_GT",
                                "K": [[K["fx"], 0, K["cx"]], [0, K["fy"], K["cy"]], [0, 0, 1]], "D": D,
                                "source": "EuRoC cam0 GT scaled to 640x480 (fixture only)"},
        "qc": {"fps_median": float(1.0 / np.median(dts)), "frame_gap_p95_ms": float(np.percentile(dts, 95) * 1000),
               "imu_rate_accel_hz": n_acc / ((imu_ts[-1] - imu_ts[0])), "imu_rate_gyro_hz": n_gyro / ((imu_ts[-1] - imu_ts[0])),
               "camera_imu_clock_delta_median_ms": float(np.median(cap_delta)),
               "camera_imu_clock_delta_p95_ms": float(np.percentile(cap_delta, 95)),
               "gyro_norm_p95_rad_s": float(np.percentile(gn, 95))},
    }
    (root / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    (root / "README.txt").write_text(
        "SYNTHETIC FIXTURE — NOT real Android/Mi8SE capture.\n"
        "Source: EuRoC MH01 cam0 first 40 s (800 frames) resized to 640x480, JPEG q82; IMU EuRoC imu0 downsampled 200->50 Hz; "
        "rebased to pseudo elapsedRealtime ns; camera/IMU same clock.\n"
        "Purpose: validate the Android v10 dynamic-capture package format and offline pipeline.\n"
        "Ground truth for validation: EuRoC cam0 T_BS (T_body_cam) and EuRoC GT body trajectory.\n"
        "frames.csv: frame_index,filename,image_timestamp_ns,sensor_timestamp_ns,capture_elapsed_ns,exposure_ns,iso\n"
        "imu.csv: timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy (long format; accel m/s^2 incl gravity, gyro rad/s)\n",
        encoding="utf-8")

    # ---- zip ----
    zpath = OUT / f"{SID}.zip"
    if zpath.exists():
        zpath.unlink()
    with zipfile.ZipFile(zpath, "w", compression=zipfile.ZIP_STORED) as z:
        for p in sorted(root.rglob("*")):
            if p.is_file():
                z.write(p, arcname=f"{SID}/{p.relative_to(root).as_posix()}")
    info = {
        "fixture": str(root), "zip": str(zpath), "zip_bytes": zpath.stat().st_size,
        "n_frames": len(rows), "duration_s": float(ts_arr[-1] - ts_arr[0]),
        "imu_rate_hz": n_gyro / ((imu_ts[-1] - imu_ts[0])), "n_imu_gyro": n_gyro,
        "K_scaled": K, "D": D, "data_origin": "synthetic_from_EuRoC_MH01", "is_real_mobile_capture": False,
    }
    (OUT / "fixture_build_info.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    main()
