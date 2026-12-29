"""Independent validation of a generated XJ-Sim warehouse_smoke_01 dataset.

Checks (and writes `validation_report.json` + `evidence/`):
  1. inventory / schema / sha256 manifest
  2. every PNG: size, RGB, non-blank, non-identical stereo pairs, visible motion
  3. stereo parallax: SIFT + ratio test + RANSAC fundamental-matrix inliers, horizontal
     disparity u_left - u_right sign/magnitude, epipolar |dy|, expected depth from fx*B/d
  4. GT: rows, 5 ms uniform timestamps, finite, unit quaternions, trajectory summary
  5. IMU: rows, timestamps identical to GT, rest gravity = +9.80665 m/s^2 on +Z,
     yaw-rate match vs GT, gravity-compensated accelerometer match vs finite-difference GT velocity
  6. sync: cam frame k <-> gt/imu row 10k; ReferenceTime cam0==cam1==sim clock; IMU reading.time vs sim clock
  7. calibration/extrinsics consistency: camera_poses.csv & calibrated T_BS vs USD camera world positions;
     baseline; optical axis/up directions
  8. evidence figures: contact sheet, parallax match overlay, trajectory/speed/yaw, IMU signals,
     IMU-vs-GT world acceleration, disparity per frame

Run (from isaac_sim/):
    D:\\isaacsim\\6.2.0\\python.bat scripts\\validate_dataset.py --dataset out\\warehouse_smoke_01
Exit code 0 iff all critical checks pass.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

EXPECTED_IMAGE_SHAPE = (480, 640, 3)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=float,
    )


def quat_wxyz_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def read_csv_dicts(path: Path):
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        return list(reader.fieldnames or []), rows


def as_float_rows(rows, cols):
    return {c: np.array([float(r[c]) for r in rows], dtype=float) for c in cols}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--dataset", type=Path, default=Path("out/warehouse_smoke_01"))
    parser.add_argument("--out", type=Path, default=None, help="validation_report.json path (default <dataset>/validation_report.json)")
    parser.add_argument("--evidence-dir", type=Path, default=None)
    parser.add_argument("--skip-evidence", action="store_true")
    parser.add_argument("--sift-max-frames", type=int, default=0, help="0 = all frames")
    args = parser.parse_args()

    ds = args.dataset.resolve()
    out_path = (args.out or (ds / "validation_report.json")).resolve()
    ev_dir = (args.evidence_dir or (ds / "evidence")).resolve()
    ev_dir.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    report: dict = {
        "dataset": str(ds),
        "validator": "scripts/validate_dataset.py",
        "validator_sha256": sha256_file(Path(__file__).resolve()),
        "validated_utc": datetime.now(timezone.utc).isoformat(),
        "overall_passed": False,
        "checks": {},
        "errors": [],
    }

    def log(s: str) -> None:
        print(f"[VALIDATE {time.strftime('%H:%M:%S')}] {s}", flush=True)

    def check(name: str, passed: bool, detail) -> bool:
        report["checks"][name] = {"passed": bool(passed), "detail": detail}
        log(f"{'PASS' if passed else 'FAIL'} {name}: {json.dumps(detail, ensure_ascii=False) if not isinstance(detail, str) else detail}")
        return bool(passed)

    try:
        import cv2

        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        # ================================================================== 1. inventory / schema
        required = ["manifest.json", "calib.json", "imu.csv", "gt.csv", "sim_meta.csv", "camera_poses.csv",
                    "imu_extended.csv", "scene.usda", "sha256sums.txt"]
        missing = [f for f in required if not (ds / f).is_file()]
        manifest = json.loads((ds / "manifest.json").read_text(encoding="utf-8"))
        calib = json.loads((ds / "calib.json").read_text(encoding="utf-8"))
        t0_sim = float(calib["time"]["t0_sim_s"])
        K = np.array(calib["camera"]["K"], dtype=float)
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        baseline = float(calib["camera"]["baseline_m"])
        q_bs = np.array(calib["camera"]["cam0"]["T_BS"]["q_wxyz"], dtype=float)
        R_bs = quat_wxyz_to_R(q_bs)
        t_bs = {s: np.array(calib["camera"][s]["T_BS"]["t"], dtype=float) for s in ("cam0", "cam1")}
        g_world = np.array(calib["conventions"]["gravity_world_mps2"], dtype=float)
        check("files_required_present", not missing, {"missing": missing})

        cam0_files = sorted((ds / "cam0").glob("*.png"))
        cam1_files = sorted((ds / "cam1").glob("*.png"))
        n_cam0, n_cam1 = len(cam0_files), len(cam1_files)
        n_frames = int(manifest["streams"]["cameras"]["cam0"]["count"])
        names_ok = ([p.name for p in cam0_files] == [f"{i:06d}.png" for i in range(n_frames)] and
                    [p.name for p in cam1_files] == [f"{i:06d}.png" for i in range(n_frames)])
        check("camera_png_inventory", (n_cam0 == n_cam1 == n_frames == 100) and names_ok,
              {"cam0": n_cam0, "cam1": n_cam1, "manifest_count": n_frames, "gapless_names": names_ok})

        # raw bytes sanity (reject html/zero-byte etc.)
        sizes = [p.stat().st_size for p in cam0_files + cam1_files]
        check("png_file_sizes", min(sizes) > 50_000, {"min_bytes": min(sizes), "max_bytes": max(sizes), "mean_bytes": round(float(np.mean(sizes)), 1)})

        # ================================================================== 2. CSV schema
        gt_cols, gt_rows_raw = read_csv_dicts(ds / "gt.csv")
        imu_cols, imu_rows_raw = read_csv_dicts(ds / "imu.csv")
        meta_cols, meta_rows_raw = read_csv_dicts(ds / "sim_meta.csv")
        cp_cols, cp_rows_raw = read_csv_dicts(ds / "camera_poses.csv")
        imx_cols, imx_rows_raw = read_csv_dicts(ds / "imu_extended.csv")
        exp_gt = ["timestamp_ns", "tx", "ty", "tz", "qx", "qy", "qz", "qw", "vx", "vy", "vz"]
        exp_imu = ["timestamp_ns", "gx", "gy", "gz", "ax", "ay", "az"]
        check("csv_headers", gt_cols == exp_gt and imu_cols == exp_imu,
              {"gt_header_ok": gt_cols == exp_gt, "imu_header_ok": imu_cols == exp_imu,
               "sim_meta_cols": len(meta_cols), "camera_poses_cols": len(cp_cols), "imu_extended_cols": len(imx_cols)})
        check("csv_row_counts", len(gt_rows_raw) == 1001 and len(imu_rows_raw) == 1001 and len(meta_rows_raw) == 100 and len(cp_rows_raw) == 100,
              {"gt": len(gt_rows_raw), "imu": len(imu_rows_raw), "sim_meta": len(meta_rows_raw), "camera_poses": len(cp_rows_raw)})

        gt = as_float_rows(gt_rows_raw, exp_gt)
        imu = as_float_rows(imu_rows_raw, exp_imu)
        meta = as_float_rows(meta_rows_raw, ["frame_index", "timestamp_ns", "sim_time_abs_s", "ref_time_abs_ns", "ref_time_num", "ref_time_den", "gt_row", "imu_row", "wall_render_s", "cam0_mean", "cam0_std", "cam1_mean", "cam1_std"])
        gt_ts = gt["timestamp_ns"].astype(np.int64)
        imu_ts = imu["timestamp_ns"].astype(np.int64)
        finite_gt = bool(np.isfinite(np.column_stack([gt[c] for c in exp_gt])).all())
        finite_imu = bool(np.isfinite(np.column_stack([imu[c] for c in exp_imu])).all())
        dt_all = bool(np.all(np.diff(gt_ts) == 5_000_000) and np.all(np.diff(imu_ts) == 5_000_000))
        check("csv_numeric_and_timestamps",
              finite_gt and finite_imu and dt_all and gt_ts[0] == 0 and gt_ts[-1] == 5_000_000_000 and np.array_equal(gt_ts, imu_ts),
              {"finite_gt": finite_gt, "finite_imu": finite_imu, "uniform_5ms": dt_all,
               "gt_first_last_ns": [int(gt_ts[0]), int(gt_ts[-1])], "gt_imu_timestamps_identical": bool(np.array_equal(gt_ts, imu_ts))})

        # ================================================================== 3. GT geometry
        pos = np.column_stack([gt["tx"], gt["ty"], gt["tz"]])
        quat = np.column_stack([gt["qw"], gt["qx"], gt["qy"], gt["qz"]])  # wxyz
        vel = np.column_stack([gt["vx"], gt["vy"], gt["vz"]])
        qnorm = np.linalg.norm(quat, axis=1)
        yaw = np.unwrap(np.arctan2(2 * (quat[:, 0] * quat[:, 3] + quat[:, 1] * quat[:, 2]),
                                   1 - 2 * (quat[:, 2] ** 2 + quat[:, 3] ** 2)))
        roll = np.degrees(np.arcsin(np.clip(2 * (quat[:, 0] * quat[:, 1] + quat[:, 2] * quat[:, 3]), -1, 1)))
        pitch = np.degrees(np.arcsin(np.clip(2 * (quat[:, 0] * quat[:, 2] - quat[:, 3] * quat[:, 1]), -1, 1)))
        speed = np.linalg.norm(vel[:, :2], axis=1)
        travel = float(np.sum(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1)))
        gt_stats = {
            "rows": len(gt_rows_raw),
            "pos_start": pos[0].tolist(), "pos_end": pos[-1].tolist(),
            "xy_travel_m": travel,
            "max_abs_y_m": float(np.abs(pos[:, 1]).max()),
            "max_speed_mps": float(speed.max()),
            "mean_cruise_speed_mps": float(speed[(gt_ts >= 1.5e9) & (gt_ts <= 3.4e9)].mean()),
            "yaw_min_deg": float(np.degrees(yaw.min())), "yaw_max_deg": float(np.degrees(yaw.max())),
            "max_abs_roll_deg": float(np.abs(roll).max()), "max_abs_pitch_deg": float(np.abs(pitch).max()),
            "quat_norm_max_abs_err": float(np.abs(qnorm - 1).max()),
            "yaw_end_deg": float(np.degrees(yaw[-1])),
            "end_speed_mps": float(speed[-1]),
        }
        traj_ok = (1.15 <= travel <= 1.40 and 0.38 <= speed.max() <= 0.46 and abs(yaw[-1]) < 0.01 and
                   np.degrees(yaw.max() - yaw.min()) >= 2.0 and np.degrees(yaw.max() - yaw.min()) <= 5.0 and
                   abs(roll).max() < 0.05 and abs(pitch).max() < 0.05 and np.abs(qnorm - 1).max() < 1e-5 and
                   speed[-1] < 0.02)
        check("gt_trajectory_and_quaternion", traj_ok, gt_stats)

        # ================================================================== 4. IMU
        acc = np.column_stack([imu["ax"], imu["ay"], imu["az"]])
        gyr = np.column_stack([imu["gx"], imu["gy"], imu["gz"]])
        rest = gt_ts <= 500_000_000
        acc_rest_mean = acc[rest].mean(axis=0)
        acc_rest_std = acc[rest].std(axis=0)
        gyr_rest_max = np.abs(gyr[rest]).max(axis=0)
        gravity_ok = (np.abs(acc_rest_mean - np.array([0.0, 0.0, 9.80665])).max() < 0.02 and
                      acc_rest_std.max() < 0.02 and gyr_rest_max.max() < 0.005)
        check("imu_rest_gravity_convention", gravity_ok,
              {"rest_acc_mean_mps2": acc_rest_mean.tolist(), "rest_acc_std": acc_rest_std.tolist(),
               "rest_gyro_abs_max_radps": gyr_rest_max.tolist(), "expected_rest_acc": [0.0, 0.0, 9.80665]})

        # yaw-rate from GT vs gyro z (central difference)
        yaw_rate_gt = np.gradient(yaw, 5e-3)
        sl = slice(5, -5)
        gyro_yaw_err = gyr[sl, 2] - yaw_rate_gt[sl]
        gyro_corr = float(np.corrcoef(gyr[sl, 2], yaw_rate_gt[sl])[0, 1])
        gyro_rmse = float(np.sqrt(np.mean(gyro_yaw_err ** 2)))
        gyro_max_abs = float(np.abs(gyr[sl, 2]).max())
        gyro_ok = gyro_corr > 0.995 and gyro_rmse < 0.01 and 0.12 <= gyro_max_abs <= 0.16 and np.abs(gyr[sl, :2]).max() < 1e-3
        report["imu_gyro_vs_gt_yawrate"] = {"corr": gyro_corr, "rmse_radps": gyro_rmse, "max_abs_gyro_z": gyro_max_abs,
                                            "max_abs_gyro_xy": float(np.abs(gyr[sl, :2]).max()), "gt_max_yaw_rate": float(np.abs(yaw_rate_gt[sl]).max())}
        check("imu_gyro_matches_gt_yawrate", gyro_ok, report["imu_gyro_vs_gt_yawrate"])

        # gravity-compensated IMU acceleration in world vs finite difference of GT velocity
        R_all = np.stack([quat_wxyz_to_R(q) for q in quat])
        a_world_from_imu = np.einsum("nij,nj->ni", R_all, acc) + g_world[None, :]
        a_world_gt_back = np.vstack([np.zeros(3), np.diff(vel, axis=0) / 5e-3])  # backward difference, aligned to end-of-step sample
        a_world_gt_cent = np.gradient(vel, 5e-3, axis=0)
        acc_sel = slice(3, -3)
        res_b = a_world_from_imu[acc_sel] - a_world_gt_back[acc_sel]
        res_c = a_world_from_imu[acc_sel] - a_world_gt_cent[acc_sel]
        def rms(a):
            return float(np.sqrt(np.mean(a ** 2)))
        acc_consistency = {
            "backward_diff_rms_xyz_mps2": [rms(res_b[:, i]) for i in range(3)],
            "backward_diff_rms_norm_mps2": rms(res_b),
            "backward_diff_max_abs_mps2": float(np.abs(res_b).max()),
            "central_diff_rms_xyz_mps2": [rms(res_c[:, i]) for i in range(3)],
            "central_diff_rms_norm_mps2": rms(res_c),
            "central_diff_max_abs_mps2": float(np.abs(res_c).max()),
            "corr_ax": float(np.corrcoef(a_world_from_imu[acc_sel, 0], a_world_gt_back[acc_sel, 0])[0, 1]),
            "corr_ay": float(np.corrcoef(a_world_from_imu[acc_sel, 1], a_world_gt_back[acc_sel, 1])[0, 1]),
            "max_abs_gt_accel_x": float(np.abs(a_world_gt_back[acc_sel, 0]).max()),
            "max_abs_gt_accel_y": float(np.abs(a_world_gt_back[acc_sel, 1]).max()),
            "max_abs_a_world_from_imu_xy": float(np.abs(a_world_from_imu[acc_sel, :2]).max()),
            "one_sample_lag_check_rmse_mps2": rms(a_world_from_imu[acc_sel][:-1] - a_world_gt_back[acc_sel][1:]),
        }
        report["imu_accel_vs_gt_world_accel"] = acc_consistency
        acc_ok = (acc_consistency["backward_diff_rms_norm_mps2"] < 0.12 and acc_consistency["corr_ax"] > 0.98 and
                  acc_consistency["corr_ay"] > 0.90 and acc_consistency["max_abs_gt_accel_x"] > 0.5)
        check("imu_accel_matches_gt_gravity_compensated", acc_ok, acc_consistency)

        # ================================================================== 5. sync
        meta_ts = meta["timestamp_ns"].astype(np.int64)
        f_idx = meta["frame_index"].astype(int)
        gt_row_idx = meta["gt_row"].astype(int)
        imu_row_idx = meta["imu_row"].astype(int)
        ts_chain_ok = bool(np.array_equal(meta_ts, gt_ts[gt_row_idx]) and np.array_equal(meta_ts, imu_ts[imu_row_idx]) and
                           np.array_equal(gt_row_idx, f_idx * 10) and np.array_equal(imu_row_idx, f_idx * 10) and
                           np.array_equal(gt_row_idx, np.arange(100) * 10))
        ref_ns = np.round(meta["ref_time_num"] * 1e9 / np.maximum(meta["ref_time_den"], 1)).astype(np.int64)
        ref_expected = np.round((t0_sim + meta_ts / 1e9) * 1e9).astype(np.int64)
        ref_diff = np.abs(ref_ns - ref_expected)
        ref_stereo_diff = np.abs(meta["ref_time_abs_ns"].astype(np.int64) - ref_ns)
        imx = as_float_rows(imx_rows_raw, imx_cols)
        reading_minus_sim = np.abs(imx["reading_time_abs_s"] - imx["sim_time_abs_s"])
        imx_grid_err = np.abs(imx["sim_time_abs_s"] - (t0_sim + imx["timestamp_ns"] / 1e9))
        sync_ok = (ts_chain_ok and ref_diff.max() <= 1_000_000 and ref_stereo_diff.max() == 0 and
                   reading_minus_sim.max() <= 1e-5 and imx_grid_err.max() <= 1e-5)
        sync_detail = {
            "camera_frame_k_equals_gt_and_imu_row_10k": ts_chain_ok,
            "camera_frames": len(meta_ts), "first_last_camera_ts_ns": [int(meta_ts[0]), int(meta_ts[-1])],
            "reference_time_vs_simclock_max_abs_ns": int(ref_diff.max()),
            "stereo_reference_time_ns_equal_all_frames": bool(ref_stereo_diff.max() == 0),
            "imu_reading_time_vs_simclock_max_abs_s": float(reading_minus_sim.max()),
            "sim_time_abs_vs_ts_grid_max_abs_s": float(imx_grid_err.max()),
            "t0_sim_s": t0_sim,
        }
        check("camera_imu_gt_time_alignment", sync_ok, sync_detail)

        # ================================================================== 6. images + stereo consistency
        stats = []
        frame0, frame99 = None, None
        prev = None
        pair_diffs = []
        temporal_diffs = []
        for k in range(n_frames):
            a = np.asarray(Image.open(cam0_files[k]).convert("RGB"))
            b = np.asarray(Image.open(cam1_files[k]).convert("RGB"))
            if a.shape != EXPECTED_IMAGE_SHAPE or b.shape != EXPECTED_IMAGE_SHAPE:
                report["errors"].append(f"frame {k}: bad shape {a.shape}/{b.shape}")
            if k == 0:
                frame0 = a.copy()
            if k == n_frames - 1:
                frame99 = a.copy()
            if prev is not None:
                temporal_diffs.append(float(np.abs(a.astype(np.float32) - prev.astype(np.float32)).mean()))
            prev = a
            pair_diffs.append(float(np.abs(a.astype(np.float32) - b.astype(np.float32)).mean()))
            stats.append({
                "frame": k,
                "cam0": {"mean": float(a.mean()), "std": float(a.std()), "min": int(a.min()), "max": int(a.max()),
                         "nonblack_frac": float((a.max(axis=2) > 8).mean()), "unique_colors": int(len(np.unique(a.reshape(-1, 3), axis=0))),
                         "bytes": cam0_files[k].stat().st_size, "sha256": sha256_file(cam0_files[k])},
                "cam1": {"mean": float(b.mean()), "std": float(b.std()), "min": int(b.min()), "max": int(b.max()),
                         "nonblack_frac": float((b.max(axis=2) > 8).mean()), "unique_colors": int(len(np.unique(b.reshape(-1, 3), axis=0))),
                         "bytes": cam1_files[k].stat().st_size, "sha256": sha256_file(cam1_files[k])},
                "mean_abs_diff_cam0_cam1": pair_diffs[-1],
            })
        means = [s[c]["mean"] for s in stats for c in ("cam0", "cam1")]
        stds = [s[c]["std"] for s in stats for c in ("cam0", "cam1")]
        nonblacks = [s[c]["nonblack_frac"] for s in stats for c in ("cam0", "cam1")]
        uniq = [s[c]["unique_colors"] for s in stats for c in ("cam0", "cam1")]
        img_ok = (min(means) >= 30 and max(means) <= 200 and min(stds) >= 15 and min(nonblacks) >= 0.60 and min(uniq) >= 300)
        report["images"] = {
            "count": 2 * n_frames, "shape_hwc": list(EXPECTED_IMAGE_SHAPE), "dtype": "uint8 RGB",
            "mean_range": [float(min(means)), float(max(means))], "std_range": [float(min(stds)), float(max(stds))],
            "nonblack_frac_range": [float(min(nonblacks)), float(max(nonblacks))],
            "unique_colors_minmax": [int(min(uniq)), int(max(uniq))],
            "bytes_range": [int(min(sizes)), int(max(sizes))],
            "mean_abs_diff_cam0_vs_cam1_range": [float(min(pair_diffs)), float(max(pair_diffs))],
            "temporal_adjacent_frame_diff_mean": float(np.mean(temporal_diffs)),
            "temporal_adjacent_frame_diff_max": float(np.max(temporal_diffs)),
            "frame0_vs_frame99_mean_abs_diff": float(np.abs(frame0.astype(np.float32) - frame99.astype(np.float32)).mean()),
        }
        check("images_nonblank_and_colored", img_ok, {k: report["images"][k] for k in ("count", "shape_hwc", "mean_range", "std_range", "nonblack_frac_range", "unique_colors_minmax")})
        stereo_diff_ok = min(pair_diffs) > 1.0 and np.abs(frame0.astype(np.float32) - frame99.astype(np.float32)).mean() > 2.0
        check("stereo_pairs_differ_and_scene_moves", stereo_diff_ok,
              {"min_cam0_cam1_mean_abs_diff": float(min(pair_diffs)), "max_cam0_cam1_mean_abs_diff": float(max(pair_diffs)),
               "frame0_vs_frame99_mean_abs_diff": report["images"]["frame0_vs_frame99_mean_abs_diff"]})

        # compare PNG stats/hashes against sim_meta
        meta_ok = True
        for k, s in enumerate(stats):
            if abs(meta["cam0_mean"][k] - s["cam0"]["mean"]) > 0.02 or abs(meta["cam1_mean"][k] - s["cam1"]["mean"]) > 0.02:
                meta_ok = False
            if abs(meta["cam0_std"][k] - s["cam0"]["std"]) > 0.02 or abs(meta["cam1_std"][k] - s["cam1"]["std"]) > 0.02:
                meta_ok = False
        # hashes from CSV are strings -> re-read separately
        with open(ds / "sim_meta.csv", newline="", encoding="utf-8") as f:
            meta_str = list(csv.DictReader(f))
        hash_ok = all(meta_str[k]["cam0_sha256"] == stats[k]["cam0"]["sha256"] and meta_str[k]["cam1_sha256"] == stats[k]["cam1"]["sha256"]
                      and int(meta_str[k]["cam0_bytes"]) == stats[k]["cam0"]["bytes"] and int(meta_str[k]["cam1_bytes"]) == stats[k]["cam1"]["bytes"] for k in range(n_frames))
        check("sim_meta_image_stats_and_hashes_match_pngs", meta_ok and hash_ok, {"stats_match": meta_ok, "sha256_bytes_match": hash_ok})

        # ================================================================== 7. sha256sums.txt verification
        manifest_hash_ok = True
        manifest_hash_count = 0
        listed = set()
        for line in (ds / "sha256sums.txt").read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            parts = line.split("  ", 1)
            if len(parts) != 2:
                manifest_hash_ok = False
                continue
            h, rel = parts
            p = ds / rel
            listed.add(rel)
            manifest_hash_count += 1
            if not p.is_file() or sha256_file(p) != h:
                manifest_hash_ok = False
                report["errors"].append(f"sha256 mismatch: {rel}")
        # every core file except the mutable validation outputs must be listed
        core = [f"cam0/{i:06d}.png" for i in range(n_frames)] + [f"cam1/{i:06d}.png" for i in range(n_frames)] + \
               ["manifest.json", "calib.json", "imu.csv", "gt.csv", "sim_meta.csv", "camera_poses.csv", "imu_extended.csv", "scene.usda"]
        unlisted = [c for c in core if c not in listed]
        check("sha256sums_inventory_verified", manifest_hash_ok and not unlisted,
              {"listed_files": manifest_hash_count, "unlisted_core": unlisted})

        # ================================================================== 8. calibration / extrinsics
        # camera_poses.csv vs recomputed from GT + T_BS
        cp = as_float_rows(cp_rows_raw, cp_cols)
        cp_err_pos, cp_err_quat, baseline_err, fwd_err, up_err = 0.0, 0.0, 0.0, 0.0, 0.0
        usd_vs_cp_err = 0.0
        usd_pos_rows = as_float_rows(meta_rows_raw, ["usd_cam0_x", "usd_cam0_y", "usd_cam0_z", "usd_cam1_x", "usd_cam1_y", "usd_cam1_z"])
        for k in range(n_frames):
            g = gt_row_idx[k]
            Rwb = R_all[g]
            pw = pos[g]
            for si, side in enumerate(("cam0", "cam1")):
                twc = Rwb @ t_bs[side] + pw
                qwc = quat_wxyz_mul(quat[g], q_bs)
                cp_pos = np.array([cp[f"{side}_tx"][k], cp[f"{side}_ty"][k], cp[f"{side}_tz"][k]])
                cp_q = np.array([cp[f"{side}_qw"][k], cp[f"{side}_qx"][k], cp[f"{side}_qy"][k], cp[f"{side}_qz"][k]])
                cp_err_pos = max(cp_err_pos, float(np.linalg.norm(cp_pos - twc)))
                dot = abs(float(np.dot(cp_q, qwc)))
                cp_err_quat = max(cp_err_quat, math.degrees(2 * math.acos(min(1.0, dot))))
                usdpos = np.array([usd_pos_rows[f"usd_{side}_x"][k], usd_pos_rows[f"usd_{side}_y"][k], usd_pos_rows[f"usd_{side}_z"][k]])
                usd_vs_cp_err = max(usd_vs_cp_err, float(np.linalg.norm(usdpos - twc)))
                Rwc = quat_wxyz_to_R(qwc)
                fwd = Rwc @ np.array([0.0, 0.0, 1.0])  # optical +Z is forward
                up = Rwc @ np.array([0.0, -1.0, 0.0])  # optical -Y is up
                yaw_g = yaw[g]
                fwd_err = max(fwd_err, float(np.linalg.norm(fwd - np.array([math.cos(yaw_g), math.sin(yaw_g), 0.0]))))
                up_err = max(up_err, float(np.linalg.norm(up - np.array([0.0, 0.0, 1.0]))))
            bl = np.linalg.norm(np.array([cp["cam0_tx"][k], cp["cam0_ty"][k], cp["cam0_tz"][k]]) -
                                np.array([cp["cam1_tx"][k], cp["cam1_ty"][k], cp["cam1_tz"][k]]))
            baseline_err = max(baseline_err, abs(float(bl) - baseline))
        cam_checks = manifest.get("build_checks", {}).get("camera_initial_world", {})
        build_pos_err = 0.0
        if cam_checks:
            for side in ("cam0", "cam1"):
                build_pos_err = max(build_pos_err, float(np.linalg.norm(np.array(cam_checks[side]["world_pos_build"]) - (pos[0] + R_all[0] @ t_bs[side]))))
        # CSV values are rounded to 9 decimals; quaternion-angle error from that rounding is ~0.05 deg.
        extr_ok = (cp_err_pos < 1e-5 and cp_err_quat < 0.2 and usd_vs_cp_err < 1e-3 and baseline_err < 1e-6 and fwd_err < 1e-3 and up_err < 1e-3)
        extr_detail = {
            "camera_poses_vs_gt_TBS_max_pos_err_m": cp_err_pos, "camera_poses_vs_gt_TBS_max_quat_err_deg": cp_err_quat,
            "sim_meta_USD_camera_vs_GTderived_max_pos_err_m": usd_vs_cp_err,
            "baseline_max_abs_err_m": baseline_err, "baseline_m": baseline,
            "forward_axis_max_err": fwd_err, "up_axis_max_err": up_err,
            "initial_build_world_pos_vs_gt_max_err_m": build_pos_err,
            "T_BS_cam0_t": t_bs["cam0"].tolist(), "T_BS_cam1_t": t_bs["cam1"].tolist(), "q_BS_wxyz": q_bs.tolist(),
            "K": K.tolist(), "fx": fx, "fy": fy, "cx": cx, "cy": cy,
        }
        check("calibration_extrinsics_consistent_with_render", extr_ok, extr_detail)

        # ================================================================== 9. SIFT stereo parallax
        sift = cv2.SIFT_create(nfeatures=2500, contrastThreshold=0.02, edgeThreshold=12)
        bf = cv2.BFMatcher()
        parallax_rows = []
        overlay_info = None
        max_par = args.sift_max_frames if args.sift_max_frames > 0 else n_frames

        def imread_gray(path: Path):
            # cv2.imread() cannot open non-ASCII Windows paths; decode bytes instead.
            return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)

        for k in range(max_par):
            g0 = imread_gray(cam0_files[k])
            g1 = imread_gray(cam1_files[k])
            kp0, d0 = sift.detectAndCompute(g0, None)
            kp1, d1 = sift.detectAndCompute(g1, None)
            row = {"frame": k, "kp0": len(kp0) or 0, "kp1": len(kp1) or 0, "ratio_matches": 0, "f_inliers": 0, "final_inliers": 0,
                   "median_d": float("nan"), "p25_d": float("nan"), "p75_d": float("nan"), "median_dy": float("nan"), "positive_frac": float("nan")}
            if d0 is not None and d1 is not None and len(kp0) >= 8 and len(kp1) >= 8:
                knn = bf.knnMatch(d0, d1, k=2)
                good = [m for m, n in knn if m.distance < 0.78 * n.distance]
                row["ratio_matches"] = len(good)
                if len(good) >= 8:
                    p0 = np.float32([kp0[m.queryIdx].pt for m in good])
                    p1 = np.float32([kp1[m.trainIdx].pt for m in good])
                    F, mask = cv2.findFundamentalMat(p0, p1, cv2.FM_RANSAC, 1.5, 0.995)
                    inl = mask.ravel().astype(bool) if mask is not None and len(mask) == len(good) else np.zeros(len(good), bool)
                    row["f_inliers"] = int(inl.sum())
                    d = p0[:, 0] - p1[:, 0]
                    dy = p0[:, 1] - p1[:, 1]
                    sift_sel = inl & (np.abs(dy) <= 4.0) & (d >= 1.0) & (d <= 100.0)
                    row["final_inliers"] = int(sift_sel.sum())
                    if sift_sel.sum() >= 1:
                        dv = d[sift_sel]
                        row["median_d"] = float(np.median(dv))
                        row["p25_d"] = float(np.percentile(dv, 25))
                        row["p75_d"] = float(np.percentile(dv, 75))
                        row["median_dy"] = float(np.median(dy[sift_sel]))
                        row["positive_frac"] = float((dv > 0).mean())
                        row["implied_depth_median_m"] = float(fx * baseline / row["median_d"]) if row["median_d"] > 0 else None
                    if k == 50:
                        # build visual overlay: side-by-side with best 14 filtered inliers (sorted by closeness to median)
                        sel_idx = np.flatnonzero(sift_sel)
                        if len(sel_idx) > 0:
                            med = np.median(d[sel_idx])
                            order = sel_idx[np.argsort(np.abs(d[sel_idx] - med))][:14]
                            overlay_info = {"frame": k, "g0": g0, "g1": g1, "p0": p0, "p1": p1, "sel": order, "d": d, "dy": dy,
                                            "median_d": float(med)}
            parallax_rows.append(row)
            if k % 20 == 0:
                log(f"parallax frame {k}: matches={row['ratio_matches']} inliers={row['final_inliers']} median_d={row['median_d']:.2f}px dy={row['median_dy']:.2f}px")
        good_rows = [r for r in parallax_rows if r["final_inliers"] >= 8 and math.isfinite(r["median_d"])]
        meds = np.array([r["median_d"] for r in good_rows])
        dys = np.array([r["median_dy"] for r in good_rows if math.isfinite(r["median_dy"])])
        pos_fracs = np.array([r["positive_frac"] for r in good_rows])
        par_summary = {
            "frames_checked": max_par,
            "frames_with_valid_parallax(>=8 inliers)": len(good_rows),
            "frames_low_inliers": [r["frame"] for r in parallax_rows if r["final_inliers"] < 8],
            "total_ratio_matches": int(sum(r["ratio_matches"] for r in parallax_rows)),
            "total_final_inliers": int(sum(r["final_inliers"] for r in parallax_rows)),
            "inliers_per_frame_min_median_max": [int(min(r["final_inliers"] for r in good_rows)), float(np.median([r["final_inliers"] for r in good_rows])), int(max(r["final_inliers"] for r in good_rows))] if good_rows else None,
            "per_frame_median_disparity_px": {"min": float(meds.min()), "p25": float(np.percentile(meds, 25)), "median": float(np.median(meds)), "p75": float(np.percentile(meds, 75)), "max": float(meds.max())} if len(meds) else None,
            "per_frame_median_dy_px": {"min": float(dys.min()), "median": float(np.median(dys)), "max": float(dys.max())} if len(dys) else None,
            "positive_disparity_fraction_range": [float(pos_fracs.min()), float(pos_fracs.max())] if len(pos_fracs) else None,
            "sign_convention": "positive = u_cam0 - u_cam1 > 0 (left camera cam0 at +Y, right camera cam1 at -Y)",
            "implied_median_depth_m_fx_B_d": float(fx * baseline / np.median(meds)) if len(meds) and np.median(meds) > 0 else None,
            "expected_disparity_for_depth_1p5_to_8m_px": [float(fx * baseline / 8.0), float(fx * baseline / 1.5)],
            "method": "SIFT(nfeatures=2500, contrastThreshold=0.02) + BFMatcher ratio 0.78 + cv2.findFundamentalMat RANSAC(1.5px) + |dy|<=4px + 1<=d<=100",
        }
        report["parallax"] = par_summary
        par_ok = (len(good_rows) >= 0.9 * max_par and meds.min() >= 4.0 and meds.max() <= 45.0 and
                  np.median(meds) > 0 and np.percentile(meds, 5) > 0 and float(np.abs(dys).max()) <= 2.0 and
                  float(pos_fracs.min()) >= 0.95 and len(good_rows) > 0)
        check("sift_positive_horizontal_disparity", par_ok, {k: par_summary[k] for k in ("frames_checked", "frames_with_valid_parallax(>=8 inliers)", "frames_low_inliers", "per_frame_median_disparity_px", "per_frame_median_dy_px", "positive_disparity_fraction_range", "implied_median_depth_m_fx_B_d")})

        # parallax per-frame csv
        with open(ev_dir / "parallax_per_frame.csv", "w", newline="", encoding="utf-8") as f:
            cols = ["frame", "kp0", "kp1", "ratio_matches", "f_inliers", "final_inliers", "median_d", "p25_d", "p75_d", "median_dy", "positive_frac", "implied_depth_median_m"]
            w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
            w.writeheader()
            for r in parallax_rows:
                w.writerow(r)

        # ================================================================== 10. evidence figures
        evidence = []
        if not args.skip_evidence:
            plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 110})
            t = gt_ts / 1e9
            # ---- contact sheet (PIL): frames 0,25,50,75,99, cam0 left / cam1 right
            sel_frames = [0, 25, 50, 75, 99]
            tile_w, tile_h = 480, 360
            pad, top = 8, 26
            sheet = Image.new("RGB", (2 * tile_w + 3 * pad, len(sel_frames) * (tile_h + top) + pad), (24, 24, 28))
            draw = ImageDraw.Draw(sheet)
            try:
                font = ImageFont.truetype("arial.ttf", 15)
            except Exception:  # noqa: BLE001
                font = ImageFont.load_default()
            for r, k in enumerate(sel_frames):
                y0 = pad + r * (tile_h + top)
                draw.text((pad, y0 + 4), f"frame {k:03d}   t = {k * 0.05:.2f} s   cam0 (left, +Y)", fill=(235, 235, 235), font=font)
                draw.text((pad + tile_w + pad, y0 + 4), f"frame {k:03d}   cam1 (right, -Y)", fill=(235, 235, 235), font=font)
                for c, files in enumerate((cam0_files, cam1_files)):
                    im = Image.open(files[k]).convert("RGB").resize((tile_w, tile_h), Image.LANCZOS)
                    sheet.paste(im, (pad + c * (tile_w + pad), y0 + top))
            cs_path = ev_dir / "contact_sheet.jpg"
            sheet.save(cs_path, quality=90)
            evidence.append(cs_path.name)

            # ---- parallax match overlay (side by side left/right with connecting lines)
            if overlay_info is not None:
                ov = overlay_info
                canvas = np.zeros((480, 640 * 2 + 20, 3), dtype=np.uint8) + 18
                canvas[:, :640] = cv2.cvtColor(ov["g0"], cv2.COLOR_GRAY2BGR)
                canvas[:, 660:] = cv2.cvtColor(ov["g1"], cv2.COLOR_GRAY2BGR)
                colors = [(0, 220, 0), (0, 200, 255), (255, 160, 0), (255, 80, 80), (220, 0, 220), (255, 255, 0)]
                for j, i in enumerate(ov["sel"]):
                    x0, y0 = ov["p0"][i]
                    x1, y1 = ov["p1"][i]
                    col = colors[j % len(colors)]
                    cv2.circle(canvas, (int(round(x0)), int(round(y0))), 3, col, -1)
                    cv2.circle(canvas, (int(round(660 + x1)), int(round(y1))), 3, col, -1)
                    cv2.line(canvas, (int(round(x0)), int(round(y0))), (int(round(660 + x1)), int(round(y1))), col, 1, cv2.LINE_AA)
                cv2.putText(canvas, f"frame {ov['frame']:03d}  |  SIFT+RANSAC matches  |  median disparity = +{ov['median_d']:.2f} px  (u_cam0 - u_cam1)", (10, 22),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.52, (240, 240, 240), 1, cv2.LINE_AA)
                cv2.putText(canvas, "cam0 (left, +Y)", (10, 468), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
                cv2.putText(canvas, "cam1 (right, -Y)", (670, 468), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1, cv2.LINE_AA)
                ovp = ev_dir / "parallax_matches_frame0050.png"
                ok_enc, enc = cv2.imencode(".png", canvas)
                if not ok_enc:
                    raise RuntimeError("cv2.imencode failed for parallax overlay")
                enc.tofile(str(ovp))
                evidence.append(ovp.name)

            # ---- trajectory XY
            fig, ax = plt.subplots(figsize=(7.2, 4.4))
            ax.plot(pos[:, 0], pos[:, 1], "-", color="#1f77b4", lw=1.6, label="GT body (== IMU) path")
            ax.scatter([pos[0, 0]], [pos[0, 1]], c="#2ca02c", s=45, zorder=5, label="start")
            ax.scatter([pos[-1, 0]], [pos[-1, 1]], c="#d62728", s=45, zorder=5, label="end")
            for k in range(0, n_frames, 10):
                g = gt_row_idx[k]
                ax.arrow(pos[g, 0], pos[g, 1], 0.12 * math.cos(yaw[g]), 0.12 * math.sin(yaw[g]),
                         head_width=0.018, color="#ff7f0e", length_includes_head=True, lw=1.0)
            ax.set_xlabel("world X [m]"); ax.set_ylabel("world Y [m]")
            ax.set_title("warehouse_smoke_01 - GT body trajectory (XY, yaw arrows every 0.5 s)")
            ax.set_aspect("equal", adjustable="datalim"); ax.legend(loc="lower right", fontsize=8)
            fig.tight_layout(); p = ev_dir / "trajectory_xy.png"; fig.savefig(p, dpi=120); plt.close(fig); evidence.append(p.name)

            # ---- speed + yaw
            fig, axes = plt.subplots(2, 1, figsize=(7.4, 5.0), sharex=True)
            axes[0].plot(t, speed, color="#1f77b4", label="GT |v_xy| [m/s]")
            axes[0].plot(t, gyr[:, 2] * 0 + np.abs(gyr[:, 2]), color="#d62728", alpha=0.6, lw=0.8, label="|gyro_z| [rad/s] (same axis)")
            axes[0].set_ylabel("m/s  /  rad/s"); axes[0].legend(fontsize=8, loc="upper right")
            axes[0].set_title("GT speed, yaw and physical IMU yaw-rate")
            axes[1].plot(t, np.degrees(yaw), color="#2ca02c", label="GT yaw [deg]")
            axes[1].plot(t, np.degrees(np.cumsum(gyr[:, 2]) * 5e-3), "--", color="#9467bd", lw=1.0, label="integrated gyro_z [deg]")
            axes[1].set_xlabel("session time [s]"); axes[1].set_ylabel("yaw [deg]"); axes[1].legend(fontsize=8)
            fig.tight_layout(); p = ev_dir / "speed_yaw.png"; fig.savefig(p, dpi=120); plt.close(fig); evidence.append(p.name)

            # ---- IMU signals
            fig, axes = plt.subplots(2, 1, figsize=(7.6, 5.2), sharex=True)
            for i, (nm, col) in enumerate(zip(("ax", "ay", "az"), ("#d62728", "#2ca02c", "#1f77b4"))):
                axes[0].plot(t, acc[:, i], color=col, lw=0.8, label=f"{nm} (mean {acc[:, i].mean():+.2f})")
            axes[0].set_ylabel("accel [m/s^2]"); axes[0].legend(fontsize=8, ncol=3, loc="lower right")
            axes[0].set_title("Physical IMU: specific force including gravity (rest az ~ +9.80665)")
            for i, (nm, col) in enumerate(zip(("gx", "gy", "gz"), ("#d62728", "#2ca02c", "#1f77b4"))):
                axes[1].plot(t, gyr[:, i], color=col, lw=0.8, label=f"{nm} (max|.| {np.abs(gyr[:, i]).max():.3f})")
            axes[1].set_xlabel("session time [s]"); axes[1].set_ylabel("gyro [rad/s]"); axes[1].legend(fontsize=8, ncol=3, loc="upper right")
            fig.tight_layout(); p = ev_dir / "imu_signals.png"; fig.savefig(p, dpi=120); plt.close(fig); evidence.append(p.name)

            # ---- IMU gravity-compensated accel vs GT finite-difference accel
            fig, axes = plt.subplots(2, 1, figsize=(7.6, 5.0), sharex=True)
            for i, (nm, col) in enumerate(zip(("x", "y"), ("#1f77b4", "#2ca02c"))):
                axes[0].plot(t, a_world_gt_back[:, i], color=col, lw=1.2, alpha=0.55, label=f"GT dv/dt {nm}")
                axes[0].plot(t, a_world_from_imu[:, i], color=col, lw=0.8, ls="--", label=f"IMU-gravity {nm}")
            axes[0].set_ylabel("world accel [m/s^2]"); axes[0].legend(fontsize=7, ncol=2, loc="upper right")
            axes[0].set_title("Gravity-compensated IMU accelerometer vs finite-difference GT velocity")
            axes[1].plot(t[acc_sel], res_b[:, 0], color="#1f77b4", lw=0.8, label="residual x")
            axes[1].plot(t[acc_sel], res_b[:, 1], color="#2ca02c", lw=0.8, label="residual y")
            axes[1].plot(t[acc_sel], res_b[:, 2], color="#d62728", lw=0.8, label="residual z")
            axes[1].set_xlabel("session time [s]"); axes[1].set_ylabel("residual [m/s^2]"); axes[1].legend(fontsize=8, ncol=3)
            axes[1].set_title(f"residual RMS norm = {acc_consistency['backward_diff_rms_norm_mps2']:.4f} m/s^2 (backward diff, n={len(res_b)})")
            fig.tight_layout(); p = ev_dir / "imu_vs_gt_accel.png"; fig.savefig(p, dpi=120); plt.close(fig); evidence.append(p.name)

            # ---- disparity per frame
            fig, ax = plt.subplots(figsize=(7.4, 3.3))
            fr = [r["frame"] for r in parallax_rows if r["final_inliers"] >= 8]
            md = np.array([r["median_d"] for r in parallax_rows if r["final_inliers"] >= 8])
            lo = np.array([r["p25_d"] for r in parallax_rows if r["final_inliers"] >= 8])
            hi = np.array([r["p75_d"] for r in parallax_rows if r["final_inliers"] >= 8])
            ax.fill_between(fr, lo, hi, color="#1f77b4", alpha=0.25, label="IQR")
            ax.plot(fr, md, color="#1f77b4", lw=1.0, label="median disparity (SIFT+RANSAC)")
            ax.axhline(0, color="k", lw=0.8)
            ax.set_xlabel("camera frame index (20 Hz)"); ax.set_ylabel("u_cam0 - u_cam1 [px]")
            ax.set_title("Left-right disparity per frame: positive -> correct sign for cam0 left (+Y), cam1 right (-Y)")
            ax.legend(fontsize=8)
            fig.tight_layout(); p = ev_dir / "disparity_per_frame.png"; fig.savefig(p, dpi=120); plt.close(fig); evidence.append(p.name)

        report["evidence_files"] = evidence

        # ================================================================== overall
        critical = ["files_required_present", "camera_png_inventory", "png_file_sizes", "csv_headers", "csv_row_counts",
                    "csv_numeric_and_timestamps", "gt_trajectory_and_quaternion", "imu_rest_gravity_convention",
                    "imu_gyro_matches_gt_yawrate", "imu_accel_matches_gt_gravity_compensated",
                    "camera_imu_gt_time_alignment", "images_nonblank_and_colored", "stereo_pairs_differ_and_scene_moves",
                    "sim_meta_image_stats_and_hashes_match_pngs", "sha256sums_inventory_verified",
                    "calibration_extrinsics_consistent_with_render", "sift_positive_horizontal_disparity"]
        passed_all = all(report["checks"].get(c, {}).get("passed", False) for c in critical)
        report["overall_passed"] = bool(passed_all and not report["errors"])
        report["critical_checks"] = critical
        report["failed_checks"] = [c for c in critical if not report["checks"].get(c, {}).get("passed", False)]
        report["total_wall_s"] = round(time.perf_counter() - started, 2)
        report["validated_utc_end"] = datetime.now(timezone.utc).isoformat()
        out_path.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        log(f"OVERALL {'PASS' if report['overall_passed'] else 'FAIL'} | failed={report['failed_checks']} | report={out_path} | wall={report['total_wall_s']}s")
        print(f"XJ_ISAAC_SCRIPT_END exit={0 if report['overall_passed'] else 1}", flush=True)
        return 0 if report["overall_passed"] else 1
    except BaseException:
        traceback.print_exc()
        report["errors"].append(traceback.format_exc())
        report["total_wall_s"] = round(time.perf_counter() - started, 2)
        try:
            out_path.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass
        print("XJ_ISAAC_SCRIPT_END exit=1", flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
