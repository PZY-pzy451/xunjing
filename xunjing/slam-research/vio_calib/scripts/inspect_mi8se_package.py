"""Inspect the Mi 8 SE calibration package (zip) to determine whether it supports
dynamic camera-IMU calibration (td / translation). Read-only on zip; writes JSON+txt summary into vio_calib/results/mi8se_inspect/."""
import json, zipfile, io, csv, statistics, math
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ZIP = Path(r"D:\视觉仓储\视觉仓储_手机采集APK\datas\session_20261228_134634_calibration_package.zip")
OUT = ROOT / "results" / "mi8se_inspect"
OUT.mkdir(parents=True, exist_ok=True)

zf = zipfile.ZipFile(ZIP)
names = zf.namelist()
summary = {"zip": str(ZIP), "size_bytes": ZIP.stat().st_size, "n_entries": len(names)}
imgs = [n for n in names if n.lower().endswith((".jpg", ".jpeg", ".png"))]
imujson = [n for n in names if n.endswith(".json")]
imucsv = [n for n in names if n.endswith(".csv")]
summary["n_images"] = len(imgs)
summary["json_files"] = [Path(n).name for n in imujson]
summary["imu_csvs"] = [Path(n).name for n in imucsv]
summary["image_names"] = [Path(n).name for n in imgs]

# --- profile snapshot ---
for n in imujson:
    if "calibration_profile_snapshot" in n:
        prof = json.loads(zf.read(n))
        summary["profile_snapshot"] = prof

# --- session manifest ---
for n in imujson:
    if n.endswith("session_manifest.json"):
        man = json.loads(zf.read(n))
        summary["manifest_top_keys"] = list(man.keys())
        # keep small structural summary, not all base64
        def trim(o, depth=0):
            if depth > 2:
                return "..."
            if isinstance(o, dict):
                return {k: trim(v, depth + 1) for k, v in list(o.items())[:30]}
            if isinstance(o, list):
                return {"len": len(o), "first": trim(o[0], depth + 1) if o else None}
            if isinstance(o, str) and len(o) > 200:
                return o[:200] + "..."
            return o
        summary["manifest_trim"] = trim(man)
        photos = man.get("photos") or []
        summary["photo_times"] = [{k: p.get(k) for k in ("photo_file", "captured_at_utc_ms", "image_timestamp_ns", "sensor_timestamp_ns", "imu_nearest_available", "imu_nearest")} for p in photos]
        summary["photo_interval_ms"] = [float(photos[i + 1].get("captured_at_utc_ms", 0)) - float(photos[i].get("captured_at_utc_ms", 0)) for i in range(len(photos) - 1)] if len(photos) > 1 else []
        summary["imu_manifest"] = man.get("imu")
        summary["timeline"] = man.get("timeline")

# --- imu meta + csv stats ---
imu_stats = []
for n in names:
    if n.endswith(".meta.json"):
        meta = json.loads(zf.read(n))
        base = n[:-len(".meta.json")]
        csvname = base + ".csv"
        st = {"meta_file": Path(n).name, "meta": meta}
        if csvname in names:
            raw = zf.read(csvname).decode("utf-8", errors="replace").splitlines()
            rows = [r for r in raw if r.strip() and not r.lstrip().startswith("#")]
            header = raw[0] if raw else ""
            st["header"] = header
            acc, gyr = [], []
            for r in rows[1:]:
                parts = [p.strip() for p in r.split(",")]
                if len(parts) < 7:
                    continue
                try:
                    row = [float(parts[0]), float(parts[1]), float(parts[3]), float(parts[4]), float(parts[5]), float(parts[6])]
                except Exception:
                    continue
                if "accel" in parts[2].lower():
                    acc.append(row)
                elif "gyro" in parts[2].lower():
                    gyr.append(row)
            st["n_accel"] = len(acc); st["n_gyro"] = len(gyr)
            for label, arr in (("accel", acc), ("gyro", gyr)):
                if not arr:
                    continue
                a = np.array(arr)
                ts = a[:, 0] * 1e-9
                xyz = a[:, 2:5]
                norm = np.linalg.norm(xyz, axis=1)
                dt = np.diff(ts)
                st[label] = {
                    "n": int(len(arr)),
                    "t_first": float(ts[0]), "t_last": float(ts[-1]), "duration_s": float(ts[-1] - ts[0]),
                    "dt_median_ms": float(np.median(dt) * 1000) if len(dt) else None,
                    "dt_min_ms": float(dt.min() * 1000) if len(dt) else None,
                    "dt_max_ms": float(dt.max() * 1000) if len(dt) else None,
                    "rate_hz": float(1.0 / np.median(dt)) if len(dt) and np.median(dt) > 0 else None,
                    "norm_mean": float(norm.mean()), "norm_std": float(norm.std()),
                    "norm_min": float(norm.min()), "norm_max": float(norm.max()),
                    "norm_p50": float(np.percentile(norm, 50)), "norm_p95": float(np.percentile(norm, 95)),
                    "norm_p99": float(np.percentile(norm, 99)),
                }
                if label == "gyro":
                    st["gyro_gt_0.05_frac"] = float((norm > 0.05).mean())
                    st["gyro_gt_0.2_frac"] = float((norm > 0.2).mean())
                    st["gyro_gt_0.5_frac"] = float((norm > 0.5).mean())
                    # time with |w|>0.1 split by 1s bins, to see whether motion is bursty vs stationary
                    bins = np.floor(ts - ts[0]).astype(int)
                    moving_bins = sorted(set(int(b) for b in bins[norm > 0.1]))
                    st["moving_seconds_gt_0.1"] = len(moving_bins)
                    st["moving_bin_indices"] = moving_bins[:120]
                if label == "accel":
                    st["accel_gt_10.5_frac"] = float((norm > 10.5).mean())
                    st["accel_lt_9.2_frac"] = float((norm < 9.2).mean())
        imu_stats.append(st)
summary["imu_stats"] = imu_stats

# photo sidecar timestamps: first photo sidecar
for n in imujson:
    if n.endswith("_cam0.json") and "IMG_" in n:
        side = json.loads(zf.read(n))
        summary["first_photo_sidecar_keys"] = list(side.keys())
        summary["first_photo_sidecar_trim"] = {k: (v if not isinstance(v, str) or len(v) < 160 else v[:160] + "...") for k, v in side.items()}
        break

(OUT / "mi8se_inspect.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps(summary, ensure_ascii=False, indent=2)[:12000])
