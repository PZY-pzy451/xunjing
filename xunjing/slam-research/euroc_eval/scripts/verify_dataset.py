#!/usr/bin/env python3
"""Verify the downloaded/extracted EuRoC MH_01_easy (ASL format) dataset.

Checks: inner zip CRC (testzip), file counts vs CSV rows, timestamp monotonicity and
cam0/cam1 sync, IMU/GT sample rates, GT quaternion norms, PNG headers (all files) and
full decode of a sample using Pillow if available. Writes JSON next to the dataset.
"""
import csv
import hashlib
import json
import os
import struct
import sys
import time

DEST = r"D:\视觉仓储\xunjing\slam-research\datasets\Euroc"
ZIP = os.path.join(DEST, "MH_01_easy.zip")
MAV0 = os.path.join(DEST, "MH_01_easy", "mav0")


def read_csv(p):
    rows = []
    with open(p, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            rows.append(s.split(","))
    return rows


def main():
    out = {"dataset": "EuRoC MAV MH_01_easy", "path": MAV0, "checks": {}}
    t0 = time.time()
    # 1) zip integrity
    import zipfile
    with zipfile.ZipFile(ZIP) as zf:
        bad = zf.testzip()
        names = zf.namelist()
    out["checks"]["inner_zip_testzip"] = "OK" if bad is None else f"BAD:{bad}"
    out["checks"]["inner_zip_entries"] = len(names)
    out["checks"]["inner_zip_bytes"] = os.path.getsize(ZIP)
    h = hashlib.sha256()
    with open(ZIP, "rb") as f:
        while True:
            b = f.read(8 * 1024 * 1024)
            if not b:
                break
            h.update(b)
    out["inner_zip_sha256"] = h.hexdigest()
    out["checks"]["zip_verified_seconds"] = round(time.time() - t0, 1)

    # 2) cam csv counts
    cams = {}
    for cam in ("cam0", "cam1"):
        d = os.path.join(MAV0, cam, "data")
        rows = read_csv(os.path.join(MAV0, cam, "data.csv"))
        pngs = sorted(x for x in os.listdir(d) if x.endswith(".png"))
        ts = [int(r[0]) for r in rows]
        names_in_csv = [r[1].strip() for r in rows]
        cams[cam] = {"csv_rows": len(rows), "png_files": len(pngs), "all_csv_files_exist": all(os.path.exists(os.path.join(d, n)) for n in names_in_csv),
                     "all_png_listed": sorted(names_in_csv) == pngs, "t_first_ns": ts[0], "t_last_ns": ts[-1],
                     "duration_s": (ts[-1] - ts[0]) / 1e9,
                     "strictly_increasing": all(b > a for a, b in zip(ts, ts[1:])),
                     "median_dt_ms": sorted([(b - a) / 1e6 for a, b in zip(ts, ts[1:])])[len(ts) // 2]}
    out["cam0"] = cams["cam0"]
    out["cam1"] = cams["cam1"]
    # cam0/cam1 sync
    c0 = [int(r[0]) for r in read_csv(os.path.join(MAV0, "cam0", "data.csv"))]
    c1 = [int(r[0]) for r in read_csv(os.path.join(MAV0, "cam1", "data.csv"))]  # same path, kept for clarity
    n = min(len(c0), len(c1))
    diffs = [abs(c0[i] - c1[i]) for i in range(n)]
    out["cam_sync"] = {"n_compared": n, "exact_equal": sum(1 for d in diffs if d == 0),
                       "max_abs_diff_ns": max(diffs) if diffs else None}

    # 3) IMU
    imu = read_csv(os.path.join(MAV0, "imu0", "data.csv"))
    its = [int(r[0]) for r in imu]
    dts = [(b - a) / 1e6 for a, b in zip(its, its[1:])]
    out["imu0"] = {"csv_rows": len(imu), "cols": len(imu[0]) if imu else 0,
                   "t_first_ns": its[0], "t_last_ns": its[-1], "duration_s": (its[-1] - its[0]) / 1e9,
                   "strictly_increasing": all(b > a for a, b in zip(its, its[1:])),
                   "mean_dt_ms": sum(dts) / len(dts), "min_dt_ms": min(dts), "max_dt_ms": max(dts),
                   "rate_hz_estimate": 1000.0 / (sum(dts) / len(dts))}
    # 4) GT
    gt = read_csv(os.path.join(MAV0, "state_groundtruth_estimate0", "data.csv"))
    gts = [int(r[0]) for r in gt]
    qn = []
    for r in gt:
        qw, qx, qy, qz = map(float, r[4:8])
        qn.append((qw * qw + qx * qx + qy * qy + qz * qz) ** 0.5)
    out["groundtruth"] = {"csv_rows": len(gt), "cols": len(gt[0]) if gt else 0,
                          "t_first_ns": gts[0], "t_last_ns": gts[-1], "duration_s": (gts[-1] - gts[0]) / 1e9,
                          "strictly_increasing": all(b > a for a, b in zip(gts, gts[1:])),
                          "quat_norm_min": min(qn), "quat_norm_max": max(qn),
                          "gt_start_minus_cam0_start_ms": (gts[0] - c0[0]) / 1e6,
                          "gt_end_minus_cam0_end_ms": (gts[-1] - c0[-1]) / 1e6}

    # 5) PNG headers for every image (IHDR: width,height,bitdepth,colortype)
    bad_png = []
    dims = {}
    for cam in ("cam0", "cam1"):
        d = os.path.join(MAV0, cam, "data")
        for fn in os.listdir(d):
            if not fn.endswith(".png"):
                continue
            with open(os.path.join(d, fn), "rb") as f:
                sig = f.read(8)
                ln, typ = struct.unpack(">I4s", f.read(8))
                w, hgt, bd, ct = struct.unpack(">IIBB", f.read(10))
            key = f"{w}x{hgt},bit{bd},ct{ct}"
            dims[key] = dims.get(key, 0) + 1
            if sig != b"\x89PNG\r\n\x1a\n":
                bad_png.append(fn)
    out["png_headers"] = {"dimension_histogram": dims, "bad_signature_count": len(bad_png),
                          "expected_752x480": sum(v for k, v in dims.items() if k.startswith("752x480"))}

    # 6) full decode of sample images with Pillow (if available)
    try:
        from PIL import Image
        import numpy as np
        samples = []
        for cam in ("cam0", "cam1"):
            ts = [int(r[0]) for r in read_csv(os.path.join(MAV0, cam, "data.csv"))]
            idxs = [0, len(ts) // 3, 2 * len(ts) // 3, len(ts) - 1]
            for i in idxs:
                p = os.path.join(MAV0, cam, "data", f"{ts[i]}.png")
                im = Image.open(p)
                a = np.asarray(im)
                samples.append({"cam": cam, "idx": i, "shape": list(a.shape), "dtype": str(a.dtype),
                                "mean": round(float(a.mean()), 3), "std": round(float(a.std()), 3),
                                "min": int(a.min()), "max": int(a.max()), "nonzero_fraction": round(float((a > 0).mean()), 4)})
        out["sample_decode"] = samples
    except Exception as e:  # noqa: BLE001
        out["sample_decode_error"] = repr(e)

    out["elapsed_s"] = round(time.time() - t0, 1)
    out["all_critical_checks_passed"] = (
        out["checks"]["inner_zip_testzip"] == "OK"
        and cams["cam0"]["csv_rows"] == cams["cam0"]["png_files"] == 3682
        and cams["cam1"]["csv_rows"] == cams["cam1"]["png_files"] == 3682
        and cams["cam0"]["all_csv_files_exist"] and cams["cam1"]["all_csv_files_exist"]
        and out["cam_sync"]["exact_equal"] == n
        and out["imu0"]["strictly_increasing"] and out["groundtruth"]["strictly_increasing"]
        and out["groundtruth"]["quat_norm_min"] > 0.99 and out["groundtruth"]["quat_norm_max"] < 1.01
        and sum(v for k, v in dims.items() if k.startswith("752x480")) == 7364
        and len(bad_png) == 0
    )
    dst = os.path.join(DEST, "MH_01_easy.verify.json")
    with open(dst, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
