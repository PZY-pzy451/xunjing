#!/usr/bin/env python3
"""Build a schema-compatibility variant of the synthetic fixture that mirrors android-build v10's actual
DynamicCalibActivity output: meta.imu.accelerometer/gyroscope (not accel/gyro), extra imu.csv columns
(callback_elapsed_ns,system_time_ms), extra frames.csv columns (system_time_ms,width,height,jpeg_bytes),
assumed pinhole intrinsics. Still synthetic (NOT real Android capture)."""
import csv, json, shutil
from pathlib import Path

DCT = Path(__file__).resolve().parents[1] / "results" / "dynamic_capture_test"
SRC = DCT / "fixture" / "xunjing_dynamic_calib_synthetic_euroc_40s"
OUT = DCT / "_compat" / "xunjing_dynamic_calib_compat_android_schema"


def main():
    if OUT.exists():
        shutil.rmtree(OUT)
    shutil.copytree(SRC, OUT)
    meta = json.loads((OUT / "meta.json").read_text(encoding="utf-8"))
    im = meta["imu"]
    im["accelerometer"] = im.pop("accel"); im["gyroscope"] = im.pop("gyro")
    im["requested_delay_us"] = 0
    meta["schema"] = "xunjing.dynamic_calib.v1"
    meta["data_origin"] = "schema_compat_variant_of_synthetic_euroc (NOT real phone)"
    meta["is_real_mobile_capture"] = False
    meta["is_emulator"] = False
    meta["notes"] = meta.get("notes", "") + " | schema-compat variant: android-build extra columns / accelerometer+gyroscope keys."
    meta["camera"]["intrinsics"]["source"] = "assumed"
    meta["camera"]["yuv_size"] = "640x480"
    meta["app_version"] = "10.0.0"
    (OUT / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    # imu.csv: append callback_elapsed_ns,system_time_ms
    rows = list(csv.reader(open(OUT / "imu.csv", encoding="utf-8", newline="")))
    h = rows[0] + ["callback_elapsed_ns", "system_time_ms"]
    out = [h]
    for r in rows[1:]:
        ts = int(r[0]); out.append(r + [str(ts + 40_000_000), f"{1_798_500_000_000 + int(r[1]) / 1e6:.0f}"])
    with open(OUT / "imu.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows(out)

    # frames.csv: append system_time_ms,width,height,jpeg_bytes
    rows = list(csv.reader(open(OUT / "frames.csv", encoding="utf-8", newline="")))
    h = rows[0] + ["system_time_ms", "width", "height", "jpeg_bytes"]
    out = [h]
    for r in rows[1:]:
        jb = (OUT / r[1]).stat().st_size
        out.append(r + [f"{1_798_500_000_000 + int(r[2]) / 1e6:.0f}", "640", "480", str(jb)])
    with open(OUT / "frames.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows(out)
    print("wrote schema-compat variant:", OUT)


if __name__ == "__main__":
    main()
