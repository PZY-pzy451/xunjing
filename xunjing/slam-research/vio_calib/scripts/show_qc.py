#!/usr/bin/env python3
"""Print compact QC + result summary for a calibrate_dynamic_capture.py output dir."""
import json, sys
from pathlib import Path

d = Path(sys.argv[1])
q = json.loads((d / "qc.json").read_text(encoding="utf-8"))
print("overall", q["overall"], "ready_for_R_td", q["ready_for_R_td"], "fails", q["fails"], "warns", q["warns"])
for c in q["checks"]:
    print(f"  {c['check']:42s} {str(c['value']):>22s} {c['level']}")
print("frames", q["n_frames"], "dur", round(q["frames_duration_s"], 2), "fps", round(q["fps_effective"], 2),
      "gap", {k: round(v, 1) for k, v in q["frame_gap_ms"].items()}, "dropped_est", q["dropped_frames_est"])
i = q["imu"]
print("imu accel", i["n_accel"], "gyro", i["n_gyro"], "rates", round(i["accel_rate_hz"], 2), round(i["gyro_rate_hz"], 2),
      "gyro norm", {k: round(v, 5) for k, v in i["gyro_norm_rad_s"].items()}, "accel mean", round(i["accel_norm_mean"], 3),
      "astd", [round(x, 4) for x in i["accel_axis_std"]], "gstd", [round(x, 5) for x in i["gyro_axis_std"]])
print("overlap", round(q["overlap_s"], 2), "margins", round(q["margin_before_s"], 3), round(q["margin_after_s"], 3))
print("timebase", q["timebase"])
print("static", q["static_window"])
r = json.loads((d / "result.json").read_text(encoding="utf-8"))
print("status", r["status"], "handeye", r.get("handeye"), "translation", r.get("translation_exploratory"))
print("camera", {k: r["camera_trajectory"].get(k) for k in ("status", "source", "orb_run_tail", "n_poses")})
