# v21.0.0/code30 — Lean fix (based on v20) — Evidence Index

Generated 2026-12-29T19:20:24+08:00

> P0: main YOLO default OFF + lean main/More notes; Stream lean (semantic removed, UI<=4Hz, no per-frame big allocs, F log every 5 frames, AppLog); DenseKeyframeCapture IO backpressure + 22s finalize; main save->dense explicit toasts/logs; Stream 保存+稠密 end-to-end. API35 x86 AVD only; offline DEMO; no GT/ATE; Mi8SE/arm64 run untested; old artifacts frozen; v8 recommended stable; v14 calibration frozen; v16/v17/v18 retained; v20 frozen; no Git push.

## PASS (verified on final bench `819845a0…`)

- Main replay 120f: 5.339s/22.47fps; yoloRuns=0 yolo=off; 40/40 keyframes (images_moved=40, skipped=0, waited=12ms) → ONDEVICE done **V=29076 T=50778 P=29076 ms=14914** → DENSE_3D_OPEN (`ondevice_map_20261229_110651`).
- Stream replay 239f: FORWARD 5.819s / RETURN 12.019s; tracked 235 / ready 200 / fused 199 / depth 30 / loops 11 / drops 0 / **semantic=0**; 38 real forward keyframes; F logs 56; SEM/YOLO 0.
- Stream 保存+稠密: STREAM_SAVE_DENSE poses=235 kfSaved=38 bytes=613262 → KEYFRAME saved 38/38 images → ONDEVICE done **keyframes=38/38 V=21543 T=35503 P=21543 ms=14332** → DENSE_3D_OPEN (`ondevice_map_20261229_110517`).
- Lean UI: More visible nodes 70, long texts >70 visible = 0; main/More/Stream screenshots (preview/); AppLog init/crash/session (12 STREAM events); PSS 112,798kB / RSS 210,516kB / swap 680kB; no FATAL/OOM.

## Honest gaps

- **Stream live (corrected)**: image stream + IMU + UI VERIFIED on API35 (XJ21 frames=332, gyro=2712/accel=2713, drops=268 over 27.377s, preview visible, UI 实时相机 · 跳过 246); tracked=0 static virtual scene -> VIO tracking NOT verified; live F logs none (tracked0); live JPEG keyframe fallback not triggered; drops/s −30% vs v20 (345/24.6s). `E/MonoSlam: CAMERA_FAIL 相机断开 onDisconnected` is the OLD MonoSlamActivity prior-camera stale log on page switch, NOT StreamActivity failure (XJ21 has no FAIL; streaming continues 27s).
- API29 v21 quick: launch/main/More(71 nodes, long>70=0)/Stream idle(20 lean nodes) PASS with ON_CREATE v21.0.0-x86_64-bench code=30; main replay attempted -> 104s timeout, no MAP_SAVED_OK; API29 replay/auto-dense/Stream replay/API29 live NOT verified (timeboxed).
- Stream dense debugging: map_points empty → too few map_points; trajectory anchors → valid depth alignment 0/38; real Frame.map3d landmarks → success (documented).
- Failure branches (no tracked frames, kf<2, auto-off, native unavailable, auto-start fail) implemented but not triggered/tested; YOLO opt-in; HomeDetect; LogDiag click; v17 loop; v14 device regression; API29 v21; Mi8SE/arm64 run — not tested.

## Files

- `preview/` 8 key screenshots; `device-run/` final-bench screenshots (v21-40..44, v21-50..58), UI XML, final logcats, session logs, meminfo, device-results.json, records (Stream/main map.json + dense_keyframes.json); `device-run/earlier-builds/` intermediate benches (not final evidence).
- `scripts/`: patches (dense/main/misc), StreamActivity_v21.java, drivers stage1–6, collect, build logs; `source/`: v21 key sources + v20-backup (60 files).
- Delivery `视觉仓储_手机采集APK/v21.0.0-lean-fix/`: arm64 APK 162,706,610B `4f5801a7…` (not run); x86 bench 197,029,611B `819845a0…`; zip; README; 8 previews; SHA256SUMS.txt.
