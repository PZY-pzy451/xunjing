# v14 patch: gyro magnitude gate (g25 / g10) + B10 f_scale_rad=0.002 — apply here

**Base:** Android v13 sources as of 2026-12-29 (`xunjing/android/app/src/main/...`), copied read-only into `orig/`.
**Files changed (4):** `app/src/main/cpp/klt_relrot_jni.cpp`, `app/src/main/java/com/xunjing/slam/KltRelRotNative.java`, `app/src/main/java/com/xunjing/slam/OnDeviceCalibActivity.java`, `app/src/main/java/com/xunjing/slam/OnDeviceHandEye.java`.
**Apply:** from `xunjing/android` project root:
```bash
cd /path/to/xunjing/android
patch -p1 --dry-run < /path/to/vio_calib/klt_diag/patch/v14_klt_gate.diff   # check
patch -p1 < /path/to/vio_calib/klt_diag/patch/v14_klt_gate.diff
```
Dry-run/apply verified against temp copies; after apply md5 equals `patched/*`. Or copy/replace with `patched/` files (same content). **We did not modify Android.** Per-file diffs also in `klt_relrot_jni.cpp.diff`, `KltRelRotNative.java.diff`, `OnDeviceCalibActivity.java.diff`, `OnDeviceHandEye.java.diff`.

## Gate definition (confirmed from host `klt_relrot_avg.cpp`; DEGREES, not 0.10/0.25 rad)
- `gateDeg` unit = **degree**. **g10 = 10.0°, g25 = 25.0°**; `<=0` disables. Primary = **g25 (25.0)**; alt = **g10 (10.0)**.
- **Edge-level**, at edge creation (`nativeStep`, after `a=angDeg(bestR)` & maxAng check, before push_back); rejected edge not added. Filtering before averaging is equivalent; patch matches host (edge creation).
- **Reject if** `ga > 0 && |a - ga| > gateDeg`, where
  - `a` = angle of essential `R_rel` (cam_j←cam_i), degrees (`angDeg`);
  - `ga` = magnitude of bias-corrected gyro vector integral over `[frame_i.ts, frame_j.ts]`, degrees:
    - gyro timestamps `d.gyroT` **seconds** (`ts/1e9`), `d.gyro` x,y,z **rad/s**;
    - `dt=mean(diff(gyroT))`; `nw=max(5,round(1.0/dt))`; static bias = mean of lowest-variance 1 s sliding window (step `max(1,nw/4)`);
    - `gcum[k]=Σ ((g[m]-bias)+(g[m-1]-bias))*0.5*dt_m`; `ga=|gcum[ib]-gcum[ia]|*180/π`, `ia/ib=lower_bound(gyroT, ts*1e-9)` (frame sensor_timestamp_ns, clamp, swap if tb<ta).
  - **Only gyro magnitude used**; no axes/td/direction; no other KLT/RANSAC/averaging/B10 logic/threshold changed.
- Host prototype reference: `android/build-logs/slam-12.0.0-ondevice-orbcalib/klt_relrot_avg.cpp` lines ~63–75 + `run_klt_gate.sh` (`... gateDeg ...`); host g10/g25 results in `../REPORT_KLTT_GATE_PATCH.md` §3.

## New JNI (KltRelRotNative.java)
```java
public static native void nativeSetFrameTs(long handle, long[] tsNs);                 // all frame sensor ts, call once before loop
public static native int  nativeSetGyro(long handle, double[] tsSec, double[] gx, double[] gy, double[] gz, double gateDeg); // returns 1 if ready
```
- Native computes bias+cumulative in `nativeSetGyro`; `nativeStep` gate is OFF unless `nativeSetGyro(..., gateDeg>0)` was called; existing signatures/behavior unchanged (v13 ungated = don't call, or gateDeg=0).
- `nativeStats` JSON adds `gate_deg, gate_enabled, gyro_ready, gate_candidates, gate_rejected, gate_mean_abs_diff_deg` — check on device that `gate_enabled=1` and `gate_rejected>0`.

## Activity edits (included in diff)
- Constants (~line 69): `KLT_GATE_DEG = 25.0` (`10.0` for g10; `0` disables); `B10_OPTIONS_JSON = "{\"f_scale_rad\":0.002}"` (was `"{}"`).
- `runKltAttempt` after `nativeCreate`: build `allTs[i]=d.frames.get(i).tsNs` → `nativeSetFrameTs`; split `d.gyroT`/`d.gyro` into gx/gy/gz → `nativeSetGyro(h, d.gyroT, gx, gy, gz, KLT_GATE_DEG)`; log `ODC_KLT_GATE requested/ready/gyroN`.
- B10 call: `nativeCalibrateFromStrings(..., B10_OPTIONS_JSON)` (line ~354).
- KLT config JSON adds `gyro_gate_deg`, `b10_f_scale_rad`; TUM header updated; stats unchanged otherwise.
- `OnDeviceHandEye.F_SCALE` `0.02 → 0.002` (Java fallback/cross-impl parity with C++ B10 f_scale=0.002; recommended with patch).
- **No libdyn_calib_jni.so rebuild needed for f_scale**: B10 core already supports `optionsJson {"f_scale_rad":0.002}` (`vio_calib/cpp/include/dyn_calib/dyn_calib.hpp Options::f_scale_rad`; `dyn_calib.cpp` line ~799 `options_from_json`); host CLI verified. If device result `options.f_scale_rad` is not 0.002 → old .so; rebuild via `vio_calib/cpp/build_android_jni.ps1` (no source change).
- Rollback/control: set `KLT_GATE_DEG=0` (+ `B10_OPTIONS_JSON="{}"`+`F_SCALE=0.02`) or simply don't call nativeSetGyro → v13 behavior unchanged. Keep a v13 ungated control run for A/B.

## Host expected (not device-tested)
| gate | f_scale | pairs | R_err° | td_err ms | split° | resid med° | p90° | CI ms | conv |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **g25** | **.002** | 299 | **.598** | **+.48** | **1.756** | **.419** | **1.687** | **24** | T |
| g10 | .002 | 307 | .362 | −.34 | .725 | .438 | 2.780 | 29 | T |
| g25 | .005 | 299 | .833 | +.62 | 1.761 | .423 | 1.691 | 25 | T |
| v13 host baseline (ungated) | .02 | 308 | .986 | −1.47 | .658 | .477 | 3.052 | 44 | T |
| device v12/v13 ungated | .02 | 304 | 1.168 | −5.00 | 2.249 | .479 | 3.588 | 45 | F |
- **CI≤12ms NOT met by any (24–29ms)** → left to vio-calib bootstrap CI task; if device CI still wide → **FAIL+diagnostic; do NOT lower QC thresholds**. resid .419/.438 slightly >0.4 strict target; page v12 passed .479 → likely page passes, but verify on device. Device gate benefit expected (device more jitter: RPE0.2 2.48 vs host 1.84) but unverified; must A/B vs v13. No guarantee of first PASS.
- Validation done: diff dry-run/apply OK; patched C++ syntax-check OK with stub JNI/log headers + host OpenCV (not NDK build); host gate results from read-only host prototype binary + B10 CLI; not Android built/run.
