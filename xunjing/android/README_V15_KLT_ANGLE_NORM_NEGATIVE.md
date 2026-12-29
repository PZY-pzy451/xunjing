# v15 KLT gyro-angle normalization — NEGATIVE RESEARCH ONLY / **NOT RELEASED**; v14 remains latest experiment

> **STATUS: v15.0.0 was NOT released. No v15 arm64/bench release artifact, no v15 verification, no v15 PASS.** This is a negative-research archive only. **v14.0.0/code23 remains the latest published experiment** (`artifacts/v14.0.0-ondevice-klt-gate/`, PASS 71/72→72/72 verification; KLT still QC FAIL + diagnostic, no trustworthy R/td; TUM-override PASS; static fail-fast). **v14 artifacts were not modified by this research; old v7–v13 artifacts remain frozen.**
> **Do NOT use angle normalization in the calibration pipeline. Do NOT build/distribute the current unpublished v15 source state as a release** (see §4). 未降阈值、未伪造、未宣称 PASS。

## 1. Hypothesis tested (task-66/67)
KLT cumulative rotation angle was ~2× GT (device rotOA 27–28°, cumulative 594° vs GT 291.5°; gyro integral ≈344°), so per-edge rescale the KLT relative rotation angle to the bias-corrected gyro integral angle while preserving its axis:
`R_rel' = Exp( Log(R_rel) · clamp(ga / a, rmin, rmax) )`, where `a = angleDeg(R_rel)`, `ga` = magnitude of bias-corrected gyro integral over the edge interval (quietest-1s static bias), td ignored; then BFS + robust SO(3) averaging and B10 f_scale=.002. Not a VIO; no R_cam_imu axis used.

## 2. iekf task-66 host results — NEGATIVE (decisive)
Report: `docs_reference/klt_angle_norm/REPORT_KLT_ANGLE_NORM.md`; summary: `summary_klt_angle_norm.json`; data: `gyro_norm/tum_level_results.json`, `edge_norm/edge_norm_results.json`.
- **TUM-level (device v14 TUM, per-adjacent-step normalization → rechain; B10 f_scale=.002)**: rotOA 27.30°→**6.68–11.59°**, RPE0.2 2.48°→0.73–1.37°, cumulative-angle ratio 2.04→1.06–1.48, p90 3.59°→1.0–1.5°, CI 45→19–24 ms, R_err 1.168→0.63–0.72°. **BUT td −5.00→+1.18…+2.41 ms, split 2.25→3.80–4.51° (worse), CI 19–24 ms>12 → FAIL.** (clamp [.33,3]: rotOA 7.19°, R_err .724°, td +1.80 ms, split 4.157°, CI 22; [.25,4]: rotOA 6.68°, R_err .704°, td +2.41 ms, split 4.281°, CI 21.)
- **Edge-level (host KLT lags 1,2,4; correct edge-level implementation)**: rotOA 28.5→13.7–15.5°, RPE 1.84→1.57–1.59°; **td +3.40…+5.69 ms, split 2.0–2.64°, CI 21–31**; lags 1,2,4,8 gave split 1.205° but td +5.62 ms/CI 27/rotOA 22° → **no configuration passes R/td/split/CI**. Tried angle≥0.3/0.5°, clamp [.5,2], lags 1,2 only — no success.
- **Smoking gun (ORB-SLAM3)**: even ORB-SLAM3 rotations, when angle-normalized to gyro, degrade **td −0.288→+5.09 ms** (R_err .202→.242°, split .124→.244°, CI 2→4). Resetting camera rotation angles to gyro angles **forces td=0 and erases the camera-vs-gyro amplitude/time-delay alignment that B10 needs to observe td** → td unobservable/biased; robust weights & split-half change → split/CI worse. **Angle normalization is fundamentally incompatible with B10 td calibration.**
- Recommendation from task-66: **keep v14 (KLT as-is + g25 gate (device rejected 0) + B10 f_scale=.002 + new CI); do not integrate angle normalization; do not lower thresholds.** Offline-only absolute-rotation trajectory may benefit (rotOA 27→7.2°, RPE .73–1.03°, still not <5°) but is not usable for calibration/td/CI.
- Next direction: **joint estimation of td and angle/scale** (e.g., B10 global/per-edge scale + td joint optimization, VIO joint gyro-axis+td), not prior angle replacement; or global BA / ORB-SLAM3-style trajectory.

## 3. Our on-device attempt (v15 prototype) — ABORTED per lead; no v15 device result / no release
- We had independently implemented the edge-level version in JNI for an A/B test: `nativeSetAngleNorm(ratioMin=1/3, ratioMax=3, minAngleDeg=0.05)`; per accepted edge (after v14 g25 gate): `a=angle(R_rel)`, `ga=bias-corrected gyro integral angle`; if `a≥0.05° && ga≥0.02°` → `R_rel' = Exp(Log(R_rel)*clamp(ga/a, 1/3, 3))`; else skip; stats `angle_norm_applied/skipped/ratio_min/ratio_max/avg_scale/avg_before_deg/avg_ga_deg`; rest identical to v14 (lags 1,2,4, g25 gate, B10 f_scale=.002, new B10 .so bootstrap/split-half CI, conservative AND, old heuristic hard gate, diagnostic transparency); new mode `klt_angnorm_full`, frontend `klt_relrot_anglenorm`; v14 gated and v13 config comparison buttons retained.
- Built only a bench APK in `build-logs/slam-15.0.0-ondevice-klt-angle-norm/` for A/B; started device A/B (v14 control first) when lead relayed iekf's task-66 negative conclusion (incl. ORB td 0.29→5.09 ms) and instructed: **stop all tests/builds, do not publish v15, keep v14 latest**. The run was aborted; **no v15 on-device calibration result was obtained or used; no v15 arm64/bench release artifact; no v15 verification**. Partial v14-control TUM from the aborted run is not a deliverable and changes nothing (v14 result remains as archived). No v15 claims are made.
- `build-logs/slam-15.0.0-ondevice-klt-angle-norm/` contains the unpublished bench build + partial logs only → **research residue, NOT a release; do not distribute**. No `artifacts/v15.0.0-*` release directory exists.

## 4. Unpublished source-tree changes (do not build/publish; revert before any release)
The Android source tree currently contains the unpublished v15 experimental edits (made before the negative conclusion; **not released, not validated on device**):
- `app/src/main/cpp/klt_relrot_jni.cpp`: v15 `nativeSetAngleNorm`, fields/`angle_norm_*` stats, per-edge Rodrigues-angle rescale; JNI `nativeSetGyro`/gate unchanged.
- `app/src/main/java/com/xunjing/slam/KltRelRotNative.java`: `nativeSetAngleNorm` declaration.
- `app/src/main/java/com/xunjing/slam/OnDeviceCalibActivity.java`: `KLT_ANORM_*` constants, `btnV14`/v15 buttons, `klt_angnorm_full` mode, `runKltAttempt(..., angNorm)`/`writeTumKlt(..., angNorm)`, TUM `_klt_anglenorm`; diagnostic policy `angle_norm_rule_v15`; output version 15.0.0/24.
- `app/src/main/java/com/xunjing/slam/MonoSlamActivity.java`, `HelpActivity.java`: v15 notes.
- `app/build.gradle` (15.0.0/code24), `app/src/main/cpp/mono_slam_jni.cpp` (`libmono_slam 15.0.0`).
**Authoritative release = v14 artifact** (v14.0.0/code23; arm64 151,419,760 B sha `d02b7059b5528342364696e31d80eff6d86985dba8e26125f36adb37b15bbee2`; bench 185,677,253 B sha `a246813010948c6113deb69190e43192c061461933ab7ef1113a22cbd8b864ad`; verification PASS 72/72; SHA 130 entries/131 files — unchanged by this research). **Do not treat the v15 source state or build-logs bench as a release; before any future release, revert these unpublished edits or base on v14 artifact/source.** Patch scripts for the prototype are archived here for reproducibility only.
- v15 did NOT change QC thresholds or the trusted rule; no threshold lowering/truncation; v14 diagnostic transparency/new CI policy unchanged; v14 remains the latest experiment and still fails KLT full-pipeline QC with `handeye=null` (split 2.061°, old CI 34 ms; g25 gate rejected 0; f_scale .002 improvement only), TUM-override PASS, static fail-fast.

## 5. Archive contents (`artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH/` — research only, no APK)
- `README_V15_KLT_ANGLE_NORM_NEGATIVE.md` (this file; copy in android root).
- `docs_reference/klt_angle_norm/`: iekf `REPORT_KLT_ANGLE_NORM.md`, `README_KLT_ANGLE_NORM.md`, `summary_klt_angle_norm.json`, `gyro_norm/tum_level_results.json`, `edge_norm/edge_norm_results.json` (if present), scripts (`gyro_norm_tum.py`, `edge_norm_host.py`, `summarize_angle_norm.py`).
- `scripts/`: our unpublished prototype patches (`patch_v15_jni.py`, `patch_v15_java.py`, `drive_v15.py`) — research reproducibility only.
- No arm64 APK / no bench APK / no verification claim; `artifacts/v14.0.0-ondevice-klt-gate/` untouched.

## 6. Bottom line
**v15 angle normalization: negative; not integrated, not released, not recommended. v14 remains latest experiment (KLT still QC FAIL + diagnostic; TUM-override PASS; static fail-fast; thresholds unchanged).** For trustworthy on-device R/td: joint td/angle-scale estimation (B10 joint scale+td, VIO) or global BA/ORB-SLAM3-style frontend — not prior angle replacement.
