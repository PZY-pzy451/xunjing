#!/usr/bin/env python3
"""task-63: aggregate gate patch host results + patch inventory into results/klt_diag/summary_klt_gate_patch.json."""
import hashlib, json, os
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); RES=os.path.join(os.path.dirname(KD),"results","klt_diag")
hp=json.load(open(os.path.join(RES,"gate_patch_host_results.json")))
def sha(p): return hashlib.sha256(open(p,"rb").read()).hexdigest() if os.path.exists(p) else None
pd=os.path.join(KD,"patch")
files=["v14_klt_gate.diff","PATCH_README.md","klt_relrot_jni.cpp.diff","KltRelRotNative.java.diff","OnDeviceCalibActivity.java.diff","OnDeviceHandEye.java.diff"]
out={"task":"task-63 gyro-gated KLT (g25/g10) + B10 f_scale_rad=0.002 Android patch (host-verified; v14 A/B)",
     "date":"2026-12-29","verdict":"NO GUARANTEE OF PASS: host g25+f.002 = R_err .598 / td +.48ms / split 1.756 / resid .419 / p90 1.687 / CI 24ms (converged true); g10+f.002 = R .362 / td -.34 / split .725 / resid .438 / p90 2.780 / CI 29ms. R/td/split/p90 pass; resid slightly >0.4; CI 24-29ms >12 -> CI left to bootstrap CI task; if device CI still wide -> FAIL+diagnostic, do NOT lower thresholds. Device gate benefit expected (device more jitter) but NOT device-tested; A/B vs v13 ungated required. Do not claim PASS.",
     "gate_definition":hp.get("gate_definition"),"targets_note":hp.get("note_targets"),
     "host_results":hp.get("trajs"),"expected_if_device_like_host":hp.get("device_expected_caveat"),
     "patch_files":{f:{"path":"vio_calib/klt_diag/patch/"+f,"sha256":sha(os.path.join(pd,f))} for f in files},
     "patched_sources":[ "app/src/main/cpp/klt_relrot_jni.cpp","app/src/main/java/com/xunjing/slam/KltRelRotNative.java","app/src/main/java/com/xunjing/slam/OnDeviceCalibActivity.java","app/src/main/java/com/xunjing/slam/OnDeviceHandEye.java"],
     "apply":"cd xunjing/android && patch -p1 --dry-run < .../vio_calib/klt_diag/patch/v14_klt_gate.diff && patch -p1 < ... (verified dry-run/apply on temp copies; md5 matches patched/)",
     "b10_f_scale":{"key":"f_scale_rad","value":0.002,"support":"B10 core options_from_json already reads f_scale_rad (dyn_calib.cpp ~line 799; dyn_calib.hpp Options::f_scale_rad); Android nativeCalibrateFromStrings passes optionsJson verbatim; no libdyn_calib_jni.so rebuild needed if .so built from current source; check result.options.f_scale_rad==0.002; else rebuild via vio_calib/cpp/build_android_jni.ps1","java_fallback":"OnDeviceHandEye.F_SCALE 0.02 -> 0.002 (patch) for cross-impl parity"},
     "validation":{"diff_dryrun_apply":"PASS (4 files; md5 patched match)","patched_cpp_syntax":"PASS g++ -std=c++17 -fsyntax-only with stub jni.h/android/log.h + host OpenCV (NOT real NDK/Android build)","host_gate_runs":"existing host klt_relrot_avg prototype binary (same gate definition), lags 1,2,4 gate 10/25 + B10 CLI --options-json f_scale_rad","device_build_avd_real":"NOT RUN (not modified Android); device raw edges not exported -> gate benefit on device not directly host-testable"},
     "risks":["device KT trajectory differs from host (RPE0.2 2.48 vs 1.84; orientation diff median 29.8/max 57.1) -> gate reject fraction may differ; A/B required","CI 24-29ms host gated >12; without bootstrap CI change v14 likely still FAIL","resid med .419/.438 slightly >0.4 strict target (page may accept; v12 .479 passed)","gate uses gyro magnitude only (no axes/td); gyro excitation & bias window on device may differ","OnDeviceHandEye F_SCALE change needed for cross_impl parity; otherwise cross-impl QC may still fail"],
     "rollback":"KLT_GATE_DEG=0 (or skip nativeSetGyro) + B10_OPTIONS_JSON=\"{}\" + OnDeviceHandEye F_SCALE=0.02 -> v13 behavior; keep v13 ungated control run",
     "next":"v14 device A/B: g25 primary, g10 alt, v13 ungated control; inspect ODC_KLT_GATE ready=1, stats gate_rejected/gate_mean_abs_diff_deg, split/resid/p90/td/CI; if CI still wide -> still FAIL+raw diagnostic (no threshold lowering); if gate hurts -> rollback and move to gyro-axis/VIO/BA direction."}
json.dump(out,open(os.path.join(RES,"summary_klt_gate_patch.json"),"w"),indent=2)
print("wrote",os.path.join(RES,"summary_klt_gate_patch.json"))
print("files:",[(f,out["patch_files"][f]["sha256"][:12] if out["patch_files"][f]["sha256"] else None) for f in files])
