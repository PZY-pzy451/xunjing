#!/usr/bin/env python3
"""task-59: aggregate evaluation + KLT external reference + conclusion into results/orb_relrot/summary_orb_relrot.json."""
import json, os

HERE = os.path.dirname(os.path.abspath(__file__))
ORBROOT = os.path.abspath(os.path.join(HERE, ".."))
RES = os.path.abspath(os.path.join(ORBROOT, "..", "results", "orb_relrot"))
ev = json.load(open(os.path.join(RES, "eval_orb_relrot.json"))) if os.path.exists(os.path.join(RES, "eval_orb_relrot.json")) else {}

def pick(traj_name):
    t = ev.get("trajectories", {}).get(traj_name, {})
    b = ev.get("b10", {}).get(traj_name, {})
    return {"rotation_orientation_anchored": t.get("rotation_orientation_anchored"),
            "rpe_rotation": t.get("rpe_rotation"),
            "poses": t.get("poses"), "gt_matched": t.get("gt_matched"),
            "b10_R_err_deg": b.get("R_err_deg"), "b10_td_err_ms": b.get("td_err_ms"),
            "b10_td_ci_ms": b.get("td_ci_ms"), "b10_resid_median_deg": b.get("resid_median_deg"),
            "b10_split_R_deg": b.get("split_R_deg"), "b10_pairs": b.get("n_pairs"),
            "b10_targets": b.get("targets"), "b10_all_targets_met": b.get("all_targets_met")}

out = {
    "task": "task-59 ORB+essential relative-rotation frontend (host-only validation; EuRoC 800-frame synthetic fixture)",
    "date": "2026-12-29",
    "verdict": "NEGATIVE for v12 primary: ORB+essential reaches 799/799 pairs & 800/800 poses but has systematic relative-rotation over-rotation -> chained rotOA median 22.78 deg, B10 R_err ~180 deg / split 8-14 deg / CI 44-60 ms / resid 1.2-1.6 deg -> all targets fail. Do NOT use as v12 primary; use android-build KLT+relative-rotation averaging (out_klt_124: R_err 0.986 deg, split 0.658 deg, resid 0.477 deg, td -1.466 ms, pairs 308; page QC possibly PASS; still > ORB-SLAM3 0.204 deg). ORB essential kept as reference/optional experiment only.",
    "root_cause": "adjacent-frame low-parallax / near-pure-rotation essential degeneracy: findEssentialMat E-inliers high (137-736, ratio 0.6-0.9) but recoverPose cheirality often 0-30; relative rotation magnitude systematically overestimated. GT cumulative relative angle 291.5 deg over 778 matched steps; ORB-SLAM3 318.2 deg (1.09x); this ORB-essential chain 385.4-411.3 deg (1.32-1.41x). Per-bin mean GT->ess: 0.2-0.5deg .349->.629 (1.8x); 0.5-1.0deg .726->1.025 (1.41x); 1-2deg 1.321->1.547 (1.17x). Drift accumulates linearly to 22-50 deg. Multi-lag SO(3) rotation averaging (short 1,2,4,8 + long 20,40,80,160) reduces cost 0.23->0.12 but rotOA stays ~23 deg (consistent bias not removed). Homography polar 55.7 deg / Hdec-min-angle 17.46 deg (Python diag), no-dist 53.72 deg, step2 28.85 deg, step4 23.66 deg -> all fail.",
    "coverage_note": "First version accepted only 151/799 (recoverPose inliers>=25, ratio>=.30); after E-inlier gate + low-parallax fallback (decomposeEssentialMat min-angle candidate) -> 799/799 ok, 0 held, 800/800 poses, GT matched 778/800 (97.7%, same as ORB-SLAM3 778/799). Coverage is NOT the failure: rotation quality is.",
    "targets": {"R_err_deg_lt": 1.5, "abs_td_err_ms_lt": 1.0, "split_deg_lt": 2.0, "td_ci_ms_le": 12.0, "resid_median_deg_lt": 0.4},
    "klt_external_reference": {"source": "android-build out_klt_124 (not produced by this task)", "R_err_deg": 0.986, "td_err_ms": -1.466, "split_R_deg": 0.658, "resid_median_deg": 0.477, "pairs": 308, "note": "best current on-device frontend; page QC possibly PASS; td_err 1.466ms & resid 0.477deg slightly above strict targets; still > ORB-SLAM3 0.204 deg."},
    "orb_slam3_reference": pick("orb_slam3_ref"),
    "mono_vo_reference": pick("mono_vo_metaK_ref"),
    "runs": {k: pick(k) for k in ev.get("trajectories", {}) if k != "orb_slam3_ref"},
    "artifacts": {"source": "vio_calib/orb_relrot/ (orb_relrot.hpp/.cpp, orb_relrot_cli.cpp, orb_relrot_jni.cpp, OrbRelrotNative.java, build_host.sh, CMakeLists.txt)",
                  "cli": "vio_calib/orb_relrot/build_host/orb_relrot_cli",
                  "best_orb_tum": "results/orb_relrot/adj_s1_v2/trajectory_tum.txt",
                  "step4_tum": "results/orb_relrot/step4_egate/trajectory_tum.txt",
                  "eval_json": "results/orb_relrot/eval_orb_relrot.json",
                  "report": "vio_calib/docs/ORB_RELROT_FRONTEND.md"},
    "android_delivery": {"prebuilt_so": False, "jni_source": "vio_calib/orb_relrot/orb_relrot_jni.cpp + OrbRelrotNative.java (package com.xunjing.slam.calib, lib orb_relrot_jni)",
                         "deps": "OpenCV core/imgproc/features2d/calib3d/imgcodecs + Eigen3 (no new deps beyond existing monoSlam OpenCV)",
                         "api": "OrbRelrotNative.nativeOrbRelativeTrajectory(fixtureDir, outDir, optionsJson) -> result JSON; writes outDir/trajectory_tum.txt (TUM: timestamp_ns 0 0 0 qx qy qz qw; T_wc; t=0)",
                         "host_timing": "800 frames: 13.8-16.0 s chain; 37-46 s with rotavg; ORB 9-12 s; memory not measured (~46MB dense GN)",
                         "note": "host-only; NOT built/tested on Android; not recommended for v12 primary (KLT primary); compile into existing JNI if ever needed."},
    "host_perf_ms": {"adj_s1_v2": {"total": 13813, "orb": 9117, "match_chain": 4659},
                     "step4_egate": {"total": 10966, "orb": 9620, "match_chain": 1322},
                     "rotavg_long_s1": {"total": 46023, "orb": 9787, "match_chain": 5000, "rotavg": 31222}},
    "limitations": ["synthetic EuRoC fixture (not real phone capture)", "single run; 800 frames/40s", "GT only for evaluation", "no Android build/AVD/real-device test", "prebuilt .so not provided", "not SLAM-grade", "KLT/ORB-SLAM3 numbers are external references (android-build / existing vio_calib), not produced here"],
}
with open(os.path.join(RES, "summary_orb_relrot.json"), "w") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(RES, "summary_orb_relrot.json"))
for k in ("adj_s1_v2", "step2_egate", "step4_egate", "rotavg_s1", "rotavg_long_s1", "nodist_v2"):
    if k in out["runs"]:
        r = out["runs"][k]; ro = r.get("rotation_orientation_anchored") or {}
        print("%-16s rotOA med=%s max=%s | R_err=%s split=%s resid=%s CI=%s targets=%s" % (
            k, round(ro.get("median", -1), 2), round(ro.get("max", -1), 2), r.get("b10_R_err_deg"), r.get("b10_split_R_deg"),
            r.get("b10_resid_median_deg"), r.get("b10_td_ci_ms"), r.get("b10_all_targets_met")))
