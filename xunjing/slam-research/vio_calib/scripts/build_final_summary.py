#!/usr/bin/env python3
"""Aggregate all B2 evidence into results/summary.json, calibration/estimated_extrinsic.json, metrics_summary.csv."""
import json, csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "results"


def jload(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def main():
    cal = jload(RES / "calibration" / "calibration_summary.json")
    tr = jload(RES / "calibration" / "translation_summary.json")
    base_m = jload(RES / "mh01_base" / "metrics.json")
    base_d = jload(RES / "mh01_base" / "diagnose.json")
    online_d = jload(RES / "mh01_online" / "diagnose.json")
    online_a = jload(RES / "mh01_online" / "online_log_analysis.json")
    td_m = jload(RES / "mh01_tdonly" / "metrics.json")
    td_a = jload(RES / "mh01_tdonly" / "td_analysis.json")
    mi = jload(RES / "mi8se_inspect" / "mi8se_inspect.json")

    orb = [r for r in cal["runs"] if r["label"] == "orbslam3_mono_lag0.20"][0]
    mv = [r for r in cal["runs"] if r["label"] == "mono_vo_full_lag0.20"][0]
    orc = [r for r in cal["runs"] if r["label"].startswith("oracle")][0]
    sh_m = [r for r in cal["runs"] if "shift-10ms" in r["label"]][0]
    sh_p = [r for r in cal["runs"] if "shift+10ms" in r["label"]][0]
    tr_gt = [r for r in tr["runs"] if r["label"].startswith("oracle")][0]
    tr_v = [r for r in tr["runs"] if r["label"].startswith("VINS")][0]

    R_ci_hat = np.array(orb["R_cam_imu_est"])
    t_ci_hat = np.array(tr_v["joint_refined"]["t_cam_imu_est_m"])
    R_ci_gt = np.array(cal["reference"]["R_cam_imu_gt"])
    t_ci_gt = np.array(cal["reference"]["t_cam_imu_gt_m"])
    R_err = float(np.degrees(np.linalg.norm(Rot.from_matrix(R_ci_hat.T @ R_ci_gt).as_rotvec())))
    t_err = t_ci_hat - t_ci_gt
    T_ci_hat = np.eye(4); T_ci_hat[:3, :3] = R_ci_hat; T_ci_hat[:3, 3] = t_ci_hat
    T_ci_gt = np.eye(4); T_ci_gt[:3, :3] = R_ci_gt; T_ci_gt[:3, 3] = t_ci_gt
    T_bc_hat = np.linalg.inv(T_ci_hat)
    T_bc_gt = np.array([[0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
                        [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
                        [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
                        [0, 0, 0, 1.0]])
    est_ext = {
        "status": "EXPLORATORY_FULL_6DoF (rotation+td solid; translation exploratory, z weak)",
        "convention": "T_cam_imu = T_CI maps IMU/body -> camera0: p_cam = R_ci p_imu + t_ci; T_body_cam0 = inv(T_cam_imu) = EuRoC T_BS cam0",
        "R_cam_imu": {"source": "offline gyro hand-eye on ORB-SLAM3 mono camera trajectory, lag=0.2s", "est": R_ci_hat.tolist(), "gt": R_ci_gt.tolist(),
                      "euler_xyz_deg_est": orb["R_cam_imu_euler_xyz_deg"], "euler_xyz_deg_gt": cal["reference"]["R_cam_imu_gt_euler_xyz_deg"],
                      "rotation_error_deg": R_err, "error_axis_deg": orb["R_err_axis_deg"]},
        "t_cam_imu": {"source": "offline lever-arm trajectory alignment: VINS base body trajectory (0-120s) + ORB mono camera trajectory; R_ci from above",
                      "est": t_ci_hat.tolist(), "gt": t_ci_gt.tolist(), "err": t_err.tolist(), "err_norm_m": float(np.linalg.norm(t_err)),
                      "err_norm_cm": float(np.linalg.norm(t_err) * 100),
                      "caveat": "vertical z error 5.3cm, x/y 1.7/1.1cm; sensitive to body trajectory quality; exploratory only; not production calibration"},
        "T_cam_imu_est": T_ci_hat.tolist(), "T_cam_imu_gt": T_ci_gt.tolist(),
        "T_body_cam0_est": T_bc_hat.tolist(), "T_body_cam0_gt": T_bc_gt.tolist(),
        "td": {"est_ms": orb["td_est_ms"], "est_speed_magnitude_ms": orb["td_norm_est_ms"], "nominal_ms": 0.0,
               "vins_online_tdonly_last50_ms": td_a["td_mean_last_50"] * 1000.0,
               "vins_online_joint_last_ms": online_a["td_last"][1] * 1000.0 if online_a.get("td_last") else None,
               "caveat": "EuRoC cam0/imu0 nominal td=0 (hardware sync); online-joint td from diverged VINS run is NOT trustworthy"},
        "gyro_bias_est_rad_s": orb["gyro_bias_est_rad_s"],
        "gyro_bias_gt_mean_rad_s": orb["gyro_bias_ref_gt_mean_rad_s"],
    }
    (RES / "calibration" / "estimated_extrinsic.json").write_text(json.dumps(est_ext, indent=2, ensure_ascii=False), encoding="utf-8")

    summary = {
        "task": "task-37 B2 monocular-inertial VIO + camera-IMU calibration (host EuRoC MH_01_easy)",
        "date": "2026-12-28",
        "vio": {
            "vins_mono_imu_base_fixed_extrinsic": {
                "config": "VINS-Fusion upstream config/euroc/euroc_mono_imu_config.yaml, only output_path/show_track/save_image changed; commit be55a93",
                "run": {"rate": 1.5, "wall_s": 192, "poses": 1830, "coverage": base_m["coverage_fraction_of_gt_duration"],
                        "init": "Initialization finish!; gyro bias init (-0.00200,0.02468,0.08076) rad/s; poses 10 Hz from bag t=+1.10s"},
                "ate_full_m": base_m["ate_rmse_m"], "ate_full_note": "DIVERGED after ~132 s (VINS position max 334 m vs GT path 80.6 m)",
                "divergence_onset_s": base_d["divergence_onset"],
                "prefix_ate": {str(p["prefix_s"]): {"n": p["n_matched"], "ate_rmse_m": p["ate_rmse_m"], "ate_max_m": p["ate_max_m"],
                                                    "rpe_1.0s_trans_rmse_m": p["rpe_1.0s_trans_rmse_m"], "rpe_0.5s_rot_rmse_deg": p["rpe_0.5s_rot_rmse_deg"]}
                               for p in base_d["prefix_eval"]},
                "prefix_0_120s": {"ate_rmse_m": 0.11257008102620136, "ate_max_m": 0.2200130297289421,
                                   "rpe_0.1s_trans_rmse_m": 0.002750452514163857, "rpe_0.5s_trans_rmse_m": 0.011301805597399173,
                                   "rpe_1.0s_trans_rmse_m": 0.019332620855795773, "rpe_0.5s_rot_rmse_deg": 0.3899136866890094},
                "numerical_unstable_warnings": 67, "unstable_wall": ["23:15:09", "23:15:45"],
                "root_cause_assessment": "NOT a frame/quaternion/extrinsic bug: vio.csv body/IMU frame q(wxyz), RPE rot 0.109deg@0.1s & 0.39deg@0.5s, VINS-GT world offset constant ~154deg (+-3deg) for 0-128s. Divergence begins ~132s; 67 'numerical unstable in preintegration' warnings at 23:15:09-45, coincident with host CPU contention (own calibration Python + other agent's mono_vo_cli on 2-vCPU WSL) and 1.5x playback backlog; clean 100s run (tdonly) has 0 warnings.",
            },
            "vins_mono_imu_tdonly_online_first100s": {
                "config": "estimate_extrinsic=0 (fixed EuRoC T_BS), estimate_td=1, td init 0; bag -u 100; rate 1.2",
                "poses": td_a["n_pose_rows"], "duration_s": 100.0, "unstable_warnings": td_a["n_unstable_warnings"],
                "td_ms": {"first": td_a["td_first"][1] * 1000, "last": td_a["td_last"][1] * 1000,
                          "mean_last_50": td_a["td_mean_last_50"] * 1000, "min": td_a["td_min"] * 1000, "max": td_a["td_max"] * 1000},
                "ate_rmse_m": td_m["ate_rmse_m"], "ate_mean_m": td_m["ate_mean_m"], "ate_median_m": td_m["ate_median_m"],
                "ate_max_m": td_m["ate_max_m"], "ate_p95_m": td_m["ate_p95_m"], "ate_rmse_sim3_m": td_m["ate_rmse_sim3_m"],
                "sim3_scale": td_m["sim3_scale_diagnostic"], "rot_rmse_deg": td_m["rot_rmse_deg"],
                "rpe_0.1s": td_m["rpe"]["0.1s"], "rpe_0.5s": td_m["rpe"]["0.5s"], "rpe_1.0s": td_m["rpe"]["1.0s"],
                "path_len_gt_m": td_m["path_length_gt_m"], "path_len_est_m": td_m["path_length_est_aligned_m"],
                "status": "valid: best clean VIO result; no divergence; init OK; 100 s only",
            },
            "vins_mono_imu_online_extrinsic_and_td": {
                "config": "estimate_extrinsic=1 + estimate_td=1, initial guess EuRoC T_BS + td 0; full bag; rate 1.5",
                "poses": 1831, "unstable_warnings": 54,
                "td_ms": {"first": online_a["td_first"][1] * 1000, "min": online_a["td_min"] * 1000, "max": online_a["td_max"] * 1000,
                          "last": online_a["td_last"][1] * 1000},
                "final_extrinsic": online_a["extrinsic_final"],
                "prefix_ate": {str(p["prefix_s"]): {"ate_rmse_m": p["ate_rmse_m"]} for p in online_d["prefix_eval"]},
                "max_pos_m": online_d["max_pos_m"],
                "status": "FAILED / not usable: freeing extrinsic tic + td in mono+IMU destabilised estimator from ~15s; 54 numerical-unstable warnings; final rot err 6.77deg, t_est (-49.3,0,0) m, t err 49.3 m; td drifted to ~4.3-5.1 ms (not trustworthy). Negative result for online 6DoF extrinsic on mono+IMU VINS-Fusion.",
            },
        },
        "calibration": {
            "rotation_hand_eye": [{k: r[k] for k in ("label", "n_pairs", "R_err_deg", "td_est_ms", "td_norm_est_ms",
                                                     "gyro_bias_est_rad_s", "gyro_bias_err_rad_s", "R_cam_imu_euler_xyz_deg")} |
                                   {"median_resid_deg": r["residuals_deg"]["median"], "mean_resid_deg": r["residuals_deg"]["mean"],
                                    "p90_resid_deg": r["residuals_deg"]["p90"]} for r in cal["runs"]],
            "translation_lever_arm": [{"label": r["label"], "linear": r["linear"], "joint_refined": r["joint_refined"]} for r in tr["runs"]],
            "gt": cal["reference"],
            "shift_self_test": {"minus10ms": sh_m["td_est_ms"], "plus10ms": sh_p["td_est_ms"]},
        },
        "mi8se": {
            "zip": "D:\\视觉仓储\\视觉仓储_手机采集APK\\datas\\session_20261228_134634_calibration_package.zip",
            "entries": mi["n_entries"], "images": mi["n_images"], "photo_interval_ms": [round(x) for x in mi["photo_interval_ms"]],
            "imu": [{"meta_file": s["meta_file"], "n_accel": s["n_accel"], "n_gyro": s["n_gyro"],
                     "accel_rate_hz": s.get("accel", {}).get("rate_hz"), "gyro_rate_hz": s.get("gyro", {}).get("rate_hz"),
                     "duration_s": s.get("gyro", {}).get("duration_s"), "gyro_norm_mean_rad_s": s.get("gyro", {}).get("norm_mean"),
                     "gyro_norm_max_rad_s": s.get("gyro", {}).get("norm_max"),
                     "accel_norm_mean_m_s2": s.get("accel", {}).get("norm_mean"),
                     "gyro_gt_0.2_frac": s.get("gyro_gt_0.2_frac"), "moving_seconds_gt_0.1": s.get("moving_seconds_gt_0.1")} for s in mi["imu_stats"]],
            "verdict": "18 static photos (67.2 s) + 102.6 s dynamic 49.4 Hz BMI160 IMU (not static!) + session metadata; NO continuous/synchronised camera stream. td & t_cam_imu NOT observable -> not estimated. R_ci only exploratory from existing static-photo+gravity analysis (mean 0.380 deg/max 0.837 deg; cited from Mi8SE report, not re-derived here).",
        },
        "deliverables": {
            "report": str(ROOT / "REPORT.md"), "readme": str(ROOT / "README.md"),
            "scripts": [p.name for p in sorted((ROOT / "scripts").glob("*.py"))],
            "estimated_extrinsic": str(RES / "calibration" / "estimated_extrinsic.json"),
            "calibration_summary": str(RES / "calibration" / "calibration_summary.json"),
            "translation_summary": str(RES / "calibration" / "translation_summary.json"),
            "mi8se_inspect": str(RES / "mi8se_inspect" / "mi8se_inspect.json"),
        },
    }
    # ---- Round3 clean full-sequence reruns (1.0x, single task, no competing WSL jobs, nice -5) ----
    def load_clean(name):
        p = RES / name / "clean_analysis.json"
        return jload(p) if p.exists() else None

    for nm, key in (("full_clean_base", "round3_full_clean_base_1.0x"), ("full_clean_tdonly", "round3_full_clean_tdonly_1.0x")):
        c = load_clean(nm)
        if not c:
            continue
        e = c.get("eval", {})
        dg = c.get("diagnose", {})
        summary["vio"][key] = {
            "status": "CLEAN FULL-SEQUENCE RERUN (Round3)",
            "run_meta": c.get("run_meta"), "config_key_params": c.get("config_key_params"),
            "load_before_head": (c.get("load_before") or [])[:3],
            "init": c.get("init"), "unstable_warnings": c.get("unstable_warnings"),
            "td": c.get("td"), "trajectory": c.get("trajectory"),
            "eval": {k: e.get(k) for k in ("n_est_poses", "n_matched", "ate_rmse_m", "ate_mean_m", "ate_median_m", "ate_max_m",
                                            "ate_p95_m", "ate_rmse_sim3_m", "sim3_scale_diagnostic", "rot_rmse_deg",
                                            "coverage_fraction_of_gt_duration", "first_pose_delay_vs_gt_start_s", "diverged_flag")},
            "rpe": e.get("rpe"), "divergence_onset": dg.get("divergence_onset"),
            "prefix_eval": dg.get("prefix_eval"),
        }
    summary["vio"]["round3_note"] = (
        "full_clean_base: 无其它 WSL 作业、1.0x 回放、nice -5、OMP_NUM_THREADS=2、无 rosbag record；0 条 numerical unstable，"
        "完整 184s，ATE 0.1611m（max 0.314m），RPE1s 20.2mm/0.44°；与旧 base 前缀 0-120s 逐位一致后继续正常 -> 旧 base 132s 后发散确认为 CPU 争用/1.5x 积压导致，不是配置/坐标系/数据问题。旧数据保留未改。")

    # ---- Round4: dynamic capture consumer pipeline validation on SYNTHETIC EuRoC fixture ----
    dct = RES / "dynamic_capture_test"

    def _round4(name):
        p = dct / name / "result.json"
        if not p.exists():
            return None
        r = jload(p)
        h = r.get("handeye") or {}
        ref = r.get("reference") or {}
        tr = r.get("translation_exploratory") or {}
        return {
            "status": r.get("status"), "qc_overall": r.get("qc_overall"), "qc_fails": r["qc"].get("fails"), "qc_warns": r["qc"].get("warns"),
            "camera": {k: (r.get("camera_trajectory") or {}).get(k) for k in ("source", "n_poses", "n_matched", "matched_frac", "max_gap_s", "status")},
            "handeye": {"n_pairs": h.get("n_pairs"), "R_cam_imu_euler_xyz_deg": h.get("R_cam_imu_euler_xyz_deg"),
                        "td_est_ms": h.get("td_est_ms"), "td_norm_est_ms": h.get("td_norm_est_ms"),
                        "td_grid_heuristic_ci_ms": h.get("td_grid_heuristic_ci_ms"),
                        "residuals_deg": h.get("residuals_deg"), "split_half": h.get("split_half"),
                        "gyro_bias_est_rad_s": h.get("gyro_bias_est_rad_s")},
            "reference_gt": {k: ref.get(k) for k in ("R_err_deg", "td_err_ms", "td_ref_ms")},
            "translation_exploratory_oracle_body": {"t_est_m": (tr.get("joint_refined") or {}).get("t_cam_imu_est_m"),
                                                     "gt_compare": tr.get("gt_compare"), "body_label": tr.get("body_label")},
        }
    r4 = _round4("run_50hz_orb"); r4b = _round4("run_200hz_support_tum"); r4c = _round4("run_android_schema_compat")
    if r4:
        summary["round4_dynamic_capture"] = {
            "note": "SYNTHETIC EuRoC-derived v10-layout fixture — NOT real Android/Mi8SE capture; GT comparison only valid for this fixture. Real dynamic capture data still missing.",
            "format_doc": str(ROOT / "docs" / "DYNAMIC_CAPTURE_FORMAT.md"),
            "consumer_script": str(ROOT / "scripts" / "calibrate_dynamic_capture.py"),
            "test_readme": str(dct / "README.md"),
            "fixture": {"zip": str(dct / "fixture" / "xunjing_dynamic_calib_synthetic_euroc_40s.zip"),
                        "data_origin": "synthetic_from_EuRoC_MH01", "is_real_mobile_capture": False,
                        "n_frames": 800, "camera_fps": 20.0, "imu_rate_hz": 50.02, "duration_s": 39.95,
                        "resolution": "640x480 JPEG q82", "note": "IMU 200Hz->50Hz downsampled to mimic phone; body_gt_oracle.tum = oracle only"},
            "run_50hz_orb": r4, "run_200hz_support": r4b, "run_android_schema_compat": r4c,
            "android_actual_schema": "DynamicCalibActivity v10.0.0/code19: imu.csv +callback_elapsed_ns,system_time_ms; frames.csv +system_time_ms,width,height,jpeg_bytes; meta.imu.accelerometer/gyroscope; intrinsics.source=assumed; compat variant validated identically",
        }
        avd = dct / "avd_api35_20261229_030749"
        if (avd / "qc.json").exists():
            aq = jload(avd / "qc.json"); ar = jload(avd / "result.json")
            summary["round4_dynamic_capture"]["avd_api35_actual_capture"] = {
                "package_zip": r"D:\视觉仓储\xunjing\android\build-logs\slam-10.0.0-dynamic-calib\device-run\xunjing_dynamic_calib_20261229_030749.zip",
                "zip_bytes": 3584218,
                "sha256": "7ed368af7a503a04ac30d53a75868165b7e55db4e62462485d7cabb3346c607a",
                "data_origin": ar.get("data_origin"), "is_real_mobile_capture": False,
                "frames": aq["n_frames"], "fps": round(aq["fps_effective"], 2), "duration_s": round(aq["frames_duration_s"], 2),
                "frame_gap_ms": {k: round(v, 1) for k, v in aq["frame_gap_ms"].items()},
                "imu": {"n_accel": aq["imu"]["n_accel"], "n_gyro": aq["imu"]["n_gyro"],
                        "rate_hz": round(aq["imu"]["gyro_rate_hz"], 1), "gyro_norm_p95": aq["imu"]["gyro_norm_rad_s"]["p95"],
                        "accel_norm_mean": round(aq["imu"]["accel_norm_mean"], 3)},
                "qc_overall": aq["overall"], "qc_fails": aq["fails"], "qc_warns": aq["warns"],
                "timebase": aq["timebase"],
                "camera_trajectory": {"status": (ar.get("camera_trajectory") or {}).get("status"),
                                      "orb_exit": 139, "kfs": 0,
                                      "reason": "AVD virtual scene = low-texture flat colour blocks; ORB keypoints ~105-187/frame; ORB-SLAM3 mono 0 KFs cannot initialize"},
                "status": ar.get("status"), "handeye": ar.get("handeye"), "translation": ar.get("translation_exploratory"),
                "verdict": "Real API35 AVD capture validates capture/format/ZIP/timestamps/CSV/meta/parse/QC; NOT a calibration (AVD gyro=0, accel static; low-texture frames -> no ORB trajectory); R/td not estimated; real Mi8SE capture still missing.",
            }
        avd3 = dct / "avd_api35_20261229_031555"
        if (avd3 / "qc.json").exists():
            aq3 = jload(avd3 / "qc.json"); ar3 = jload(avd3 / "result.json")
            summary["round4_dynamic_capture"]["avd_api35_final_run3_actual_capture"] = {
                "package_zip": r"D:\视觉仓储\xunjing\android\artifacts\v10.0.0-dynamic-calib\xunjing_dynamic_calib_20261229_031555.zip",
                "zip_bytes": 3586271,
                "sha256": "b7c8979f213d3f07fed28441557b55d5a63d66a053198b10e8afe1cd6ebf2264",
                "data_origin": ar3.get("data_origin"), "is_real_mobile_capture": False,
                "frames": aq3["n_frames"], "fps": round(aq3["fps_effective"], 2), "duration_s": round(aq3["frames_duration_s"], 2),
                "frame_gap_ms": {k: round(v, 1) for k, v in aq3["frame_gap_ms"].items()},
                "unique_jpeg": 160, "unique_note": "871 JPEG -> 160 unique SHA256 (matches android-build report); run2 159/870",
                "imu": {"n_accel": aq3["imu"]["n_accel"], "n_gyro": aq3["imu"]["n_gyro"],
                        "rate_hz": round(aq3["imu"]["gyro_rate_hz"], 1), "gyro_norm_p95": aq3["imu"]["gyro_norm_rad_s"]["p95"],
                        "accel_norm_mean": round(aq3["imu"]["accel_norm_mean"], 3)},
                "qc_overall": aq3["overall"], "qc_fails": aq3["fails"], "qc_warns": aq3["warns"],
                "timebase": aq3["timebase"],
                "camera_trajectory": {"status": (ar3.get("camera_trajectory") or {}).get("status"), "orb_exit": 139, "kfs": 0},
                "status": ar3.get("status"), "handeye": ar3.get("handeye"), "translation": ar3.get("translation_exploratory"),
                "verdict": "Final build run3 re-validated with same consumer: parse/QC pass, only 3 excitation fails (AVD static virtual IMU); unique JPEG 160/871; ORB mono 0 KFs -> no R/td/t (not fabricated). Same conclusion as run2.",
            }

    # ---- Round5: on-device C++ hand-eye core (host-validated; NDK .so; first on-device JNI run 2026-12-29 v11.0.0/code20) ----
    cvd = RES / "ondevice_calib_cpp"
    if (cvd / "validation_summary.json").exists():
        v = jload(cvd / "validation_summary.json")
        odv = jload(cvd / "on_device_validation.json") if (cvd / "on_device_validation.json").exists() else None
        jni = {}
        for abi in ("arm64-v8a", "x86_64"):
            so = cvd / "android_jni" / abi / "libdyn_calib_jni.so"
            if so.exists():
                import hashlib
                jni[abi] = {"path": str(so), "bytes": so.stat().st_size, "sha256": hashlib.sha256(so.read_bytes()).hexdigest()}
        summary["round5_ondevice_cpp"] = {
            "task": "task-56 (Round5): C++17+Eigen on-device hand-eye core (R_cam_imu + td + gyro bias + QC; t NOT estimated)",
            "source_dir": str(ROOT / "cpp"),
            "docs": str(ROOT / "docs" / "ANDROID_ONDEVICE_CALIB.md"),
            "api": "include/dyn_calib/dyn_calib.hpp; CLI cpp/build_host/dyn_calib_cli; JNI cpp/jni/dyn_calib_jni.cpp + cpp/android_api/DynCalibNative.java",
            "deps": "C++17 + Eigen3 header-only + stdlib; no OpenCV/Ceres/ROS/SciPy",
            "dependencies_needed_android": ["liblog.so", "libm.so", "libdl.so", "libc.so"],
            "overall_pass": v.get("overall_pass"),
            "runs": {k: {kk: r.get(kk) for kk in ("n_pairs", "R_cam_imu_cpp_gt_err_deg", "R_cam_imu_py_gt_err_deg", "R_cpp_vs_py_deg",
                                                  "td_cpp_ms", "td_py_ms", "td_abs_diff_ms", "bias_diff_norm_rad_s", "residual_median_abs_diff_deg",
                                                  "split_R_diff_cpp_deg", "perf_cpp_ms", "pass")} for k, r in v.get("runs", {}).items()},
            "conventions": v.get("conventions"), "selftest": v.get("selftest"), "avd_qc_only": v.get("avd_qc_only"),
            "fallback_monovo": v.get("fallback_trajectories"), "fallback_note": v.get("fallback_note"),
            "android_jni": jni,
            "jni_device_run": ("EXECUTED on device 2026-12-29 (android-build v11.0.0/code20, API35 x86_64 AVD): JNI loaded & primary engine; TUM-override pairs 292, 707 ms, Euler [1.36587,-0.0713535,-89.1085], td -0.28836ms, split 0.12389 -> matches host Python (0.0032deg/0.0046ms); live mono_vo full flow pairs 282, split 6.454deg, td CI 16ms -> page QC (split>2deg/CI>12ms) correctly rejected, handeye=null; AVD static gyro0 fail-fast 34ms; no UnsatisfiedLinkError" if odv else "NOT YET executed inside Android app"),
            "on_device_validation": odv,
            "limits": ["t_cam_imu NOT estimated (monocular unknown scale; needs VIO/stereo/GT metric body)",
                       "R/td depend on camera trajectory quality: ORB TUM 0.20° vs mono_vo 2.5-4.3° (split-half 5-8°); use split_half.R_diff_deg >1-2° as unreliable flag",
                       "First on-device JNI run was API35 x86_64 AVD, NOT Mi8SE physical device; real Mi8SE dynamic capture not yet collected; AVD is format-only",
                       "qc.ready_for_R_td=true only means input QC passed, NOT that R/td are trustworthy: apply split_half.R_diff_deg <=~2deg, td CI span <=~12ms, resid median <=~0.3-0.4deg (v11 page enforces this; C++ raw kept as diagnostic)",
                       "C++ QC is subset of Python package QC (no frames.csv/capture_elapsed clock check)"],
        }
                # end round5

    # ---- Round8 (task-64): B18 rigorous td uncertainty (pair bootstrap 95% CI + split-half td; legacy heuristic kept) ----
    ci_dir = RES / "ondevice_calib_cpp" / "ci_bootstrap"
    if (ci_dir / "summary.json").exists():
        cis = jload(ci_dir / "summary.json")
        odv14 = None
        odv_p = RES / "ondevice_calib_cpp" / "on_device_validation.json"
        if odv_p.exists():
            odv14 = jload(odv_p).get("v14_b18_td_ci")
        summary["round8_td_ci_bootstrap"] = {
            "task": "task-64 (B18): B10 td uncertainty v2 — pair bootstrap 95% CI (B=200, seed 20261229, full 7-param refit) + split-half td difference + moving-block sensitivity; legacy td_grid_heuristic_ci_ms unchanged; no threshold relaxation",
            "report": str(ci_dir / "REPORT.md"), "summary": str(ci_dir / "summary.json"),
            "conservative_rule": "td_pass = heuristic_span<=12 AND bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood; combined_span=max(three); any >12 -> FAIL/diagnostic",
            "new_only_rule_not_recommended": "bootstrap95_span<=12 AND split_half_abs_diff<=12 AND !ci_ood (old heuristic -> warn); would unlock device KLT td & g10/g25 host td but device KLT CI excludes true td=0 (bias 5ms) -> not recommended without lead approval / bias controls",
            "cases": cis.get("cases"), "consistency_old_fields": cis.get("consistency"), "android_jni_b18": cis.get("android_jni_b18"),
            "verdict": "KLT td statistical uncertainty is <=12 ms (device iid 6.98/block8 9.51/block16 8.71/half 3.08; host KLT124 iid 7.24/block8 10.44/block16 11.97/half 7.03; g10 3.78/4.11; g25 4.01/1.47; ORB 0.81/0.065). Legacy heuristic (KLT 45/44, g10 29, g25 24) is a soft_l1 cost-plateau width, NOT a CI, over-conservative 4-6x. BUT device KLT iid CI [-9.05,-2.07] excludes true td=0 (actual -5.0ms) and host KLT124 block16 11.97ms is borderline -> precision != accuracy; iid bootstrap overconfident. Conservative AND kept for v14: device KLT still FAIL (old 45; split-R 2.249>2), g10/g25 still blocked by old heuristic; ORB/override PASS; no new pass granted.",
            "jni_device_run": "B18 .so integrated & device-validated in android-build v14.0.0/code23 (API35 x86_64 AVD, PASS 71/71): TUM-override PASS (old2/boot0.837/split0.0653/combined2/pass_12ms=true; 4788ms); gated g25+f.002 FAIL (old34/boot4.70 [−5.703,−1.003]/split-half td3.823/split-R 2.06058>2; handeye=null); v13 control boot7.883/split3.083/old45; AVD static 113ms fail-fast; conservative AND implemented, no relaxation",
            "device_validation": odv14,
        }

    (RES / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    # CSV of headline metrics
    rows = [
        ["VINS-Fusion mono+IMU (fixed calib, base)", "MH01 0-60s (prefix)", 601, 0.0436, 0.1288, "", 0.0153, "", "0.0", "prefix before divergence; 1.5x play; CPU contention; RPE0.5s rot 0.544deg"],
        ["VINS-Fusion mono+IMU (fixed calib, base)", "MH01 0-90s (prefix)", 901, 0.0883, 0.1680, "", 0.0179, "", "0.0", "prefix; RPE0.5s rot 0.448deg"],
        ["VINS-Fusion mono+IMU (fixed calib, base)", "MH01 0-100s (prefix)", 1001, 0.0908, 0.1573, "", 0.0192, "", "0.0", "prefix; RPE0.5s rot 0.426deg"],
        ["VINS-Fusion mono+IMU (fixed calib, base)", "MH01 0-120s (prefix)", 1201, 0.1126, 0.2200, "", 0.0193, "", "0.0", "prefix; RPE0.5s rot 0.390deg"],
        ["VINS-Fusion mono+IMU (fixed calib, base)", "MH01 full 184s", 1820, 60.3511, 283.4950, 4.1707, 4.0886, 0.5453, "0.017609", "DIVERGED after ~132s; 67 numerical-unstable warnings; ATE invalid"],
        ["VINS-Fusion mono+IMU (td online only, fixed extrinsic)", "MH01 0-100s", 989, 0.0685, 0.1262, 0.0434, 0.0203, 0.543, "1.011384", "CLEAN: no warnings; td->0.18ms; best VIO result; 100s only"],
        ["VINS-Fusion mono+IMU (online extrinsic+td)", "MH01 full 184s", 1819, 1703.6241, "", "", 52.0447, 2.025, "", "FAILED: online R/t/td unstable from ~15s; t_est -49.3m; not usable"],
        ["ORB-SLAM3 stereo-inertial (prior euroc_eval, context)", "MH01 full 184s", 3638, 0.0408, 0.0849, 0.0208, 0.0134, 0.0726, "1.008211", "prior task; context only"],
        ["VINS-Fusion stereo+IMU (prior euroc_eval, context)", "MH01 full 184s", 1819, 0.2524, 0.3753, 0.1633, 0.0239, 0.4639, "1.046799", "prior task; context only"],
    ]
    for cname, label in (("full_clean_base", "VINS-Fusion mono+IMU (fixed EuRoC extrinsic, td=0) Round3 clean"),
                         ("full_clean_tdonly", "VINS-Fusion mono+IMU (fixed extrinsic, td-only online) Round3 clean")):
        c = load_clean(cname)
        if c and c.get("eval"):
            e = c["eval"]; t = c["trajectory"]; u = c["unstable_warnings"]["count"]
            rows.append([label, "MH01 full 184s (clean 1.0x)", e.get("n_matched"), round(e["ate_rmse_m"], 4), round(e["ate_max_m"], 4),
                         round(e["ate_rmse_sim3_m"], 4), round(e["rpe"]["1.0s"]["trans_rmse_m"], 4), round(e["rpe"]["1.0s"]["rot_rmse_deg"], 4),
                         round(e["sim3_scale_diagnostic"], 6), f"Round3 clean full; unstable={u}; poses={t['n_rows']}; wall={c['run_meta'].get('wall_seconds')}s"])
    with open(RES / "metrics_summary.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["method", "window", "n_matched", "ate_rmse_m", "ate_max_m", "ate_rmse_sim3_m", "rpe_1.0s_trans_rmse_m",
                    "rpe_1.0s_rot_rmse_deg", "sim3_scale", "notes"])
        w.writerows(rows)
    print("wrote summary.json, estimated_extrinsic.json, metrics_summary.csv")
    print("R err deg:", R_err, "t err cm:", np.linalg.norm(t_err) * 100)


if __name__ == "__main__":
    main()
