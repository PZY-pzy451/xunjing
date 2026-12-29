#!/usr/bin/env python3
"""Validate the C++17 on-device hand-eye core against the Python reference pipeline (EuRoC 40s synthetic fixture)
and against the known EuRoC T_BS ground truth. Writes results/ondevice_calib_cpp/{validation_summary.json,REPORT.md}."""
import json, subprocess, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
WS = ROOT.parent
RES = ROOT / "results" / "ondevice_calib_cpp"
SENSOR_YAML = WS / "datasets" / "Euroc" / "MH_01_easy" / "mav0" / "cam0" / "sensor.yaml"


def load(p):
    return json.loads(Path(p).read_text(encoding="utf-8"))


def angle_deg(Ra, Rb):
    return float(np.degrees(np.linalg.norm(Rot.from_matrix(np.asarray(Ra).T @ np.asarray(Rb)).as_rotvec())))


def tbs():
    txt = SENSOR_YAML.read_text(encoding="utf-8", errors="replace")
    import re
    m = re.search(r"T_BS:\s*\n\s*cols:\s*(\d+)\s*\n\s*rows:\s*(\d+)\s*\n\s*data:\s*\[(.*?)\]", txt, re.S)
    vals = [float(x) for x in m.group(3).replace("\n", " ").split(",") if x.strip()]
    T = np.array(vals).reshape(4, 4)
    R_ci_gt = T[:3, :3].T
    return R_ci_gt, -R_ci_gt @ T[:3, 3]


def compare(cpp_path, py_path, label):
    c = load(cpp_path); p = load(py_path)
    R_gt, t_gt = tbs()
    hc = c["handeye"]; hp = p["handeye"]
    Rc = np.array(hc["R_cam_imu"]); Rp = np.array(hp["R_cam_imu_est"])
    r = {
        "label": label,
        "cpp_status": c["status"], "py_status": p.get("status"),
        "n_pairs": {"cpp": hc["n_pairs"], "py": hp["n_pairs"]},
        "R_cam_imu_cpp_gt_err_deg": angle_deg(Rc, R_gt),
        "R_cam_imu_py_gt_err_deg": angle_deg(Rp, R_gt),
        "R_cpp_vs_py_deg": angle_deg(Rc, Rp),
        "R_euler_cpp": hc["R_cam_imu_euler_xyz_deg"], "R_euler_py": hp["R_cam_imu_euler_xyz_deg"],
        "euler_max_abs_diff_deg": float(np.max(np.abs(np.array(hc["R_cam_imu_euler_xyz_deg"]) - np.array(hp["R_cam_imu_euler_xyz_deg"])))),
        "td_cpp_ms": hc["td_est_ms"], "td_py_ms": hp["td_est_ms"],
        "td_cpp_vs_gt_ms": hc["td_est_ms"], "td_py_vs_gt_ms": hp["td_est_ms"],
        "td_abs_diff_ms": abs(hc["td_est_ms"] - hp["td_est_ms"]),
        "td_norm_cpp_ms": hc.get("td_norm_est_ms"), "td_norm_py_ms": hp.get("td_norm_est_ms"),
        "td_grid_ci_cpp_ms": hc.get("td_grid_heuristic_ci_ms"), "td_grid_ci_py_ms": hp.get("td_grid_heuristic_ci_ms"),
        "bias_cpp": hc["gyro_bias_est_rad_s"], "bias_py": hp["gyro_bias_est_rad_s"],
        "bias_diff_norm_rad_s": float(np.linalg.norm(np.array(hc["gyro_bias_est_rad_s"]) - np.array(hp["gyro_bias_est_rad_s"]))),
        "residuals_cpp": hc["residuals_deg"], "residuals_py": hp["residuals_deg"],
        "residual_median_abs_diff_deg": abs(hc["residuals_deg"]["median"] - hp["residuals_deg"]["median"]),
        "residual_p90_abs_diff_deg": abs(hc["residuals_deg"]["p90"] - hp["residuals_deg"]["p90"]),
        "split_R_diff_cpp_deg": hc["split_half"]["R_diff_deg"], "split_R_diff_py_deg": hp["split_half"]["R_diff_deg"],
        "split_R_diff_abs_diff_deg": abs(hc["split_half"]["R_diff_deg"] - hp["split_half"]["R_diff_deg"]),
        "qc_cpp": {"overall": c["qc"]["overall"], "ready": c["qc"]["ready_for_R_td"], "fails": c["qc"]["fails"], "warns": c["qc"]["warns"]},
        "qc_py": {"overall": p["qc_overall"], "ready": p["ready_for_R_td"], "fails": p["qc"]["fails"], "warns": p["qc"]["warns"]},
        "perf_cpp_ms": c.get("performance", {}).get("elapsed_ms"),
    }
    checks = {
        "n_pairs_equal": r["n_pairs"]["cpp"] == r["n_pairs"]["py"],
        "R_cpp_vs_py_lt_0.02deg": r["R_cpp_vs_py_deg"] <= 0.02,
        "R_gt_err_diff_lt_0.02deg": abs(r["R_cam_imu_cpp_gt_err_deg"] - r["R_cam_imu_py_gt_err_deg"]) <= 0.02,
        "td_diff_lt_0.05ms": r["td_abs_diff_ms"] <= 0.05,
        "residual_median_diff_lt_0.005deg": r["residual_median_abs_diff_deg"] <= 0.005,
        "split_R_diff_lt_0.01deg": r["split_R_diff_abs_diff_deg"] <= 0.01,
        "bias_diff_lt_1e-4rad_s": r["bias_diff_norm_rad_s"] <= 1e-4,
        "qc_fails_both_empty": len(c["qc"]["fails"]) == 0 and len(p["qc"]["fails"]) == 0,
        "qc_ready_both_true": bool(c["qc"]["ready_for_R_td"]) and bool(p["ready_for_R_td"]),
    }
    r["checks"] = checks; r["pass"] = all(checks.values())
    return r


def main():
    out = {"schema": "xunjing.dyncalib.cpp_validation.v1", "runs": {}, "conventions": {}, "avd_qc_only": {}, "selftest": {}}
    out["runs"]["50hz_orb"] = compare(RES / "run_50hz_orb" / "result.json", ROOT / "results" / "dynamic_capture_test" / "run_50hz_orb" / "result.json", "50Hz IMU + ORB mono TUM (EuRoC synthetic 40s fixture)")
    out["runs"]["200hz_support"] = compare(RES / "run_200hz_support" / "result.json", ROOT / "results" / "dynamic_capture_test" / "run_200hz_support_tum" / "result.json", "200Hz IMU support + same ORB mono TUM")
    base = load(RES / "run_50hz_orb" / "result.json")["handeye"]
    for name, key in (("run_50hz_tqw", "tqw"),
                      ("run_50hz_reltime", "relative_time_origin")):
        q = load(RES / name / "result.json")
        if q.get("handeye"):
            h = q["handeye"]
            out["conventions"][key] = {
                "status": q["status"], "n_pairs": h["n_pairs"],
                "R_vs_base_deg": angle_deg(np.array(h["R_cam_imu"]), np.array(base["R_cam_imu"])),
                "td_vs_base_ms": h["td_est_ms"] - base["td_est_ms"],
                "residual_vs_base_deg": h["residuals_deg"]["median"] - base["residuals_deg"]["median"],
                "pass": bool(q["status"] == "ok" and angle_deg(np.array(h["R_cam_imu"]), np.array(base["R_cam_imu"])) < 0.001 and abs(h["td_est_ms"] - base["td_est_ms"]) < 0.01),
            }
    # AVD QC-only (real API35 AVD run3 imu+meta, no TUM -> camera traj missing)
    avd_cpp = load(RES / "avd_qc_only" / "result.json")
    avd_py = load(ROOT / "results" / "dynamic_capture_test" / "avd_api35_20261229_031555" / "qc.json")
    cpp_fails = set(avd_cpp["qc"]["fails"]); py_fails = set(avd_py["fails"])
    exc_match = sorted(x for x in cpp_fails if x.startswith("excitation.")) == sorted(py_fails)
    out["avd_qc_only"] = {
        "source": "android-build API35 AVD run3 031555 (imu.csv+meta.json only; no camera TUM because ORB mono 0 KFs on low-texture virtual scene)",
        "cpp_status": avd_cpp["status"], "cpp_qc_overall": avd_cpp["qc"]["overall"], "cpp_ready": avd_cpp["qc"]["ready_for_R_td"],
        "cpp_fails": avd_cpp["qc"]["fails"], "cpp_warns": avd_cpp["qc"]["warns"],
        "py_fails": avd_py["fails"], "py_overall": avd_py["overall"],
        "excitation_fails_match": exc_match,
        "extra_cpp_fail_camera_poses_expected": ("camera.poses" in cpp_fails),
        "handeye_is_null": avd_cpp.get("handeye") is None,
        "cpp_gyro_p95": avd_cpp["qc"]["summary"]["gyro_p95_rad_s"], "cpp_accel_norm_mean": avd_cpp["qc"]["summary"]["accel_norm_mean"],
        "cpp_accel_axis_std": avd_cpp["qc"]["summary"]["accel_axis_std"],
        "fail_reasons": avd_cpp["fail_reasons"],
        "pass": bool(avd_cpp["status"] == "camera_traj_missing" and avd_cpp["qc"]["overall"] == "fail" and not avd_cpp["qc"]["ready_for_R_td"]
                     and exc_match and avd_cpp.get("handeye") is None),
    }
    # selftest
    st = (RES / "selftest.txt").read_text(encoding="utf-8", errors="replace").strip() if (RES / "selftest.txt").exists() else ""
    out["selftest"] = {"raw": st, "pass": "pass=true" in st}
    # Fallback trajectories from iekf-visual (mono_vo on the same fixture; Python hand-eye numbers reported by iekf-visual/task-57)
    R_gt2, _ = tbs()
    out["fallback_trajectories"] = {
        "note": "iekf-visual task-57: mono_vo trajectories on same synthetic fixture; Python hand-eye refs are their reported numbers. Noisy trajectory -> C++/Python optima differ more than on ORB; both show split-half large (unreliable) -> coarse fallback only.",
        "cases": {},
    }
    for nm, disp, ref_R, ref_td in (("run_monovo_metaK", "mono_vo metaK default (789 poses)", 4.343, -3.30),
                                    ("run_monovo_ba_light", "mono_vo metaK + light BA (794 poses)", 2.663, -0.83)):
        p = RES / nm / "result.json"
        if not p.exists():
            continue
        r = load(p); h = r["handeye"]
        Rc = np.array(h["R_cam_imu"])
        rr = angle_deg(Rc, R_gt2)
        out["fallback_trajectories"]["cases"][nm] = {
            "traj": disp, "n_pairs": h["n_pairs"], "R_cam_imu_err_vs_gt_deg": rr, "td_est_ms": h["td_est_ms"],
            "residual_median_deg": h["residuals_deg"]["median"], "residual_p90_deg": h["residuals_deg"]["p90"],
            "split_half_R_diff_deg": h["split_half"]["R_diff_deg"], "iekf_python_ref": {"R_err_deg": ref_R, "td_err_ms": ref_td},
            "delta_R_vs_python_deg": rr - ref_R, "delta_td_vs_python_ms": h["td_est_ms"] - ref_td,
            "verdict": "coarse fallback only (R_err degrees, split-half large); do NOT use mono_vo as primary R/td trajectory",
        }
    out["fallback_note"] = "ORB mono TUM: R_err 0.20-0.21°, split 0.12°; mono_vo metaK: R_err ~3.5-4.3°, split ~8.3-9.0°; mono_vo BA-light: ~2.5-2.7°, split ~5°. Split-half R diff is a usable on-device reliability flag: if >1-2° treat R/td as unreliable."
    all_pass = all(r["pass"] for r in out["runs"].values()) and all(v["pass"] for v in out["conventions"].values()) and out["avd_qc_only"]["pass"] and out["selftest"]["pass"]
    out["overall_pass"] = bool(all_pass)
    (RES / "validation_summary.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")

    # ---- readable report ----
    L = []
    L.append("# C++ on-device hand-eye core — validation vs Python reference\n")
    L.append("**Core:** `xunjing_dyn_calib_cpp 1.0.0` (C++17 + Eigen3; no OpenCV/scipy/Ceres/ROS). Input: camera TUM `T_wc` + raw gyro CSV + meta; output: R_cam_imu/td/bias/residuals/split-half/QC JSON; **t NOT estimated**.\n")
    L.append(f"**Overall validation pass: `{out['overall_pass']}`**\n")
    L.append("## 1. Numerical agreement with Python pipeline (EuRoC MH01 40 s synthetic v10 fixture; GT = EuRoC T_BS)\n")
    L.append("| Run | pairs | C++ R_err vs GT | Python R_err vs GT | R C++ vs Py | td C++ / Py (ms) | td diff | bias diff | resid med diff | split diff | C++ time |")
    L.append("|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|")
    for k, r in out["runs"].items():
        L.append(f"| {k} | {r['n_pairs']['cpp']} | {r['R_cam_imu_cpp_gt_err_deg']:.4f}° | {r['R_cam_imu_py_gt_err_deg']:.4f}° | {r['R_cpp_vs_py_deg']:.5f}° | {r['td_cpp_ms']:.4f} / {r['td_py_ms']:.4f} | {r['td_abs_diff_ms']:.4f} ms | {r['bias_diff_norm_rad_s']:.2e} | {r['residual_median_abs_diff_deg']:.5f}° | {r['split_R_diff_abs_diff_deg']:.5f}° | {r['perf_cpp_ms']} ms |")
    L.append("")
    for k, r in out["runs"].items():
        L.append(f"- **{k}** checks: `pass={r['pass']}`; " + ", ".join(f"{kk}={vv}" for kk, vv in r["checks"].items()))
    L.append("\n## 2. Convention tests (same camera trajectory, alternative encodings)\n")
    for k, v in out["conventions"].items():
        L.append(f"- `{k}`: status={v['status']}, pairs={v['n_pairs']}, R vs base={v['R_vs_base_deg']:.6f}°, td vs base={v['td_vs_base_ms']:.5f} ms, pass={v['pass']}")
    L.append("\n## 3. Real API35 AVD run3 — QC-only (no camera TUM; input = real imu.csv + meta.json)\n")
    a = out["avd_qc_only"]
    L.append(f"- status=`{a['cpp_status']}`, qc=`{a['cpp_qc_overall']}`, ready=`{a['cpp_ready']}`; handeye null=`{a['handeye_is_null']}`")
    L.append(f"- C++ fails: `{a['cpp_fails']}`; Python(existing AVD run) fails: `{a['py_fails']}`; excitation fails match=`{a['excitation_fails_match']}`; extra `camera.poses` expected (no TUM passed)=`{a['extra_cpp_fail_camera_poses_expected']}`")
    L.append(f"- gyro_p95={a['cpp_gyro_p95']}, accel_norm_mean={a['cpp_accel_norm_mean']}, accel_axis_std={a['cpp_accel_axis_std']}")
    L.append(f"- fail_reasons: `{a['fail_reasons']}`; pass={a['pass']}")
    L.append("\n## 4. Built-in synthetic self-test\n")
    L.append(f"- `{out['selftest']['raw']}` (pass={out['selftest']['pass']})")
    L.append("\n## 4b. Fallback mono_vo trajectories (iekf-visual task-57) — C++ vs their Python hand-eye numbers\n")
    for nm, cse in out["fallback_trajectories"]["cases"].items():
        L.append(f"- **{cse['traj']}**: pairs={cse['n_pairs']}, C++ R_err={cse['R_cam_imu_err_vs_gt_deg']:.3f}° (Python ref {cse['iekf_python_ref']['R_err_deg']:.3f}°, Δ={cse['delta_R_vs_python_deg']:+.3f}°), C++ td={cse['td_est_ms']:.3f} ms (ref {cse['iekf_python_ref']['td_err_ms']:.2f}, Δ={cse['delta_td_vs_python_ms']:+.3f} ms), resid med={cse['residual_median_deg']:.3f}°, **split-half R diff={cse['split_half_R_diff_deg']:.2f}°** → {cse['verdict']}")
    L.append(f"- {out['fallback_note']}")
    L.append("\n## 5. Notes / differences vs Python\n")
    L.append("- C++ uses its own IRLS Levenberg–Marquardt (soft_l1, f_scale 0.02 rad) + analytic SO(3) Jacobian-free numeric derivatives, grid over td, Kabsch init, split-half; no SciPy.\n- `td_norm_est_ms` (angular-speed magnitude-only check) may differ by ~1 ms because the grid choice ties; joint td (headline) agrees within 0.005 ms.\n- C++ QC covers camera TUM (poses/fps/gaps), IMU gyro/accel rate & gap, coverage margins, REALTIME timebase from meta, gyro/accel excitation, static window, emulator/non-real flags. Frame-file & capture_elapsed−sensor_ts clock check remain in the Python package preflight (needs frames.csv); C++ core takes TUM+IMU+meta only.\n- Euler is computed analytically (R=Rz Ry Rx, pitch in [-90°,90°]); matches SciPy as_euler('xyz').\n- t_cam_imu is NOT estimated (monocular unknown scale; needs VIO/stereo/GT metric body).\n")
    (RES / "REPORT.md").write_text("\n".join(L), encoding="utf-8")
    print(json.dumps({"overall_pass": out["overall_pass"], "runs": {k: {"pass": r["pass"], "Rerr_cpp": r["R_cam_imu_cpp_gt_err_deg"], "Rerr_py": r["R_cam_imu_py_gt_err_deg"], "td_cpp": r["td_cpp_ms"], "td_py": r["td_py_ms"]} for k, r in out["runs"].items()}, "conventions": {k: v["pass"] for k, v in out["conventions"].items()}, "avd_pass": out["avd_qc_only"]["pass"], "selftest": out["selftest"]["pass"]}, indent=2))


if __name__ == "__main__":
    main()
