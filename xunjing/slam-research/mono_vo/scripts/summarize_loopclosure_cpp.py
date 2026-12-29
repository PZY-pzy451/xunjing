#!/usr/bin/env python3
"""task-53: aggregate C++ loop-closure port evidence into results_loopclosure_cpp/summary_loopclosure_cpp.json."""
import hashlib
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
C = os.path.join(ROOT, "results_loopclosure_cpp")


def jl(p):
    if not os.path.exists(p):
        return None
    with open(p, "r", encoding="utf-8") as f:
        return json.load(f)


def sha(p):
    return hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.exists(p) else None


out = {"task": "task-53 C++17 loop-closure port (library + CLI) on EuRoC 600 loop DB",
       "date": "2026-12-29"}
out["comparison_cpp_vs_python"] = jl(os.path.join(C, "comparison_cpp_vs_python.json"))
out["invariance"] = {
    "default_600_sha256_after_cpp_module": sha(os.path.join(C, "euroc_600_noba_check", "trajectory_tum.txt")),
    "task15_sha256": sha(os.path.join(ROOT, "results", "euroc_mh01_mono", "trajectory_tum.txt")),
}
out["invariance"]["identical"] = out["invariance"]["default_600_sha256_after_cpp_module"] == out["invariance"]["task15_sha256"]
tm = os.path.join(C, "cpp_time_mem.txt")
if os.path.exists(tm):
    txt = open(tm, "r", errors="replace").read()
    def grab(key):
        for line in txt.splitlines():
            if key in line:
                try:
                    return line.split(":")[-1].strip()
                except Exception:
                    return None
        return None
    out["runtime_memory"] = {
        "elapsed": grab("Elapsed (wall clock)"),
        "user_time_s": grab("User time (seconds)"),
        "system_time_s": grab("System time (seconds)"),
        "cpu_percent": grab("Percent of CPU this job got"),
        "max_rss_kb": grab("Maximum resident set size (kbytes)"),
        "raw_file": "results_loopclosure_cpp/cpp_time_mem.txt",
    }
out["cpp_binaries"] = ["build/mono_vo_loopclosure_cli", "libxunjing_mono_vo.a (includes mono_vo_loop_closure.cpp)"]
out["not_done"] = {
    "in_engine_online_closure": "NOT implemented: MonoVoEngine still only records loop DB (2.2.0); no online loop detection/Sim3/graph/map update/feedback; C++ loop closure is an offline post-processing library+CLI callable from Android.",
    "android_v9_build": "NOT built/tested on Android; docs/ANDROID_V9_LOOP_CLOSURE_CPP.md gives copy list, API, host-600-DB test path, runtime/memory and limits.",
    "full_sequence": "only EuRoC 600 loop DB (task-49); no full 3682/high-drift loop test.",
    "map_update": "only trajectory corrected; map/landmarks not updated; corrected trajectory not fed back to VO.",
}
with open(os.path.join(C, "summary_loopclosure_cpp.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, indent=2)
print("wrote", os.path.join(C, "summary_loopclosure_cpp.json"))
comp = out.get("comparison_cpp_vs_python") or {}
lo = comp.get("loops", {})
print("loops py=%s cpp=%s same_set=%s | true py/cpp=%s/%s strict=%s/%s false_cpp=%s | inlier_diff=%s rms_diff=%s" % (
    lo.get("python"), lo.get("cpp"), lo.get("same_loop_set"), lo.get("python_true_loose"), lo.get("cpp_true_loose"),
    lo.get("python_strict"), lo.get("cpp_strict"), lo.get("cpp_false_loose"),
    lo.get("inliers_max_abs_diff"), lo.get("rms_px_max_abs_diff")))
ev = comp.get("evaluation", {})
for k in ("before", "cpp_after_sim3_posegraph", "cpp_after_sim3_only"):
    if k in ev:
        w = ev[k]["whole"]
        print("%s: ATE %.4f m, RPE1s %.4f m/%.3f deg, rotOA %.3f, terminal %.4f, segs %s" % (
            k, w["ate_rmse_m"], w["rpe_1.0s_trans_rmse_m"], w["rpe_1.0s_rot_rmse_deg"],
            w["rot_rmse_deg_orientation_anchored"], w["terminal_m"],
            {s: round(v["ate_rmse_m"] * 1000, 2) for s, v in ev[k]["segments"].items()}))
print("traj diff:", comp.get("cpp_vs_python_trajectory_diff_after_posegraph"))
print("runtime:", out.get("runtime_memory"))
print("invariance identical:", out["invariance"]["identical"])
