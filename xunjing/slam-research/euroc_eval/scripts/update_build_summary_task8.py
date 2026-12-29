#!/usr/bin/env python3
"""Update results/build_summary.json after task-8: ORB-SLAM3 resumed build & run succeeded."""
import json
import os

ROOT = r"D:\视觉仓储\xunjing\slam-research\euroc_eval"
p = os.path.join(ROOT, "results", "build_summary.json")
d = json.load(open(p, encoding="utf-8"))
o = d["orbslam3"]
o.update({
    "status": "built_and_ran",
    "build_exit_code": 0,
    "resume_build_wall_seconds": 389,
    "resume_command": "bash scripts/wsl/06_resume_orbslam3_build.sh  (make -j1 stereo_inertial_euroc in existing -O2 -DNDEBUG build dir; swap enabled via swapon /swapfile)",
    "objects_compiled": 29,
    "objects_total": 28,
    "objects_note": "28 library TUs + 1 example TU (stereo_inertial_euroc.cc) = 29 .o files after successful build",
    "objects_compiled_at_stop": None,
    "main_lib_exists": True,
    "main_lib_path": "/root/slam_ws/src/ORB_SLAM3/lib/libORB_SLAM3.so",
    "main_lib_bytes": 4704824,
    "example_binary": "/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc",
    "example_binary_bytes": 118408,
    "example_binary_exists": True,
    "stopped_by_timebox": False,
    "run_completed": True,
    "run_wall_seconds": 244.93,
    "run_exit_code": 0,
    "run_poses_frame": 3678,
    "run_poses_keyframe": 127,
    "run_log": "logs/run_orbslam3.log",
    "run_time_log": "logs/run_orbslam3_time.log",
    "run_meta": "results/orbslam3/run_meta.json",
    "eval": "results/orbslam3/eval.json",
})
o["observations"] = [
    "v1 (task-6) stopped at 18/28 library TUs due to lead timebox and WSL 2 vCPU/1.9 GiB swap thrash; not a compile error.",
    "task-8 resumed from 18/28 objects with make -j1, no cache wipe. First resume attempt OOM-killed Optimizer.cc (exit 2, 'cc1plus Killed') because /swapfile was not active after the WSL distro restart (Swap: 0B). Enabled swapon /swapfile (5 GiB), retried -j1: exit 0 in 389 s, all 28 lib TUs + example built and linked.",
    "ORB-SLAM3 main library was compiled with -O2 -DNDEBUG instead of upstream -O3 to shorten 2-vCPU build; algorithm untouched.",
    "Pangolin v0.6 was built from source and installed (/usr/local); g2o + DBoW2 built from Thirdparty; Sophus is header-only (unit tests skipped).",
    "Runtime: 244.93 s wall, exit 0, 3678 frame poses (of 3682 images; initial 4 frames before first output) + 127 keyframe poses, 1 map; peakt RSS 898 MB; CPU 64% (time -v).",
    "Initialization log shows one 'Not enough motion for initializing. Reseting...' during startup plus 2 'not enough acceleration'/'not IMU meas' early messages; after reset, final Atlas has 1 map with 127 KFs; no tracking-lost messages; all frames after first saved pose tracked.",
    "Offline fast mode (ORB_REALTIME unset) skipped real-time usleep pacing; IMU samples injected per frame; viewer hardcoded off in example (bUseViewer=false).",
]
o["logs"] = ["logs/build_orbslam3.log", "logs/build_orbslam3_resume.log", "logs/build_orbslam3_resume_console.log",
             "logs/build_orbslam3_thirdparty.log", "logs/run_orbslam3.log", "logs/run_orbslam3_time.log",
             "patches/orbslam3_opencv42_fastmode.patch"]
d["generated_at"] = "2026-12-27T23:59:00+08:00"
json.dump(d, open(p, "w", encoding="utf-8"), indent=2, ensure_ascii=False)
print("updated build_summary: orbslam3.status =", o["status"])
