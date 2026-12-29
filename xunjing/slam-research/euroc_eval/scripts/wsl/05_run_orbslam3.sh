#!/bin/bash
# Run ORB-SLAM3 stereo-inertial on EuRoC MH_01_easy (headless, viewer disabled in example).
# Example is patched only to skip real-time pacing (ORB_REALTIME unset => offline fast mode).
set -u
ROOT=/root/euroc_eval
RES=$ROOT/results/orbslam3
LOGS=$ROOT/logs
DATA=${1:-/root/euroc_data/MH_01_easy}
# ORB-SLAM3 CMake puts the example binary next to its source (not in build/)
BIN=/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/stereo_inertial_euroc
VOC=/root/slam_ws/src/ORB_SLAM3/Vocabulary/ORBvoc.txt
CFG=/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC.yaml
TS=/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt
mkdir -p "$RES" "$LOGS"
cd "$RES" || exit 1
rm -f f_MH01.txt kf_MH01.txt CameraTrajectory.txt KeyFrameTrajectory.txt
cp "$CFG" "$RES/EuRoC_upstream.yaml"

START=$(date +%s.%N)
START_ISO=$(date -Is)
echo "[orb] start $(date -Is) binary=$BIN"
# /usr/bin/time -v records wall, CPU and max RSS. timeout protects the timebox.
/usr/bin/time -v -o "$LOGS/run_orbslam3_time.log" timeout 1500 "$BIN" "$VOC" "$CFG" "$DATA" "$TS" MH01 > "$LOGS/run_orbslam3.log" 2>&1
EXIT=$?
END=$(date +%s.%N)
END_ISO=$(date -Is)
POSES=0; [ -f f_MH01.txt ] && POSES=$(wc -l < f_MH01.txt)
KFPOSES=0; [ -f kf_MH01.txt ] && KFPOSES=$(wc -l < kf_MH01.txt)
echo "[orb] exit=$EXIT poses=$POSES kf_poses=$KFPOSES wall=$(python3 -c "print(round($END-$START,1))")s end=$(date -Is)"
tail -25 "$LOGS/run_orbslam3.log"
grep -E 'Elapsed|Maximum resident|User time|System time' "$LOGS/run_orbslam3_time.log" || true

python3 - "$RES" "$LOGS" "$START" "$END" "$EXIT" "$POSES" "$KFPOSES" "$START_ISO" "$END_ISO" <<'PY'
import json, sys, os
res, logs, start, end, ex, poses, kf, si, ei = sys.argv[1:10]
meta = {
    "method": "ORB-SLAM3 (stereo-inertial, headless, viewer off)",
    "dataset": "EuRoC MH_01_easy",
    "start_iso": si, "end_iso": ei,
    "wall_seconds": round(float(end) - float(start), 2),
    "exit_code": int(ex),
    "poses_written_frame": int(poses), "poses_written_keyframe": int(kf),
    "trajectory_raw": os.path.join(res, "f_MH01.txt"),
    "keyframe_trajectory_raw": os.path.join(res, "kf_MH01.txt"),
    "config_file": "/root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC.yaml",
    "run_log": os.path.join(logs, "run_orbslam3.log"),
    "time_log": os.path.join(logs, "run_orbslam3_time.log"),
    "status": "completed" if int(ex) == 0 and int(poses) > 0 else ("partial" if int(poses) > 0 else "failed_or_empty"),
}
json.dump(meta, open(os.path.join(res, "run_meta.json"), "w"), indent=2)
print(json.dumps(meta, indent=2))
PY
