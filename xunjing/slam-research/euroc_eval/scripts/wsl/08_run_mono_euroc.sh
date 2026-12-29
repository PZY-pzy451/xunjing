#!/bin/bash
# task-16: run ORB-SLAM3 pure monocular (no IMU) mono_euroc on EuRoC MH_01_easy.
# Upstream Examples/Monocular/EuRoC.yaml (600x350 resize, no IMU); viewer=false;
# offline fast mode (ORB_REALTIME unset; example pacing sleep gated; algorithm untouched).
set -u
ROOT=/root/euroc_eval
RES=$ROOT/results/orbslam3_mono
LOGS=$ROOT/logs
DATA=${1:-/root/euroc_data/MH_01_easy}
BIN=/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc
VOC=/root/slam_ws/src/ORB_SLAM3/Vocabulary/ORBvoc.txt
CFG=/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/EuRoC.yaml
TS=/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/EuRoC_TimeStamps/MH01.txt
mkdir -p "$RES" "$LOGS"
cd "$RES" || exit 1
rm -f f_MH01.txt kf_MH01.txt CameraTrajectory.txt KeyFrameTrajectory.txt
cp "$CFG" "$RES/EuRoC_mono_upstream.yaml"
START=$(date +%s.%N); START_ISO=$(date -Is)
echo "[mono] start $(date -Is) binary=$BIN"
echo "[mono] config=$CFG  times=$TS  data=$DATA"
/usr/bin/time -v -o "$LOGS/run_mono_euroc_time.log" timeout 1500 "$BIN" "$VOC" "$CFG" "$DATA" "$TS" MH01 > "$LOGS/run_mono_euroc.log" 2>&1
EXIT=$?
END=$(date +%s.%N); END_ISO=$(date -Is)
POSES=0; [ -f f_MH01.txt ] && POSES=$(wc -l < f_MH01.txt)
KFPOSES=0; [ -f kf_MH01.txt ] && KFPOSES=$(wc -l < kf_MH01.txt)
echo "[mono] exit=$EXIT poses=$POSES kf_poses=$KFPOSES wall=$(python3 -c "print(round($END-$START,1))")s end=$(date -Is)"
tail -30 "$LOGS/run_mono_euroc.log"
grep -E 'Elapsed|Maximum resident|User time|System time|Exit status' "$LOGS/run_mono_euroc_time.log" || true

python3 - "$RES" "$LOGS" "$START" "$END" "$EXIT" "$POSES" "$KFPOSES" "$START_ISO" "$END_ISO" <<'PY'
import json, sys, os
res, logs, start, end, ex, poses, kf, si, ei = sys.argv[1:10]
meta = {
    "method": "ORB-SLAM3 monocular (no IMU, mono_euroc, viewer off, offline fast mode)",
    "dataset": "EuRoC MH_01_easy (cam0 only)",
    "start_iso": si, "end_iso": ei,
    "wall_seconds": round(float(end) - float(start), 2),
    "exit_code": int(ex),
    "poses_written_frame": int(poses), "poses_written_keyframe": int(kf),
    "trajectory_raw": os.path.join(res, "f_MH01.txt"),
    "keyframe_trajectory_raw": os.path.join(res, "kf_MH01.txt"),
    "config_file": "/root/slam_ws/src/ORB_SLAM3/Examples/Monocular/EuRoC.yaml",
    "config_copy": os.path.join(res, "EuRoC_mono_upstream.yaml"),
    "run_log": os.path.join(logs, "run_mono_euroc.log"),
    "time_log": os.path.join(logs, "run_mono_euroc_time.log"),
    "status": "completed" if int(ex) == 0 and int(poses) > 0 else ("partial" if int(poses) > 0 else "failed_or_empty"),
    "notes": "Pure monocular, cam0 only; no IMU. Upstream Monocular/EuRoC.yaml resizes 752x480 -> 600x350 (Camera.newWidth/newHeight). Output f_MH01.txt is SaveTrajectoryEuRoC non-IMU branch = Twc (camera0/left frame); evaluation converts to body frame via T_b_c0 from mav0/cam0/sensor.yaml before ATE.",
}
json.dump(meta, open(os.path.join(res, "run_meta.json"), "w"), indent=2)
print(json.dumps(meta, indent=2))
PY
