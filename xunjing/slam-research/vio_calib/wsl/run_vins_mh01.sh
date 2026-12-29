#!/usr/bin/env bash
# Usage: run_vins_mh01.sh <run_name> <config_file> [play_rate] [duration_s]
# Runs VINS-Fusion mono+IMU on EuRoC MH_01_easy (ROS1 bag), captures stdout, ROS topics, and vio.csv.
set +u
RUN="$1"
CFG="$2"
RATE="${3:-1.3}"
DUR="${4:-}"
BAG="/mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy_ros1.bag"
WS="/mnt/d/视觉仓储/xunjing/slam-research/vio_calib"
OUTROOT="/root/vio_calib_runs/$RUN"
PORT=11321
export ROS_MASTER_URI="http://127.0.0.1:$PORT"
export ROS_IP="127.0.0.1"
export ROS_HOSTNAME="127.0.0.1"
source /opt/ros/noetic/setup.bash
source /root/slam_ws/devel/setup.bash

# swap on (WSL has ~1.9 GB RAM)
swapon /swapfile 2>/dev/null || true

rm -rf "$OUTROOT"
mkdir -p "$OUTROOT/output" "$OUTROOT/roslog"
export ROS_LOG_DIR="$OUTROOT/roslog"
cp "$CFG" "$OUTROOT/config_used.yaml"

START_ISO=$(date -Is); START=$(date +%s)
echo "[run] $RUN rate=$RATE start=$START_ISO"
roscore -p $PORT > "$OUTROOT/roscore.log" 2>&1 &
ROSCORE_PID=$!
for i in $(seq 1 30); do
  sleep 1
  if rostopic list >/dev/null 2>&1; then echo "[run] roscore ready after ${i}s"; break; fi
done

cd /root/slam_ws
rosrun vins vins_node "$CFG" > "$OUTROOT/vins_stdout.log" 2>&1 &
VINS_PID=$!
sleep 4
if ! kill -0 $VINS_PID 2>/dev/null; then echo "[run] VINS died early"; tail -30 "$OUTROOT/vins_stdout.log"; fi
rostopic list > "$OUTROOT/topics.txt" 2>&1 || true

rosbag record -O "$OUTROOT/vins_topics.bag" \
  /vins_estimator/odometry /vins_estimator/camera_pose /vins_estimator/extrinsic \
  > "$OUTROOT/record.log" 2>&1 &
REC_PID=$!
sleep 1.5

echo "[run] playing bag at rate $RATE duration=${DUR:-full} ..."
if [ -n "$DUR" ]; then
  rosbag play -q -r "$RATE" -u "$DUR" "$BAG" --topics /cam0/image_raw /imu0 > "$OUTROOT/rosbag_play.log" 2>&1
else
  rosbag play -q -r "$RATE" "$BAG" --topics /cam0/image_raw /imu0 > "$OUTROOT/rosbag_play.log" 2>&1
fi
BAG_EXIT=$?
BAG_END=$(date +%s)
echo "[run] bag done exit=$BAG_EXIT at $(date -Is); draining VINS"

# Drain: wait until pose count is stable for 3 checks (or node dead / 150 s)
last=-1; stable=0
for i in $(seq 1 30); do
  sleep 5
  cur=$(wc -l < "$OUTROOT/output/vio.csv" 2>/dev/null || echo 0)
  alive=0; kill -0 $VINS_PID 2>/dev/null && alive=1
  echo "[run] drain $i: poses=$cur alive=$alive"
  if [ "$cur" = "$last" ]; then stable=$((stable+1)); else stable=0; fi
  last=$cur
  [ "$stable" -ge 3 ] && break
done
END=$(date +%s)

rostopic list > "$OUTROOT/topics_after.txt" 2>&1 || true
kill -INT $REC_PID 2>/dev/null || true
sleep 1
kill -INT $VINS_PID 2>/dev/null || true
sleep 2
kill -9 $VINS_PID 2>/dev/null || true
kill -9 $REC_PID 2>/dev/null || true
kill -INT $ROSCORE_PID 2>/dev/null || true
sleep 1
kill -9 $ROSCORE_PID 2>/dev/null || true

POSES=$(wc -l < "$OUTROOT/output/vio.csv" 2>/dev/null || echo 0)
ls -la "$OUTROOT" "$OUTROOT/output" > "$OUTROOT/files.txt" 2>&1
cat > "$OUTROOT/run_meta.txt" <<EOF
run=$RUN
rate=$RATE
start_iso=$START_ISO
end_iso=$(date -Is)
wall_seconds=$((END-START))
bag_play_exit=$BAG_EXIT
poses_written=$POSES
EOF
mkdir -p "$WS/results/$RUN"
cp -f "$OUTROOT/vio.csv" "$OUTROOT/vins_stdout.log" "$OUTROOT/rosbag_play.log" "$OUTROOT/record.log" \
      "$OUTROOT/config_used.yaml" "$OUTROOT/topics.txt" "$OUTROOT/topics_after.txt" "$OUTROOT/files.txt" \
      "$OUTROOT/run_meta.txt" "$WS/results/$RUN/" 2>/dev/null || true
cp -f "$OUTROOT/output/"* "$WS/results/$RUN/" 2>/dev/null || true
cp -f "$OUTROOT/vins_topics.bag" "$WS/results/$RUN/" 2>/dev/null || true
echo "[run] done poses=$POSES wall=$((END-START))s; results in $WS/results/$RUN"
ls -la "$WS/results/$RUN" 2>/dev/null
