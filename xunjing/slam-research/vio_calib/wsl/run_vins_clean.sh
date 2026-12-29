#!/usr/bin/env bash
# Round3 clean full-sequence VINS-Fusion mono+IMU runner (single task, no rosbag record, nice -5, rate 1.0).
# Usage: run_vins_clean.sh <run_name> <config_file> [rate] [duration_s]
set +u
RUN="$1"
CFG="$2"
RATE="${3:-1.0}"
DUR="${4:-}"
BAG="/mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy_ros1.bag"
WS="/mnt/d/视觉仓储/xunjing/slam-research/vio_calib"
OUTROOT="/root/vio_calib_runs/$RUN"
PORT=11331
export ROS_MASTER_URI="http://127.0.0.1:$PORT"
export ROS_IP="127.0.0.1"
export ROS_HOSTNAME="127.0.0.1"
export OMP_NUM_THREADS=2
source /opt/ros/noetic/setup.bash
source /root/slam_ws/devel/setup.bash
swapon /swapfile 2>/dev/null || true

rm -rf "$OUTROOT"
mkdir -p "$OUTROOT/output" "$OUTROOT/roslog"
export ROS_LOG_DIR="$OUTROOT/roslog"
cp "$CFG" "$OUTROOT/config_used.yaml"
{ date -Is; uptime; free -m; echo '--- top ---'; ps -eo pid,pcpu,pmem,etime,cmd --sort=-pcpu | head -12; swapon --show; } > "$OUTROOT/load_before.txt" 2>&1
START=$(date +%s); START_ISO=$(date -Is)
echo "[clean] $RUN rate=$RATE dur=${DUR:-full} start=$START_ISO"

roscore -p $PORT > "$OUTROOT/roscore.log" 2>&1 &
ROSCORE_PID=$!
for i in $(seq 1 30); do
  sleep 1
  if rostopic list >/dev/null 2>&1; then echo "[clean] roscore ready after ${i}s"; break; fi
done

cd /root/slam_ws
OMP_NUM_THREADS=2 nice -n -5 rosrun vins vins_node "$CFG" > "$OUTROOT/vins_stdout.log" 2>&1 &
VINS_PID=$!
sleep 4
if ! kill -0 $VINS_PID 2>/dev/null; then echo "[clean] VINS died early"; tail -30 "$OUTROOT/vins_stdout.log"; fi

if [ -n "$DUR" ]; then
  echo "[clean] playing bag at rate $RATE duration=$DUR ..."
  rosbag play -q -r "$RATE" -u "$DUR" "$BAG" --topics /cam0/image_raw /imu0 > "$OUTROOT/rosbag_play.log" 2>&1
else
  echo "[clean] playing bag at rate $RATE (full 184.095s) ..."
  rosbag play -q -r "$RATE" "$BAG" --topics /cam0/image_raw /imu0 > "$OUTROOT/rosbag_play.log" 2>&1
fi
BAG_EXIT=$?
BAG_END=$(date +%s)
echo "[clean] bag done exit=$BAG_EXIT at $(date -Is); draining"
last=-1; stable=0
for i in $(seq 1 40); do
  sleep 5
  cur=$(wc -l < "$OUTROOT/output/vio.csv" 2>/dev/null || echo 0)
  alive=0; kill -0 $VINS_PID 2>/dev/null && alive=1
  echo "[clean] drain $i: poses=$cur alive=$alive"
  if [ "$cur" = "$last" ]; then stable=$((stable+1)); else stable=0; fi
  last=$cur
  [ "$stable" -ge 3 ] && break
done
END=$(date +%s)

kill -INT $VINS_PID 2>/dev/null || true
sleep 2
kill -9 $VINS_PID 2>/dev/null || true
kill -INT $ROSCORE_PID 2>/dev/null || true
sleep 1
kill -9 $ROSCORE_PID 2>/dev/null || true

POSES=$(wc -l < "$OUTROOT/output/vio.csv" 2>/dev/null || echo 0)
UNSTABLE=$(grep -a -c 'numerical unstable' "$OUTROOT/vins_stdout.log" 2>/dev/null || echo 0)
cat > "$OUTROOT/run_meta.txt" <<EOF
run=$RUN
rate=$RATE
duration_arg=${DUR:-full}
start_iso=$START_ISO
end_iso=$(date -Is)
wall_seconds=$((END-START))
bag_play_exit=$BAG_EXIT
poses_written=$POSES
numerical_unstable_count=$UNSTABLE
EOF
ls -la "$OUTROOT" "$OUTROOT/output" > "$OUTROOT/files.txt" 2>&1
mkdir -p "$WS/results/$RUN"
cp -f "$OUTROOT/vio.csv" "$OUTROOT/vins_stdout.log" "$OUTROOT/rosbag_play.log" "$OUTROOT/config_used.yaml" \
      "$OUTROOT/load_before.txt" "$OUTROOT/run_meta.txt" "$OUTROOT/files.txt" "$WS/results/$RUN/" 2>/dev/null || true
cp -f "$OUTROOT/output/"* "$WS/results/$RUN/" 2>/dev/null || true
echo "[clean] done $RUN poses=$POSES unstable=$UNSTABLE wall=$((END-START))s"
