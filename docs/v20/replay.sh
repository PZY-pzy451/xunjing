#!/bin/bash
set -e
here=$(cd "$(dirname "$0")" && pwd)
root="$here/../../xunjing/slam-research"
dir=/root/vio_calib_runs/bc20_est_rt
mkdir -p /root/vio_calib_runs
mkdir "$dir"
mkdir "$dir/output" "$dir/roslog"
export ROS_MASTER_URI=http://127.0.0.1:11427 ROS_IP=127.0.0.1 ROS_HOSTNAME=127.0.0.1 ROS_LOG_DIR="$dir/roslog" OMP_NUM_THREADS=2
source /opt/ros/noetic/setup.bash
source /root/slam_ws/devel/setup.bash
cd /root/slam_ws
roscore -p 11427 > "$dir/core.log" 2>&1 &
master=$!
trap 'kill -INT $master 2>/dev/null || true' EXIT
sleep 4
rostopic list
rosrun vins vins_node "$here/estimated.yaml" > "$dir/run.log" 2>&1 &
node=$!
trap 'kill -INT $node $master 2>/dev/null || true' EXIT
sleep 5
kill -0 $node
rosbag play -q -r 1 "$root/datasets/Euroc/MH_01_easy_ros1.bag" --topics /cam0/image_raw /imu0 > "$dir/play.log" 2>&1
sleep 15
kill -0 $node
cp "$dir/output/vio.csv" "$here/estimated_vio.csv"
wc -l "$here/estimated_vio.csv"
grep -ac 'numerical unstable' "$dir/run.log" || true
