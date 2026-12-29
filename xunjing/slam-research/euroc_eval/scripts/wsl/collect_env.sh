#!/bin/bash
# Collect WSL toolchain + repo version evidence for the report.
{
  echo "=== WSL ==="
  lsb_release -ds
  uname -a
  echo "nproc=$(nproc)"
  free -h | head -2
  df -h / /mnt/d | tail -3
  echo "=== toolchain ==="
  g++ --version | head -1
  cmake --version | head -1
  echo "OpenCV=$(pkg-config --modversion opencv4)"
  echo "Eigen=$(dpkg-query -W -f='${Version}' libeigen3-dev)"
  echo "Ceres=$(dpkg-query -W -f='${Version}' libceres-dev)"
  echo "ROS_DISTRO=noetic ($(lsb_release -ds), /opt/ros/noetic/setup.bash)"
  echo "Pangolin=built from source v0.6"
  echo "python3=$(python3 --version 2>&1)"
  echo "=== repos ==="
  echo "ORB_SLAM3=$(git -C /root/slam_ws/src/ORB_SLAM3 rev-parse HEAD)"
  echo "ORB_SLAM3_describe=$(git -C /root/slam_ws/src/ORB_SLAM3 log -1 --format='%h %ad %s' --date=short)"
  echo "VINS_Fusion=$(git -C /root/slam_ws/src/VINS-Fusion rev-parse HEAD)"
  echo "VINS_Fusion_describe=$(git -C /root/slam_ws/src/VINS-Fusion log -1 --format='%h %ad %s' --date=short)"
  echo "Pangolin=$(git -C /root/slam_ws/src/Pangolin rev-parse HEAD)"
  echo "Pangolin_describe=$(git -C /root/slam_ws/src/Pangolin log -1 --format='%h %ad %s' --date=short)"
  echo "=== build artifacts ==="
  ls -la /root/slam_ws/src/ORB_SLAM3/build/stereo_inertial_euroc /root/slam_ws/devel/lib/vins/vins_node 2>&1
  echo "=== patches ==="
  ls -la /root/euroc_eval/patches 2>&1
} 2>&1 | tee /root/euroc_eval/logs/environment_wsl.txt
