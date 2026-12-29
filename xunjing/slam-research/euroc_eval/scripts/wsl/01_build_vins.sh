#!/bin/bash
# Build VINS-Fusion ROS1 (camera_models + vins_estimator only) in WSL Ubuntu 20.04
# Logs: /root/euroc_eval/logs/build_vins.log
set -o pipefail
JOBS=${JOBS:-2}   # WSL: 2 vCPU / 1.9 GiB RAM; -j1 avoids swap thrash on huge TUs
source /opt/ros/noetic/setup.bash
cd /root/slam_ws
mkdir -p /root/euroc_eval/logs
{
  echo "=== build start $(date -Is) ==="
  echo "host: $(uname -a)"
  echo "g++: $(g++ --version | head -1)"
  echo "cmake: $(cmake --version | head -1)"
  echo "OpenCV: $(pkg-config --modversion opencv4)"
  echo "Ceres: $(dpkg-query -W -f='${Version}' libceres-dev 2>/dev/null)"
  echo "ROS: $ROS_DISTRO"
  echo "VINS commit: $(git -C /root/slam_ws/src/VINS-Fusion rev-parse HEAD)"
  echo "command: catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_WHITELIST_PACKAGES=camera_models;vins -j$JOBS  (catkin package name is 'vins', dir is vins_estimator)"
} | tee /root/euroc_eval/logs/build_vins.log
catkin_make -DCMAKE_BUILD_TYPE=Release \
  -DCATKIN_WHITELIST_PACKAGES="camera_models;vins" -j"$JOBS" 2>&1 | tee -a /root/euroc_eval/logs/build_vins.log
rc=${PIPESTATUS[0]}
echo "VINS_BUILD_EXIT=$rc" | tee -a /root/euroc_eval/logs/build_vins.log
ls -la /root/slam_ws/devel/lib/vins_node /root/slam_ws/devel/lib/libcamera_models.so 2>&1 | tee -a /root/euroc_eval/logs/build_vins.log
exit $rc
