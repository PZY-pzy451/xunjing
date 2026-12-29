#!/bin/bash
# Prepare ORB-SLAM3 + Pangolin sources in WSL (clone, vocab extraction, documented patches).
set -euo pipefail
mkdir -p /root/euroc_eval/logs /root/euroc_eval/patches
LOG=/root/euroc_eval/logs/prep_orbslam3.log
exec > >(tee "$LOG") 2>&1
echo "=== ORB prep start $(date -Is) ==="

cd /root/slam_ws/src
if [ ! -d Pangolin ]; then
  echo "cloning Pangolin v0.6 ..."
  git clone --depth 1 --branch v0.6 https://github.com/stevenlovegrove/Pangolin.git Pangolin
fi
echo "Pangolin commit: $(git -C Pangolin rev-parse HEAD)"
echo "ORB_SLAM3 commit: $(git -C ORB_SLAM3 rev-parse HEAD)"

# 1) Patch OpenCV requirement 4.4 -> 4.2 (WSL has OpenCV 4.2.0); algorithm untouched.
cd /root/slam_ws/src/ORB_SLAM3
if grep -q 'find_package(OpenCV 4.4)' CMakeLists.txt; then
  sed -i 's/find_package(OpenCV 4.4)/find_package(OpenCV 4.2)/' CMakeLists.txt
fi
# 2) Offline fast mode: skip the real-time usleep pacing in the EuRoC example.
#    IMU samples are still injected per frame from the dataset; no algorithm change.
if grep -q 'if(ttrack<T)$' Examples/Stereo-Inertial/stereo_inertial_euroc.cc; then
  sed -i 's/if(ttrack<T)$/if(ttrack<T \&\& std::getenv("ORB_REALTIME") != nullptr)/' Examples/Stereo-Inertial/stereo_inertial_euroc.cc
fi
grep -n 'ttrack<T\|OpenCV 4' Examples/Stereo-Inertial/stereo_inertial_euroc.cc CMakeLists.txt
git diff > /root/euroc_eval/patches/orbslam3_opencv42_fastmode.patch
echo "patch written: /root/euroc_eval/patches/orbslam3_opencv42_fastmode.patch"
git diff --stat

# 3) vocabulary
cd /root/slam_ws/src/ORB_SLAM3/Vocabulary
if [ ! -f ORBvoc.txt ]; then
  echo "extracting ORBvoc.txt ..."
  tar -xf ORBvoc.txt.tar.gz
fi
ls -lh ORBvoc.txt
echo "=== ORB prep done $(date -Is) ==="
