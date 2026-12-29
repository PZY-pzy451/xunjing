#!/usr/bin/env bash
set +e
echo '=== visualization.cpp (output section) ==='
sed -n '130,240p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/utility/visualization.cpp
echo '=== grep online calib output topics ==='
grep -n 'extrinsic\|td\|EXTRINSIC\|pubExtrinsic\|PUB' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/utility/visualization.cpp | head -40
echo '=== estimator online calib code ==='
sed -n '1015,1080p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/estimator.cpp
echo '=== initial_ex_rotation (rotation only?) ==='
grep -n 'CalibrationExRotation\|estimate_td\|td' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/initial/initial_ex_rotation.cpp | head -20
echo '=== ORB build ==='
ls /root/slam_ws/src/ORB_SLAM3/build/CMakeFiles | grep -iE 'inertial|mono' 
ls -la /root/slam_ws/src/ORB_SLAM3/build/CMakeFiles/mono_inertial_euroc.dir 2>/dev/null | head
find /root/slam_ws/src/ORB_SLAM3/build/CMakeFiles/mono_inertial_euroc.dir -name '*.o' 2>/dev/null | head
grep -n 'mono_inertial_euroc' /root/slam_ws/src/ORB_SLAM3/build/Makefile | head
echo '=== ROS tools ==='
source /opt/ros/noetic/setup.bash
source /root/slam_ws/devel/setup.bash
which roscore rosbag rosrun rostopic python3
python3 -c 'import rosbag; print("rosbag py ok")' 2>&1 | tail -1
echo '=== running procs ==='
ps aux | grep -E 'roscore|rosmaster|vins|orb|cmake|make' | grep -v grep | head
echo '=== VINS config output_path ==='
grep -n 'output_path\|VINS_RESULT_PATH' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/parameters.cpp | head
echo '=== euprocam data ==='
ls /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0 | head
ls /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/imu0
cat /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0/sensor.yaml
cat /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/imu0/sensor.yaml
cat /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/body.yaml
