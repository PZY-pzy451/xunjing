#!/usr/bin/env bash
set +e
echo '=== parameters.cpp output & extrinsic ==='
sed -n '100,145p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/parameters.cpp
echo '=== visualization pubExtrinsic ==='
sed -n '70,125p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/utility/visualization.cpp
echo '=== PoseLocalParameterization ==='
cat /root/slam_ws/src/VINS-Fusion/vins_estimator/src/factor/pose_local_parameterization.cpp
echo '=== Ex_Pose init ==='
grep -rn 'para_Ex_Pose\|openExEstimation\|RIC\|TIC' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/estimator.cpp | head -40
echo '=== bag info ==='
source /opt/ros/noetic/setup.bash
rosbag info --yaml /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy_ros1.bag 2>&1 | head -60
echo '=== mav0 csv ==='
ls /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/state_groundtruth_estimate0/ /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0/data | head -8
head -3 /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv
head -3 /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/imu0/data.csv
head -3 /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/cam0/data.csv
wc -l /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv /mnt/d/视觉仓储/xunjing/slam-research/datasets/Euroc/MH_01_easy/mav0/imu0/data.csv
