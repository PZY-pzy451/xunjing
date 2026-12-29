#!/usr/bin/env bash
set +e
echo '=== parameters.cpp 55-100 ==='
sed -n '55,100p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/parameters.cpp
echo '=== cam0_mei.yaml ==='
cat /root/slam_ws/src/VINS-Fusion/config/euroc/cam0_mei.yaml
echo '=== estimator init ex rotation region ==='
sed -n '420,470p' /root/slam_ws/src/VINS-Fusion/vins_estimator/src/estimator/estimator.cpp
echo '=== extractible paths ==='
grep -rn 'VINS_FOLDER_PATH\|CAM_NAMES\|cam0_calib' /root/slam_ws/src/VINS-Fusion/vins_estimator/src --include='*.cpp' --include='*.h' | head -20
