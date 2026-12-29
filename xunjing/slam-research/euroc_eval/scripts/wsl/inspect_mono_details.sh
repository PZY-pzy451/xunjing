#!/bin/bash
O=/root/slam_ws/src/ORB_SLAM3
echo "=== Tracking.cc around 3890-3920 ==="
sed -n 3885,3920p "$O/src/Tracking.cc"
echo "=== Tracking.cc around 3755-3780 ==="
sed -n 3755,3780p "$O/src/Tracking.cc"
echo "=== 'Track lost'/lost prints ==="
grep -nE '"(Track lost|Track Lost|Tracking lost|track lost|Relocalized|relocaliz|Frames set to lost|Do not insert)' "$O/src/Tracking.cc" | head -20
echo "=== Shutdown prints in System.cc ==="
grep -nE 'Shutdown|ShutDown|SaveTrajectory|KFs|maps in the atlas' "$O/src/System.cc" | head -25
echo "=== sensor.yaml T_BS cam0 ==="
cat /root/euroc_data/MH_01_easy/mav0/cam0/sensor.yaml
echo "=== EuRoC stereo yaml T_b_c1 (same body<-cam0 extrinsic) ==="
sed -n '/IMU.T_b_c1/,/^# IMU noise/p' "$O/Examples/Stereo-Inertial/EuRoC.yaml" | head -12
echo "=== mono EuRoC yaml newWidth ==="
grep -nE 'newWidth|newHeight|Camera.fps|Camera1.fx|Camera.type' "$O/Examples/Monocular/EuRoC.yaml"
echo "=== eval script head ==="
sed -n 1,60p "$O/evaluation/evaluate_ate_scale.py" | head -60
