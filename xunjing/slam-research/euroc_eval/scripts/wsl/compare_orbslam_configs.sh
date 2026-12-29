#!/bin/bash
# task-16: list config differences between ORB-SLAM3 Monocular/EuRoC.yaml and Stereo-Inertial/EuRoC.yaml
for f in Monocular/EuRoC.yaml Stereo-Inertial/EuRoC.yaml; do
  echo "--- $f"
  grep -nE 'Camera.newWidth|Camera.newHeight|ORBextractor.nFeatures|ORBextractor.nLevels|ORBextractor.scaleFactor|Camera.fps|IMU.NoiseAcc|IMU.NoiseGyro|Camera1.fx|Camera2.fx|Stereo.ThDepth|IMU.T_b_c1' "/root/slam_ws/src/ORB_SLAM3/Examples/$f" || true
done
echo "--- mono binary / patch ---"
ls -la /root/slam_ws/src/ORB_SLAM3/Examples/Monocular/mono_euroc /root/euroc_eval/patches/orbslam3_mono_fastmode.patch
echo "--- mono patch content ---"
cat /root/euroc_eval/patches/orbslam3_mono_fastmode.patch
