#!/usr/bin/env python3
"""Minimal OpenCV4 compatibility patch for VINS-Fusion (ROS1 Noetic, OpenCV 4.2).

Upstream VINS-Fusion (ROS1 branch, commit be55a93) was written for OpenCV 3:
  * camera_models library compiles calibration-only sources that use removed C API
    constants (CV_GRAY2BGR, CV_CALIB_CB_*, ...). VINS itself only needs the camera
    model classes, so we drop the Calibrations executable and the two calibration
    translation units from the library target.
  * vins_estimator builds two KITTI-only offline executables that also use
    CV_LOAD_IMAGE_GRAYSCALE; drop them (we only build vins_node).
  * feature_tracker.cpp uses CV_GRAY2RGB -> cv::COLOR_GRAY2RGB.
No algorithm code is changed.
"""
import re
from pathlib import Path

ROOT = Path("/root/slam_ws/src/VINS-Fusion")


def sub_once(path, old, new):
    p = ROOT / path
    s = p.read_text(encoding="utf-8")
    assert old in s, f"pattern not found in {path}:\n{old[:120]}"
    p.write_text(s.replace(old, new, 1), encoding="utf-8")


# 1) camera_models/CMakeLists.txt: drop Calibrations exe and calibration-only sources
p = ROOT / "camera_models/CMakeLists.txt"
s = p.read_text()
s2 = re.sub(r"add_executable\(Calibrations.*?\n\n", "", s, flags=re.S)
assert s2 != s
for line in ["    src/chessboard/Chessboard.cc\n", "    src/calib/CameraCalibration.cc\n"]:
    assert line in s2, line
    s2 = s2.replace(line, "", 1)
s2 = s2.replace("target_link_libraries(Calibrations ${Boost_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES})\n", "")
assert "Calibrations" not in s2
p.write_text(s2)

# 2) vins_estimator/CMakeLists.txt: drop KITTI-only executables
sub_once("vins_estimator/CMakeLists.txt", """
add_executable(kitti_odom_test src/KITTIOdomTest.cpp)
target_link_libraries(kitti_odom_test vins_lib) 

add_executable(kitti_gps_test src/KITTIGPSTest.cpp)
target_link_libraries(kitti_gps_test vins_lib) 
""", "")

# 3) feature_tracker.cpp: OpenCV4 color constant
sub_once("vins_estimator/src/featureTracker/feature_tracker.cpp",
         "cv::cvtColor(imTrack, imTrack, CV_GRAY2RGB);",
         "cv::cvtColor(imTrack, imTrack, cv::COLOR_GRAY2RGB);")
print("patched VINS-Fusion for OpenCV 4.2")
