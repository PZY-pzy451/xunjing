#!/bin/bash
# Inspect ORB-SLAM3 resume state in WSL (objects, cache, libs, idle).
echo "=== WSL ==="; uptime; free -h | head -2; cat /proc/loadavg
echo "=== busy procs ==="
ps -eo pid,pcpu,rss,etime,args | grep -E 'cc1plus|make -j|vins_node|roscore|rosbag play|cmake' | grep -v grep | cut -c1-120 | head -8
echo "=== ORB build dir ==="
B=/root/slam_ws/src/ORB_SLAM3/build
ls -la "$B" | head -20
echo "objects=$(find "$B/CMakeFiles" -name '*.o' 2>/dev/null | wc -l)"
find "$B/CMakeFiles" -name '*.o' 2>/dev/null | sed 's|.*/||' | sort | tr '\n' ' '; echo
echo "=== binaries ==="
ls -la "$B/stereo_inertial_euroc" /root/slam_ws/src/ORB_SLAM3/lib/libORB_SLAM3.so 2>&1
echo "=== cache flags ==="
grep -E 'CMAKE_CXX_FLAGS_RELEASE:|CMAKE_BUILD_TYPE:|CMAKE_CXX_COMPILER:' "$B/CMakeCache.txt" 2>/dev/null
echo "=== thirdparty / pangolin ==="
ls -la /root/slam_ws/src/ORB_SLAM3/Thirdparty/g2o/lib/libg2o.so /root/slam_ws/src/ORB_SLAM3/Thirdparty/DBoW2/lib/libDBoW2.so 2>&1
ls /usr/local/lib/libpango* 2>/dev/null | head -5
echo "=== disk ==="; df -h / /mnt/d | tail -2
echo "=== orb time files ==="
wc -l /root/slam_ws/src/ORB_SLAM3/Examples/Stereo-Inertial/EuRoC_TimeStamps/MH01.txt 2>&1
ls /root/euroc_data/MH_01_easy/mav0/cam0/data 2>/dev/null | wc -l
