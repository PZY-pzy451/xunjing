#!/bin/bash
# Sophus in ORB-SLAM3 is a header-only INTERFACE target; its unit tests are not
# needed. g2o + DBoW2 libraries are already built. Stop the test builds to free CPU
# for the VINS-Fusion compile.
for p in $(pgrep -f 'build_orbslam3_thirdparty'); do kill -TERM "$p" 2>/dev/null; done
sleep 1
for p in $(ps -eo pid,args | grep -E 'Sophus/build/test|Sophus/build/examples|cc1plus.*/Sophus/build' | grep -v grep | awk '{print $1}'); do
  kill -KILL "$p" 2>/dev/null
done
sleep 1
echo '--- compile procs ---'
ps -eo pid,pcpu,rss,etime,args | grep -E 'cc1plus|make -j' | grep -v grep | cut -c1-125
echo '--- libs ---'
ls -la /root/slam_ws/src/ORB_SLAM3/Thirdparty/g2o/lib/libg2o.so /root/slam_ws/src/ORB_SLAM3/Thirdparty/DBoW2/lib/libDBoW2.so
echo '--- mem ---'
free -h | head -2
