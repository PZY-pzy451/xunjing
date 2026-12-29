#!/bin/bash
# Timebox stop: abort the (incomplete) ORB-SLAM3 main-library build after VINS run.
# Records object-file counts / last log lines for the honest build-blocked report.
echo "=== ORB objects before stop ==="
find /root/slam_ws/src/ORB_SLAM3/build/CMakeFiles -name '*.o' 2>/dev/null | wc -l
find /root/slam_ws/src/ORB_SLAM3/build/CMakeFiles -name '*.o' 2>/dev/null | sed 's|.*/||' | sort
echo "=== last log lines ==="
tail -5 /root/euroc_eval/logs/build_orbslam3.log
for p in $(pgrep -f '03_build_orbslam3'); do kill -TERM "$p" 2>/dev/null; done
sleep 1
for p in $(ps -eo pid,args | grep -E 'cc1plus.*ORB_SLAM3|ORB_SLAM3\.dir|stereo_inertial_euroc' | grep -v grep | awk '{print $1}'); do
  kill -KILL "$p" 2>/dev/null
done
sleep 2
echo "=== after stop ==="
ps -eo pid,pcpu,rss,etime,args | grep -E 'cc1plus|make -j|ORB_SLAM3' | grep -v grep | cut -c1-120
rm -f /root/slam_ws/bags/*.tmp 2>/dev/null || true
free -h | head -2
