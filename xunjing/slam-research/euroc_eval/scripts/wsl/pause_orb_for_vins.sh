#!/bin/bash
# Temporarily stop the ORB-SLAM3 build (resumable via make) so VINS-Fusion can finish
# without swap thrash (WSL has 2 vCPU / 1.9 GiB RAM + 5 GiB swap).
for p in $(pgrep -f '03_build_orbslam3'); do kill -TERM "$p" 2>/dev/null; done
sleep 1
for p in $(ps -eo pid,args | grep -E 'stereo_inertial_euroc|cc1plus.*ORB_SLAM3|ORB_SLAM3\.dir' | grep -v grep | awk '{print $1}'); do
  kill -KILL "$p" 2>/dev/null
done
# pause bag builder (SIGSTOP) while VINS compiles; resume with SIGCONT later
for p in $(pgrep -f 'make_euroc_bag.py'); do kill -STOP "$p" 2>/dev/null; done
sleep 2
echo '--- remaining compile/bag procs ---'
ps -eo pid,stat,pcpu,rss,etime,args | grep -E 'cc1plus|make -j2|py.*make_euroc_bag' | grep -v grep | cut -c1-135
echo '--- mem ---'
free -h | head -2
