#!/bin/bash
# Resume ORB-SLAM3 build from the existing 18/28 objects (task-8).
# Does NOT wipe CMake cache/objects; uses existing -O2 -DNDEBUG configuration.
# -j1: 2 vCPU / 1.9 GiB RAM; single heavy TU fits without swap thrash.
set -o pipefail
B=/root/slam_ws/src/ORB_SLAM3/build
LOG=/root/euroc_eval/logs/build_orbslam3_resume.log
# /swapfile does not survive WSL distro restarts automatically; enable it or the
# single Optimizer.cc TU (~1.5+ GiB) gets OOM-killed (observed 23:46).
if ! swapon --show | grep -q '/swapfile'; then swapon /swapfile; fi
cd "$B" || exit 1
echo "=== ORB resume build start $(date -Is) ===" | tee "$LOG"
echo "swap: $(swapon --show --noheadings 2>/dev/null | tr '\n' ' ')" | tee -a "$LOG"
echo "objects_before=$(find CMakeFiles -name '*.o' | wc -l)" | tee -a "$LOG"
echo "free_before: $(free -m | awk 'NR==2{print "used=" $3 "MB avail=" $7 "MB"}')" | tee -a "$LOG"
START=$(date +%s)
timeout 1500 make -j1 stereo_inertial_euroc 2>&1 | tee -a "$LOG"
rc=${PIPESTATUS[0]}
END=$(date +%s)
echo "ORB_RESUME_BUILD_EXIT=$rc wall=$((END-START))s objects_after=$(find CMakeFiles -name '*.o' | wc -l)" | tee -a "$LOG"
ls -la "$B/stereo_inertial_euroc" /root/slam_ws/src/ORB_SLAM3/lib/libORB_SLAM3.so 2>&1 | tee -a "$LOG"
echo "=== ORB resume build end $(date -Is) ===" | tee -a "$LOG"
exit $rc
