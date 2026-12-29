#!/bin/bash
# Inspect mono_euroc example, config, CMake target, and tracking/reloc log strings.
set -o pipefail
O=/root/slam_ws/src/ORB_SLAM3
echo "=== mono_euroc.cc main ==="
sed -n '/^int main/,/SLAM.TrackMonocular/p' "$O/Examples/Monocular/mono_euroc.cc" | head -80
echo "=== mono_euroc.cc tail (save/args) ==="
sed -n '/SLAM.TrackMonocular/,$p' "$O/Examples/Monocular/mono_euroc.cc" | head -90
echo "=== Monocular/EuRoC.yaml ==="
grep -vE '^\s*$' "$O/Examples/Monocular/EuRoC.yaml" | head -70
echo "=== CMake mono targets ==="
grep -n 'mono_euroc' "$O/CMakeLists.txt" | head -12
echo "=== eval dir ==="
ls "$O/evaluation" 2>/dev/null | head -20
echo "=== tracking lost/reloc prints ==="
grep -nE 'Track lost|Tracking lost|lost|Lost|Relocal|relocal|RELOCAL' "$O/src/Tracking.cc" | grep -E 'cout|cerr|<<"' | head -25
echo "=== Map/Atlas prints about relocal ==="
grep -nE 'Relocal|relocal' "$O/src/Tracking.cc" | head -25
echo "=== current binaries ==="
ls -la "$O/lib/libORB_SLAM3.so" "$O/Examples/Stereo-Inertial/stereo_inertial_euroc" 2>&1
echo "=== swap ==="
free -h | tail -2; swapon --show
