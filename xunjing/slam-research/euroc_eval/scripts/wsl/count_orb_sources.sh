#!/bin/bash
# Count ORB_SLAM3 library sources and compiled objects at the timebox stop.
cd /root/slam_ws/src/ORB_SLAM3 || exit 1
echo "=== library source list (CMakeLists add_library SHARED block) ==="
awk '/add_library\(\$\{PROJECT_NAME\} SHARED/,/^\)/' CMakeLists.txt | tee /tmp/orb_lib_block.txt | sed 's/^/  /'
echo "=== counts ==="
echo "lib_sources=$(grep -cE '\.(cc|cpp)\)?$' /tmp/orb_lib_block.txt)"
echo "object_files=$(find build/CMakeFiles -name '*.o' | wc -l)"
echo "objects:"
find build/CMakeFiles -name '*.o' | sed 's|.*/||' | sort | tr '\n' ' '; echo
echo "main_lib_exists=$(test -f lib/libORB_SLAM3.so && echo yes || echo no)"
echo "example_binary_exists=$(test -f build/stereo_inertial_euroc && echo yes || echo no)"
echo "=== last 3 log lines ==="
tail -3 /root/euroc_eval/logs/build_orbslam3.log
