#!/bin/bash
set -e
cd "$(dirname "$0")/../../../.."
B=xunjing/android/build-logs/v24-slam
mkdir -p "$B/bin" "$B/ikd"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -Ixunjing/android/app/src/main/cpp/mono_vo/include -Ixunjing/android/app/src/main/cpp/third_party/slam/include docs/v24/slam/scripts/ikd_incremental_test.cpp -o "$B/bin/ikd_incremental_test" > "$B/ikd/build.log" 2>&1
"$B/bin/ikd_incremental_test" "xunjing/android/artifacts/v21.0.0-lean-fix/device-run/records/map_20261229_110651/map.json" "$B/ikd/result.json" > "$B/ikd/run.log" 2>&1
echo EXIT=$?
cat "$B/ikd/run.log"
