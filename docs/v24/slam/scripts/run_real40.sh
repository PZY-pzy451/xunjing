#!/bin/bash
cd "$(dirname "$0")/../../../.."
B=xunjing/android/build-logs/v24-slam
mkdir -p "$B/out/real40"
"$B/bin/map_loop_host_test" "$B/fixtures/real40" "$B/out/real40" 70 1 > "$B/out/real40/run.log" 2>&1
echo EXIT=$?
tail -c 4000 "$B/out/real40/run.log"
