#!/bin/bash
cd "$(dirname "$0")/../../../.."
B=xunjing/android/build-logs/v24-slam
for name in revisit_same_scale revisit_scale_1p10; do
  mkdir -p "$B/out/$name"
  "$B/bin/map_loop_host_test" "$B/fixtures/$name" "$B/out/$name" 70 1 > "$B/out/$name/run.log" 2>&1
  echo "== $name EXIT=$? =="
  tail -n 4 "$B/out/$name/run.log"
done
