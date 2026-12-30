#!/bin/bash
cd "$(dirname "$0")/../../../.."
B=xunjing/android/build-logs/v24-slam
for name in real40 revisit_same_scale revisit_scale_1p10; do
  mkdir -p "$B/out/$name"
  if [ "$name" = "real40" ]; then "$B/bin/map_loop_host_test" "$B/fixtures/$name" "$B/out/$name" 70 1 1 > "$B/out/$name/run.log" 2>&1; else "$B/bin/map_loop_host_test" "$B/fixtures/$name" "$B/out/$name" 70 1 0 > "$B/out/$name/run.log" 2>&1; fi
  echo "== $name EXIT=$? =="
  tail -n 2 "$B/out/$name/run.log"
done
