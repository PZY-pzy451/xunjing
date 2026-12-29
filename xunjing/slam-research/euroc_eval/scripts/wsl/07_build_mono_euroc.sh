#!/bin/bash
# task-16: build ONLY mono_euroc (existing ORB-SLAM3 lib/objects reused) with -j1.
# Enables /swapfile first (WSL restart leaves it inactive); patches example pacing only.
set -o pipefail
ROOT=/root/euroc_eval
LOG=$ROOT/logs/build_mono_euroc.log
O=/root/slam_ws/src/ORB_SLAM3
cd "$O" || exit 1

if ! swapon --show | grep -q '/swapfile'; then swapon /swapfile || exit 1; fi
{
  echo "=== mono_euroc build start $(date -Is) ==="
  echo "swap: $(swapon --show --noheadings | tr '\n' ' ')"
  echo "free_before: $(free -m | awk 'NR==2{print "used=" $3 "MB avail=" $7 "MB"}')"
  python3 "$ROOT/scripts/wsl/patch_mono_fastmode.py" || exit 1
  git diff -- Examples/Monocular/mono_euroc.cc > "$ROOT/patches/orbslam3_mono_fastmode.patch"
  echo "mono patch: $(wc -l < "$ROOT/patches/orbslam3_mono_fastmode.patch") lines"
  echo "--- make -j1 mono_euroc ---"
  cd "$O/build" || exit 1
  timeout 900 make -j1 mono_euroc 2>&1
  rc=$?
  echo "MONO_BUILD_EXIT=$rc wall_check=$(date -Is) objects=$(find CMakeFiles -name '*.o' | wc -l)"
  ls -la "$O/Examples/Monocular/mono_euroc" "$O/lib/libORB_SLAM3.so" 2>&1
  echo "=== mono_euroc build end $(date -Is) ==="
  exit $rc
} 2>&1 | tee "$LOG"
exit ${PIPESTATUS[0]}
