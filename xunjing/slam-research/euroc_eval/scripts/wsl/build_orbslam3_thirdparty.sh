#!/bin/bash
# Build ORB-SLAM3 Thirdparty g2o + Sophus correctly (absolute dirs; the first
# version of the combined script had a relative mkdir/cd bug after the first loop
# iteration, so g2o/Sophus were never built). DBoW2 was already built ok.
# Usage: JOBS=1 bash build_orbslam3_thirdparty.sh
set -o pipefail
JOBS=${JOBS:-1}
ROOT=/root/slam_ws/src/ORB_SLAM3
LOG=/root/euroc_eval/logs/build_orbslam3_thirdparty.log
: > "$LOG"
log() { echo "$@" | tee -a "$LOG"; }
log "=== thirdparty g2o/Sophus build start $(date -Is) jobs=$JOBS ==="
for d in Thirdparty/g2o Thirdparty/Sophus; do
  abs="$ROOT/$d"
  log "--- build $d ---"
  mkdir -p "$abs/build"
  cd "$abs/build" || exit 1
  cmake .. -DCMAKE_BUILD_TYPE=Release 2>&1 | tee -a "$LOG"
  rc=${PIPESTATUS[0]}; log "${d}_CONFIGURE_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
  make -j"$JOBS" 2>&1 | tee -a "$LOG"
  rc=${PIPESTATUS[0]}; log "${d}_BUILD_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
done
ls -la "$ROOT/Thirdparty/g2o/lib" "$ROOT/Thirdparty/Sophus/build/libSophus.so" 2>&1 | tee -a "$LOG"
log "=== thirdparty g2o/Sophus build done $(date -Is) ==="
