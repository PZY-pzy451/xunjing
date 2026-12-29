#!/bin/bash
# Canonical ORB-SLAM3 build (Pangolin v0.6 -> Thirdparty -> ORB_SLAM3 + stereo_inertial_euroc).
# g++ 9.4.0 / OpenCV 4.2.0 / Eigen 3.3.7 / Pangolin v0.6 from source / ROS not needed.
#
# Env:
#   ORB_JOBS=2                 make parallelism (WSL has 2 vCPU, 1.9 GiB RAM + 5 GiB swap)
#   ORB_RELEASE_FLAGS="-O2 -DNDEBUG"   compile flags for ORB_SLAM3 library/examples
#                                      (-O2 instead of upstream -O3 to shorten the build on 2 vCPU;
#                                       algorithm and optimization levels semantics unchanged)
#   ORB_SKIP_DEPS=1            skip Pangolin/Thirdparty (already built)
#   ORB_SKIP_PANGOLIN=1        skip Pangolin (already installed)
#
# NOTE: an earlier revision of this script had a relative mkdir after cd in the
# Thirdparty loop, so g2o/Sophus silently weren't built; fixed here with absolute
# paths. See build_orbslam3_thirdparty.sh for the one-off corrective build.
set -o pipefail
JOBS=${ORB_JOBS:-2}
ORB_FLAGS=${ORB_RELEASE_FLAGS:--O2 -DNDEBUG}
LOG=/root/euroc_eval/logs/build_orbslam3.log
: > "$LOG"
log() { echo "$@" | tee -a "$LOG"; }

log "=== ORB-SLAM3 build start $(date -Is) jobs=$JOBS orb_flags='$ORB_FLAGS' ==="
log "g++: $(g++ --version | head -1); cmake: $(cmake --version | head -1); OpenCV: $(pkg-config --modversion opencv4)"
log "ORB_SLAM3 commit: $(git -C /root/slam_ws/src/ORB_SLAM3 rev-parse HEAD)"
log "Pangolin commit: $(git -C /root/slam_ws/src/Pangolin rev-parse HEAD)"

# ---- Pangolin v0.6 ----
if [ "${ORB_SKIP_DEPS:-0}" != "1" ] && [ "${ORB_SKIP_PANGOLIN:-0}" != "1" ]; then
  cd /root/slam_ws/src/Pangolin
  mkdir -p build
  cd build || exit 1
  log "--- configure Pangolin ---"
  cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_TOOLS=OFF \
    -DBUILD_PANGOLIN_PYTHON=OFF 2>&1 | tee -a "$LOG"
  rc=${PIPESTATUS[0]}; log "PANGOLIN_CONFIGURE_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
  log "--- build Pangolin -j$JOBS ---"
  make -j"$JOBS" 2>&1 | tee -a "$LOG"
  rc=${PIPESTATUS[0]}; log "PANGOLIN_BUILD_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
  log "--- install Pangolin ---"
  make install 2>&1 | tee -a "$LOG"
  rc=${PIPESTATUS[0]}; log "PANGOLIN_INSTALL_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
  ldconfig
fi

# ---- ORB-SLAM3 thirdparty (absolute paths; each build dir is created under its own source) ----
ORB_ROOT=/root/slam_ws/src/ORB_SLAM3
if [ "${ORB_SKIP_DEPS:-0}" != "1" ]; then
  for d in Thirdparty/DBoW2 Thirdparty/g2o Thirdparty/Sophus; do
    log "--- build $d -j$JOBS ---"
    mkdir -p "$ORB_ROOT/$d/build"
    cd "$ORB_ROOT/$d/build" || exit 1
    cmake .. -DCMAKE_BUILD_TYPE=Release 2>&1 | tee -a "$LOG"
    rc=${PIPESTATUS[0]}; log "${d}_CONFIGURE_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
    make -j"$JOBS" 2>&1 | tee -a "$LOG"
    rc=${PIPESTATUS[0]}; log "${d}_BUILD_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
  done
fi

# ---- ORB-SLAM3 library + stereo_inertial_euroc ----
cd "$ORB_ROOT" || exit 1
mkdir -p build
cd build || exit 1
# clean cache so ORB_FLAGS takes effect deterministically
rm -rf CMakeCache.txt CMakeFiles Makefile cmake_install.cmake
log "--- configure ORB_SLAM3 (Release, ORB_RELEASE_FLAGS='$ORB_FLAGS') ---"
cmake .. -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS_RELEASE=$ORB_FLAGS" 2>&1 | tee -a "$LOG"
rc=${PIPESTATUS[0]}; log "ORB_CONFIGURE_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
log "--- build ORB_SLAM3 target stereo_inertial_euroc -j$JOBS ---"
make -j"$JOBS" stereo_inertial_euroc 2>&1 | tee -a "$LOG"
rc=${PIPESTATUS[0]}; log "ORB_BUILD_EXIT=$rc"; [ $rc -eq 0 ] || exit $rc
ls -la "$ORB_ROOT/build/stereo_inertial_euroc" "$ORB_ROOT/lib/libORB_SLAM3.so" 2>&1 | tee -a "$LOG"
log "=== ORB-SLAM3 build done $(date -Is) ==="
exit 0
