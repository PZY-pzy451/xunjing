#!/usr/bin/env bash
# task-72 host validation: compile the minimal loop-closure source set (2 cpp + header) and run
# the host600 demo four-piece set. Requires: g++ C++17, OpenCV4 (pkg-config opencv4), Eigen3 headers.
set -euo pipefail
cd "$(dirname "$0")/.."
g++ -O2 -std=c++17 -I cpp/include -I /usr/include/eigen3 \
  host_demo/run_loop_closure_demo.cpp cpp/src/mono_vo_loop_closure.cpp \
  -o host_demo/run_loop_closure_demo $(pkg-config --cflags --libs opencv4)
mkdir -p host_demo/out
./host_demo/run_loop_closure_demo demo_euroc600 host_demo/out
sha256sum host_demo/out/trajectory_tum.txt demo_euroc600/expected/trajectory_expected_tum.txt
echo "expected: 27 loops / scales 1.0,0.9256,1.7370 / cost 2.0304->0.6239 / 556 rows; host ~25.3 s"
