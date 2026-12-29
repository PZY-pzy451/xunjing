#!/usr/bin/env bash
# Build host orb_relrot_cli (WSL/Linux): OpenCV (core/imgproc/features2d/calib3d/imgcodecs) + Eigen3.
set -euo pipefail
cd "$(dirname "$0")"
cmake -S . -B build_host -DCMAKE_BUILD_TYPE=Release
cmake --build build_host -j1
echo "built: $(pwd)/build_host/orb_relrot_cli"
