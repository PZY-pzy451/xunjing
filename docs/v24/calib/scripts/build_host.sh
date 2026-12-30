#!/bin/bash
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -o charuco_host_cli charuco_host_cli.cpp ../../android/app/src/main/cpp/charuco_core.cpp -I../../android/app/src/main/cpp $(pkg-config --cflags opencv4) $(pkg-config --libs opencv4) -lpthread
ls -l charuco_host_cli
EOF
