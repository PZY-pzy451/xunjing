#!/bin/bash
ls /opt/opencv-4.10.0-build/lib | grep -E 'objdetect|aruco|highgui|calib3d' | head
ls /opt/opencv-4.10.0-build/modules 2>/dev/null | head
ls /usr/lib/x86_64-linux-gnu/libopencv_objdetect* 2>/dev/null | head
EOF
