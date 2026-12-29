#!/bin/bash
pkg-config --modversion opencv4 2>/dev/null || true
python3 - <<'EOF'
try:
 import cv2; print("pycv2",cv2.__version__)
except Exception as e: print("no pycv2",e)
EOF
ls /usr/local/lib/libopencv_core* 2>/dev/null | head -3
find /opt /usr/local -maxdepth 3 -iname '*opencv*' 2>/dev/null | head -10
EOF
