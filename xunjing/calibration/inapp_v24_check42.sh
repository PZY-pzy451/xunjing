#!/bin/bash
sed -n '150,180p' /usr/include/opencv4/opencv2/aruco/charuco.hpp
grep -n "getPredefinedDictionary" /usr/include/opencv4/opencv2/aruco/dictionary.hpp | head -5
EOF
