#!/bin/bash
# OpenCV 4.10 C++ ONNX verification for home_indoor_seg 25-class DeepLabV3-MobileNet on 106 held-out COCO test images.
set -uo pipefail
cd /mnt/d/瑙嗚浠撳偍/xunjing/slam-research/home_indoor_seg
PALETTE="#E08A2E,#5B7DB1,#4B9B58,#9C6B3C,#B86B9B,#7E8CA0,#3C6E9E,#C75B5B,#8A6FB0,#D4A017,#5E8C61,#D06A8E,#A07850,#B24C3D,#E0A96D,#58A6A6,#6C8EBF,#C9A227,#8C6D62,#7FA37A,#C98B5A,#3B8EA5,#D98B5F,#9B7EBD,#202020"
for T in 1 2; do
  mkdir -p results/cpp_deeplab_t${T}
  /usr/bin/time -v ./build/seg_onnx_cli --model models/home_deeplab_mobilenet.onnx --images-dir work/test_imgs --out-dir results/cpp_deeplab_t${T} --input-size 320 240 --threads $T --bench-iters 20 --palette "$PALETTE" > results/cpp_deeplab_t${T}.log 2>&1
  echo "t$T exit=$?"
done
echo CPP_VERIFY_DONE_HOME_SEG
