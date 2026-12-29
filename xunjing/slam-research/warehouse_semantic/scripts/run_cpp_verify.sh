#!/bin/bash
set -uo pipefail
cd /mnt/d/视觉仓储/xunjing/slam-research/warehouse_semantic
PAL="#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA"
/usr/bin/time -v ./build/seg_onnx_cli --model models/warehouse_unet_small.onnx --images-dir work/test_imgs --out-dir results/cpp_fallback_t1 --input-size 320 240 --threads 1 --bench-iters 15 --palette "$PAL" > results/cpp_fallback_t1.log 2>&1
mkdir -p results/cpp_fallback_t2
/usr/bin/time -v ./build/seg_onnx_cli --model models/warehouse_unet_small.onnx --images-dir work/test_imgs --out-dir results/cpp_fallback_t2 --input-size 320 240 --threads 2 --bench-iters 15 --palette "$PAL" > results/cpp_fallback_t2.log 2>&1
echo done