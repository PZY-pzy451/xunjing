#!/bin/bash
set -uo pipefail
cd /mnt/d/视觉仓储/xunjing/slam-research/warehouse_semantic
PAL="#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA"
for T in 1 2; do
  mkdir -p results/cpp_rl_t${T}
  /usr/bin/time -v ./build/seg_onnx_cli --model models/warehouse_unet_small.onnx --images-dir work/test_imgs --out-dir results/cpp_rl_t${T} --input-size 320 240 --threads $T --bench-iters 15 --palette "$PAL" > results/cpp_rl_t${T}.log 2>&1
done
echo done