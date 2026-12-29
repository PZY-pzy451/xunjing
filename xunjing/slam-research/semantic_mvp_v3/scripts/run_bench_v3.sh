#!/bin/bash
set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
mkdir -p results/bench
IMGS="samples/indoor/living_room_tv_couch.jpg,samples/indoor/kitchen_cabinets_sink_fridge.jpg"
for SZ in 320 416 640; do
  for T in 1 2; do
    ./build/yolo_cli bench --model "models/yolov8n-oiv7-${SZ}.onnx" --size "$SZ" --images "$IMGS" --conf 0.25 --iou 0.45 --max-det 100 --filter all --threads "$T" --warmup 8 --iters 60 --out "results/bench/oiv7_${SZ}_t${T}.json" > "results/bench/oiv7_${SZ}_t${T}.log" 2>&1
    tail -n 1 "results/bench/oiv7_${SZ}_t${T}.log"
  done
done
for SZ in 320 416; do
  for T in 1 2; do
    ./build/yolo_cli bench --model "../semantic_mvp/models/yolov8n-${SZ}.onnx" --size "$SZ" --images "$IMGS" --conf 0.25 --iou 0.45 --max-det 100 --filter all --threads "$T" --warmup 8 --iters 60 --out "results/bench/coco_${SZ}_t${T}.json" > "results/bench/coco_${SZ}_t${T}.log" 2>&1
    tail -n 1 "results/bench/coco_${SZ}_t${T}.log"
  done
done
# app-like: OIV7-320 with core allowlist, 1 thread; old COCO-320 with default setting
./build/yolo_cli bench --model models/yolov8n-oiv7-320.onnx --size 320 --images "$IMGS" --conf 0.25 --iou 0.45 --max-det 50 --filter core --threads 1 --warmup 8 --iters 60 --out "results/bench/oiv7_320_core_t1.json" > "results/bench/oiv7_320_core_t1.log" 2>&1
tail -n 1 "results/bench/oiv7_320_core_t1.log"
echo BENCH_V3_DONE