#!/bin/bash
# Real CPU latency / FPS benchmark: 640/416/320 x 1 thread and 2 threads.
# Warmup is excluded; every timed sample is a full detect() call (preprocess + forward + NMS).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p results
WARMUP="${WARMUP:-8}"
ITERS="${ITERS:-60}"
IMAGES="samples/bus.jpg,samples/zidane.jpg"
for SIZE in 640 416 320; do
  for THREADS in 1 2; do
    OUT="results/bench_${SIZE}_t${THREADS}.json"
    LOG="results/bench_${SIZE}_t${THREADS}.log"
    ./build/yolo_cli bench \
      --model "models/yolov8n-${SIZE}.onnx" --size "$SIZE" \
      --images "$IMAGES" --conf 0.25 --iou 0.45 --max-det 100 \
      --threads "$THREADS" --warmup "$WARMUP" --iters "$ITERS" \
      --out "$OUT" > "$LOG" 2>&1
    tail -n 4 "$LOG"
  done
done
echo "bench done"
