#!/bin/bash
# Run real C++ inference on the bundled COCO sample images at 640 / 416 / 320,
# write detection JSON + English-annotated JPEGs, and dump the C++ label table.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p results/annotated

./build/yolo_cli labels --out results/labels_cpp_dump.json
for SIZE in 640 416 320; do
  ./build/yolo_cli predict \
    --model "models/yolov8n-${SIZE}.onnx" \
    --size "$SIZE" \
    --images "samples/bus.jpg,samples/zidane.jpg" \
    --conf 0.25 --iou 0.45 --max-det 100 --threads 1 \
    --out "results/samples_det_${SIZE}.json" \
    --annotated-dir results/annotated > "results/predict_${SIZE}.log" 2>&1
  cat "results/predict_${SIZE}.log"
done
echo "samples done"
