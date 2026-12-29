#!/bin/bash
# Accuracy evaluation of the C++ OpenCV-DNN detector on real labelled COCO data.
#   * COCO128 (128 images, 941 boxes, 71 classes) -- COCO train2017 subset (pretrained-seen: optimistic)
#   * COCO val2017 mini (first 256 sorted images) -- clean held-out subset
# Low-confidence raw detections (conf=0.001, NMS IoU=0.7, max_det=300) are dumped by
# yolo_cli eval and scored by scripts/evaluate_coco.py (COCO-style AP).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
mkdir -p results
for SIZE in 640 416 320; do
  echo "=== COCO128 eval size=$SIZE ==="
  if [ "${FORCE_RAW:-0}" = "1" ] || [ ! -f "results/coco128_dets_${SIZE}.json" ]; then
    ./build/yolo_cli eval \
      --model "models/yolov8n-${SIZE}.onnx" --size "$SIZE" \
      --images-dir datasets/coco128/images/train2017 \
      --conf 0.001 --iou 0.7 --max-det 300 --threads 1 \
      --out "results/coco128_dets_${SIZE}.json" > "results/coco128_eval_${SIZE}.log" 2>&1
    tail -n 2 "results/coco128_eval_${SIZE}.log"
  else
    echo "reusing raw detections results/coco128_dets_${SIZE}.json"
  fi
  python3 scripts/evaluate_coco.py \
    --raw "results/coco128_dets_${SIZE}.json" \
    --gt-format yolo --labels-dir datasets/coco128/labels/train2017 \
    --dataset "coco128" \
    --notes "COCO128 is a 128-image subset of COCO train2017 that YOLOv8n saw during pretraining; AP here is optimistic and not a held-out generalization estimate. See cocoval256 for clean held-out numbers." \
    --op-confs 0.25,0.35,0.5 \
    --out "results/coco128_metrics_${SIZE}.json" > "results/coco128_metrics_${SIZE}.log" 2>&1
  grep -E 'mAP@|^@conf|lowest' "results/coco128_metrics_${SIZE}.log" || true

  echo "=== COCO val2017 mini256 eval size=$SIZE ==="
  if [ "${FORCE_RAW:-0}" = "1" ] || [ ! -f "results/cocoval256_dets_${SIZE}.json" ]; then
    ./build/yolo_cli eval \
      --model "models/yolov8n-${SIZE}.onnx" --size "$SIZE" \
      --images-dir .cache/coco_val/val2017 \
      --conf 0.001 --iou 0.7 --max-det 300 --threads 1 --limit 256 \
      --out "results/cocoval256_dets_${SIZE}.json" > "results/cocoval256_eval_${SIZE}.log" 2>&1
    tail -n 2 "results/cocoval256_eval_${SIZE}.log"
  else
    echo "reusing raw detections results/cocoval256_dets_${SIZE}.json"
  fi
  python3 scripts/evaluate_coco.py \
    --raw "results/cocoval256_dets_${SIZE}.json" \
    --gt-format coco --annotations .cache/coco_val/annotations/instances_val2017.json \
    --dataset "coco_val2017_mini256" \
    --notes "Clean held-out subset: first 256 sorted filenames of COCO val2017 (not in train2017). Full val2017 = 5000 images; results are a subset estimate." \
    --op-confs 0.25,0.35,0.5 \
    --out "results/cocoval256_metrics_${SIZE}.json" > "results/cocoval256_metrics_${SIZE}.log" 2>&1
  grep -E 'mAP@|^@conf|lowest' "results/cocoval256_metrics_${SIZE}.log" || true
done
echo "eval done"
