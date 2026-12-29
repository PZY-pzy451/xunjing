#!/bin/bash
set -uo pipefail
ROOT=/mnt/d/视觉仓储/xunjing/slam-research
cd $ROOT/semantic_mvp_v3
mkdir -p $ROOT/warehouse_semantic/results/zeroshot
IMGS=""
for i in $(seq 85 99); do IMGS="$IMGS,$ROOT/isaac_sim/out/warehouse_smoke_01/cam0/$(printf '%06d' $i).png"; done
IMGS="${IMGS#,}"
echo "n_imgs=$(echo "$IMGS" | tr ',' '\n' | wc -l)"
./build/yolo_cli predict --model ../semantic_mvp/models/yolov8n-320.onnx --size 320 --images "$IMGS" --conf 0.35 --iou 0.45 --max-det 50 --filter all --out $ROOT/warehouse_semantic/results/zeroshot/det_coco320.json > $ROOT/warehouse_semantic/results/zeroshot/det_coco320.log 2>&1
echo "coco exit=$?"
./build/yolo_cli predict --model models/yolov8n-oiv7-416.onnx --size 416 --images "$IMGS" --conf 0.25 --iou 0.45 --max-det 50 --filter all --out $ROOT/warehouse_semantic/results/zeroshot/det_oiv7416.json > $ROOT/warehouse_semantic/results/zeroshot/det_oiv7416.log 2>&1
echo "oiv7 exit=$?"
tail -n 2 $ROOT/warehouse_semantic/results/zeroshot/det_coco320.log
tail -n 2 $ROOT/warehouse_semantic/results/zeroshot/det_oiv7416.log