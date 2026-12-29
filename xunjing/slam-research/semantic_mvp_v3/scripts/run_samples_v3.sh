#!/bin/bash
set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
mkdir -p results/samples_v3
for NAME in living_room_tv_couch kitchen_cabinets_sink_fridge bookcase_person_books living_room_dog_tv; do
  IMG="samples/indoor/${NAME}.jpg"
  ./build/yolo_cli predict --model ../semantic_mvp/models/yolov8n-320.onnx --size 320 --images "$IMG" --conf 0.35 --iou 0.45 --max-det 50 --filter all --out "results/samples_v3/${NAME}__coco320.json" > "results/samples_v3/${NAME}__coco320.log" 2>&1
  ./build/yolo_cli predict --model models/yolov8n-oiv7-320.onnx --size 320 --images "$IMG" --conf 0.20 --iou 0.45 --max-det 50 --filter core --out "results/samples_v3/${NAME}__oiv7320.json" > "results/samples_v3/${NAME}__oiv7320.log" 2>&1
  ./build/yolo_cli predict --model models/yolov8n-oiv7-416.onnx --size 416 --images "$IMG" --conf 0.20 --iou 0.45 --max-det 50 --filter core --out "results/samples_v3/${NAME}__oiv7416.json" > "results/samples_v3/${NAME}__oiv7416.log" 2>&1
  ./build/yolo_cli predict --model models/yolov8n-oiv7-320.onnx --size 320 --images "$IMG" --conf 0.25 --iou 0.45 --max-det 30 --filter new --out "results/samples_v3/${NAME}__oiv7320_new.json" > "results/samples_v3/${NAME}__oiv7320_new.log" 2>&1
  echo "$NAME done: $(grep -h 'detections in' results/samples_v3/${NAME}__*.log | sed 's/.*jpg: //' | tr '\n' ' | ')"
done
echo SAMPLES_V3_DONE