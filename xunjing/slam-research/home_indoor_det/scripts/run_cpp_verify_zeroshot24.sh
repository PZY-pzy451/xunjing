#!/bin/bash
# OpenCV 4.10 C++ ONNX verify for 24-class zero-shot ONNX (COCO-pretrained head channel selection) on 106 test images.
set -uo pipefail
cd /mnt/d/视觉仓储/xunjing/slam-research/home_indoor_det
NAME="yolov8n_zeroshot24_480"
MODEL="models/${NAME}.onnx"
NAMES="chair,couch,potted plant,bed,dining table,toilet,tv,laptop,mouse,remote,keyboard,cell phone,microwave,oven,toaster,sink,refrigerator,book,clock,vase,teddy bear,bottle,cup,bowl"
PALETTE="#E08A2E,#5B7DB1,#4B9B58,#9C6B3C,#B86B9B,#7E8CA0,#3C6E9E,#C75B5B,#8A6FB0,#D4A017,#5E8C61,#D06A8E,#A07850,#B24C3D,#E0A96D,#58A6A6,#6C8EBF,#C9A227,#8C6D62,#7FA37A,#C98B5A,#3B8EA5,#D98B5F,#9B7EBD"
mkdir -p results/cpp_${NAME}_eval results/cpp_${NAME}_t1 results/cpp_${NAME}_t2
/usr/bin/time -v ./build/yolo_det_onnx_cli --model "$MODEL" --names "$NAMES" --imgsz 480 --images-dir work/test_imgs --out-dir results/cpp_${NAME}_eval --conf 0.001 --iou 0.6 --threads 1 --bench-iters 5 --palette "$PALETTE" > results/cpp_${NAME}_eval.log 2>&1
echo "eval exit=$?"
for T in 1 2; do
  /usr/bin/time -v ./build/yolo_det_onnx_cli --model "$MODEL" --names "$NAMES" --imgsz 480 --images-dir work/test_imgs --out-dir results/cpp_${NAME}_t${T} --conf 0.25 --iou 0.45 --threads $T --bench-iters 20 --palette "$PALETTE" > results/cpp_${NAME}_t${T}.log 2>&1
  echo "t$T exit=$?"
done
echo CPP_VERIFY_DONE_ZS24