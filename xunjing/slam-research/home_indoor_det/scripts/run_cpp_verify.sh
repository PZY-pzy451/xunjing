#!/bin/bash
# run_cpp_verify.sh NAME MODEL NAMES PALETTE [CLASS_MAP]
# Runs OpenCV 4.10 C++ ONNX postprocess on work/test_imgs:
#  1) eval mode: conf .001 iou .6 1T -> detections.json (for custom AP)     [results/cpp_<name>_eval]
#  2) app bench 1T: conf .25 iou .45 threads 1 -> render+bench               [results/cpp_<name>_t1]
#  3) app bench 2T: conf .25 iou .45 threads 2 -> render+bench               [results/cpp_<name>_t2]
set -uo pipefail
NAME="$1"; MODEL="$2"; NAMES="$3"; CMAP="${4:-}"
case "$NAMES" in
  floor*) PALETTE="#8C7B6B,#5B7DB1,#B8C4D0,#E08A2E,#9C6B3C,#F2D16B,#A78BFA" ;;
  *) PALETTE="#E08A2E,#9C6B3C,#F2D16B,#A78BFA" ;;
esac
cd /mnt/d/视觉仓储/xunjing/slam-research/warehouse_det
mkdir -p results/cpp_${NAME}_eval results/cpp_${NAME}_t1 results/cpp_${NAME}_t2
CM=""
if [ -n "$CMAP" ]; then CM="--class-map $CMAP"; fi
/usr/bin/time -v ./build/yolo_det_onnx_cli --model "$MODEL" --names "$NAMES" --imgsz 480 --images-dir work/test_imgs --out-dir results/cpp_${NAME}_eval --conf 0.001 --iou 0.6 --threads 1 --bench-iters 5 --palette "$PALETTE" $CM > results/cpp_${NAME}_eval.log 2>&1
echo "eval exit=$?"
for T in 1 2; do
  /usr/bin/time -v ./build/yolo_det_onnx_cli --model "$MODEL" --names "$NAMES" --imgsz 480 --images-dir work/test_imgs --out-dir results/cpp_${NAME}_t${T} --conf 0.25 --iou 0.45 --threads $T --bench-iters 20 --palette "$PALETTE" $CM > results/cpp_${NAME}_t${T}.log 2>&1
  echo "t$T exit=$?"
done
echo CPP_VERIFY_DONE_${NAME}
