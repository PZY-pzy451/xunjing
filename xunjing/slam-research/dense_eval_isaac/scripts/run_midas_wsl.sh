#!/bin/bash
# Reproduce the MiDaS / Depth-Anything V2 inference runs on the Isaac P0 RGB inputs (task-32).
# Reuses the existing validated dense_depth OpenCV DNN CLI and models (task-25).
# Run inside WSL: bash "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac/scripts/run_midas_wsl.sh"
set -u
cd "/mnt/d/视觉仓储/xunjing/slam-research" || exit 2
DE=dense_eval_isaac
mkdir -p "$DE/logs" "$DE/out"
CLI=./dense_depth/build/depth_cli
MODELS=dense_depth/models

# DA V2 20-frame subset (every 5th depth-pass cam0 RGB frame)
mkdir -p "$DE/out/da_subset20_images"
for k in $(seq 0 5 95); do
  n=$(printf "%06d" "$k")
  cp -f "isaac_sim/out/warehouse_smoke_01_depth/rgb/cam0/$n.png" "$DE/out/da_subset20_images/$n.png"
done

echo "=== MiDaS on depth-pass cam0 (primary, 100 frames) $(date +%H:%M:%S)"
"$CLI" --model "$MODELS/midas_v21_small.onnx" --kind midas \
  --images-dir isaac_sim/out/warehouse_smoke_01_depth/rgb/cam0 \
  --out-dir "$DE/out/midas_depthpass_cam0_256" --threads 2 > "$DE/logs/midas_depthpass_cam0.log" 2>&1
tail -2 "$DE/logs/midas_depthpass_cam0.log"

echo "=== MiDaS on original P0 cam0 RGB (sensitivity, 100 frames) $(date +%H:%M:%S)"
"$CLI" --model "$MODELS/midas_v21_small.onnx" --kind midas \
  --images-dir isaac_sim/out/warehouse_smoke_01/cam0 \
  --out-dir "$DE/out/midas_cam0_256" --threads 2 > "$DE/logs/midas_cam0_256.log" 2>&1
tail -2 "$DE/logs/midas_cam0_256.log"

echo "=== MiDaS on depth-pass cam1 (supplementary, 100 frames) $(date +%H:%M:%S)"
"$CLI" --model "$MODELS/midas_v21_small.onnx" --kind midas \
  --images-dir isaac_sim/out/warehouse_smoke_01_depth/rgb/cam1 \
  --out-dir "$DE/out/midas_depthpass_cam1_256" --threads 2 > "$DE/logs/midas_depthpass_cam1.log" 2>&1
tail -2 "$DE/logs/midas_depthpass_cam1.log"

echo "=== Depth Anything V2 Small static518 on 20-frame subset (optional) $(date +%H:%M:%S)"
"$CLI" --model "$MODELS/depth_anything_v2_small_static518.onnx" --kind dav2 \
  --images-dir "$DE/out/da_subset20_images" \
  --out-dir "$DE/out/dav2_depthpass_cam0_20" --threads 2 > "$DE/logs/dav2_depthpass_cam0_20.log" 2>&1
tail -3 "$DE/logs/dav2_depthpass_cam0_20.log"
echo "MIDAS_DA_DONE"
