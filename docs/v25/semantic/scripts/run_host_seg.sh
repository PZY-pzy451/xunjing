#!/bin/bash
cd "$(dirname "$0")"
ROOT=../../../..
MODEL="$ROOT/xunjing/android/app/src/main/assets/home_indoor_seg/home_deeplab_mobilenet.onnx"
IMGS="$ROOT/xunjing/slam-research/home_indoor_seg/android_ready/samples"
./../host/host_seg_cli --model "$MODEL" --classes 25 --images "$IMGS" --out ../host/home24_samples.json > ../host/home24_samples.err 2>&1
echo HOME_EXIT=$?
WMODEL="$ROOT/xunjing/android/app/src/main/assets/warehouse_semantic/warehouse_unet_small.onnx"
WIMGS="$ROOT/xunjing/slam-research/isaac_sim/out/warehouse_smoke_01/cam0"
./../host/host_seg_cli --model "$WMODEL" --classes 7 --images "$WIMGS" --out ../host/warehouse7_isaac.json --limit 5 > ../host/warehouse7_isaac.err 2>&1
echo WH_EXIT=$?
tail -5 ../host/home24_samples.err
tail -3 ../host/warehouse7_isaac.err
EOF
