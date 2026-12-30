#!/bin/bash
set -e
cd "$(dirname "$0")"
ROOT=../../../..
mkdir -p ../host/masks
WMODEL="$ROOT/xunjing/android/app/src/main/assets/warehouse_semantic/warehouse_unet_small.onnx"
KFS="$ROOT/docs/v25/semantic/test_bundle/map_semfb1/keyframes"
../host/host_seg_cli --model "$WMODEL" --classes 7 --images "$KFS" --out ../host/warehouse7_semfb1_40kf.json --dump-dir ../host/masks > ../host/warehouse7_semfb1_40kf.err 2>&1
tail -2 ../host/warehouse7_semfb1_40kf.err
EOF
