#!/bin/bash
cd "$(dirname "$0")/../../../.."
cd xunjing/slam-research/mono_vo
OUT="../../android/build-logs/v24-slam/ba_audit_w16"
rm -rf "$OUT"; mkdir -p "$OUT"
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --max-frames 600 --out "$OUT" --slam-v2 --local-ba 1 --reloc 1 --ba-window 16 --ba-every 4 --ba-iters 3 > "$OUT/run.log" 2>&1
echo EXIT=$?
tail -n 2 "$OUT/run.log"
