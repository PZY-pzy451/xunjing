#!/bin/bash
cd "$(dirname "$0")/../../../.."
cd xunjing/slam-research/mono_vo
OUT="../../android/build-logs/v24-slam/ba_audit"
rm -rf "$OUT"; mkdir -p "$OUT"
./build/mono_vo_cli --dataset euroc --data-root ../datasets/Euroc/MH_01_easy/mav0 --max-frames 300 --out "$OUT" --slam-v2 --local-ba 1 --reloc 1 > "$OUT/run.log" 2>&1
echo EXIT=$?
tail -n 2 "$OUT/run.log"
