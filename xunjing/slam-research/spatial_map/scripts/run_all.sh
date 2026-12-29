#!/usr/bin/env bash
# Reproduce task-22 host evidence (WSL, g++ 9.4 / Eigen 3.3.7).
#
#   bash scripts/run_all.sh
#
# Builds into /tmp (does not leave binaries in the workspace), runs the 101
# C++ checks, benchmark, synthetic + real self-test demos (incl. clearly
# labelled manual-hypothesis demo), regenerates schemas, SVGs, and validates
# every artifact.  Official logs (build/spatial_tests.log etc.) are NOT
# overwritten; rerun logs get a *_rerun.log suffix.  PNGs under out/ are
# rendered separately from the SVGs with Edge headless (see REPORT.md).

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

BUILD_DIR="${XUNJING_SPATIAL_BUILD_DIR:-/tmp/xunjing_spatial_map_run}"
mkdir -p "$BUILD_DIR" build

REAL_MAP_JSON="${REAL_MAP_JSON:-$ROOT/../../android/artifacts/v2.1.0-api29-validation/device-run/mono_maps/map_20261228_081518/map.json}"
if [ ! -f "$REAL_MAP_JSON" ]; then
  echo "ERROR: real map.json not found: $REAL_MAP_JSON" >&2
  exit 1
fi
REAL_MAP_JSON="$(cd "$(dirname "$REAL_MAP_JSON")" && pwd)/$(basename "$REAL_MAP_JSON")"
echo "[run_all] real map: $REAL_MAP_JSON"

CXXFLAGS="-std=c++17 -O2 -Wall -Wextra -Wpedantic -I include -I tools -I /usr/include/eigen3"
SRCS="src/geometry.cpp src/anchor.cpp src/occupancy_grid.cpp src/planner.cpp"

echo "[run_all] 1/7 build + run tests"
g++ $CXXFLAGS -DXUNJING_REAL_MAP_JSON="\"$REAL_MAP_JSON\"" \
  tests/test_spatial_map.cpp $SRCS -o "$BUILD_DIR/test_spatial_map"
"$BUILD_DIR/test_spatial_map" | tee build/spatial_tests_rerun.log

echo "[run_all] 2/7 build + run benchmark"
g++ $CXXFLAGS tools/bench_ikd.cpp -o "$BUILD_DIR/bench_ikd"
"$BUILD_DIR/bench_ikd" --out benchmark.json > build/benchmark_rerun.log 2>&1
tail -n 14 build/benchmark_rerun.log

echo "[run_all] 3/7 build spatial_demo"
g++ $CXXFLAGS tools/spatial_demo.cpp $SRCS -lstdc++fs -o "$BUILD_DIR/spatial_demo"

echo "[run_all] 4/7 synthetic scene outputs"
"$BUILD_DIR/spatial_demo" --mode synthetic --out out | tee build/demo_synthetic_rerun.log

echo "[run_all] 5/7 real v2.1 map outputs (relative fallback demo + manual hypothesis)"
"$BUILD_DIR/spatial_demo" --mode real --map "$REAL_MAP_JSON" --out out \
  --fallback-up 0 0 1 --fallback-forward 0 1 0 \
  --cell-units-unscaled 0.25 --corridor-units 0.6 --all-obstacles | tee build/demo_real_rerun.log
"$BUILD_DIR/spatial_demo" --mode real --map "$REAL_MAP_JSON" --out out/manual_hypothesis \
  --up 0 -1 0 --camera-height-m 1.0 --cell-m 0.25 \
  --ground-free-band-units 0.30 --obstacle-min-units 0.20 --obstacle-max-units 4.50 \
  --corridor-units 0.60 --all-obstacles | tee build/demo_manual_hypothesis_rerun.log

echo "[run_all] 6/7 schemas + SVG visualisations"
python3 scripts/make_schemas.py --dir schemas
python3 scripts/visualize.py --out out

echo "[run_all] 7/7 validate artifacts"
python3 scripts/validate_outputs.py | tee build/validation_rerun.log

echo "[run_all] done. Rerun logs: build/*_rerun.log; PNGs are rendered from SVGs separately."
