#!/bin/bash
# Run the existing dense_recon C++17 TSDF + Marching Cubes engine (built in task-26, /tmp/xunjing_dense_recon/dense_recon)
# on Isaac P0 metric depth inputs prepared by scripts/prepare_recon.py.
# Run inside WSL: bash scripts/run_recon.sh
set -u
cd "/mnt/d/视觉仓储/xunjing/slam-research/dense_eval_isaac" || exit 2
BIN=/tmp/xunjing_dense_recon/dense_recon
if [ ! -x "$BIN" ]; then
  echo "MISSING_BINARY $BIN"; exit 3
fi
mkdir -p logs
NOTE="Isaac P0 metric warehouse (metres, Z-up). dense_recon generic meta units line is a stale EuRoC template; actual inputs/outputs are METRES. See dense_eval_isaac/results/recon_metrics.json."

run() {
  name="$1"; out="$2"; title="$3"; src="$4"; ds="$5"
  echo "=== $name $(date +%H:%M:%S)"
  "$BIN" --scene "out/recon_inputs/$name/scene.txt" --out "out/$out" \
    --max-dim 180 --trunc-voxels 4 --min-weight 2 --depth-max 20 \
    --name "$title" --source "$src" --depth-source "$ds" --note "$NOTE" \
    > "logs/recon_${out}.log" 2>&1
  rc=$?
  echo "exit=$rc $(date +%H:%M:%S)"
  tail -6 "logs/recon_${out}.log"
  return $rc
}

run gt_all recon_gt_all "Isaac P0 GT-depth TSDF+MC (all 100 cam0 frames)" "Isaac Sim 6.2 warehouse_smoke_01 GT depth + GT camera poses (metres, Z-up)" "Isaac RTX distance_to_image_plane z-depth, 100 cam0 frames"
run gt_train0_49 recon_gt_train0_49 "Isaac P0 GT-depth TSDF+MC (train frames 0-49 only)" "Isaac Sim 6.2 warehouse_smoke_01 GT depth + GT camera poses (metres, Z-up)" "Isaac RTX distance_to_image_plane z-depth, cam0 frames 0-49 only"
run midas_invd_oracle_all recon_midas_invd_oracle_all "Isaac P0 MiDaS oracle inverse-depth-affine TSDF+MC (all 100 cam0 frames)" "Isaac Sim 6.2 warehouse_smoke_01 + MiDaS v2.1 small 256; GT poses; ORACLE per-frame affine in inverse depth" "MiDaS z_rel with GT-fitted per-frame 1/z=a*disp+b (ORACLE, not deployable)"
run gt_cam1_all recon_gt_cam1_all "Isaac P0 GT-depth TSDF+MC (cam1, all 100 frames)" "Isaac Sim 6.2 warehouse_smoke_01 cam1 GT depth + GT camera poses (metres, Z-up)" "Isaac RTX distance_to_image_plane z-depth, 100 cam1 frames"
echo ALL_RECON_DONE
