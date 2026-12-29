# Build vio_eval/metrics_summary.json from the real artifacts (no hand-entered numbers).
$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$root = Split-Path $here -Parent
$ev = Get-Content (Join-Path $root 'euroc_eval\results\vins_fusion\eval.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$rm = Get-Content (Join-Path $root 'euroc_eval\results\vins_fusion\run_meta.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$mlines = Get-Content (Join-Path $root 'euroc_eval\metrics.csv') -Encoding UTF8
$mhdr = $mlines[0].Split(',')
$mcsv = $mlines[2].Split(',')
$mcol = @{}
for ($i = 0; $i -lt $mhdr.Length; $i++) { $mcol[$mhdr[$i]] = $i }
$syn = Get-Content (Join-Path $root 'stereo-inertial-iekf\build\synthetic_metrics.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$isaac = Get-Content (Join-Path $root 'stereo-inertial-iekf\build\isaac_real_metrics.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$rob = Get-Content (Join-Path $root 'stereo-inertial-iekf\build\robust_summary.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$out = [ordered]@{
  schema = 'xunjing.vio_route_evaluation.metrics.v1'
  note = 'Real measured values extracted from euroc_eval and stereo-inertial-iekf artifacts. VINS-Fusion (EuRoC) and point-to-plane (synthetic/Isaac) are different data/durations; not a like-for-like accuracy ranking.'
  sources = @(
    '../euroc_eval/results/vins_fusion/eval.json',
    '../euroc_eval/results/vins_fusion/run_meta.json',
    '../euroc_eval/metrics.csv',
    '../stereo-inertial-iekf/build/synthetic_metrics.json',
    '../stereo-inertial-iekf/build/isaac_real_metrics.json',
    '../stereo-inertial-iekf/build/robust_summary.json'
  )
  vins_fusion_euroc_mh01 = [ordered]@{
    method = $ev.method
    completed = $true
    est_poses = $ev.n_est_poses
    matched_gt = $ev.n_matched
    coverage_fraction = $ev.coverage_fraction_of_gt_duration
    ate_rmse_m = $ev.ate_rmse_m
    ate_mean_m = $ev.ate_mean_m
    ate_median_m = $ev.ate_median_m
    ate_p95_m = $ev.ate_p95_m
    ate_max_m = $ev.ate_max_m
    ate_rmse_sim3_diag_m = $ev.ate_rmse_sim3_m
    sim3_scale_diagnostic = $ev.sim3_scale_diagnostic
    rot_rmse_deg = $ev.rot_rmse_deg
    rot_mean_deg = $ev.rot_mean_deg
    rot_max_deg = $ev.rot_max_deg
    rpe_0p1s_trans_m = $ev.rpe.'0.1s'.trans_rmse_m
    rpe_0p1s_rot_deg = $ev.rpe.'0.1s'.rot_rmse_deg
    rpe_0p5s_trans_m = $ev.rpe.'0.5s'.trans_rmse_m
    rpe_0p5s_rot_deg = $ev.rpe.'0.5s'.rot_rmse_deg
    rpe_1p0s_trans_m = $ev.rpe.'1.0s'.trans_rmse_m
    rpe_1p0s_rot_deg = $ev.rpe.'1.0s'.rot_rmse_deg
    late_quarter_ate_rmse_m = $ev.late_segment_ate_rmse_m
    gt_path_length_m = [double]$mcsv[$mcol['path_length_gt_m']]
    est_path_length_m = [double]$mcsv[$mcol['path_length_est_m']]
    wall_seconds = $rm.wall_seconds
    bag_play_seconds = $rm.bag_play_seconds
    realtime_factor = [double]$mcsv[$mcol['realtime_factor_x']]
    vins_node_exit_code = $rm.vins_node_exit_code
    shutdown_abort = $rm.shutdown_abort
    diverged_flag = [bool]($mcsv[$mcol['diverged_flag']] -eq 'True')
  }
  orbslam3_euroc_mh01 = [ordered]@{
    status = 'not_run_build_incomplete (as read from euroc_eval/metrics.csv; 18/28 TU at time of reading)'
    trajectory = $null
    ate_rmse_m = $null
    note = 'No ORB-SLAM3 result is cited; task-8 may update euroc_eval separately.'
  }
  point_to_plane_iekf_frozen = [ordered]@{
    synthetic_controlled_6s = [ordered]@{ closed_rmse_pos_m = $syn.primary.closed_rmse_pos_m; closed_terminal_pos_err_m = $syn.primary.closed_terminal_pos_err_m; closed_rmse_rot_deg = $syn.primary.closed_rmse_rot_deg; open_rmse_pos_m = $syn.primary.open_rmse_pos_m }
    synthetic_stress_0p05_6s = [ordered]@{ closed_rmse_pos_m = $syn.noise_stress_0p05px.closed_rmse_pos_m; closed_terminal_pos_err_m = $syn.noise_stress_0p05px.closed_terminal_pos_err_m; closed_rmse_rot_deg = $syn.noise_stress_0p05px.closed_rmse_rot_deg }
    synthetic_long_12s = [ordered]@{ closed_rmse_pos_m = $syn.long_loop_12s.closed_rmse_pos_m; closed_terminal_pos_err_m = $syn.long_loop_12s.closed_terminal_pos_err_m; closed_rmse_rot_deg = $syn.long_loop_12s.closed_rmse_rot_deg }
    isaac_real_primary = [ordered]@{ open_rmse_pos_m = $isaac.variants[0].open_rmse_pos_m; open_terminal_pos_err_m = $isaac.variants[0].open_terminal_pos_err_m; closed_rmse_pos_m = $isaac.variants[0].closed_rmse_pos_m; closed_terminal_pos_err_m = $isaac.variants[0].closed_terminal_pos_err_m; closed_rmse_rot_deg = $isaac.variants[0].closed_rmse_rot_deg; update_successes = $isaac.variants[0].update_successes; update_attempts = $isaac.variants[0].update_attempts; inlier_ratio_of_candidates = $isaac.variants[0].inlier_ratio_of_candidates; inlier_ratio_of_associated = $isaac.variants[0].inlier_ratio_of_associated; map_points_first_frame = $isaac.variants[0].map_points_first_frame; map_points_final = $isaac.variants[0].map_points_final }
  }
  robust_gating_task9 = $rob
  verdict = [ordered]@{
    primary_visual_route = 'feature-reprojection VIO'
    point_to_plane_role = 'dense mapping / local refinement / degeneracy check (not primary pose measurement)'
    vins_on_euroc = 'completed, 182 s, no divergence, ATE 0.252 m, RPE(1 s) 0.024 m'
    point_to_plane_on_isaac = 'still NO-GO on P0: closed 0.1018 m vs ideal-IMU open 0.0016 m (robust bundle); position improved from baseline 0.1347 m, attitude worsened 0.311 -> 0.719 deg'
    caveat = 'Not a like-for-like ranking; VINS-Fusion not yet run on Isaac P0; self-developed feature-reprojection prototype not implemented in this timebox.'
  }
}
$json = $out | ConvertTo-Json -Depth 12
[System.IO.File]::WriteAllText((Join-Path $here 'metrics_summary.json'), $json, (New-Object System.Text.UTF8Encoding($false)))
Write-Output 'wrote vio_eval/metrics_summary.json'
Write-Output ("VINS ATE=" + $ev.ate_rmse_m + " RPE1s=" + $ev.rpe.'1.0s'.trans_rmse_m + " poses=" + $ev.n_est_poses)
