//
// replay_synthetic -- synthetic tight-coupled stereo-depth + IMU closed-loop
// replay for the Xunjing stereo-inertial research prototype.
//
// Runs the following variants from the same IMU/depth stream and initial state:
//   (1) primary: first-frame ikd-Tree map anchored at the GT camera pose
//       (the one and only GT use on the estimator side; documented),
//   (2) self-seeded ablation: first-frame map anchored at the initial nominal
//       pose; no GT is used in initialisation, updates or map growth,
//   (3) noise stress (6 s, disparity noise 0.05 px instead of 0.01 px):
//       documents a NO-GO at SGBM-like depth noise,
//   (4) long loop (12 s, controlled noise, full ellipse loop): documents
//       accumulated drift without loop closure.
//
// Outputs (in --out DIR):
//   synthetic_traj.csv          trajectory (GT / open-loop / closed-loop) + errors
//   synthetic_metrics.json      all metrics, config, all runs
//   synthetic_report.md         generated Chinese report (reads test log if present)
//   synthetic_traj_self_seeded.csv  (if ablation runs)
//   synthetic_traj_noise_stress.csv, synthetic_traj_long_loop.csv (if stress runs)
//
// Usage:
//   replay_synthetic [--out build] [--seed 20261227] [--duration 6]
//                    [--no-ablation] [--no-stress] [--self-seeded] [--verbose]
//                    [--test-log build/pipeline_tests.log]
//

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#include <sys/types.h>
#endif

#include "xunjing/slam/engine.hpp"

using namespace xunjing::slam;
using namespace xunjing::slam::pipeline;

namespace {

std::string joinPath(const std::string& dir, const std::string& name) {
  if (dir.empty()) return name;
  if (dir.back() == '/' || dir.back() == '\\') return dir + name;
  return dir + "/" + name;
}

void printUsage(const char* argv0) {
  std::printf(
      "Usage: %s [options]\n"
      "  --out DIR            output directory (default: build)\n"
      "  --seed N             RNG seed for IMU noise + depth corruption (default: 20261227)\n"
      "  --duration S         sequence duration seconds (default: 6.0; must keep 200/20 Hz grid)\n"
      "  --no-ablation        skip the self-seeded (no-GT) ablation run\n"
      "  --no-stress          skip the noise-stress (0.05 px) and 12 s long-loop runs\n"
      "  --self-seeded        run only the self-seeded variant as 'primary' (no GT anchor)\n"
      "  --test-log PATH      test log to summarise in the report (default: OUT/pipeline_tests.log)\n"
      "  --verbose            per-depth-frame diagnostics on stdout\n"
      "  Optional tuning overrides (defaults come from defaultSyntheticConfig()):\n"
      "  --disparity-noise PX      synthetic disparity noise sigma [px]\n"
      "  --outlier-fraction F      coherent wrong-depth patch pixel fraction\n"
      "  --salt-fraction F         isolated salt-noise pixel fraction\n"
      "  --invalid-fraction F      random invalid pixel fraction\n"
      "  --voxel-size M            front-end camera-frame voxel size [m] (0 disables)\n"
      "  --base-plane-std M        point-to-plane base std [m]\n"
      "  --knn K                   ikd-Tree neighbours for the local PCA plane\n"
      "  --max-planarity R         lambda_min/lambda_mid threshold\n"
      "  --residual-gate M         association residual gate [m]\n"
      "  --map-voxel-size M        map insertion occupancy voxel [m]\n"
      "  --map-insert-every N      insert every N-th depth frame (0 disables growth)\n"
      "  --filter-noise-scale S    multiply filter IMU noise densities + bias random walks\n"
      "  --init-bg-std X           prior std of gyro bias [rad/s]\n"
      "  --init-ba-std X           prior std of accel bias [m/s^2]\n"
      "  --init-rot-std X          prior std of attitude [rad]\n"
      "  --init-pos-std X          prior std of position [m]\n"
      "  --bias-rw-scale S         multiply filter bias random walks only\n"
      "  --freeze-bias             tiny bias prior + zero bias random walk (bias states frozen)\n"
      "  --res WxH                 override depth image resolution (fx scaled from 80x60 default)\n"
      "  --robust-planarity-power P  normal-confidence weight (1-planarity/max_planarity)^P\n"
      "  --robust-bias-z-gate Z      reject update if |standardized weighted mean residual| > Z\n"
      "  --robust-bias-z-warmup N    skip bias_z gate for the first N update attempts\n"
      "  --robust-nis-gate N         reject update if mean prior NIS > N\n"
      "  --max-dp M                  stricter per-frame position correction limit [m]\n"
      "  --max-dtheta R              stricter per-frame rotation correction limit [rad]\n"
      "  --help               show this help\n",
      argv0);
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_dir = "build";
  std::string test_log;
  std::uint64_t seed = 20261227ULL;
  double duration = 6.0;
  bool do_ablation = true;
  bool do_stress = true;
  bool gt_seeded_primary = true;
  bool verbose = false;
  bool set_disparity_noise = false, set_outlier_fraction = false, set_salt_fraction = false,
       set_invalid_fraction = false, set_voxel_size = false, set_base_plane_std = false,
       set_knn = false, set_max_planarity = false, set_residual_gate = false,
       set_map_voxel_size = false, set_map_insert_every = false,
       set_filter_noise_scale = false, set_init_bg_std = false, set_init_ba_std = false,
       set_init_rot_std = false, set_init_pos_std = false, set_bias_rw_scale = false,
       freeze_bias = false, set_res = false;
  double disparity_noise = 0.0, outlier_fraction = 0.0, salt_fraction = 0.0,
         invalid_fraction = 0.0, voxel_size = 0.0, base_plane_std = 0.0,
         max_planarity = 0.0, residual_gate = 0.0, map_voxel_size = 0.0,
         filter_noise_scale = 1.0, init_bg_std = 0.0, init_ba_std = 0.0,
         init_rot_std = 0.0, init_pos_std = 0.0, bias_rw_scale = 1.0;
  int knn = 0, map_insert_every = 0;
  int res_w = 0, res_h = 0;
  bool set_robust_pp = false, set_biasz_gate = false, set_nis_gate = false;
  bool set_max_dp = false, set_max_dtheta = false;
  bool set_biasz_warmup = false;
  int biasz_warmup = 0;
  double robust_pp = 0.0, biasz_gate = 0.0, nis_gate = 0.0, max_dp = 0.0, max_dtheta = 0.0;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto need = [&](const char* what) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "replay_synthetic: missing value for %s\n", what);
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--out") {
      out_dir = need("--out");
    } else if (arg == "--seed") {
      seed = std::strtoull(need("--seed"), nullptr, 10);
    } else if (arg == "--duration") {
      duration = std::strtod(need("--duration"), nullptr);
    } else if (arg == "--no-ablation") {
      do_ablation = false;
    } else if (arg == "--no-stress") {
      do_stress = false;
    } else if (arg == "--self-seeded") {
      gt_seeded_primary = false;
      do_ablation = false;
    } else if (arg == "--test-log") {
      test_log = need("--test-log");
    } else if (arg == "--disparity-noise") {
      disparity_noise = std::strtod(need("--disparity-noise"), nullptr);
      set_disparity_noise = true;
    } else if (arg == "--outlier-fraction") {
      outlier_fraction = std::strtod(need("--outlier-fraction"), nullptr);
      set_outlier_fraction = true;
    } else if (arg == "--salt-fraction") {
      salt_fraction = std::strtod(need("--salt-fraction"), nullptr);
      set_salt_fraction = true;
    } else if (arg == "--invalid-fraction") {
      invalid_fraction = std::strtod(need("--invalid-fraction"), nullptr);
      set_invalid_fraction = true;
    } else if (arg == "--voxel-size") {
      voxel_size = std::strtod(need("--voxel-size"), nullptr);
      set_voxel_size = true;
    } else if (arg == "--base-plane-std") {
      base_plane_std = std::strtod(need("--base-plane-std"), nullptr);
      set_base_plane_std = true;
    } else if (arg == "--knn") {
      knn = static_cast<int>(std::strtol(need("--knn"), nullptr, 10));
      set_knn = true;
    } else if (arg == "--max-planarity") {
      max_planarity = std::strtod(need("--max-planarity"), nullptr);
      set_max_planarity = true;
    } else if (arg == "--residual-gate") {
      residual_gate = std::strtod(need("--residual-gate"), nullptr);
      set_residual_gate = true;
    } else if (arg == "--map-voxel-size") {
      map_voxel_size = std::strtod(need("--map-voxel-size"), nullptr);
      set_map_voxel_size = true;
    } else if (arg == "--map-insert-every") {
      map_insert_every = static_cast<int>(std::strtol(need("--map-insert-every"), nullptr, 10));
      set_map_insert_every = true;
    } else if (arg == "--filter-noise-scale") {
      filter_noise_scale = std::strtod(need("--filter-noise-scale"), nullptr);
      set_filter_noise_scale = true;
    } else if (arg == "--init-bg-std") {
      init_bg_std = std::strtod(need("--init-bg-std"), nullptr);
      set_init_bg_std = true;
    } else if (arg == "--init-ba-std") {
      init_ba_std = std::strtod(need("--init-ba-std"), nullptr);
      set_init_ba_std = true;
    } else if (arg == "--init-rot-std") {
      init_rot_std = std::strtod(need("--init-rot-std"), nullptr);
      set_init_rot_std = true;
    } else if (arg == "--init-pos-std") {
      init_pos_std = std::strtod(need("--init-pos-std"), nullptr);
      set_init_pos_std = true;
    } else if (arg == "--bias-rw-scale") {
      bias_rw_scale = std::strtod(need("--bias-rw-scale"), nullptr);
      set_bias_rw_scale = true;
    } else if (arg == "--freeze-bias") {
      freeze_bias = true;
    } else if (arg == "--res") {
      if (std::sscanf(need("--res"), "%dx%d", &res_w, &res_h) != 2 || res_w <= 0 || res_h <= 0) {
        std::fprintf(stderr, "replay_synthetic: --res expects WxH, e.g. 160x120\n");
        return 2;
      }
      set_res = true;
    } else if (arg == "--robust-planarity-power") {
      robust_pp = std::strtod(need("--robust-planarity-power"), nullptr);
      set_robust_pp = true;
    } else if (arg == "--robust-bias-z-gate") {
      biasz_gate = std::strtod(need("--robust-bias-z-gate"), nullptr);
      set_biasz_gate = true;
    } else if (arg == "--robust-bias-z-warmup") {
      biasz_warmup = static_cast<int>(std::strtol(need("--robust-bias-z-warmup"), nullptr, 10));
      set_biasz_warmup = true;
    } else if (arg == "--robust-nis-gate") {
      nis_gate = std::strtod(need("--robust-nis-gate"), nullptr);
      set_nis_gate = true;
    } else if (arg == "--max-dp") {
      max_dp = std::strtod(need("--max-dp"), nullptr);
      set_max_dp = true;
    } else if (arg == "--max-dtheta") {
      max_dtheta = std::strtod(need("--max-dtheta"), nullptr);
      set_max_dtheta = true;
    } else if (arg == "--verbose") {
      verbose = true;
    } else if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      return 0;
    } else {
      std::fprintf(stderr, "replay_synthetic: unknown argument '%s'\n", arg.c_str());
      printUsage(argv[0]);
      return 2;
    }
  }

#ifndef _WIN32
  ::mkdir(out_dir.c_str(), 0755);
#endif
  if (test_log.empty()) test_log = joinPath(out_dir, "pipeline_tests.log");

  try {
    SyntheticConfig cfg = defaultSyntheticConfig();
    cfg.seed = seed;
    cfg.duration = duration;
    cfg.gt_seeded_map = gt_seeded_primary;
    if (set_disparity_noise) {
      cfg.disparity_noise_px = disparity_noise;
      cfg.estimator.plane.depth_sigma_quadratic =
          cfg.disparity_noise_px / (cfg.frontend.camera.fx * cfg.frontend.camera.baseline);
    }
    if (set_outlier_fraction) cfg.outlier_patch_fraction = outlier_fraction;
    if (set_salt_fraction) cfg.salt_noise_fraction = salt_fraction;
    if (set_invalid_fraction) cfg.invalid_fraction = invalid_fraction;
    if (set_voxel_size) cfg.frontend.voxel_size = voxel_size;
    if (set_base_plane_std) cfg.estimator.plane.base_plane_std = base_plane_std;
    if (set_knn) cfg.estimator.plane.knn = knn;
    if (set_max_planarity) cfg.estimator.plane.max_planarity = max_planarity;
    if (set_residual_gate) cfg.estimator.plane.residual_gate = residual_gate;
    if (set_map_voxel_size) cfg.map_voxel_size = map_voxel_size;
    if (set_map_insert_every) cfg.map_insert_every = map_insert_every;
    if (set_filter_noise_scale) {
      cfg.estimator.imu_noise.gyro_noise_density *= filter_noise_scale;
      cfg.estimator.imu_noise.accel_noise_density *= filter_noise_scale;
      cfg.estimator.imu_noise.gyro_bias_random_walk *= filter_noise_scale;
      cfg.estimator.imu_noise.accel_bias_random_walk *= filter_noise_scale;
    }
    if (set_init_bg_std) cfg.estimator.init_bg_std = init_bg_std;
    if (set_init_ba_std) cfg.estimator.init_ba_std = init_ba_std;
    if (set_init_rot_std) cfg.estimator.init_rot_std = init_rot_std;
    if (set_init_pos_std) cfg.estimator.init_pos_std = init_pos_std;
    if (set_bias_rw_scale) {
      cfg.estimator.imu_noise.gyro_bias_random_walk *= bias_rw_scale;
      cfg.estimator.imu_noise.accel_bias_random_walk *= bias_rw_scale;
    }
    if (freeze_bias) {
      cfg.estimator.init_bg_std = 1e-6;
      cfg.estimator.init_ba_std = 1e-6;
      cfg.estimator.imu_noise.gyro_bias_random_walk = 0.0;
      cfg.estimator.imu_noise.accel_bias_random_walk = 0.0;
    }
    if (set_res) {
      vision::StereoCameraModel& cam = cfg.frontend.camera;
      cam.width = res_w;
      cam.height = res_h;
      cam.fx = 55.0 * static_cast<double>(res_w) / 80.0;
      cam.fy = cam.fx;
      cam.cx = 0.5 * (static_cast<double>(res_w) - 1.0);
      cam.cy = 0.5 * (static_cast<double>(res_h) - 1.0);
      const double fb = cam.fx * cam.baseline;
      cfg.frontend.max_disparity =
          std::max(cfg.frontend.max_disparity, fb / cfg.frontend.min_depth + 2.0);
    }
    if (set_robust_pp) {
      cfg.estimator.robust.enabled = true;
      cfg.estimator.robust.planarity_weight_power = robust_pp;
    }
    if (set_biasz_gate) {
      cfg.estimator.robust.enabled = true;
      cfg.estimator.robust.bias_z_gate = biasz_gate;
    }
    if (set_biasz_warmup) {
      cfg.estimator.robust.enabled = true;
      cfg.estimator.robust.bias_z_min_attempts = biasz_warmup;
    }
    if (set_nis_gate) {
      cfg.estimator.robust.enabled = true;
      cfg.estimator.robust.nis_mean_gate = nis_gate;
    }
    if (set_max_dp) cfg.estimator.max_position_correction = max_dp;
    if (set_max_dtheta) cfg.estimator.max_rotation_correction = max_dtheta;
    // Keep the point-to-plane depth noise model consistent with the effective
    // camera and disparity noise (sigma_z = sigma_d * z^2 / (fx * baseline)).
    cfg.estimator.plane.depth_sigma_quadratic =
        cfg.disparity_noise_px / (cfg.frontend.camera.fx * cfg.frontend.camera.baseline);

    std::printf("== replay_synthetic: seed=%llu duration=%.2f s, %s, %s ==\n",
                static_cast<unsigned long long>(seed), duration,
                gt_seeded_primary ? "GT-seeded first-frame map"
                                  : "self-seeded map (no GT in estimator)",
                do_ablation ? "with self-seeded ablation" : "without ablation");
    std::fflush(stdout);

    const RunResult primary = runSynthetic(cfg, verbose);

    RunResult self_seeded_storage;
    const RunResult* self_seeded = nullptr;
    if (do_ablation) {
      SyntheticConfig cfg_ablation = cfg;
      cfg_ablation.gt_seeded_map = false;
      self_seeded_storage = runSynthetic(cfg_ablation, verbose);
      self_seeded = &self_seeded_storage;
    }

    RunResult stress_storage;
    RunResult long_loop_storage;
    const RunResult* noise_stress = nullptr;
    const RunResult* long_loop = nullptr;
    if (do_stress && gt_seeded_primary) {
      // Noise stress: identical sequence / initial state / estimator settings,
      // only the synthetic disparity noise is raised to 0.05 px (~SGBM-like).
      SyntheticConfig stress_cfg = cfg;
      stress_cfg.gt_seeded_map = true;
      stress_cfg.disparity_noise_px = 0.05;
      stress_cfg.estimator.plane.depth_sigma_quadratic =
          stress_cfg.disparity_noise_px /
          (stress_cfg.frontend.camera.fx * stress_cfg.frontend.camera.baseline);
      stress_storage = runSynthetic(stress_cfg, false);
      noise_stress = &stress_storage;

      // Long loop: same controlled settings, 12 s = one full ellipse loop.
      if (std::abs(cfg.duration - 12.0) > 1e-6) {
        SyntheticConfig long_cfg = cfg;
        long_cfg.gt_seeded_map = true;
        long_cfg.duration = 12.0;
        long_loop_storage = runSynthetic(long_cfg, false);
        long_loop = &long_loop_storage;
      }
    }

    const std::string traj_path = joinPath(out_dir, "synthetic_traj.csv");
    const std::string metrics_path = joinPath(out_dir, "synthetic_metrics.json");
    const std::string report_path = joinPath(out_dir, "synthetic_report.md");
    writeTrajectoryCsv(traj_path, primary.trajectory);
    if (self_seeded != nullptr) {
      writeTrajectoryCsv(joinPath(out_dir, "synthetic_traj_self_seeded.csv"),
                         self_seeded->trajectory);
    }
    if (noise_stress != nullptr) {
      writeTrajectoryCsv(joinPath(out_dir, "synthetic_traj_noise_stress.csv"),
                         noise_stress->trajectory);
    }
    if (long_loop != nullptr) {
      writeTrajectoryCsv(joinPath(out_dir, "synthetic_traj_long_loop.csv"),
                         long_loop->trajectory);
    }
    writeMetricsJson(metrics_path, primary, self_seeded, noise_stress, long_loop);
    writeReportMarkdown(report_path, primary, self_seeded, test_log, noise_stress, long_loop);

    const RunMetrics& m = primary.metrics;
    std::printf(
        "\n[primary] open RMSE pos %.4f m / terminal %.4f m; closed RMSE pos %.4f m / "
        "terminal %.4f m; rot RMSE %.3f -> %.3f deg\n",
        m.open_rmse_pos_m, m.open_terminal_pos_err_m, m.closed_rmse_pos_m,
        m.closed_terminal_pos_err_m, m.open_rmse_rot_deg, m.closed_rmse_rot_deg);
    std::printf(
        "[primary] updates %d/%d ok (%.1f%%), inliers/candidates %.1f%% (inliers/assoc "
        "%.1f%%), mean iter %.2f, map %llu -> %llu (%llu insertions in %llu frames), "
        "tree valid %d, runtime %.2f s\n",
        m.update_successes, m.update_attempts, 100.0 * m.update_success_ratio,
        100.0 * m.inlier_ratio_of_candidates, 100.0 * m.inlier_ratio_of_associated,
        m.mean_iterations_per_attempt, static_cast<unsigned long long>(m.map_points_first_frame),
        static_cast<unsigned long long>(m.map_points_final),
        static_cast<unsigned long long>(m.map_insertions),
        static_cast<unsigned long long>(m.map_insertion_frames), m.tree_valid ? 1 : 0,
        m.runtime_sec);
    if (self_seeded != nullptr) {
      const RunMetrics& s = self_seeded->metrics;
      std::printf(
          "[self-seeded ablation] raw GT RMSE %.4f -> %.4f m | aligned RMSE %.4f -> %.4f m "
          "| aligned terminal closed %.4f m | updates %d/%d | map %llu -> %llu\n",
          s.open_rmse_pos_m, s.closed_rmse_pos_m, s.aligned_open_rmse_pos_m,
          s.aligned_closed_rmse_pos_m, s.aligned_closed_terminal_pos_err_m,
          s.update_successes, s.update_attempts,
          static_cast<unsigned long long>(s.map_points_first_frame),
          static_cast<unsigned long long>(s.map_points_final));
    }
    if (noise_stress != nullptr) {
      const RunMetrics& n = noise_stress->metrics;
      std::printf(
          "[noise stress, 0.05 px] closed RMSE %.4f m, terminal %.4f m, rot RMSE %.2f deg, "
          "updates %d/%d, inliers/cand %.1f%%, anchor normal median %.2f deg -> %s\n",
          n.closed_rmse_pos_m, n.closed_terminal_pos_err_m, n.closed_rmse_rot_deg,
          n.update_successes, n.update_attempts, 100.0 * n.inlier_ratio_of_candidates,
          n.anchor_normal_median_err_deg,
          (n.closed_terminal_pos_err_m > 0.2 || n.closed_rmse_rot_deg > 5.0)
              ? "NO-GO (drifts)"
              : "within gate");
    }
    if (long_loop != nullptr) {
      const RunMetrics& l = long_loop->metrics;
      std::printf(
          "[long loop, 12 s] closed RMSE %.4f m, terminal %.4f m, rot RMSE %.2f deg, "
          "updates %d/%d, inliers/cand %.1f%%, map %llu -> %llu\n",
          l.closed_rmse_pos_m, l.closed_terminal_pos_err_m, l.closed_rmse_rot_deg,
          l.update_successes, l.update_attempts, 100.0 * l.inlier_ratio_of_candidates,
          static_cast<unsigned long long>(l.map_points_first_frame),
          static_cast<unsigned long long>(l.map_points_final));
    }
    std::printf("\nwrote:\n  %s\n  %s\n  %s\n", traj_path.c_str(), metrics_path.c_str(),
                report_path.c_str());
    if (self_seeded != nullptr) {
      std::printf("  %s\n", joinPath(out_dir, "synthetic_traj_self_seeded.csv").c_str());
    }
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "replay_synthetic: error: %s\n", e.what());
    return 1;
  }
}
