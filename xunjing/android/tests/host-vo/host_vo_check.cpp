// Host-side check: compile the Android-copied stereo_vo.cpp (same source, renamed main)
// against host OpenCV, run the Isaac P0 100-frame sequence and evaluate with the SAME
// native vo_eval.cpp used on Android. Used to verify the copied source / native evaluator
// against upstream results and the Python evaluator before the device run.
#include "vo_eval.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

extern int xunjing_stereo_vo_main(int argc, char** argv);

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: host_vo_check <data_root> <out_dir> <max_frames>\n");
        return 2;
    }
    const std::string data_root = argv[1];
    const std::string out_dir = argv[2];
    const int max_frames = std::atoi(argv[3]);
    std::vector<std::string> args = {"stereo_vo", "--dataset", "isaac", "--data-root", data_root,
                                     "--out", out_dir, "--max-frames", std::to_string(max_frames)};
    std::vector<char*> av;
    av.reserve(args.size() + 1);
    for (auto& a : args) av.push_back(a.data());
    av.push_back(nullptr);
    const int rc = xunjing_stereo_vo_main(static_cast<int>(args.size()), av.data());
    if (rc != 0) {
        std::printf("HOST_VO_MAIN_RC=%d\n", rc);
        return 1;
    }
    const xunjing::vo::EvalMetrics m = xunjing::vo::evaluateIsaacVo(out_dir + "/trajectory_tum.txt", data_root + "/gt.csv");
    std::printf("HOST_VO_NATIVE_EVAL ok=%d error=%s n_est=%d n_matched=%d ate_rmse=%.9f ate_mean=%.9f ate_median=%.9f ate_p95=%.9f ate_max=%.9f terminal=%.9f rot_ao=%.6f ate_ao=%.9f rot_rmse=%.6f rpe05=%.9f rpe05rot=%.6f rpe10=%.9f rpe10rot=%.6f gt_path=%.9f est_path=%.9f collinear=%.9f diverged=%d\n",
                m.ok ? 1 : 0, m.error.c_str(), m.n_est_poses, m.n_matched, m.ate_rmse_m, m.ate_mean_m,
                m.ate_median_m, m.ate_p95_m, m.ate_max_m, m.terminal_error_m,
                m.rot_rmse_deg_orientation_anchored, m.ate_rmse_orientation_anchored_m, m.rot_rmse_deg,
                m.rpe_05_trans_rmse_m, m.rpe_05_rot_rmse_deg, m.rpe_10_trans_rmse_m, m.rpe_10_rot_rmse_deg,
                m.gt_path_length_m, m.est_path_length_m, m.path_collinearity_diagnostic, m.diverged_flag ? 1 : 0);
    return m.ok ? 0 : 1;
}
