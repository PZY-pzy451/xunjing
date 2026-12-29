// orb_relrot_cli.cpp -- task-59 host CLI for ORB+essential relative-rotation frontend.
// Usage: orb_relrot_cli --fixture DIR --out DIR [--step 1|2|4] [--nfeatures 800] [--use-dist 1|0] ...
// Output: OUT/trajectory_tum.txt (timestamp_ns 0 0 0 qx qy qz qw; T_wc; rotation-only) + OUT/orb_relrot_result.json
#include "orb_relrot.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace xunjing::orb_relrot;

static void usage() {
  std::printf(
      "orb_relrot_cli -- ORB + essential relative-rotation frontend (task-59; C++17/OpenCV)\n"
      "  --fixture DIR        dynamic-capture fixture (frames.csv, meta.json, frames/)\n"
      "  --out DIR            output dir (trajectory_tum.txt, orb_relrot_result.json)\n"
      "  --frames-csv FILE    override <fixture>/frames.csv\n"
      "  --meta FILE          override <fixture>/meta.json\n"
      "  --frames-dir DIR     override image base dir (default = fixture dir; filename col = frames/frame_xxx.jpg)\n"
      "  --step N             direct essential pair spacing in frames: 1=adjacent(0.05s), 2=0.1s, 4=0.2s (default 1)\n"
      "  --emit-all 1|0       emit every frame (keyframe rotations + SLERP fill) [1] or keyframes only [0]\n"
      "  --bridge 1|0         on failed keyframe pair try direct bridge to next keyframe [1]\n"
      "  --rotavg 1|0         global SO(3) rotation averaging over multi-lag essential constraints [0]\n"
      "  --lags 1,2,4,8       frame spacings of direct essential constraints (0.05/0.1/0.2/0.4 s) [1,2,4,8]\n"
      "  --long-lags 20,40,80,160  long-range constraints (1/2/4/8 s; stride=lag/4); empty disables [20,40,80,160]\n"
      "  --rotavg-huber-deg F Huber delta for rotation averaging (default 0.5 deg)\n"
      "  --rotavg-iters N     rotation-averaging GN iterations (default 12)\n"
      "  --rotavg-damping F   LM damping (default 1e-3)\n"
      "  --nfeatures N        ORB features per frame (default 800)\n"
      "  --fast N             ORB FAST threshold (default 20)\n"
      "  --levels N           ORB pyramid levels (default 8)\n"
      "  --edge N             ORB edge threshold (default 31)\n"
      "  --scale F            ORB scale factor (default 1.2)\n"
      "  --ratio F            Lowe ratio (default 0.75)\n"
      "  --max-hamming N      max descriptor Hamming distance (default 64)\n"
      "  --min-corr N         minimum correspondences (default 20)\n"
      "  --min-inliers N      minimum recoverPose inliers (default 25)\n"
      "  --min-inlier-ratio F minimum inlier ratio (default 0.30)\n"
      "  --min-cheirality N   minimum recoverPose cheirality inliers (default 3; low for pure rotation)\n"
      "  --ransac-thresh F    findEssentialMat reproj threshold px (default 1.0)\n"
      "  --ransac-prob F      RANSAC confidence (default 0.999)\n"
      "  --method ransac|lmeds  essential robust method (default ransac)\n"
      "  --use-dist 1|0       undistort ORB points with meta D before essential (default 1)\n"
      "  --max-rel-angle-deg F  sanity reject relative rotation above F deg (default 45)\n"
      "  --max-frames N       only first N frames (0=all)\n"
      "  --verbose            print per-stage summary\n"
      "Convention: R_rel = R_{j<-i} = R_wc_i^T R_wc_j; chain R_wc(j)=R_wc(i)*R_rel, R_wc(t0)=I, t=0.\n"
      "TUM: standard 8 columns timestamp_ns 0 0 0 qx qy qz qw (T_wc; xyzw; sensor_timestamp_ns; valid frames).\n");
}

int main(int argc, char** argv) {
  Options opt;
  std::string out;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* flag) -> std::string {
      if (i + 1 >= argc) { std::fprintf(stderr, "missing value for %s\n", flag); std::exit(2); }
      return argv[++i];
    };
    if (a == "--help" || a == "-h") { usage(); return 0; }
    else if (a == "--fixture") opt.fixture_dir = need("--fixture");
    else if (a == "--out") out = need("--out");
    else if (a == "--frames-csv") opt.frames_csv = need("--frames-csv");
    else if (a == "--meta") opt.meta_json = need("--meta");
    else if (a == "--frames-dir") opt.frames_dir = need("--frames-dir");
    else if (a == "--step") opt.step = std::atoi(need("--step").c_str());
    else if (a == "--emit-all") opt.emit_all = std::atoi(need("--emit-all").c_str()) != 0;
    else if (a == "--bridge") opt.bridge_failed = std::atoi(need("--bridge").c_str()) != 0;
    else if (a == "--rotavg") opt.rotavg = std::atoi(need("--rotavg").c_str()) != 0;
    else if (a == "--lags") opt.lags = need("--lags");
    else if (a == "--long-lags") opt.long_lags = need("--long-lags");
    else if (a == "--rotavg-huber-deg") opt.rotavg_huber_deg = std::atof(need("--rotavg-huber-deg").c_str());
    else if (a == "--rotavg-iters") opt.rotavg_iters = std::atoi(need("--rotavg-iters").c_str());
    else if (a == "--rotavg-damping") opt.rotavg_damping = std::atof(need("--rotavg-damping").c_str());
    else if (a == "--nfeatures") opt.nfeatures = std::atoi(need("--nfeatures").c_str());
    else if (a == "--fast") opt.fast_threshold = std::atoi(need("--fast").c_str());
    else if (a == "--levels") opt.nlevels = std::atoi(need("--levels").c_str());
    else if (a == "--edge") opt.edge_threshold = std::atoi(need("--edge").c_str());
    else if (a == "--patch") opt.patch_size = std::atoi(need("--patch").c_str());
    else if (a == "--scale") opt.scale_factor = std::atof(need("--scale").c_str());
    else if (a == "--ratio") opt.match_ratio = std::atof(need("--ratio").c_str());
    else if (a == "--max-hamming") opt.max_hamming = std::atoi(need("--max-hamming").c_str());
    else if (a == "--min-corr") opt.min_corr = std::atoi(need("--min-corr").c_str());
    else if (a == "--min-inliers") opt.min_inliers = std::atoi(need("--min-inliers").c_str());
    else if (a == "--min-inlier-ratio") opt.min_inlier_ratio = std::atof(need("--min-inlier-ratio").c_str());
    else if (a == "--min-cheirality") opt.min_cheirality_inliers = std::atoi(need("--min-cheirality").c_str());
    else if (a == "--ransac-thresh") opt.ransac_thresh_px = std::atof(need("--ransac-thresh").c_str());
    else if (a == "--ransac-prob") opt.ransac_prob = std::atof(need("--ransac-prob").c_str());
    else if (a == "--method") { const std::string m = need("--method"); opt.ransac_method = (m == "lmeds" || m == "LMEDS") ? 1 : 0; }
    else if (a == "--use-dist") opt.use_dist = std::atoi(need("--use-dist").c_str()) != 0;
    else if (a == "--max-rel-angle-deg") opt.max_rel_angle_deg = std::atof(need("--max-rel-angle-deg").c_str());
    else if (a == "--max-frames") opt.max_frames = std::atoi(need("--max-frames").c_str());
    else if (a == "--verbose") opt.verbose = true;
    else { std::fprintf(stderr, "unknown arg: %s\n", a.c_str()); usage(); return 2; }
  }
  if (opt.fixture_dir.empty() || out.empty()) { usage(); return 2; }
  std::printf("[orb_relrot_cli] %s\n", version());
  Result res;
  std::string err;
  const bool ok = run(opt, out, &res, &err);
  if (!ok) {
    std::fprintf(stderr, "[orb_relrot_cli] FAILED: %s\n", err.c_str());
    return 1;
  }
  std::printf("status=ok frames=%d poses=%d keyframes=%d | ok=%d bridge=%d adj_fallback=%d held=%d slerp_fill=%d | "
              "ORB %.1fms match+chain %.1fms total %.1fms\n",
              res.n_frames, res.n_poses, res.n_keyframes, res.n_ok, res.n_bridge, res.n_adjacent_fallback,
              res.n_held, res.n_slerp_fill, res.orb_ms, res.match_ms, res.elapsed_ms);
  std::printf("TUM: %s\nJSON: %s\n", res.output_tum.c_str(), res.output_json.c_str());
  return 0;
}
