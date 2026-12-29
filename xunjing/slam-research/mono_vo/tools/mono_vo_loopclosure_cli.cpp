// mono_vo_loopclosure_cli.cpp -- task-53 offline C++ loop-closure post-processing.
//
// Reads a "MOEV2LOP" v1 loop DB (mono_vo_cli --loop-closure 1) + the baseline
// frames.csv / trajectory_tum.txt / calib_used.json, runs candidate filtering,
// ORB+PnP verification, cross-segment Sim3 and the 6-DoF pose graph, then writes
// a corrected trajectory + loopclosure_cpp.json.
//
// This is an OFFLINE post-processing CLI; it does not modify the VO engine and
// does not feed corrections back into tracking.  GT is not read here.
#include "mono_vo_loop_closure.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

bool fileExists(const std::string& p) {
  std::FILE* f = std::fopen(p.c_str(), "rb");
  if (!f) return false;
  std::fclose(f);
  return true;
}
std::string dirOf(const std::string& path) {
  const size_t p = path.find_last_of("/\\");
  return (p == std::string::npos) ? std::string(".") : path.substr(0, p);
}

void usage() {
  std::printf(
      "mono_vo_loopclosure_cli -- offline C++ loop closure (task-53; mono_vo 2.2 loop DB)\n"
      "usage: mono_vo_loopclosure_cli --db loop_db.bin --out DIR [options]\n"
      "  --db FILE          loop_db.bin (MOEV2LOP v1; recorded by mono_vo_cli --loop-closure 1)\n"
      "  --out DIR          output directory (trajectory_tum.txt, frames.csv, calib_used.json, loopclosure_cpp.json)\n"
      "  --frames FILE      baseline frames.csv (default: <db dir>/frames.csv)\n"
      "  --traj FILE        baseline trajectory_tum.txt (default: <db dir>/trajectory_tum.txt)\n"
      "  --calib FILE       baseline calib_used.json (default: <db dir>/calib_used.json)\n"
      "  --no-optimize      Sim3 alignment only (skip pose graph ablation)\n"
      "  --verbose          print loop list / Sim3 fits / GN iterations\n"
      "  --help\n"
      "Offline only: candidate filtering, ORB+PnP-RANSAC/LM verification, cross-segment Sim3,\n"
      "6-DoF pose graph (GN+numeric Jacobian+line search), trajectory correction. GT not used.\n");
}

}  // namespace

int main(int argc, char** argv) {
  std::string db, out, frames, traj, calib;
  xunjing::mono_vo::MonoVoLoopClosureOptions opt;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* flag) -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "missing value for %s\n", flag);
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--db") db = need("--db");
    else if (a == "--out") out = need("--out");
    else if (a == "--frames") frames = need("--frames");
    else if (a == "--traj") traj = need("--traj");
    else if (a == "--calib") calib = need("--calib");
    else if (a == "--no-optimize") opt.optimize = false;
    else if (a == "--verbose") opt.verbose = true;
    else if (a == "--help" || a == "-h") { usage(); return 0; }
    else {
      std::fprintf(stderr, "unknown arg: %s\n", a.c_str());
      usage();
      return 2;
    }
  }
  if (db.empty() || out.empty()) {
    usage();
    return 2;
  }
  if (frames.empty()) frames = dirOf(db) + "/frames.csv";
  if (traj.empty()) traj = dirOf(db) + "/trajectory_tum.txt";
  if (calib.empty()) calib = dirOf(db) + "/calib_used.json";
  for (const auto& p : {db, frames, traj, calib}) {
    if (!fileExists(p)) {
      std::fprintf(stderr, "input not found: %s\n", p.c_str());
      return 2;
    }
  }
  std::printf("[mono_vo_loopclosure] %s\n", xunjing::mono_vo::monoVoLoopClosureVersion());
  xunjing::mono_vo::MonoVoLoopClosureResult res;
  std::string err;
  const bool ok = xunjing::mono_vo::monoVoRunLoopClosureFiles(db, frames, traj, calib, out, opt, &res, &err);
  if (!ok) {
    std::fprintf(stderr, "[mono_vo_loopclosure] FAILED: %s\n", err.c_str());
    return 1;
  }
  std::printf("loop_db_kfs=%d tracked_kfs=%d candidates=%d verified=%d accepted_loops=%d\n",
              res.loop_db_kfs, res.tracked_kfs, res.candidate_pairs, res.verified_pairs, res.accepted_loops);
  std::printf("mode=%s graph: nodes=%d odom_edges=%d loop_edges=%d cost %.4f -> %.4f\n",
              res.optimized ? "sim3+posegraph" : "sim3_only", res.graph_nodes, res.odom_edges,
              res.loop_edges, res.graph_cost_before, res.graph_cost_after);
  std::printf("segment scales to ref0:");
  for (const auto& kv : res.segment_scale_to_ref0) std::printf(" seg%d=%.4f", kv.first, kv.second);
  std::printf("\ncorrected trajectory: %s\nsummary: %s\nruntime: %.1f ms\n",
              res.output_tum.c_str(), res.output_json.c_str(), res.runtime_ms);
  return 0;
}
