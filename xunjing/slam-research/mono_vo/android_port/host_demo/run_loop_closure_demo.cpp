// run_loop_closure_demo.cpp -- task-72 host-side validation runner for the same minimal
// C++ source set used by the Android JNI port (cpp/include + cpp/src + demo four-piece set).
// Usage: run_loop_closure_demo <demoDir> <outDir>
// Prints the key fields expected from Android UI; writes outDir outputs via monoVoRunLoopClosureFiles.
#include "mono_vo_loop_closure.h"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace xunjing::mono_vo;

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <demoDir> <outDir>\n", argv[0]);
    return 2;
  }
  const std::string demo = argv[1], out = argv[2];
  MonoVoLoopClosureOptions opt;  // defaults (optimize=true)
  MonoVoLoopClosureResult res;
  std::string err;
  const bool ok = monoVoRunLoopClosureFiles(demo + "/loop_db.bin", demo + "/frames.csv",
                                            demo + "/trajectory_tum.txt", demo + "/calib_used.json",
                                            out, opt, &res, &err);
  if (!ok) {
    std::printf("{\"ok\":false,\"error\":\"%s\"}\n", (err.empty() ? res.error : err).c_str());
    return 1;
  }
  int rows = 0;
  {
    std::FILE* f = std::fopen(res.output_tum.c_str(), "r");
    if (f) {
      char buf[4096];
      while (std::fgets(buf, sizeof buf, f)) if (buf[0] != '#' && buf[0] != '\n' && buf[0] != '\r') ++rows;
      std::fclose(f);
    }
  }
  std::printf("{\"ok\":true,\"accepted_loops\":%d,\"candidate_pairs\":%d,\"verified_pairs\":%d,"
              "\"loop_db_kfs\":%d,\"tracked_kfs\":%d,\"graph_nodes\":%d,\"odom_edges\":%d,\"loop_edges\":%d,"
              "\"cost_before\":%.9f,\"cost_after\":%.9f,\"corrected_rows\":%d,\"runtime_ms\":%.3f,"
              "\"segment_scale_to_ref0\":{",
              res.accepted_loops, res.candidate_pairs, res.verified_pairs, res.loop_db_kfs, res.tracked_kfs,
              res.graph_nodes, res.odom_edges, res.loop_edges, res.graph_cost_before, res.graph_cost_after,
              rows, res.runtime_ms);
  bool first = true;
  for (const auto& kv : res.segment_scale_to_ref0) {
    std::printf("%s\"%d\":%.9f", first ? "" : ",", kv.first, kv.second);
    first = false;
  }
  std::printf("}}\n");
  return 0;
}
