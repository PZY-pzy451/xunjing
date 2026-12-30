// v24-C host test driver for the posthoc saved-map loop closure header.
// Usage: map_loop_host_test <map_dir> <out_dir> [min_frame_gap=70] [verbose=0] [allow_same_seg=1]
#include "mono_vo_map_loop.h"
#include <cstdio>
#include <cstdlib>
#include <string>

int main(int argc, char** argv) {
  using namespace xunjing::mono_vo;
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <map_dir> <out_dir> [min_frame_gap=70] [verbose=0] [allow_same_seg=1]\n", argv[0]);
    return 2;
  }
  MonoVoMapLoopOptions opt;
  if (argc >= 4) opt.min_frame_gap = std::atoi(argv[3]);
  if (argc >= 5) opt.verbose = std::atoi(argv[4]) != 0;
  if (argc >= 6) opt.allow_same_segment = std::atoi(argv[5]) != 0;
  MonoVoMapLoopResult res;
  std::string err;
  const bool ok = monoVoRunMapLoopPostprocess(argv[1], argv[2], opt, &res, &err);
  std::printf("{\"ok\":%s,\"error\":\"%s\",\"map_id\":\"%s\",\"keyframes\":%d,\"segments\":%d,"
              "\"candidate_pairs\":%d,\"verified_pairs\":%d,\"accepted_loops\":%d,"
              "\"optimized\":%s,\"graph_nodes\":%d,\"odom_edges\":%d,\"loop_edges\":%d,"
              "\"gn_iterations\":%d,\"cost_before\":%.9f,\"cost_after\":%.9f,"
              "\"corrected_rows\":%d,\"corrected_keyframes\":%d,\"runtime_ms\":%.3f}\n",
              ok ? "true" : "false", res.error.c_str(), res.map_id.c_str(), res.keyframes,
              res.segments, res.candidate_pairs, res.verified_pairs, res.accepted_loops,
              res.optimized ? "true" : "false", res.graph_nodes, res.odom_edges, res.loop_edges,
              res.gn_iterations, res.graph_cost_before, res.graph_cost_after,
              res.corrected_rows, res.corrected_keyframes, res.runtime_ms);
  if (!ok) std::fprintf(stderr, "map loop failed: %s\n", res.error.c_str());
  return ok ? 0 : 1;
}
