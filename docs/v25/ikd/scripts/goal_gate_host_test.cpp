// v25.0 host test for the ikd-Tree goal-gap gate logic on REAL sparse map_points.
// Reads a real map.json (e.g. v21 record map_20261229_110651 / map_20261229_110517),
// builds MonoVoIkdIndex exactly like IkdQueryNative::nativeGoalGate does, picks:
//   - a near goal = an existing map point  -> nearest ~0, must FAIL (inside radius)
//   - a far goal  = open bbox sample with max nearest distance -> must PASS
// and writes JSON evidence.  Relative units, non-metric; gate only (not A*/ESDF/nav).
#include "mono_vo_ikd_index.h"
#include "mini_json.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using xunjing::mono_vo::MonoVoIkdIndex;

static bool fileToText(const std::string& p, std::string* out) {
  std::ifstream f(p, std::ios::binary);
  if (!f) return false;
  std::ostringstream ss; ss << f.rdbuf(); *out = ss.str(); return true;
}

int main(int argc, char** argv) {
  if (argc < 3) { std::cerr << "usage: goal_gate_host_test <map.json> <out.json>\n"; return 2; }
  std::string text;
  if (!fileToText(argv[1], &text)) { std::cerr << "cannot read " << argv[1] << "\n"; return 1; }
  mini_json::Value mp;
  try { mp = mini_json::Parser(text).parse(); } catch (const std::exception& e) {
    std::cerr << "parse error: " << e.what() << "\n"; return 1;
  }
  std::vector<MonoVoIkdIndex::Point> pts;
  const auto& ptsv = mp["map_points"];
  if (ptsv.isArray()) {
    for (std::size_t i = 0; i < ptsv.size(); ++i) {
      const auto& a = ptsv[i]["xyz"];
      if (!a.isArray() || a.size() < 3) continue;
      const double x = a[0].asNumber(), y = a[1].asNumber(), z = a[2].asNumber();
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) pts.emplace_back(x, y, z);
    }
  }
  if (pts.size() < 3) { std::cerr << "too few map points\n"; return 1; }

  double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
  for (const auto& p : pts) for (int k = 0; k < 3; ++k) { mn[k] = std::min(mn[k], p[k]); mx[k] = std::max(mx[k], p[k]); }
  const double dx = mx[0] - mn[0], dy = mx[1] - mn[1], dz = mx[2] - mn[2];
  const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
  const double fraction = 0.02;
  const double radius = fraction * diag;

  MonoVoIkdIndex tree;
  tree.insertBatch(pts);
  auto nearestOf = [&](const MonoVoIkdIndex::Point& q, int* inside, double* ms) {
    const auto t0 = std::chrono::steady_clock::now();
    const auto nb = tree.kNearest(q, pts.size());
    *ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    int c = 0;
    for (const auto& n : nb) if (n.dist2 <= radius * radius) ++c;
    *inside = c;
    return nb.empty() ? -1.0 : std::sqrt(std::max(0.0, nb[0].dist2));
  };

  // near: an existing map point (must be inside radius -> blocked)
  const MonoVoIkdIndex::Point nearQ = pts[pts.size() / 2];
  int nearInside = 0; double nearMs = 0;
  const double nearDist = nearestOf(nearQ, &nearInside, &nearMs);

  // far: deterministic open-space sample maximizing nearest distance within bbox
  std::mt19937 rng(20261230);
  std::uniform_real_distribution<double> ux(mn[0], mx[0]), uy(mn[1], mx[1]), uz(mn[2], mx[2]);
  double bestNear = -1; MonoVoIkdIndex::Point farQ(0, 0, 0);
  for (int i = 0; i < 4000; ++i) {
    MonoVoIkdIndex::Point q(ux(rng), uy(rng), uz(rng));
    auto nb = tree.kNearest(q, 1);
    if (nb.empty()) continue;
    if (std::sqrt(std::max(0.0, nb[0].dist2)) > bestNear) { bestNear = std::sqrt(std::max(0.0, nb[0].dist2)); farQ = q; }
  }
  // refine 150 local jitter steps around best random candidate
  for (int i = 0; i < 150; ++i) {
    MonoVoIkdIndex::Point q(farQ[0] + ux(rng) * 0.02, farQ[1] + uy(rng) * 0.02, farQ[2] + uz(rng) * 0.02);
    auto nb = tree.kNearest(q, 1);
    if (nb.empty()) continue;
    if (std::sqrt(std::max(0.0, nb[0].dist2)) > bestNear) { bestNear = std::sqrt(std::max(0.0, nb[0].dist2)); farQ = q; }
  }
  int farInside = 0; double farMs = 0;
  const double farDist = nearestOf(farQ, &farInside, &farMs);
  const bool nearPass = nearDist >= radius;
  const bool farPass = farDist >= radius;

  char buf[1400];
  std::snprintf(buf, sizeof(buf),
    "{\n"
    "  \"schema\": \"xunjing.ikd_goal_gate_host.v1\",\n"
    "  \"input\": \"%s\",\n"
    "  \"n_points\": %zu,\n"
    "  \"extent_diag\": %.6f,\n"
    "  \"radius_fraction\": %.4f,\n"
    "  \"radius\": %.6f,\n"
    "  \"unit\": \"relative_unit\",\n"
    "  \"near\": {\"target\": [%.5f, %.5f, %.5f], \"nearest_dist\": %.6f, \"inside_count\": %d, \"pass\": %s, \"query_ms\": %.3f, \"reason\": \"%s\"},\n"
    "  \"far\": {\"target\": [%.5f, %.5f, %.5f], \"nearest_dist\": %.6f, \"inside_count\": %d, \"pass\": %s, \"query_ms\": %.3f},\n"
    "  \"ok\": %s,\n"
    "  \"note\": \"host replication of mono_slam_jni nativeGoalGate logic (MonoVoIkdIndex kNN, relative units); not Android JNI run; gate only, not A*/ESDF/safe navigation\"\n"
    "}\n",
    argv[1], pts.size(), diag, fraction, radius,
    nearQ[0], nearQ[1], nearQ[2], nearDist, nearInside, nearPass ? "true" : "false", nearMs, nearPass ? "" : "goal_too_close_to_ikd_obstacle",
    farQ[0], farQ[1], farQ[2], farDist, farInside, farPass ? "true" : "false", farMs,
    (!nearPass && farPass) ? "true" : "false");
  std::ofstream o(argv[2]); o << buf; o.close();
  std::cout << buf;
  return (!nearPass && farPass) ? 0 : 1;
}
