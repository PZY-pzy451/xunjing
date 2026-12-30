// v24-C host test for MonoVoIkdIndex (optional header-only index over existing ikd-Tree).
// Usage: ikd_incremental_test <record/map.json> <out.json>
#include "mono_vo_ikd_index.h"
#include "mini_json.hpp"

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using xunjing::mono_vo::MonoVoIkdIndex;
using Vec3 = xunjing::mono_vo::MonoVoIkdIndex::Point;

struct Brute {
  std::vector<Vec3> pts;
  std::vector<uint64_t> ids;
  std::vector<char> alive;
  std::pair<std::vector<std::pair<double, uint64_t>>, int> knn(const Vec3& q, size_t k) const {
    std::vector<std::pair<double, uint64_t>> out;
    for (size_t i = 0; i < pts.size(); ++i) {
      if (!alive[i]) continue;
      out.emplace_back((pts[i] - q).squaredNorm(), ids[i]);
    }
    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
      if (a.first != b.first) return a.first < b.first;
      return a.second < b.second;
    });
    if (out.size() > k) out.resize(k);
    return {out, 0};
  }
};

static bool equalNeighbors(const std::vector<xunjing::mono_vo::MonoVoIkdIndex::Neighbor>& a,
                           const std::vector<std::pair<double, uint64_t>>& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].second) return false;
    if (std::abs(a[i].dist2 - b[i].first) > 1e-12) return false;
  }
  return true;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <map.json> <out.json>\n", argv[0]);
    return 2;
  }
  using Clock = std::chrono::steady_clock;
  auto ms = [](Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
  };

  // ---- real map points (record map_20261229_110651) ----
  std::ifstream in(argv[1], std::ios::binary);
  if (!in) { std::fprintf(stderr, "cannot read %s\n", argv[1]); return 1; }
  std::stringstream ss; ss << in.rdbuf();
  mini_json::Value mv;
  try { mv = mini_json::Parser(ss.str()).parse(); }
  catch (const std::exception& e) { std::fprintf(stderr, "JSON parse: %s\n", e.what()); return 1; }
  std::vector<Vec3> realPts;
  const auto& mp = mv["map_points"];
  for (size_t i = 0; i < mp.size(); ++i) {
    const auto& xyz = mp[i]["xyz"];
    if (!xyz.isArray() || xyz.size() < 3) continue;
    Vec3 p(xyz[0].asNumber(), xyz[1].asNumber(), xyz[2].asNumber());
    if (p.allFinite()) realPts.push_back(p);
  }
  MonoVoIkdIndex ridx;
  auto r0 = Clock::now();
  for (const auto& p : realPts) ridx.insert(p);
  auto r1 = Clock::now();
  std::mt19937 rng(12345);
  std::uniform_real_distribution<double> u(-20.0, 20.0);
  std::vector<Vec3> rq; for (int i = 0; i < 200; ++i) rq.emplace_back(u(rng), u(rng), u(rng));
  Brute rb; for (size_t i = 0; i < realPts.size(); ++i) { rb.pts.push_back(realPts[i]); rb.ids.push_back(i + 1); rb.alive.push_back(1); }
  auto r2 = Clock::now(); bool realExact = true;
  for (const auto& q : rq) {
    auto got = ridx.kNearest(q, 8); auto want = rb.knn(q, 8).first;
    if (!equalNeighbors(got, want)) { realExact = false; break; }
  }
  auto r3 = Clock::now();
  std::string reason; const bool realValid = ridx.validate(&reason);
  auto rstats = ridx.stats();

  // ---- synthetic incremental benchmark ----
  const int N = 8000;
  std::vector<Vec3> syn;
  std::mt19937 gen(20261230);
  std::normal_distribution<double> g(0.0, 6.0);
  for (int i = 0; i < N; ++i) syn.emplace_back(g(gen), g(gen), g(gen));
  MonoVoIkdIndex idx;
  Brute brute;
  std::vector<uint64_t> ids;
  double insertMs = 0.0;
  auto t0 = Clock::now();
  for (size_t off = 0; off < syn.size(); off += 250) {
    std::vector<Vec3> batch(syn.begin() + off, syn.begin() + std::min(syn.size(), off + 250));
    auto tb = Clock::now(); auto bid = idx.insertBatch(batch); auto te = Clock::now();
    insertMs += ms(tb, te);
    for (size_t k = 0; k < batch.size(); ++k) { brute.pts.push_back(batch[k]); brute.ids.push_back(bid[k]); brute.alive.push_back(1); ids.push_back(bid[k]); }
  }
  auto t_ins = Clock::now();
  std::uniform_real_distribution<double> uq(-12.0, 12.0);
  std::vector<Vec3> queries; for (int i = 0; i < 600; ++i) queries.emplace_back(uq(gen), uq(gen), uq(gen));
  auto q0 = Clock::now(); bool exact1 = true;
  for (const auto& q : queries) {
    auto got = idx.kNearest(q, 10); auto want = brute.knn(q, 10).first;
    if (!equalNeighbors(got, want)) { exact1 = false; break; }
  }
  auto q1 = Clock::now();
  const bool valid1 = idx.validate();
  auto stats1 = idx.stats();

  // erase 1200 (every 5th live-ish id), insert 600 new points incrementally
  auto e0 = Clock::now(); int erased = 0;
  for (size_t i = 0; i < ids.size() && erased < 1200; i += 5) {
    if (idx.eraseById(ids[i])) {
      for (size_t j = 0; j < brute.ids.size(); ++j) if (brute.ids[j] == ids[i]) { brute.alive[j] = 0; break; }
      ++erased;
    }
  }
  auto e1 = Clock::now();
  std::vector<Vec3> added;
  for (int i = 0; i < 600; ++i) added.emplace_back(g(gen), g(gen), g(gen));
  auto a0 = Clock::now(); auto aid = idx.insertBatch(added); auto a1 = Clock::now();
  for (size_t k = 0; k < added.size(); ++k) { brute.pts.push_back(added[k]); brute.ids.push_back(aid[k]); brute.alive.push_back(1); }
  auto q2 = Clock::now(); bool exact2 = true;
  for (const auto& q : queries) {
    auto got = idx.kNearest(q, 10); auto want = brute.knn(q, 10).first;
    if (!equalNeighbors(got, want)) { exact2 = false; break; }
  }
  auto q3 = Clock::now();
  // radius exactness on a few queries
  bool radiusExact = true; size_t radiusCount = 0;
  for (int i = 0; i < 30; ++i) {
    const double rad = 2.0 + 0.1 * i;
    auto got = idx.radiusSearch(queries[i], rad);
    std::vector<std::pair<double, uint64_t>> want;
    for (size_t j = 0; j < brute.pts.size(); ++j) if (brute.alive[j] && (brute.pts[j] - queries[i]).squaredNorm() <= rad * rad) want.emplace_back((brute.pts[j] - queries[i]).squaredNorm(), brute.ids[j]);
    std::sort(want.begin(), want.end(), [](const auto& a, const auto& b) { return a.first != b.first ? a.first < b.first : a.second < b.second; });
    if (!equalNeighbors(got, want)) { radiusExact = false; break; }
    radiusCount += got.size();
  }
  const bool valid2 = idx.validate();
  auto stats2 = idx.stats();

  std::ofstream out(argv[2]);
  out << std::setprecision(10);
  out << "{\n  \"schema\": \"xunjing.ikd_index.test.v1\",\n";
  out << "  \"engine\": \"xunjing::slam::map::IKDTree (existing third_party header) + MonoVoIkdIndex wrapper\",\n";
  out << "  \"scope\": \"optional/standalone incremental map-point index; NOT wired into MonoVoEngine/Stream/map-loop/ESDF in v24-C\",\n";
  out << "  \"real_map\": {\"map_points\": " << realPts.size() << ", \"insert_ms\": " << ms(r0, r1)
      << ", \"query_knn_k8_n200_ms\": " << ms(r2, r3) << ", \"exact_vs_bruteforce\": " << (realExact ? "true" : "false")
      << ", \"validate\": " << (realValid ? "true" : "false") << ", \"active\": " << rstats.active_points
      << ", \"height\": " << ridx.height() << "},\n";
  out << "  \"synthetic_incremental\": {\"initial_points\": " << N
      << ", \"insert_batches_of_250_total_ms\": " << insertMs
      << ", \"query_knn_k10_n600_ms\": " << ms(q0, q1)
      << ", \"exact_after_insert\": " << (exact1 ? "true" : "false")
      << ", \"validate_after_insert\": " << (valid1 ? "true" : "false")
      << ", \"erased\": " << erased << ", \"erase_ms\": " << ms(e0, e1)
      << ", \"inserted_after_erase\": 600, \"insert_after_erase_ms\": " << ms(a0, a1)
      << ", \"query_knn_k10_n600_after_incremental_ms\": " << ms(q2, q3)
      << ", \"exact_after_incremental\": " << (exact2 ? "true" : "false")
      << ", \"validate_after_incremental\": " << (valid2 ? "true" : "false")
      << ", \"radius_queries\": 30, \"radius_total_results\": " << radiusCount
      << ", \"radius_exact_vs_bruteforce\": " << (radiusExact ? "true" : "false") << "},\n";
  out << "  \"stats_after_insert\": {\"active_points\": " << stats1.active_points << ", \"stored_nodes\": " << stats1.stored_nodes
      << ", \"deleted_points\": " << stats1.deleted_points << ", \"height\": " << stats1.height
      << ", \"insertions\": " << stats1.insertions << ", \"rebuilds\": " << stats1.rebuilds
      << ", \"rebuilds_balance\": " << stats1.rebuilds_balance << ", \"rebuilds_deleted\": " << stats1.rebuilds_deleted << "},\n";
  out << "  \"stats_after_incremental\": {\"active_points\": " << stats2.active_points << ", \"stored_nodes\": " << stats2.stored_nodes
      << ", \"deleted_points\": " << stats2.deleted_points << ", \"height\": " << stats2.height
      << ", \"insertions\": " << stats2.insertions << ", \"erasures\": " << stats2.erasures
      << ", \"rebuilds\": " << stats2.rebuilds << ", \"rebuilds_balance\": " << stats2.rebuilds_balance
      << ", \"rebuilds_deleted\": " << stats2.rebuilds_deleted << "}\n";
  out << "}\n";
  std::printf("real=%zu insert=%.2fms exact=%d | syn=%d insert=%.2fms q600=%.2fms exact=%d erase=%d q_after=%.2fms exact2=%d radiusExact=%d | active=%zu rebuilds=%llu\n",
              realPts.size(), ms(r0, r1), realExact ? 1 : 0, N, insertMs, ms(q0, q1), exact1 ? 1 : 0,
              erased, ms(q2, q3), exact2 ? 1 : 0, radiusExact ? 1 : 0,
              stats2.active_points, static_cast<unsigned long long>(stats2.rebuilds));
  return (realExact && realValid && exact1 && exact2 && radiusExact && valid1 && valid2) ? 0 : 1;
}
