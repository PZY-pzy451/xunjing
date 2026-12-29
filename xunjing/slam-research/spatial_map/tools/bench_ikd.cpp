// Host benchmark: incremental ikd-Tree spatial map vs brute-force vector kNN.
//
// Usage: bench_ikd [--out benchmark.json]
//
// Produces benchmark.json + a human-readable table on stdout (redirect to
// build/benchmark.log).  All numbers are measured with std::chrono::steady_clock
// on this host; mismatches between tree and brute-force results are counted and
// must be zero.

#include <Eigen/Core>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "json_io.hpp"
#include "xunjing/spatial/spatial_map.hpp"

using namespace xunjing::spatial;
using spatial_tools::jbool;
using spatial_tools::jnum;
using spatial_tools::jstr;

namespace {

using Clock = std::chrono::steady_clock;

double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

struct Candidate {
  double d2;
  int idx;
};

struct BruteResult {
  std::vector<IKDTreeNeighbor> neighbors;
};

bool candLess(const Candidate& a, const Candidate& b) {
  if (a.d2 != b.d2) return a.d2 < b.d2;
  return a.idx < b.idx;
}

// Brute-force exact kNN over a vector of points.  IDs match map insertion ids
// (index + 1 for a map built by a single addPoints batch of the same vector).
std::vector<IKDTreeNeighbor> bruteKnn(const std::vector<Vec3>& points, const Vec3& q,
                                      std::size_t k, std::vector<Candidate>& scratch) {
  scratch.resize(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) {
    scratch[i] = Candidate{(points[i] - q).squaredNorm(), static_cast<int>(i)};
  }
  if (k == 0) return {};
  if (scratch.size() > k) {
    std::nth_element(scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(k),
                     scratch.end(), candLess);
    scratch.resize(k);
  }
  std::sort(scratch.begin(), scratch.end(), candLess);
  std::vector<IKDTreeNeighbor> out;
  out.reserve(scratch.size());
  for (const Candidate& c : scratch) {
    IKDTreeNeighbor n;
    n.id = static_cast<std::uint64_t>(c.idx) + 1;
    n.point = points[static_cast<std::size_t>(c.idx)];
    n.dist2 = c.d2;
    out.push_back(n);
  }
  return out;
}

std::vector<IKDTreeNeighbor> bruteRadius(const std::vector<Vec3>& points, const Vec3& q,
                                         double radius, std::vector<Candidate>& scratch) {
  scratch.clear();
  const double r2 = radius * radius;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double d2 = (points[i] - q).squaredNorm();
    if (d2 <= r2) scratch.push_back(Candidate{d2, static_cast<int>(i)});
  }
  std::sort(scratch.begin(), scratch.end(), candLess);
  std::vector<IKDTreeNeighbor> out;
  out.reserve(scratch.size());
  for (const Candidate& c : scratch) {
    IKDTreeNeighbor n;
    n.id = static_cast<std::uint64_t>(c.idx) + 1;
    n.point = points[static_cast<std::size_t>(c.idx)];
    n.dist2 = c.d2;
    out.push_back(n);
  }
  return out;
}

struct TimingStats {
  double mean_ms = 0.0;
  double p50_ms = 0.0;
  double p95_ms = 0.0;
  double min_ms = 0.0;
  double max_ms = 0.0;
};

TimingStats timingStats(std::vector<double> samples) {
  TimingStats s;
  if (samples.empty()) return s;
  std::sort(samples.begin(), samples.end());
  s.min_ms = samples.front();
  s.max_ms = samples.back();
  double sum = 0.0;
  for (double v : samples) sum += v;
  s.mean_ms = sum / static_cast<double>(samples.size());
  auto pct = [&samples](double p) {
    const double pos = p * static_cast<double>(samples.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = std::min(samples.size() - 1, lo + 1);
    const double w = pos - static_cast<double>(lo);
    return samples[lo] * (1.0 - w) + samples[hi] * w;
  };
  s.p50_ms = pct(0.50);
  s.p95_ms = pct(0.95);
  return s;
}

bool sameKnn(const std::vector<IKDTreeNeighbor>& a, const std::vector<IKDTreeNeighbor>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id) return false;
    if (std::abs(a[i].dist2 - b[i].dist2) > 1e-9 * std::max(1.0, std::abs(b[i].dist2))) return false;
  }
  return true;
}

bool sameRadius(const std::vector<IKDTreeNeighbor>& a, const std::vector<IKDTreeNeighbor>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id) return false;
    if (std::abs(a[i].dist2 - b[i].dist2) > 1e-9 * std::max(1.0, std::abs(b[i].dist2))) return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  std::string out_path = "benchmark.json";
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--out" && i + 1 < argc) {
      out_path = argv[++i];
    }
  }

  const std::vector<std::size_t> Ns = {5000, 20000, 50000, 100000};
  constexpr std::size_t kK = 20;
  constexpr int kQueries = 300;
  constexpr int kRadiusQueries = 120;
  constexpr double kRadius = 2.5;
  constexpr double kBoxHalf = 25.0;
  constexpr std::size_t kBatch = 1000;

  // Shared query sets (same for every N).
  std::vector<Vec3> knn_queries, radius_queries;
  {
    std::mt19937_64 rng(0xC0FFEE1234ull);
    std::uniform_real_distribution<double> u(-kBoxHalf, kBoxHalf);
    for (int i = 0; i < kQueries; ++i) knn_queries.emplace_back(u(rng), u(rng), u(rng));
    for (int i = 0; i < kRadiusQueries; ++i) radius_queries.emplace_back(u(rng), u(rng), u(rng));
  }

  std::ostringstream json;
  json << "{\n";
  json << "  \"schema\": \"xunjing.spatial.benchmark.v1\",\n";
  json << "  \"schema_version\": \"1.0\",\n";
  json << "  \"compiler\": " << jstr(__VERSION__) << ",\n";
  json << "  \"build\": \"-std=c++17 -O2 (release)\",\n";
  json << "  \"method\": {\n";
  json << "    \"points\": \"uniform random in [-25,25]^3; independent seed per N\",\n";
  json << "    \"insert\": \"IncrementalSpatialMap.addPoints in batches of " << kBatch
       << " (voxel_size=0, de-dup disabled); includes finite validation + tree insert\",\n";
  json << "    \"tree\": \"xunjing::spatial::IKDTree (adapted from Day-1 ikd-Tree; alpha=0.75, deleted_rebuild_ratio=0.30)\",\n";
  json << "    \"knn\": \"k=20, " << kQueries
       << " uniform queries; brute = exact scan + nth_element + sort, same-points vector, same query order; times exclude data generation\",\n";
  json << "    \"radius\": \"r=2.5, " << kRadiusQueries
       << " uniform queries; brute = exact scan + filter + sort\",\n";
  json << "    \"timing\": \"std::chrono::steady_clock, per-query wall time; mean/P50/P95 over queries; single-threaded\",\n";
  json << "    \"mismatches\": \"counted by comparing returned (id, dist2) sequences of tree and brute; must be 0\"\n";
  json << "  },\n";
  json << "  \"knn20\": [\n";

  std::ostringstream log;
  log << "=== Xunjing spatial_map ikd-Tree benchmark ===\n";
  log << "compiler: " << __VERSION__ << "\n";
  log << "timing: steady_clock, single thread; queries: kNN k=20 Q=" << kQueries
      << ", radius r=" << kRadius << " Q=" << kRadiusQueries << "\n\n";
  log << std::left << std::setw(7) << "N" << std::setw(11) << "insert_ms" << std::setw(11)
      << "ns/pt" << std::setw(8) << "height" << std::setw(9) << "rebuilds" << std::setw(12)
      << "tree_MB" << std::setw(12) << "vec_MB" << std::setw(11) << "knn_tree" << std::setw(11)
      << "knn_brute" << std::setw(9) << "speedup" << std::setw(9) << "mism" << "\n";
  log << std::string(120, '-') << "\n";

  std::vector<std::string> result_json_entries;
  struct SummaryRow {
    std::size_t N;
    double insert_ms;
    double ns_per_pt;
    std::size_t height;
    double knn_tree_mean, knn_tree_p95, knn_brute_mean, knn_brute_p95, speedup;
    std::size_t mismatches;
  };
  std::vector<SummaryRow> rows;

  for (const std::size_t N : Ns) {
    std::vector<Vec3> points;
    points.reserve(N);
    {
      std::mt19937_64 rng(0x100000ull + N);
      std::uniform_real_distribution<double> u(-kBoxHalf, kBoxHalf);
      for (std::size_t i = 0; i < N; ++i) points.emplace_back(u(rng), u(rng), u(rng));
    }
    SpatialMapOptions mopts;
    mopts.voxel_size = 0.0;
    IncrementalSpatialMap map(mopts);
    const auto t_ins0 = Clock::now();
    for (std::size_t off = 0; off < N; off += kBatch) {
      const std::size_t end = std::min(N, off + kBatch);
      std::vector<Vec3> batch(points.begin() + static_cast<std::ptrdiff_t>(off),
                              points.begin() + static_cast<std::ptrdiff_t>(end));
      map.addPoints(batch);
    }
    const double insert_ms = msSince(t_ins0);
    std::string why;
    const bool valid = map.validate(&why);
    const SpatialMapStats st = map.stats();
    if (map.size() != N || !valid) {
      std::cerr << "FATAL: map invalid after insert N=" << N << " valid=" << valid << " why=" << why << "\n";
      return 1;
    }

    // ---- kNN20 ----
    std::vector<double> tree_ms, brute_ms;
    tree_ms.reserve(kQueries);
    brute_ms.reserve(kQueries);
    std::vector<Candidate> scratch;
    scratch.reserve(N);
    std::vector<IKDTreeNeighbor> tree_out, brute_out;
    std::size_t mismatches = 0;
    std::size_t visited_total = 0, pruned_total = 0;
    for (const Vec3& q : knn_queries) {
      auto t0 = Clock::now();
      map.kNearest(q, kK, tree_out);
      tree_ms.push_back(msSince(t0));
      const SpatialMapStats qs = map.stats();
      visited_total += qs.last_query_visited;
      pruned_total += qs.last_query_pruned;
      t0 = Clock::now();
      brute_out = bruteKnn(points, q, kK, scratch);
      brute_ms.push_back(msSince(t0));
      if (!sameKnn(tree_out, brute_out)) ++mismatches;
    }
    const TimingStats tt = timingStats(tree_ms);
    const TimingStats bt = timingStats(brute_ms);
    const double speedup_mean = bt.mean_ms / std::max(1e-12, tt.mean_ms);
    const double speedup_p95 = bt.p95_ms / std::max(1e-12, tt.p95_ms);

    // ---- radius search ----
    std::vector<double> rtree_ms, rbrute_ms;
    rtree_ms.reserve(kRadiusQueries);
    rbrute_ms.reserve(kRadiusQueries);
    std::size_t r_mismatches = 0;
    std::size_t r_returned_total = 0;
    for (const Vec3& q : radius_queries) {
      auto t0 = Clock::now();
      map.radiusSearch(q, kRadius, tree_out);
      rtree_ms.push_back(msSince(t0));
      r_returned_total += tree_out.size();
      t0 = Clock::now();
      brute_out = bruteRadius(points, q, kRadius, scratch);
      rbrute_ms.push_back(msSince(t0));
      if (!sameRadius(tree_out, brute_out)) ++r_mismatches;
    }
    const TimingStats rt = timingStats(rtree_ms);
    const TimingStats rb = timingStats(rbrute_ms);
    const double r_speedup = rb.mean_ms / std::max(1e-12, rt.mean_ms);

    const double tree_mb = static_cast<double>(map.tree().memoryBytes()) / (1024.0 * 1024.0);
    const double vec_mb = static_cast<double>(N * sizeof(Vec3)) / (1024.0 * 1024.0);
    const double batch_ms_mean = insert_ms / static_cast<double>((N + kBatch - 1) / kBatch);
    const double ns_per_pt = insert_ms * 1e6 / static_cast<double>(N);

    std::ostringstream e;
    e << "    {\"N\":" << N << ",\"seed\":" << (0x100000ull + N) << ",\"insert_ms\":" << jnum(insert_ms)
      << ",\"insert_ns_per_point\":" << jnum(ns_per_pt) << ",\"insert_batch_size\":" << kBatch
      << ",\"insert_batch_mean_ms\":" << jnum(batch_ms_mean) << ",\"height\":" << st.height
      << ",\"rebuilds\":" << st.rebuilds << ",\"rebuilds_balance\":" << st.rebuilds_balance
      << ",\"stored_nodes\":" << st.stored_nodes << ",\"tree_node_bytes\":" << IKDTree::nodeMemoryBytes()
      << ",\"tree_memory_mb\":" << jnum(tree_mb) << ",\"vector_memory_mb\":" << jnum(vec_mb)
      << ",\"knn20\":{\"k\":20,\"queries\":" << kQueries
      << ",\"tree_mean_ms\":" << jnum(tt.mean_ms) << ",\"tree_p50_ms\":" << jnum(tt.p50_ms)
      << ",\"tree_p95_ms\":" << jnum(tt.p95_ms) << ",\"tree_min_ms\":" << jnum(tt.min_ms)
      << ",\"tree_max_ms\":" << jnum(tt.max_ms) << ",\"brute_mean_ms\":" << jnum(bt.mean_ms)
      << ",\"brute_p50_ms\":" << jnum(bt.p50_ms) << ",\"brute_p95_ms\":" << jnum(bt.p95_ms)
      << ",\"speedup_mean\":" << jnum(speedup_mean) << ",\"speedup_p95\":" << jnum(speedup_p95)
      << ",\"visited_mean\":" << jnum(static_cast<double>(visited_total) / kQueries)
      << ",\"pruned_mean\":" << jnum(static_cast<double>(pruned_total) / kQueries)
      << ",\"mismatches\":" << mismatches << "}"
      << ",\"radius\":{\"radius\":" << kRadius << ",\"queries\":" << kRadiusQueries
      << ",\"tree_mean_ms\":" << jnum(rt.mean_ms) << ",\"tree_p95_ms\":" << jnum(rt.p95_ms)
      << ",\"brute_mean_ms\":" << jnum(rb.mean_ms) << ",\"brute_p95_ms\":" << jnum(rb.p95_ms)
      << ",\"speedup_mean\":" << jnum(r_speedup) << ",\"returned_mean\":"
      << jnum(static_cast<double>(r_returned_total) / kRadiusQueries)
      << ",\"mismatches\":" << r_mismatches << "}}";
    result_json_entries.push_back(e.str());

    log << std::left << std::setw(7) << N << std::setw(11) << std::fixed << std::setprecision(2)
        << insert_ms << std::setw(11) << std::setprecision(1) << ns_per_pt << std::setw(8) << st.height
        << std::setw(9) << st.rebuilds << std::setw(12) << std::setprecision(2) << tree_mb
        << std::setw(12) << vec_mb << std::setw(12) << std::setprecision(4) << tt.mean_ms
        << std::setw(12) << bt.mean_ms
        << std::setw(9) << std::setprecision(1) << speedup_mean << std::setw(9) << mismatches
        << "  (tree P95 " << std::setprecision(4) << tt.p95_ms << " ms, brute P95 " << bt.p95_ms
        << " ms, visited " << std::setprecision(1)
        << static_cast<double>(visited_total) / kQueries << "/query)\n";
    rows.push_back(SummaryRow{N, insert_ms, ns_per_pt, st.height, tt.mean_ms, tt.p95_ms,
                              bt.mean_ms, bt.p95_ms, speedup_mean, mismatches});
    if (mismatches != 0 || r_mismatches != 0) {
      std::cerr << "FATAL: tree/brute mismatch at N=" << N << " knn=" << mismatches
                << " radius=" << r_mismatches << "\n";
      return 1;
    }
  }

  for (std::size_t i = 0; i < result_json_entries.size(); ++i) {
    json << (i ? ",\n" : "") << result_json_entries[i];
  }
  json << "\n  ],\n";

  // ---- Incremental frame insertion with voxel de-duplication ---------------
  struct VoxelFrameStat {
    int frame;
    std::size_t input, inserted, duplicates;
    double ms;
  };
  std::vector<VoxelFrameStat> frames;
  std::size_t vox_input = 0, vox_inserted = 0, vox_dup = 0, vox_active = 0;
  double vox_ms = 0.0;
  {
    SpatialMapOptions mopts;
    mopts.voxel_size = 0.25;
    IncrementalSpatialMap vm(mopts);
    std::mt19937_64 rng(0xABCDEFull);
    std::uniform_real_distribution<double> uy(-2.0, 2.0), uz(0.0, 2.0), ux(0.0, 6.0);
    for (int f = 0; f < 20; ++f) {
      std::vector<Vec3> pts;
      pts.reserve(2000);
      for (int i = 0; i < 2000; ++i) {
        pts.emplace_back(0.2 * f + ux(rng), uy(rng), uz(rng));
      }
      const auto t0 = Clock::now();
      const AddPointsStats as = vm.addPoints(pts);
      const double ms = msSince(t0);
      frames.push_back(VoxelFrameStat{f, as.input, as.inserted, as.duplicate_voxels, ms});
      vox_input += as.input;
      vox_inserted += as.inserted;
      vox_dup += as.duplicate_voxels;
      vox_ms += ms;
    }
    vox_active = vm.size();
    std::string why;
    const bool vok = vm.validate(&why);
    std::cout << "[voxel] frames=" << frames.size() << " input=" << vox_input
              << " inserted=" << vox_inserted << " duplicates=" << vox_dup << " active=" << vox_active
              << " ms=" << vox_ms << " validate=" << vok << "\n";
    if (!vok || vox_active != vox_inserted || vox_inserted + vox_dup != vox_input) {
      std::cerr << "FATAL: voxel incremental map invariants failed: " << why << "\n";
      return 1;
    }
  }
  json << "  \"incremental_voxel_dedup\": {\n";
  json << "    \"voxel_size\":0.25,\"frames\":20,\"points_per_frame\":2000,\"total_input\":" << vox_input
       << ",\"total_inserted\":" << vox_inserted << ",\"total_duplicates\":" << vox_dup
       << ",\"dedup_ratio\":" << jnum(static_cast<double>(vox_dup) / std::max<std::size_t>(1, vox_input))
       << ",\"active_points\":" << vox_active << ",\"total_ms\":" << jnum(vox_ms)
       << ",\"ms_per_frame\":" << jnum(vox_ms / 20.0) << ",\"ns_per_input_point\":"
       << jnum(vox_ms * 1e6 / std::max<std::size_t>(1, vox_input)) << ",\"per_frame\":[";
  for (std::size_t i = 0; i < frames.size(); ++i) {
    if (i) json << ",";
    json << "{\"frame\":" << frames[i].frame << ",\"input\":" << frames[i].input
         << ",\"inserted\":" << frames[i].inserted << ",\"duplicates\":" << frames[i].duplicates
         << ",\"ms\":" << jnum(frames[i].ms) << "}";
  }
  json << "]\n  },\n";

  json << "  \"notes\": [\n";
  json << "    \"All kNN/radius tree results were verified equal to brute force (mismatches=0) at every N.\",\n";
  json << "    \"Tree memory counts tree nodes only (136 B/node); vector memory is 24 B/point; neither includes the active-id hash map, voxel maps or query output vectors.\",\n";
  json << "    \"Timings are host WSL2 numbers, single-threaded, shared 2-vCPU environment; expect variance and do not treat as Android performance.\",\n";
  json << "    \"The brute-force baseline is intentionally simple exact scan + nth_element; speedups are algorithmic, not tuned-BLAS comparisons.\"\n";
  json << "  ]\n";
  json << "}\n";

  std::ofstream out(out_path, std::ios::binary);
  if (!out) {
    std::cerr << "cannot write " << out_path << "\n";
    return 1;
  }
  out << json.str();
  out.close();

  std::cout << log.str();
  std::cout << "\nbenchmark.json written to " << out_path << "\n";
  return 0;
}
