#include "xunjing/spatial/geometry.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <utility>

namespace xunjing::spatial {

namespace {

void canonicalizeDirection(Vec3* dir) {
  for (int i = 0; i < 3; ++i) {
    if (std::abs((*dir)(i)) > 1e-12) {
      if ((*dir)(i) < 0.0) *dir = -*dir;
      return;
    }
  }
}

void fillPlaneStats(const std::vector<Vec3>& points, Plane* plane) {
  plane->inlier_count = static_cast<int>(plane->inlier_indices.size());
  plane->inlier_ratio = points.empty()
                            ? 0.0
                            : static_cast<double>(plane->inlier_count) /
                                  static_cast<double>(points.size());
  if (plane->inlier_indices.empty()) {
    plane->centroid = Vec3::Zero();
    plane->extent_min = Vec3::Zero();
    plane->extent_max = Vec3::Zero();
    plane->rms = 0.0;
    return;
  }
  Vec3 sum = Vec3::Zero();
  Vec3 mn = Vec3::Constant(std::numeric_limits<double>::infinity());
  Vec3 mx = Vec3::Constant(-std::numeric_limits<double>::infinity());
  double sum_sq = 0.0;
  for (int idx : plane->inlier_indices) {
    const Vec3& p = points[static_cast<std::size_t>(idx)];
    sum += p;
    mn = mn.cwiseMin(p);
    mx = mx.cwiseMax(p);
    const double r = plane->normal.dot(p) + plane->d;
    sum_sq += r * r;
  }
  plane->centroid = sum / static_cast<double>(plane->inlier_indices.size());
  plane->extent_min = mn;
  plane->extent_max = mx;
  plane->rms = std::sqrt(sum_sq / static_cast<double>(plane->inlier_indices.size()));
}

void fillLineStats(const std::vector<Vec3>& points, Line3D* line) {
  line->inlier_count = static_cast<int>(line->inlier_indices.size());
  if (line->inlier_indices.empty()) {
    line->point = Vec3::Zero();
    line->start = line->end = Vec3::Zero();
    line->length = 0.0;
    line->rms = 0.0;
    return;
  }
  Vec3 sum = Vec3::Zero();
  for (int idx : line->inlier_indices) sum += points[static_cast<std::size_t>(idx)];
  line->point = sum / static_cast<double>(line->inlier_indices.size());

  double tmin = std::numeric_limits<double>::infinity();
  double tmax = -std::numeric_limits<double>::infinity();
  double sum_sq = 0.0;
  for (int idx : line->inlier_indices) {
    const Vec3& p = points[static_cast<std::size_t>(idx)];
    const Vec3 v = p - line->point;
    const double t = v.dot(line->direction);
    const double perp2 = std::max(0.0, v.squaredNorm() - t * t);
    sum_sq += perp2;
    tmin = std::min(tmin, t);
    tmax = std::max(tmax, t);
  }
  line->start = line->point + line->direction * tmin;
  line->end = line->point + line->direction * tmax;
  line->length = std::max(0.0, tmax - tmin);
  line->rms = std::sqrt(sum_sq / static_cast<double>(line->inlier_indices.size()));
}

}  // namespace

bool fitPlanePCA(const std::vector<Vec3>& points, const std::vector<int>& indices,
                 Plane* out) {
  if (out == nullptr || indices.size() < 3) return false;
  Vec3 mean = Vec3::Zero();
  for (int idx : indices) {
    if (idx < 0 || static_cast<std::size_t>(idx) >= points.size()) return false;
    mean += points[static_cast<std::size_t>(idx)];
  }
  mean /= static_cast<double>(indices.size());
  Mat3 cov = Mat3::Zero();
  for (int idx : indices) {
    const Vec3 q = points[static_cast<std::size_t>(idx)] - mean;
    cov.noalias() += q * q.transpose();
  }
  cov /= static_cast<double>(indices.size());
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  if (es.info() != Eigen::Success) return false;
  const Vec3 ev = es.eigenvalues();
  // A plane needs two non-degenerate in-plane directions; reject collinear sets.
  if (!(ev(2) > 0.0) || ev(1) <= 1e-10 * std::max(ev(2), 1e-30)) return false;
  Vec3 normal = es.eigenvectors().col(0);
  const double n_norm = normal.norm();
  if (!(n_norm > 0.0) || !normal.allFinite()) return false;
  normal /= n_norm;
  canonicalizeDirection(&normal);
  Plane p;
  p.normal = normal;
  p.d = -normal.dot(mean);
  p.inlier_indices = indices;
  fillPlaneStats(points, &p);
  if (!std::isfinite(p.d) || !std::isfinite(p.rms)) return false;
  *out = std::move(p);
  return true;
}

bool fitLinePCA(const std::vector<Vec3>& points, const std::vector<int>& indices,
                Vec3* centroid, Vec3* direction) {
  if (centroid == nullptr || direction == nullptr || indices.size() < 2) return false;
  Vec3 mean = Vec3::Zero();
  for (int idx : indices) {
    if (idx < 0 || static_cast<std::size_t>(idx) >= points.size()) return false;
    mean += points[static_cast<std::size_t>(idx)];
  }
  mean /= static_cast<double>(indices.size());
  Mat3 cov = Mat3::Zero();
  for (int idx : indices) {
    const Vec3 q = points[static_cast<std::size_t>(idx)] - mean;
    cov.noalias() += q * q.transpose();
  }
  cov /= static_cast<double>(indices.size());
  Eigen::SelfAdjointEigenSolver<Mat3> es(cov);
  if (es.info() != Eigen::Success) return false;
  const Vec3 ev = es.eigenvalues();
  if (!(ev(2) > 1e-14) || ev(2) <= 1e-10 * (ev(0) + ev(1) + ev(2))) return false;
  Vec3 dir = es.eigenvectors().col(2);
  const double n = dir.norm();
  if (!(n > 0.0) || !dir.allFinite()) return false;
  dir /= n;
  canonicalizeDirection(&dir);
  *centroid = mean;
  *direction = dir;
  return true;
}

RansacPlaneResult ransacPlanes(const std::vector<Vec3>& points,
                               const RansacPlaneOptions& options_in) {
  RansacPlaneResult result;
  const double th = options_in.distance_threshold;
  const int min_inliers = std::max(3, options_in.min_inliers);
  if (points.size() < static_cast<std::size_t>(min_inliers) || !(th > 0.0) ||
      options_in.max_planes <= 0 || options_in.max_iterations <= 0) {
    result.residual_indices.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      result.residual_indices[i] = static_cast<int>(i);
    }
    result.residual_points = points;
    return result;
  }

  RansacPlaneOptions opts = options_in;
  Vec3 up = Vec3::Zero();
  if (opts.has_up && opts.up_world.norm() > 1e-9) {
    up = opts.up_world.normalized();
  } else {
    opts.has_up = false;
  }
  std::mt19937_64 rng(opts.seed);
  std::vector<int> remaining(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) remaining[i] = static_cast<int>(i);

  for (int plane_idx = 0; plane_idx < opts.max_planes; ++plane_idx) {
    if (remaining.size() < static_cast<std::size_t>(min_inliers)) break;

    std::uniform_int_distribution<std::size_t> pick(0, remaining.size() - 1);
    int best_count = 0;
    double best_sum = std::numeric_limits<double>::infinity();
    Vec3 best_n = Vec3::Zero();
    double best_d = 0.0;
    std::vector<int> best_inliers;

    for (int it = 0; it < opts.max_iterations; ++it) {
      const std::size_t ia = pick(rng);
      std::size_t ib = pick(rng);
      std::size_t ic = pick(rng);
      if (ia == ib || ib == ic || ia == ic) continue;
      const Vec3& a = points[static_cast<std::size_t>(remaining[ia])];
      const Vec3& b = points[static_cast<std::size_t>(remaining[ib])];
      const Vec3& c = points[static_cast<std::size_t>(remaining[ic])];
      const Vec3 e1 = b - a;
      const Vec3 e2 = c - a;
      const Vec3 cr = e1.cross(e2);
      const double area2 = cr.norm();
      const double l1 = e1.norm();
      const double l2 = e2.norm();
      if (!(l1 > 1e-12) || !(l2 > 1e-12)) continue;
      if (!(area2 > 1e-6 * l1 * l2)) continue;  // near-collinear triangle -> noisy normal
      const Vec3 n = cr / area2;
      const double d = -n.dot(a);
      int count = 0;
      double sum = 0.0;
      for (int idx : remaining) {
        const double r = n.dot(points[static_cast<std::size_t>(idx)]) + d;
        const double ar = std::abs(r);
        if (ar <= th) {
          ++count;
          sum += ar;
        }
      }
      ++result.hypotheses_tried;
      if (count > best_count || (count == best_count && sum < best_sum)) {
        best_count = count;
        best_sum = sum;
        best_n = n;
        best_d = d;
        best_inliers.clear();
        for (int idx : remaining) {
          if (std::abs(best_n.dot(points[static_cast<std::size_t>(idx)]) + best_d) <= th) {
            best_inliers.push_back(idx);
          }
        }
      }
    }
    if (best_count < min_inliers) break;

    // Refine with PCA least squares on the inlier set; re-collect inliers each pass.
    Plane plane;
    plane.normal = best_n;
    plane.d = best_d;
    plane.inlier_indices = best_inliers;
    std::vector<int> current = std::move(best_inliers);
    for (int r = 0; r < opts.refine_iterations; ++r) {
      Plane refit;
      if (!fitPlanePCA(points, current, &refit)) break;
      std::vector<int> next;
      next.reserve(current.size() + 8);
      for (int idx : remaining) {
        if (std::abs(refit.normal.dot(points[static_cast<std::size_t>(idx)]) + refit.d) <= th) {
          next.push_back(idx);
        }
      }
      if (static_cast<int>(next.size()) < min_inliers) break;
      refit.inlier_indices = next;
      fillPlaneStats(points, &refit);
      plane = std::move(refit);
      if (next.size() == current.size()) {
        current = std::move(next);
        break;
      }
      current = std::move(next);
    }

    plane.inlier_indices = current;
    fillPlaneStats(points, &plane);

    // Orient normal: towards up when available, else canonical sign.
    if (opts.has_up) {
      if (plane.normal.dot(up) < 0.0) {
        plane.normal = -plane.normal;
        plane.d = -plane.d;
      }
      const double c = std::abs(plane.normal.dot(up));
      if (c >= opts.horizontal_cos) {
        plane.orientation = "horizontal";
      } else if (c <= opts.vertical_cos) {
        plane.orientation = "vertical";
      } else {
        plane.orientation = "slanted";
      }
    } else {
      canonicalizeDirection(&plane.normal);
      // canonicalizeDirection may flip normal; d follows the sign flip.
      // Recompute d consistently from the centroid (exact for a least-squares fit).
      plane.d = -plane.normal.dot(plane.centroid);
      plane.orientation = "unknown";
    }
    plane.id = static_cast<int>(result.planes.size());
    plane.inlier_indices = current;
    fillPlaneStats(points, &plane);
    result.planes.push_back(std::move(plane));

    if (!opts.remove_inliers) break;
    const Plane& accepted = result.planes.back();
    std::vector<char> is_inlier(points.size(), 0);
    for (int idx : accepted.inlier_indices) is_inlier[static_cast<std::size_t>(idx)] = 1;
    std::vector<int> next_remaining;
    next_remaining.reserve(remaining.size());
    for (int idx : remaining) {
      if (!is_inlier[static_cast<std::size_t>(idx)]) next_remaining.push_back(idx);
    }
    remaining.swap(next_remaining);
  }

  result.residual_indices = remaining;
  result.residual_points.reserve(remaining.size());
  for (int idx : remaining) result.residual_points.push_back(points[static_cast<std::size_t>(idx)]);
  return result;
}

RansacLineResult ransacLines(const std::vector<Vec3>& points,
                             const RansacLineOptions& options_in) {
  RansacLineResult result;
  const double th = options_in.distance_threshold;
  const int min_inliers = std::max(2, options_in.min_inliers);
  if (points.size() < static_cast<std::size_t>(min_inliers) || !(th > 0.0) ||
      options_in.max_lines <= 0 || options_in.max_iterations <= 0) {
    result.residual_indices.resize(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      result.residual_indices[i] = static_cast<int>(i);
    }
    result.residual_points = points;
    return result;
  }

  RansacLineOptions opts = options_in;
  std::mt19937_64 rng(opts.seed);
  std::vector<int> remaining(points.size());
  for (std::size_t i = 0; i < points.size(); ++i) remaining[i] = static_cast<int>(i);

  for (int line_idx = 0; line_idx < opts.max_lines; ++line_idx) {
    if (remaining.size() < static_cast<std::size_t>(min_inliers)) break;
    std::uniform_int_distribution<std::size_t> pick(0, remaining.size() - 1);
    int best_count = 0;
    double best_sum = std::numeric_limits<double>::infinity();
    Vec3 best_dir = Vec3::Zero();
    Vec3 best_a = Vec3::Zero();
    std::vector<int> best_inliers;

    for (int it = 0; it < opts.max_iterations; ++it) {
      const std::size_t ia = pick(rng);
      std::size_t ib = pick(rng);
      if (ia == ib) continue;
      const Vec3& a = points[static_cast<std::size_t>(remaining[ia])];
      const Vec3& b = points[static_cast<std::size_t>(remaining[ib])];
      const Vec3 ab = b - a;
      const double len = ab.norm();
      if (!(len >= opts.min_sample_distance)) continue;
      const Vec3 dir = ab / len;
      int count = 0;
      double sum = 0.0;
      double tmin = std::numeric_limits<double>::infinity();
      double tmax = -std::numeric_limits<double>::infinity();
      for (int idx : remaining) {
        const Vec3 v = points[static_cast<std::size_t>(idx)] - a;
        const double t = v.dot(dir);
        const double perp2 = std::max(0.0, v.squaredNorm() - t * t);
        if (perp2 <= th * th) {
          ++count;
          sum += std::sqrt(perp2);
          tmin = std::min(tmin, t);
          tmax = std::max(tmax, t);
        }
      }
      ++result.hypotheses_tried;
      if (count < min_inliers || (tmax - tmin) < opts.min_length) continue;
      if (count > best_count || (count == best_count && sum < best_sum)) {
        best_count = count;
        best_sum = sum;
        best_dir = dir;
        best_a = a;
      }
    }
    if (best_count < min_inliers) break;

    // Collect best inliers.
    std::vector<int> inliers;
    for (int idx : remaining) {
      const Vec3 v = points[static_cast<std::size_t>(idx)] - best_a;
      const double t = v.dot(best_dir);
      const double perp2 = std::max(0.0, v.squaredNorm() - t * t);
      if (perp2 <= th * th) inliers.push_back(idx);
    }
    if (static_cast<int>(inliers.size()) < min_inliers) break;

    Line3D line;
    line.direction = best_dir;
    line.point = best_a;
    line.inlier_indices = inliers;
    for (int r = 0; r < opts.refine_iterations; ++r) {
      Vec3 c;
      Vec3 dir;
      if (!fitLinePCA(points, line.inlier_indices, &c, &dir)) break;
      std::vector<int> next;
      next.reserve(line.inlier_indices.size() + 8);
      for (int idx : remaining) {
        const Vec3 v = points[static_cast<std::size_t>(idx)] - c;
        const double t = v.dot(dir);
        const double perp2 = std::max(0.0, v.squaredNorm() - t * t);
        if (perp2 <= th * th) next.push_back(idx);
      }
      if (static_cast<int>(next.size()) < min_inliers) break;
      Line3D refit;
      refit.point = c;
      refit.direction = dir;
      refit.inlier_indices = next;
      fillLineStats(points, &refit);
      if (refit.length < opts.min_length) break;
      const bool same_count = next.size() == line.inlier_indices.size();
      line = std::move(refit);
      if (same_count) break;
    }
    fillLineStats(points, &line);
    canonicalizeDirection(&line.direction);
    fillLineStats(points, &line);
    if (line.inlier_count < min_inliers || line.length < opts.min_length) break;
    line.id = static_cast<int>(result.lines.size());
    result.lines.push_back(std::move(line));

    if (!opts.remove_inliers) break;
    std::vector<char> is_inlier(points.size(), 0);
    for (int idx : result.lines.back().inlier_indices) is_inlier[static_cast<std::size_t>(idx)] = 1;
    std::vector<int> next_remaining;
    next_remaining.reserve(remaining.size());
    for (int idx : remaining) {
      if (!is_inlier[static_cast<std::size_t>(idx)]) next_remaining.push_back(idx);
    }
    remaining.swap(next_remaining);
  }

  result.residual_indices = remaining;
  result.residual_points.reserve(remaining.size());
  for (int idx : remaining) result.residual_points.push_back(points[static_cast<std::size_t>(idx)]);
  return result;
}

}  // namespace xunjing::spatial
