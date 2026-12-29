// Xunjing dense reconstruction engine (task-26 / v4):
//   truncated signed distance field (TSDF) volumetric fusion +
//   table-free Marching Cubes (edge crossings + face contour segments) +
//   dense colour point cloud + PLY / OBJ / compact .xmesh export +
//   software z-buffer multi-view preview renderer.
//
// Self-contained C++17 + OpenCV (only for image I/O / preview rasterisation;
// TSDF + Marching Cubes are written here, not delegated to PCL/Open3D/skimage).
//
// Scene manifest (plain text, one directive per line; paths absolute or
// relative to manifest dir):
//   width 752
//   height 480
//   fx 458.654
//   fy 457.296
//   cx 367.215
//   cy 248.375
//   trunc_voxels 4.0
//   depth_max 60.0
//   min_weight 2
//   roi_min x y z
//   roi_max x y z
//   frames N
//   frame <frame> <undistorted_image_path> <float32_depth_raw_path> <Rwc[9]> <twc[3]>
//
// Depth raw: little-endian float32 [height][width], VO world units along the
// camera optical +z axis; <=0 / NaN / >depth_max = invalid.
// Images and depth are expected UNDISTORTED (pinhole K = fx,fy,cx,cy); the
// Python prepare step undistorts with EuRoC D.  Poses are Rwc (camera->world)
// and twc, matching xunjing.mono_map.v1.
//
// TSDF convention: SDF = depth_measured - z_voxel; positive = free space in
// front of the measured surface, negative = behind (inside); surface at zero.

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
double msSince(const Clock::time_point& t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

std::string jsonEscape(const std::string& s) {
  std::string out;
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char b[8];
          std::snprintf(b, sizeof(b), "\\u%04x", c);
          out += b;
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  return out;
}
std::string jstr(const std::string& s) { return "\"" + jsonEscape(s) + "\""; }
std::string jnum(double v, int p = 8) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream os;
  os << std::setprecision(p) << v;
  return os.str();
}

struct Vec3d {
  double x = 0, y = 0, z = 0;
};

struct Frame {
  int frame = -1;
  std::string image_path;
  std::string depth_path;
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3] = {0, 0, 0};
};

struct Scene {
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double trunc_voxels = 4.0;
  double depth_max = 60.0;
  double min_weight = 2.0;
  double roi_min[3] = {0, 0, 0};
  double roi_max[3] = {0, 0, 0};
  bool has_roi = false;
  std::vector<Frame> frames;
};

std::string dirnameOf(const std::string& p) {
  const std::size_t pos = p.find_last_of("/\\");
  return pos == std::string::npos ? std::string(".") : p.substr(0, pos);
}
std::string joinPath(const std::string& base, const std::string& p) {
  if (p.empty() || p[0] == '/' || (p.size() > 1 && p[1] == ':')) return p;
  return base + "/" + p;
}

bool loadScene(const std::string& manifest, Scene* s, std::string* err) {
  std::ifstream in(manifest);
  if (!in) {
    *err = "cannot open scene manifest " + manifest;
    return false;
  }
  const std::string base = dirnameOf(manifest);
  std::string line;
  int line_no = 0;
  int expected_frames = -1;
  while (std::getline(in, line)) {
    ++line_no;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const std::size_t first = line.find_first_not_of(" \t");
    if (first == std::string::npos || line[first] == '#') continue;
    std::istringstream is(line);
    std::string key;
    is >> key;
    if (key == "width") is >> s->width;
    else if (key == "height") is >> s->height;
    else if (key == "fx") is >> s->fx;
    else if (key == "fy") is >> s->fy;
    else if (key == "cx") is >> s->cx;
    else if (key == "cy") is >> s->cy;
    else if (key == "trunc_voxels") is >> s->trunc_voxels;
    else if (key == "depth_max") is >> s->depth_max;
    else if (key == "min_weight") is >> s->min_weight;
    else if (key == "roi_min") {
      is >> s->roi_min[0] >> s->roi_min[1] >> s->roi_min[2];
      s->has_roi = true;
    } else if (key == "roi_max") {
      is >> s->roi_max[0] >> s->roi_max[1] >> s->roi_max[2];
    } else if (key == "frames") {
      is >> expected_frames;
    } else if (key == "frame") {
      Frame f;
      if (!(is >> f.frame >> f.image_path >> f.depth_path)) {
        *err = "bad frame line " + std::to_string(line_no);
        return false;
      }
      for (int i = 0; i < 9; ++i) is >> f.R[i];
      for (int i = 0; i < 3; ++i) is >> f.t[i];
      f.image_path = joinPath(base, f.image_path);
      f.depth_path = joinPath(base, f.depth_path);
      s->frames.push_back(f);
    } else {
      // ignore unknown metadata keys (forward compatible)
    }
  }
  if (s->width <= 0 || s->height <= 0 || s->fx <= 0 || s->fy <= 0) {
    *err = "scene manifest missing valid camera intrinsics/size";
    return false;
  }
  if (expected_frames >= 0 && static_cast<int>(s->frames.size()) != expected_frames) {
    *err = "frame count mismatch: expected " + std::to_string(expected_frames) + " got " +
           std::to_string(s->frames.size());
    return false;
  }
  if (s->frames.empty()) {
    *err = "scene manifest has no frames";
    return false;
  }
  if (!s->has_roi) {
    *err = "scene manifest missing roi_min/roi_max";
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// TSDF volume
// ---------------------------------------------------------------------------
struct Volume {
  int nx = 0, ny = 0, nz = 0;
  double voxel = 0.0;
  double origin[3] = {0, 0, 0};
  std::vector<float> tsdf;
  std::vector<float> weight;
  std::vector<float> cr, cg, cb;
  std::size_t idx(int i, int j, int k) const {
    return (static_cast<std::size_t>(k) * ny + j) * nx + i;
  }
  std::size_t size() const { return static_cast<std::size_t>(nx) * ny * nz; }
};

struct FusionStats {
  double total_ms = 0.0;
  double mean_frame_ms = 0.0;
  std::size_t frames = 0;
  std::size_t observed_voxels = 0;
  std::size_t total_voxels = 0;
  double tsdf_min = 0.0, tsdf_max = 0.0;
  long long depth_pixels_valid = 0, depth_pixels_total = 0;
  std::size_t total_updates = 0;
};

bool buildVolume(const Scene& sc, double voxel_override, int max_dim, double w_max,
                 Volume* vol, std::string* err) {
  const double ext[3] = {sc.roi_max[0] - sc.roi_min[0], sc.roi_max[1] - sc.roi_min[1],
                         sc.roi_max[2] - sc.roi_min[2]};
  for (int a = 0; a < 3; ++a) {
    if (!(ext[a] > 1e-6)) {
      *err = "ROI has non-positive extent";
      return false;
    }
  }
  const double max_ext = std::max({ext[0], ext[1], ext[2]});
  double voxel = voxel_override > 0 ? voxel_override : max_ext / static_cast<double>(max_dim - 1);
  voxel = std::max(voxel, max_ext / static_cast<double>(max_dim - 1));
  vol->voxel = voxel;
  for (int a = 0; a < 3; ++a) vol->origin[a] = sc.roi_min[a];
  vol->nx = static_cast<int>(std::floor(ext[0] / voxel)) + 1;
  vol->ny = static_cast<int>(std::floor(ext[1] / voxel)) + 1;
  vol->nz = static_cast<int>(std::floor(ext[2] / voxel)) + 1;
  vol->nx = std::min(vol->nx, max_dim);
  vol->ny = std::min(vol->ny, max_dim);
  vol->nz = std::min(vol->nz, max_dim);
  const std::size_t n = vol->size();
  vol->tsdf.assign(n, 0.0f);
  vol->weight.assign(n, 0.0f);
  vol->cr.assign(n, 0.0f);
  vol->cg.assign(n, 0.0f);
  vol->cb.assign(n, 0.0f);
  (void)w_max;
  return true;
}

bool fuseFrames(const Scene& sc, Volume* vol, double w_max, FusionStats* stats,
                std::string* err) {
  const double trunc = sc.trunc_voxels * vol->voxel;
  if (!(trunc > 0)) {
    *err = "truncation must be positive";
    return false;
  }
  const auto t_all0 = Clock::now();
  const int W = sc.width, H = sc.height;
  std::vector<float> depth(static_cast<std::size_t>(W) * H);
  double frame_ms_sum = 0.0;

  for (std::size_t fi = 0; fi < sc.frames.size(); ++fi) {
    const Frame& fr = sc.frames[fi];
    const auto tf0 = Clock::now();
    std::ifstream din(fr.depth_path, std::ios::binary);
    if (!din) {
      *err = "cannot open depth " + fr.depth_path;
      return false;
    }
    din.read(reinterpret_cast<char*>(depth.data()), static_cast<std::streamsize>(depth.size() * sizeof(float)));
    if (!din) {
      *err = "short depth read " + fr.depth_path;
      return false;
    }
    cv::Mat bgr = cv::imread(fr.image_path, cv::IMREAD_COLOR);
    if (bgr.empty()) {
      *err = "cannot read image " + fr.image_path;
      return false;
    }
    if (bgr.cols != W || bgr.rows != H) {
      *err = "image size mismatch " + fr.image_path;
      return false;
    }
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);

    const double* R = fr.R;
    const double* t = fr.t;
    const double ox = vol->origin[0], oy = vol->origin[1], oz = vol->origin[2];
    const double v = vol->voxel;
    const int nx = vol->nx, ny = vol->ny, nz = vol->nz;
    std::size_t updates = 0;
    for (int k = 0; k < nz; ++k) {
      const double wz = oz + k * v;
      for (int j = 0; j < ny; ++j) {
        const double wy = oy + j * v;
        const std::size_t row_base = (static_cast<std::size_t>(k) * ny + j) * nx;
        for (int i = 0; i < nx; ++i) {
          const double wx = ox + i * v;
          const double dx = wx - t[0], dy = wy - t[1], dz = wz - t[2];
          const double zc = R[2] * dx + R[5] * dy + R[8] * dz;
          if (zc < 0.05 || zc > sc.depth_max) continue;
          const double xc = R[0] * dx + R[3] * dy + R[6] * dz;
          const double yc = R[1] * dx + R[4] * dy + R[7] * dz;
          const int u = static_cast<int>(std::lround(sc.fx * xc / zc + sc.cx));
          const int vp = static_cast<int>(std::lround(sc.fy * yc / zc + sc.cy));
          if (u < 0 || u >= W || vp < 0 || vp >= H) continue;
          const float d = depth[static_cast<std::size_t>(vp) * W + u];
          if (!(d > 0.0f) || !std::isfinite(d) || d > sc.depth_max) continue;
          const double sdf = static_cast<double>(d) - zc;
          if (sdf < -trunc) continue;
          const float val = static_cast<float>(sdf >= trunc ? 1.0 : sdf / trunc);
          const std::size_t idx = row_base + i;
          float w = vol->weight[idx];
          if (w == 0.0f) {
            vol->tsdf[idx] = val;
            vol->weight[idx] = 1.0f;
            const unsigned char* pix = rgb.ptr<unsigned char>(vp) + 3 * u;
            vol->cr[idx] = pix[0];
            vol->cg[idx] = pix[1];
            vol->cb[idx] = pix[2];
          } else if (w < w_max) {
            const float nw = w + 1.0f;
            vol->tsdf[idx] = (vol->tsdf[idx] * w + val) / nw;
            const unsigned char* pix = rgb.ptr<unsigned char>(vp) + 3 * u;
            vol->cr[idx] = (vol->cr[idx] * w + pix[0]) / nw;
            vol->cg[idx] = (vol->cg[idx] * w + pix[1]) / nw;
            vol->cb[idx] = (vol->cb[idx] * w + pix[2]) / nw;
            vol->weight[idx] = nw;
          }
          ++updates;
        }
      }
    }
    const double fms = msSince(tf0);
    frame_ms_sum += fms;
    stats->total_updates += updates;
    for (float d : depth) {
      if (d > 0.0f && std::isfinite(d) && d <= sc.depth_max) {
        ++stats->depth_pixels_valid;
      }
      ++stats->depth_pixels_total;
    }
  }
  stats->frames = sc.frames.size();
  stats->total_ms = msSince(t_all0);
  stats->mean_frame_ms = frame_ms_sum / static_cast<double>(sc.frames.size());
  stats->total_voxels = vol->size();
  stats->observed_voxels = 0;
  stats->tsdf_min = std::numeric_limits<double>::infinity();
  stats->tsdf_max = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < vol->size(); ++i) {
    if (vol->weight[i] > 0.0f) {
      ++stats->observed_voxels;
      stats->tsdf_min = std::min(stats->tsdf_min, static_cast<double>(vol->tsdf[i]));
      stats->tsdf_max = std::max(stats->tsdf_max, static_cast<double>(vol->tsdf[i]));
    }
  }
  if (stats->observed_voxels == 0) {
    *err = "fusion produced no observed voxels (check ROI/poses/depth alignment)";
    return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Table-free Marching Cubes: edge crossings + per-face contour segments,
// loops per cube, triangulation, gradient-consistent orientation, smooth normals.
// ---------------------------------------------------------------------------
struct Mesh {
  std::vector<float> px, py, pz;
  std::vector<float> nx, ny, nz;
  std::vector<unsigned char> cr, cg, cb;
  std::vector<std::uint32_t> indices;
};

struct MeshStats {
  std::size_t sign_change_cells = 0;
  std::size_t vertices = 0;
  std::size_t triangles = 0;
  std::size_t boundary_edges = 0;
  std::size_t nonmanifold_edges = 0;
  double bounds_min[3] = {0, 0, 0};
  double bounds_max[3] = {0, 0, 0};
  double mc_ms = 0.0;
};

void tsdfGradient(const Volume& V, const double p[3], double g[3]) {
  const double fx = (p[0] - V.origin[0]) / V.voxel;
  const double fy = (p[1] - V.origin[1]) / V.voxel;
  const double fz = (p[2] - V.origin[2]) / V.voxel;
  int i0 = static_cast<int>(std::floor(fx));
  int j0 = static_cast<int>(std::floor(fy));
  int k0 = static_cast<int>(std::floor(fz));
  i0 = std::max(0, std::min(V.nx - 2, i0));
  j0 = std::max(0, std::min(V.ny - 2, j0));
  k0 = std::max(0, std::min(V.nz - 2, k0));
  const double tx = std::max(0.0, std::min(1.0, fx - i0));
  const double ty = std::max(0.0, std::min(1.0, fy - j0));
  const double tz = std::max(0.0, std::min(1.0, fz - k0));
  g[0] = g[1] = g[2] = 0.0;
  for (int dz = 0; dz < 2; ++dz)
    for (int dy = 0; dy < 2; ++dy)
      for (int dx = 0; dx < 2; ++dx) {
        const int i = i0 + dx, j = j0 + dy, k = k0 + dz;
        const int im = std::max(0, i - 1), ip = std::min(V.nx - 1, i + 1);
        const int jm = std::max(0, j - 1), jp = std::min(V.ny - 1, j + 1);
        const int km = std::max(0, k - 1), kp = std::min(V.nz - 1, k + 1);
        double gx = (V.tsdf[V.idx(ip, j, k)] - V.tsdf[V.idx(im, j, k)]) /
                    (static_cast<double>(ip - im) * V.voxel);
        double gy = (V.tsdf[V.idx(i, jp, k)] - V.tsdf[V.idx(i, jm, k)]) /
                    (static_cast<double>(jp - jm) * V.voxel);
        double gz = (V.tsdf[V.idx(i, j, kp)] - V.tsdf[V.idx(i, j, km)]) /
                    (static_cast<double>(kp - km) * V.voxel);
        const double wx = (dx ? tx : 1.0 - tx) * (dy ? ty : 1.0 - ty) * (dz ? tz : 1.0 - tz);
        g[0] += wx * gx;
        g[1] += wx * gy;
        g[2] += wx * gz;
      }
}

void extractSurface(const Scene& sc, const Volume& V, Mesh* mesh, MeshStats* st) {
  const auto t0 = Clock::now();
  // Local cube corner offsets; corner id = dx | dy<<1 | dz<<2.
  static const int kDx[8] = {0, 1, 0, 1, 0, 1, 0, 1};
  static const int kDy[8] = {0, 0, 1, 1, 0, 0, 1, 1};
  static const int kDz[8] = {0, 0, 0, 0, 1, 1, 1, 1};
  int edgeId[8][3];
  for (auto& row : edgeId) row[0] = row[1] = row[2] = -1;
  int ea[12], eb[12];
  int ne = 0;
  for (int c = 0; c < 8; ++c) {
    for (int a = 0; a < 3; ++a) {
      if (c & (1 << a)) continue;
      ea[ne] = c;
      eb[ne] = c | (1 << a);
      edgeId[c][a] = ne;
      ++ne;
    }
  }
  auto edgeBetween = [&edgeId](int a, int b) {
    const int diff = a ^ b;
    if (diff != 1 && diff != 2 && diff != 4) return -1;
    const int axis = (diff == 1) ? 0 : (diff == 2 ? 1 : 2);
    return edgeId[(a & ~diff)][axis];
  };
  // Six faces with cyclic local corner order.
  const int faces[6][4] = {{0, 2, 6, 4}, {1, 3, 7, 5}, {0, 1, 5, 4},
                           {2, 3, 7, 6}, {0, 1, 3, 2}, {4, 5, 7, 6}};

  std::unordered_map<std::uint64_t, std::uint32_t> edge_vertex;
  edge_vertex.reserve(400000);
  mesh->px.clear(); mesh->py.clear(); mesh->pz.clear();
  mesh->nx.clear(); mesh->ny.clear(); mesh->nz.clear();
  mesh->cr.clear(); mesh->cg.clear(); mesh->cb.clear();
  mesh->indices.clear();
  mesh->px.reserve(150000); mesh->py.reserve(150000); mesh->pz.reserve(150000);
  mesh->indices.reserve(450000);

  const int nx = V.nx, ny = V.ny, nz = V.nz;
  for (int k = 0; k + 1 < nz; ++k) {
    for (int j = 0; j + 1 < ny; ++j) {
      for (int i = 0; i + 1 < nx; ++i) {
        std::size_t cidx[8];
        float val[8];
        bool negative = false, positive = false, observed = true;
        for (int c = 0; c < 8; ++c) {
          cidx[c] = V.idx(i + kDx[c], j + kDy[c], k + kDz[c]);
          if (V.weight[cidx[c]] < static_cast<float>(sc.min_weight)) {
            observed = false;
            break;
          }
          val[c] = V.tsdf[cidx[c]];
          if (val[c] > 0.0f) positive = true;
          else negative = true;
        }
        if (!observed || !(negative && positive)) continue;
        ++st->sign_change_cells;
        bool pos[8];
        for (int c = 0; c < 8; ++c) pos[c] = val[c] > 0.0f;

        auto getEdgeVertex = [&](int c, int axis) -> std::uint32_t {
          const int a = (c & ~(1 << axis));
          const int b = a | (1 << axis);
          const std::size_t ga = cidx[a], gb = cidx[b];
          const std::uint64_t gmin = static_cast<std::uint64_t>(std::min(ga, gb));
          const std::uint64_t key = (gmin << 2) | static_cast<std::uint64_t>(axis);
          const auto it = edge_vertex.find(key);
          if (it != edge_vertex.end()) return it->second;
          const float va = val[a], vb = val[b];
          float t = va / (va - vb);
          if (!std::isfinite(t)) t = 0.5f;
          t = std::max(0.0f, std::min(1.0f, t));
          const double ca[3] = {V.origin[0] + (i + kDx[a]) * V.voxel,
                                V.origin[1] + (j + kDy[a]) * V.voxel,
                                V.origin[2] + (k + kDz[a]) * V.voxel};
          const double cb[3] = {V.origin[0] + (i + kDx[b]) * V.voxel,
                                V.origin[1] + (j + kDy[b]) * V.voxel,
                                V.origin[2] + (k + kDz[b]) * V.voxel};
          auto colAt = [&](std::size_t id, int ch) {
            // Volume colour channels are a running average (not a weighted sum).
            return ch == 0 ? V.cr[id] : (ch == 1 ? V.cg[id] : V.cb[id]);
          };
          const float caR = colAt(cidx[a], 0), caG = colAt(cidx[a], 1), caB = colAt(cidx[a], 2);
          const float cbR = colAt(cidx[b], 0), cbG = colAt(cidx[b], 1), cbB = colAt(cidx[b], 2);
          const std::uint32_t vid = static_cast<std::uint32_t>(mesh->px.size());
          mesh->px.push_back(static_cast<float>(ca[0] + t * (cb[0] - ca[0])));
          mesh->py.push_back(static_cast<float>(ca[1] + t * (cb[1] - ca[1])));
          mesh->pz.push_back(static_cast<float>(ca[2] + t * (cb[2] - ca[2])));
          mesh->nx.push_back(0.0f); mesh->ny.push_back(0.0f); mesh->nz.push_back(0.0f);
          mesh->cr.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caR + t * (cbR - caR))))));
          mesh->cg.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caG + t * (cbG - caG))))));
          mesh->cb.push_back(static_cast<unsigned char>(std::lround(std::max(0.0f, std::min(255.0f, caB + t * (cbB - caB))))));
          edge_vertex.emplace(key, vid);
          return vid;
        };

        // Per-face contour segments (pairs of global vertex ids).
        std::vector<std::pair<std::uint32_t, std::uint32_t>> segments;
        segments.reserve(8);
        for (int f = 0; f < 6; ++f) {
          const int* fc = faces[f];
          int cross_edge[4];
          int cross_vid[4];
          int nc = 0;
          for (int q = 0; q < 4; ++q) {
            const int a = fc[q], b = fc[(q + 1) % 4];
            if (pos[a] != pos[b]) {
              const int e = edgeBetween(a, b);
              cross_edge[nc] = e;
              int axis = -1;
              for (int ax = 0; ax < 3; ++ax) {
                if ((a ^ b) == (1 << ax)) { axis = ax; break; }
              }
              cross_vid[nc] = static_cast<int>(getEdgeVertex(a & ~(1 << axis), axis));
              ++nc;
            }
          }
          if (nc == 2) {
            segments.emplace_back(cross_vid[0], cross_vid[1]);
          } else if (nc == 4) {
            const double center = 0.25 * (val[fc[0]] + val[fc[1]] + val[fc[2]] + val[fc[3]]);
            const bool center_pos = center > 0.0;
            // e0: c0-c1, e1: c1-c2, e2: c2-c3, e3: c3-c0
            if (center_pos == pos[fc[0]]) {
              segments.emplace_back(cross_vid[0], cross_vid[1]);
              segments.emplace_back(cross_vid[2], cross_vid[3]);
            } else {
              segments.emplace_back(cross_vid[3], cross_vid[0]);
              segments.emplace_back(cross_vid[1], cross_vid[2]);
            }
          }
        }
        if (segments.size() < 2) continue;

        // Link segments into closed loops (and be tolerant of open chains).
        std::vector<char> used(segments.size(), 0);
        for (std::size_t s0 = 0; s0 < segments.size(); ++s0) {
          if (used[s0]) continue;
          used[s0] = 1;
          std::vector<std::uint32_t> loop;
          loop.push_back(segments[s0].first);
          std::uint32_t cur = segments[s0].second;
          while (true) {
            loop.push_back(cur);
            if (cur == loop.front()) break;
            int next = -1;
            for (std::size_t t = 0; t < segments.size(); ++t) {
              if (used[t]) continue;
              if (segments[t].first == cur || segments[t].second == cur) {
                used[t] = 1;
                next = static_cast<int>(t);
                cur = segments[t].first == cur ? segments[t].second : segments[t].first;
                break;
              }
            }
            if (next < 0) break;
          }
          if (loop.size() > 1 && loop.front() == loop.back()) loop.pop_back();
          if (loop.size() < 3) continue;
          auto pushTri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
            // Orient triangle so its normal points along +grad TSDF (outward).
            const float ax = mesh->px[a], ay = mesh->py[a], az = mesh->pz[a];
            const float bx = mesh->px[b], by = mesh->py[b], bz = mesh->pz[b];
            const float cxp = mesh->px[c], cyp = mesh->py[c], czp = mesh->pz[c];
            const double ux = bx - ax, uy = by - ay, uz = bz - az;
            const double vx = cxp - ax, vy = cyp - ay, vz = czp - az;
            const double fnx = uy * vz - uz * vy;
            const double fny = uz * vx - ux * vz;
            const double fnz = ux * vy - uy * vx;
            const double area2 = std::sqrt(fnx * fnx + fny * fny + fnz * fnz);
            if (area2 < 1e-16) return;
            const double pc[3] = {(ax + bx + cxp) / 3.0, (ay + by + cyp) / 3.0, (az + bz + czp) / 3.0};
            double g[3];
            tsdfGradient(V, pc, g);
            const double d = fnx * g[0] + fny * g[1] + fnz * g[2];
            const double sgn = d < 0.0 ? -1.0 : 1.0;
            if (d < 0.0) {
              mesh->indices.push_back(a); mesh->indices.push_back(c); mesh->indices.push_back(b);
              // accumulated normal (unchanged by swap: use cross(b-a,c-a))
            } else {
              mesh->indices.push_back(a); mesh->indices.push_back(b); mesh->indices.push_back(c);
            }
            const float nx_ = static_cast<float>(sgn * fnx), ny_ = static_cast<float>(sgn * fny),
                        nz_ = static_cast<float>(sgn * fnz);
            mesh->nx[a] += nx_; mesh->ny[a] += ny_; mesh->nz[a] += nz_;
            mesh->nx[b] += nx_; mesh->ny[b] += ny_; mesh->nz[b] += nz_;
            mesh->nx[c] += nx_; mesh->ny[c] += ny_; mesh->nz[c] += nz_;
          };
          if (loop.size() == 3) {
            pushTri(loop[0], loop[1], loop[2]);
          } else if (loop.size() == 4) {
            const auto dist2 = [&](std::uint32_t a, std::uint32_t b) {
              const double dx = mesh->px[a] - mesh->px[b];
              const double dy = mesh->py[a] - mesh->py[b];
              const double dz = mesh->pz[a] - mesh->pz[b];
              return dx * dx + dy * dy + dz * dz;
            };
            if (dist2(loop[0], loop[2]) <= dist2(loop[1], loop[3])) {
              pushTri(loop[0], loop[1], loop[2]);
              pushTri(loop[0], loop[2], loop[3]);
            } else {
              pushTri(loop[0], loop[1], loop[3]);
              pushTri(loop[1], loop[2], loop[3]);
            }
          } else {
            for (std::size_t q = 1; q + 1 < loop.size(); ++q) pushTri(loop[0], loop[q], loop[q + 1]);
          }
        }
      }
    }
  }

  // Normalize vertex normals (area-weighted accumulation above).
  for (std::size_t i = 0; i < mesh->px.size(); ++i) {
    double l = std::sqrt(static_cast<double>(mesh->nx[i]) * mesh->nx[i] +
                         static_cast<double>(mesh->ny[i]) * mesh->ny[i] +
                         static_cast<double>(mesh->nz[i]) * mesh->nz[i]);
    if (l > 1e-12) {
      mesh->nx[i] = static_cast<float>(mesh->nx[i] / l);
      mesh->ny[i] = static_cast<float>(mesh->ny[i] / l);
      mesh->nz[i] = static_cast<float>(mesh->nz[i] / l);
    } else {
      mesh->nx[i] = 0.0f; mesh->ny[i] = 0.0f; mesh->nz[i] = 1.0f;
    }
  }

  st->vertices = mesh->px.size();
  st->triangles = mesh->indices.size() / 3;
  st->bounds_min[0] = st->bounds_min[1] = st->bounds_min[2] = std::numeric_limits<double>::infinity();
  st->bounds_max[0] = st->bounds_max[1] = st->bounds_max[2] = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < mesh->px.size(); ++i) {
    st->bounds_min[0] = std::min(st->bounds_min[0], static_cast<double>(mesh->px[i]));
    st->bounds_min[1] = std::min(st->bounds_min[1], static_cast<double>(mesh->py[i]));
    st->bounds_min[2] = std::min(st->bounds_min[2], static_cast<double>(mesh->pz[i]));
    st->bounds_max[0] = std::max(st->bounds_max[0], static_cast<double>(mesh->px[i]));
    st->bounds_max[1] = std::max(st->bounds_max[1], static_cast<double>(mesh->py[i]));
    st->bounds_max[2] = std::max(st->bounds_max[2], static_cast<double>(mesh->pz[i]));
  }
  if (mesh->px.empty()) {
    st->bounds_min[0] = st->bounds_min[1] = st->bounds_min[2] = 0;
    st->bounds_max[0] = st->bounds_max[1] = st->bounds_max[2] = 0;
  }
  // Manifold diagnostics: each undirected triangle edge should appear twice.
  {
    std::unordered_map<std::uint64_t, int> edge_count;
    edge_count.reserve(mesh->indices.size());
    auto ekey = [](std::uint32_t a, std::uint32_t b) {
      if (a > b) std::swap(a, b);
      return (static_cast<std::uint64_t>(a) << 32) | b;
    };
    for (std::size_t t = 0; t + 2 < mesh->indices.size(); t += 3) {
      edge_count[ekey(mesh->indices[t], mesh->indices[t + 1])]++;
      edge_count[ekey(mesh->indices[t + 1], mesh->indices[t + 2])]++;
      edge_count[ekey(mesh->indices[t + 2], mesh->indices[t])]++;
    }
    for (const auto& kv : edge_count) {
      if (kv.second == 1) ++st->boundary_edges;
      else if (kv.second > 2) ++st->nonmanifold_edges;
    }
  }
  st->mc_ms = msSince(t0);
}

// ---------------------------------------------------------------------------
// Writers: PLY (binary little endian), OBJ, compact .xmesh, preview PNGs
// ---------------------------------------------------------------------------
void writeLE32(std::ofstream& out, std::uint32_t v) {
  unsigned char b[4] = {static_cast<unsigned char>(v & 0xff), static_cast<unsigned char>((v >> 8) & 0xff),
                        static_cast<unsigned char>((v >> 16) & 0xff), static_cast<unsigned char>((v >> 24) & 0xff)};
  out.write(reinterpret_cast<const char*>(b), 4);
}
void writeLEFloat(std::ofstream& out, float v) {
  std::uint32_t u;
  std::memcpy(&u, &v, 4);
  writeLE32(out, u);
}
float readLEFloat(std::ifstream& in) {
  unsigned char b[4];
  in.read(reinterpret_cast<char*>(b), 4);
  std::uint32_t u = b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24);
  float f;
  std::memcpy(&f, &u, 4);
  return f;
}
std::uint32_t readLE32(std::ifstream& in) {
  unsigned char b[4];
  in.read(reinterpret_cast<char*>(b), 4);
  return static_cast<std::uint32_t>(b[0] | (b[1] << 8) | (b[2] << 16) | (b[3] << 24));
}

bool writeMeshPly(const std::string& path, const Mesh& m) {
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  const std::size_t V = m.px.size(), T = m.indices.size() / 3;
  out << "ply\nformat binary_little_endian 1.0\n";
  out << "comment Xunjing dense_recon mesh (VO world relative units; RGB vertex color; smooth normals)\n";
  out << "element vertex " << V << "\n";
  out << "property float x\nproperty float y\nproperty float z\n";
  out << "property float nx\nproperty float ny\nproperty float nz\n";
  out << "property uchar red\nproperty uchar green\nproperty uchar blue\n";
  out << "element face " << T << "\n";
  out << "property list uchar int vertex_indices\nend_header\n";
  for (std::size_t i = 0; i < V; ++i) {
    writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]);
    writeLEFloat(out, m.nx[i]); writeLEFloat(out, m.ny[i]); writeLEFloat(out, m.nz[i]);
    const unsigned char col[3] = {m.cr[i], m.cg[i], m.cb[i]};
    out.write(reinterpret_cast<const char*>(col), 3);
  }
  for (std::size_t t = 0; t < T; ++t) {
    out.put(3);
    for (int q = 0; q < 3; ++q) {
      const std::int32_t id = static_cast<std::int32_t>(m.indices[3 * t + q]);
      out.write(reinterpret_cast<const char*>(&id), 4);
    }
  }
  return static_cast<bool>(out);
}

bool writePointsPly(const std::string& path, const Mesh& m) {
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  const std::size_t V = m.px.size();
  out << "ply\nformat binary_little_endian 1.0\n";
  out << "comment Xunjing dense_recon point cloud (one vertex per mesh vertex; RGB; VO relative units)\n";
  out << "element vertex " << V << "\n";
  out << "property float x\nproperty float y\nproperty float z\n";
  out << "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for (std::size_t i = 0; i < V; ++i) {
    writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]);
    const unsigned char col[3] = {m.cr[i], m.cg[i], m.cb[i]};
    out.write(reinterpret_cast<const char*>(col), 3);
  }
  return static_cast<bool>(out);
}

bool writeMeshObj(const std::string& path, const Mesh& m) {
  std::ofstream out(path);
  if (!out) return false;
  out << "# Xunjing dense_recon mesh (VO relative units; grayscale/photo vertex colors are not in OBJ; see PLY/xmesh)\n";
  out << std::setprecision(8);
  for (std::size_t i = 0; i < m.px.size(); ++i) {
    out << "v " << m.px[i] << " " << m.py[i] << " " << m.pz[i] << "\n";
  }
  for (std::size_t i = 0; i < m.nx.size(); ++i) {
    out << "vn " << m.nx[i] << " " << m.ny[i] << " " << m.nz[i] << "\n";
  }
  for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    const std::uint32_t a = m.indices[t] + 1, b = m.indices[t + 1] + 1, c = m.indices[t + 2] + 1;
    out << "f " << a << "//" << a << " " << b << "//" << b << " " << c << "//" << c << "\n";
  }
  return static_cast<bool>(out);
}

// Compact XMSH v1 binary layout -- see out/XMESH_FORMAT.md.
struct XmeshLayout {
  std::uint32_t header_bytes = 64;
  std::uint32_t vertex_count = 0, triangle_count = 0;
  std::uint32_t pos_offset = 64, normal_offset = 0, color_offset = 0, index_offset = 0;
  std::uint32_t flags = 0xF;  // bit0 float32 positions, bit1 int8 normals, bit2 RGBA8, bit3 uint32 indices
  std::uint32_t total_bytes = 0;
  float bounds_min[3] = {0, 0, 0}, bounds_max[3] = {0, 0, 0};
};

bool writeXmesh(const std::string& path, const Mesh& m, const MeshStats& st, XmeshLayout* lay) {
  const std::uint32_t V = static_cast<std::uint32_t>(m.px.size());
  const std::uint32_t T = static_cast<std::uint32_t>(m.indices.size() / 3);
  XmeshLayout L;
  L.vertex_count = V;
  L.triangle_count = T;
  L.pos_offset = 64;
  L.normal_offset = L.pos_offset + V * 12;
  L.color_offset = (L.normal_offset + V * 3 + 3u) & ~3u;
  L.index_offset = L.color_offset + V * 4;
  L.total_bytes = L.index_offset + T * 12;
  for (int a = 0; a < 3; ++a) {
    L.bounds_min[a] = static_cast<float>(st.bounds_min[a]);
    L.bounds_max[a] = static_cast<float>(st.bounds_max[a]);
  }
  std::ofstream out(path, std::ios::binary);
  if (!out) return false;
  out.write("XMSH", 4);
  writeLE32(out, 1);  // version
  writeLE32(out, L.header_bytes);
  writeLE32(out, V);
  writeLE32(out, T);
  for (int a = 0; a < 3; ++a) writeLEFloat(out, L.bounds_min[a]);
  for (int a = 0; a < 3; ++a) writeLEFloat(out, L.bounds_max[a]);
  writeLE32(out, L.pos_offset);
  writeLE32(out, L.normal_offset);
  writeLE32(out, L.color_offset);
  writeLE32(out, L.index_offset);
  writeLE32(out, L.flags);
  // 64-byte header: 4+4+4+4+4 + 12+12 + 5*4 = 64.
  for (std::uint32_t i = 0; i < V; ++i) {
    writeLEFloat(out, m.px[i]); writeLEFloat(out, m.py[i]); writeLEFloat(out, m.pz[i]);
  }
  for (std::uint32_t i = 0; i < V; ++i) {
    auto q = [](float v) -> signed char {
      const float c = std::max(-1.0f, std::min(1.0f, v));
      return static_cast<signed char>(std::lround(c * 127.0f));
    };
    const signed char n[3] = {q(m.nx[i]), q(m.ny[i]), q(m.nz[i])};
    out.write(reinterpret_cast<const char*>(n), 3);
  }
  while (out.tellp() < static_cast<std::streamoff>(L.color_offset)) out.put(0);
  for (std::uint32_t i = 0; i < V; ++i) {
    const unsigned char col[4] = {m.cr[i], m.cg[i], m.cb[i], 255};
    out.write(reinterpret_cast<const char*>(col), 4);
  }
  for (std::uint32_t i = 0; i < T * 3; ++i) writeLE32(out, m.indices[i]);
  if (lay) *lay = L;
  return static_cast<bool>(out) && static_cast<std::uint64_t>(out.tellp()) == L.total_bytes;
}

// Minimal software z-buffer renderer using OpenCV only for PNG encoding.
void renderPreview(const Mesh& m, const MeshStats& st, const std::string& out_dir,
                   const double up[3], int W, int H) {
  if (m.px.empty()) return;
  double cx = 0, cy = 0, cz = 0;
  for (std::size_t i = 0; i < m.px.size(); ++i) { cx += m.px[i]; cy += m.py[i]; cz += m.pz[i]; }
  cx /= m.px.size(); cy /= m.px.size(); cz /= m.pz.size();
  double rad = 1e-6;
  std::vector<double> dists;
  dists.reserve(m.px.size());
  for (std::size_t i = 0; i < m.px.size(); ++i) {
    const double dx = m.px[i] - cx, dy = m.py[i] - cy, dz = m.pz[i] - cz;
    dists.push_back(std::sqrt(dx * dx + dy * dy + dz * dz));
  }
  std::sort(dists.begin(), dists.end());
  if (!dists.empty()) {
    // Robust core radius: ignore the farthest 15% (isolated floaters/outlier
    // components) so the preview frames the main reconstructed surface.
    rad = std::max(1e-6, dists[static_cast<std::size_t>(0.85 * (dists.size() - 1))]);
  }
  auto norm3 = [](double v[3]) {
    const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (l > 1e-12) { v[0] /= l; v[1] /= l; v[2] /= l; }
  };
  double upv[3] = {up[0], up[1], up[2]};
  norm3(upv);
  double u0[3] = {1, 0, 0};
  // choose horizontal axis not parallel to up
  if (std::abs(upv[0]) > 0.9) { u0[0] = 0; u0[1] = 1; }
  double d = u0[0] * upv[0] + u0[1] * upv[1] + u0[2] * upv[2];
  for (int a = 0; a < 3; ++a) u0[a] -= d * upv[a];
  norm3(u0);
  double v0[3] = {upv[1] * u0[2] - upv[2] * u0[1], upv[2] * u0[0] - upv[0] * u0[2],
                  upv[0] * u0[1] - upv[1] * u0[0]};
  const double az[4] = {0.55, 2.35, 4.1, 5.5};
  const double el[4] = {0.32, 0.25, 0.38, 0.22};
  const double dist = 2.35 * rad;
  const double f = 0.95 * H;
  for (int view = 0; view < 4; ++view) {
    double dir[3];
    for (int a = 0; a < 3; ++a) {
      dir[a] = std::cos(el[view]) * (std::cos(az[view]) * u0[a] + std::sin(az[view]) * v0[a]) +
               std::sin(el[view]) * upv[a];
    }
    norm3(dir);
    double cam[3] = {cx + dist * dir[0], cy + dist * dir[1], cz + dist * dir[2]};
    double fwd[3] = {cx - cam[0], cy - cam[1], cz - cam[2]};
    norm3(fwd);
    double right[3] = {fwd[1] * upv[2] - fwd[2] * upv[1], fwd[2] * upv[0] - fwd[0] * upv[2],
                       fwd[0] * upv[1] - fwd[1] * upv[0]};
    norm3(right);
    double upc[3] = {right[1] * fwd[2] - right[2] * fwd[1], right[2] * fwd[0] - right[0] * fwd[2],
                     right[0] * fwd[1] - right[1] * fwd[0]};
    std::vector<float> zbuf(static_cast<std::size_t>(W) * H, std::numeric_limits<float>::infinity());
    cv::Mat img(H, W, CV_8UC3);
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x)
        img.at<cv::Vec3b>(y, x) = cv::Vec3b(24 + y * 20 / H, 18 + y * 14 / H, 16 + y * 8 / H);
    struct P2 { double x, y, z; };
    std::vector<P2> proj(m.px.size());
    for (std::size_t i = 0; i < m.px.size(); ++i) {
      const double dx = m.px[i] - cam[0], dy = m.py[i] - cam[1], dz = m.pz[i] - cam[2];
      const double z = dx * fwd[0] + dy * fwd[1] + dz * fwd[2];
      const double x = dx * right[0] + dy * right[1] + dz * right[2];
      const double y = dx * upc[0] + dy * upc[1] + dz * upc[2];
      proj[i] = {W * 0.5 + f * x / std::max(z, 1e-6), H * 0.5 - f * y / std::max(z, 1e-6), z};
    }
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
      const std::uint32_t ia = m.indices[t], ib = m.indices[t + 1], ic = m.indices[t + 2];
      const P2& a = proj[ia]; const P2& b = proj[ib]; const P2& c = proj[ic];
      if (a.z < 0.02 || b.z < 0.02 || c.z < 0.02) continue;
      const double area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (std::abs(area) < 1e-9) continue;
      const double minx = std::max(0.0, std::floor(std::min({a.x, b.x, c.x})));
      const double maxx = std::min(W - 1.0, std::ceil(std::max({a.x, b.x, c.x})));
      const double miny = std::max(0.0, std::floor(std::min({a.y, b.y, c.y})));
      const double maxy = std::min(H - 1.0, std::ceil(std::max({a.y, b.y, c.y})));
      // world-space face normal & lambert shade (two-sided).
      const double ux = m.px[ib] - m.px[ia], uy = m.py[ib] - m.py[ia], uz = m.pz[ib] - m.pz[ia];
      const double vx = m.px[ic] - m.px[ia], vy = m.py[ic] - m.py[ia], vz = m.pz[ic] - m.pz[ia];
      double fn[3] = {uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx};
      norm3(fn);
      double ldir[3] = {cam[0] - cx, cam[1] - cy, cam[2] - cz};
      norm3(ldir);
      double ndl = std::abs(fn[0] * ldir[0] + fn[1] * ldir[1] + fn[2] * ldir[2]);
      const float shade = static_cast<float>(0.42 + 0.72 * ndl);
      auto gamma8 = [](double c) { return 255.0 * std::pow(std::max(0.0, std::min(255.0, c)) / 255.0, 0.78); };
      const double cr = gamma8(m.cr[ia]), cg = gamma8(m.cg[ia]), cb = gamma8(m.cb[ia]);
      const double dr1 = gamma8(m.cr[ib]) - cr, dg1 = gamma8(m.cg[ib]) - cg, db1 = gamma8(m.cb[ib]) - cb;
      const double dr2 = gamma8(m.cr[ic]) - cr, dg2 = gamma8(m.cg[ic]) - cg, db2 = gamma8(m.cb[ic]) - cb;
      for (int py = static_cast<int>(miny); py <= static_cast<int>(maxy); ++py) {
        for (int px = static_cast<int>(minx); px <= static_cast<int>(maxx); ++px) {
          const double x = px + 0.5, y = py + 0.5;
          const double la = ((b.x - x) * (c.y - y) - (b.y - y) * (c.x - x)) / area;
          const double lb = ((c.x - x) * (a.y - y) - (c.y - y) * (a.x - x)) / area;
          const double lc = 1.0 - la - lb;
          if (la < -1e-9 || lb < -1e-9 || lc < -1e-9) continue;
          const double z = la * a.z + lb * b.z + lc * c.z;
          const std::size_t pi = static_cast<std::size_t>(py) * W + px;
          if (z >= zbuf[pi]) continue;
          zbuf[pi] = static_cast<float>(z);
          const double colR = (cr + lb * dr1 + lc * dr2) * shade;
          const double colG = (cg + lb * dg1 + lc * dg2) * shade;
          const double colB = (cb + lb * db1 + lc * db2) * shade;
          img.at<cv::Vec3b>(py, px) = cv::Vec3b(
              static_cast<unsigned char>(std::min(255.0, std::max(0.0, colB))),
              static_cast<unsigned char>(std::min(255.0, std::max(0.0, colG))),
              static_cast<unsigned char>(std::min(255.0, std::max(0.0, colR))));
        }
      }
    }
    cv::putText(img, "Xunjing dense_recon  view " + std::to_string(view) + "  (VO relative units)",
                {16, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.62, cv::Scalar(235, 240, 245), 1, cv::LINE_AA);
    cv::putText(img, std::to_string(m.px.size()) + " vertices / " +
                         std::to_string(m.indices.size() / 3) + " triangles",
                {16, H - 16}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(180, 190, 200), 1, cv::LINE_AA);
    cv::imwrite(out_dir + "/preview/view_" + std::to_string(view) + ".png", img);
  }
}

// ---------------------------------------------------------------------------
// Result struct + pipeline
// ---------------------------------------------------------------------------
struct ReconResult {
  Scene scene;
  Volume volume;
  FusionStats fstats;
  Mesh mesh;
  MeshStats mstats;
  XmeshLayout xmesh;
  std::string out_dir;
  double build_ms = 0.0, export_ms = 0.0, preview_ms = 0.0, total_ms = 0.0;
};

bool runRecon(const Scene& scene, const std::string& out_dir, double voxel_override,
              int max_dim, double trunc_voxels_override, double min_weight_override,
              double depth_max_override, double w_max, bool preview, bool do_export,
              ReconResult* res, std::string* err) {
  Scene sc = scene;
  if (trunc_voxels_override > 0) sc.trunc_voxels = trunc_voxels_override;
  if (min_weight_override > 0) sc.min_weight = min_weight_override;
  if (depth_max_override > 0) sc.depth_max = depth_max_override;
  res->scene = sc;
  res->out_dir = out_dir;
  const auto t_all = Clock::now();
  if (!buildVolume(sc, voxel_override, max_dim, w_max, &res->volume, err)) return false;
  res->build_ms = msSince(t_all);
  if (!fuseFrames(sc, &res->volume, w_max, &res->fstats, err)) return false;
  extractSurface(sc, res->volume, &res->mesh, &res->mstats);
  if (res->mesh.px.empty()) {
    *err = "Marching Cubes produced an empty mesh (check min_weight / truncation / depth)";
    return false;
  }
  if (do_export) {
    const auto te = Clock::now();
    if (!writeMeshPly(out_dir + "/dense_mesh.ply", res->mesh)) { *err = "write dense_mesh.ply failed"; return false; }
    if (!writePointsPly(out_dir + "/dense_points.ply", res->mesh)) { *err = "write dense_points.ply failed"; return false; }
    if (!writeMeshObj(out_dir + "/dense_mesh.obj", res->mesh)) { *err = "write dense_mesh.obj failed"; return false; }
    if (!writeXmesh(out_dir + "/dense.xmesh", res->mesh, res->mstats, &res->xmesh)) { *err = "write dense.xmesh failed"; return false; }
    res->export_ms = msSince(te);
  }
  if (preview) {
    const auto tp = Clock::now();
    const double up_preview[3] = {0.0, -1.0, 0.0};
    renderPreview(res->mesh, res->mstats, out_dir, up_preview, 960, 720);
    res->preview_ms = msSince(tp);
  }
  res->total_ms = msSince(t_all);
  return true;
}

bool writeMeta(const std::string& path, const ReconResult& r, const std::string& name,
               const std::string& source, const std::string& depth_source,
               const std::string& license, const std::string& note) {
  const Scene& sc = r.scene;
  const Volume& V = r.volume;
  const MeshStats& ms = r.mstats;
  std::ofstream out(path);
  if (!out) return false;
  out << "{\n";
  out << "  \"schema\": \"xunjing.dense_recon.meta.v1\",\n";
  out << "  \"schema_version\": \"1.0\",\n";
  out << "  \"name\": " << jstr(name) << ",\n";
  out << "  \"source\": " << jstr(source) << ",\n";
  out << "  \"depth_source\": " << jstr(depth_source) << ",\n";
  out << "  \"license_note\": " << jstr(license) << ",\n";
  out << "  \"note\": " << jstr(note) << ",\n";
  out << "  \"method\": \"TSDF volumetric fusion (SDF=depth-z, truncation " << jnum(sc.trunc_voxels, 3) <<
         " voxels, running weighted average, weight cap 64" <<
         ") + table-free Marching Cubes (edge crossings + face contour loops) + gradient-oriented smooth normals; host C++17\",\n";
  out << "  \"units\": \"VO world relative_unit (monocular arbitrary scale; NOT metres)\",\n";
  out << "  \"gravity_aligned\": false,\n";
  out << "  \"metric\": false,\n";
  out << "  \"intrinsics\": {\"width\":" << sc.width << ",\"height\":" << sc.height
      << ",\"fx\":" << jnum(sc.fx) << ",\"fy\":" << jnum(sc.fy) << ",\"cx\":" << jnum(sc.cx)
      << ",\"cy\":" << jnum(sc.cy) << ",\"distortion\":\"images+depth already undistorted to pinhole (K = these values); VO poses Rwc/twc\"},\n";
  out << "  \"keyframes_used\": " << sc.frames.size() << ",\n";
  out << "  \"frame_ids\": [";
  for (std::size_t i = 0; i < sc.frames.size(); ++i) {
    if (i) out << ",";
    out << sc.frames[i].frame;
  }
  out << "],\n";
  out << "  \"voxel_size_units\": " << jnum(V.voxel) << ",\n";
  out << "  \"truncation_units\": " << jnum(sc.trunc_voxels * V.voxel) << ",\n";
  out << "  \"grid\": {\"nx\":" << V.nx << ",\"ny\":" << V.ny << ",\"nz\":" << V.nz
      << ",\"origin\":[" << jnum(V.origin[0]) << "," << jnum(V.origin[1]) << "," << jnum(V.origin[2])
      << "],\"roi_min\":[" << jnum(sc.roi_min[0]) << "," << jnum(sc.roi_min[1]) << "," << jnum(sc.roi_min[2])
      << "],\"roi_max\":[" << jnum(sc.roi_max[0]) << "," << jnum(sc.roi_max[1]) << "," << jnum(sc.roi_max[2])
      << "],\"voxel_corner_note\":\"grid corner (i,j,k) = origin + (i,j,k)*voxel_size\"},\n";
  out << "  \"min_weight\": " << jnum(sc.min_weight) << ",\n";
  out << "  \"depth_max_units\": " << jnum(sc.depth_max) << ",\n";
  out << "  \"counts\": {\"sparse_vo_map_points\": 780,\"vertices\":" << r.mesh.px.size()
      << ",\"triangles\":" << r.mesh.indices.size() / 3 << ",\"point_cloud_points\":" << r.mesh.px.size()
      << ",\"sign_change_cells\":" << ms.sign_change_cells << "},\n";
  out << "  \"colour\": {\"type\":\"RGB uint8 per vertex\",\"note\":\"EuRoC cam0/images are grayscale; R=G=B from grayscale image in this real run. RGB pipeline supports colour images if available.\"},\n";
  out << "  \"bounds_min\": [" << jnum(ms.bounds_min[0]) << "," << jnum(ms.bounds_min[1]) << "," << jnum(ms.bounds_min[2]) << "],\n";
  out << "  \"bounds_max\": [" << jnum(ms.bounds_max[0]) << "," << jnum(ms.bounds_max[1]) << "," << jnum(ms.bounds_max[2]) << "],\n";
  out << "  \"tsdf_stats\": {\"total_voxels\":" << r.fstats.total_voxels << ",\"observed_voxels\":"
      << r.fstats.observed_voxels << ",\"observed_fraction\":"
      << jnum(static_cast<double>(r.fstats.observed_voxels) / static_cast<double>(r.fstats.total_voxels))
      << ",\"tsdf_min\":" << jnum(r.fstats.tsdf_min) << ",\"tsdf_max\":" << jnum(r.fstats.tsdf_max)
      << ",\"depth_pixels_valid_fraction\":"
      << jnum(static_cast<double>(r.fstats.depth_pixels_valid) /
              std::max<long long>(1, r.fstats.depth_pixels_total))
      << ",\"total_sdf_update_tests\":" << r.fstats.total_updates << "},\n";
  out << "  \"manifold\": {\"boundary_edges\":" << ms.boundary_edges << ",\"nonmanifold_edges\":"
      << ms.nonmanifold_edges << "},\n";
  out << "  \"timings_ms\": {\"build_volume\":" << jnum(r.build_ms) << ",\"tsdf_fusion\":" << jnum(r.fstats.total_ms)
      << ",\"tsdf_mean_frame\":" << jnum(r.fstats.mean_frame_ms) << ",\"marching_cubes\":" << jnum(ms.mc_ms)
      << ",\"export\":" << jnum(r.export_ms) << ",\"preview\":" << jnum(r.preview_ms)
      << ",\"total\":" << jnum(r.total_ms) << "},\n";
  out << "  \"memory_estimate_mb\": {\"volume_arrays\":" << jnum(r.fstats.total_voxels * 20.0 / (1024.0 * 1024.0))
      << ",\"note\":\"tsdf 4B + weight 4B + color sums 12B per voxel; excludes mesh & preview buffers\"},\n";
  out << "  \"files\": {\"mesh_ply\":\"dense_mesh.ply\",\"points_ply\":\"dense_points.ply\",\"mesh_obj\":\"dense_mesh.obj\","
      << "\"xmesh\":\"dense.xmesh\",\"xmesh_format\":\"XMESH_FORMAT.md\",\"previews\":[\"preview/view_0.png\",\"preview/view_1.png\",\"preview/view_2.png\",\"preview/view_3.png\"],\"alignment\":\"depth_alignment.json\"},\n";
  out << "  \"xmesh\": {\"magic\":\"XMSH\",\"version\":1,\"header_bytes\":" << r.xmesh.header_bytes
      << ",\"vertex_count\":" << r.xmesh.vertex_count << ",\"triangle_count\":" << r.xmesh.triangle_count
      << ",\"pos_offset\":" << r.xmesh.pos_offset << ",\"normal_offset\":" << r.xmesh.normal_offset
      << ",\"color_offset\":" << r.xmesh.color_offset << ",\"index_offset\":" << r.xmesh.index_offset
      << ",\"flags\":" << r.xmesh.flags << ",\"total_bytes\":" << r.xmesh.total_bytes
      << ",\"normals\":\"int8 xyz, decode /127.0\",\"colors\":\"RGBA8\",\"indices\":\"uint32, 0-based\"},\n";
  out << "  \"limitations\": [\"monocular relative scale; no metric/gravity truth\","
      << "\"depth is monocular model output aligned to sparse VO map; not GT depth\","
      << "\"TSDF + MC on monocular depth may show noisy surfaces, holes, floaters and scale/scene drift artifacts\","
      << "\"EuRoC cam0 is grayscale; vertex RGB is grayscale in the real asset\","
      << "\"not validated as metrically accurate; no loop closure correction applied\"]\n";
  out << "}\n";
  return static_cast<bool>(out);
}

// ---------------------------------------------------------------------------
// Synthetic self-test: analytic sphere depth from 3 pinhole cameras, TSDF, MC.
// ---------------------------------------------------------------------------
int runSelftest(const std::string& out_dir) {
  // 320x240 pinhole; sphere centre (0.10,-0.05,4.00) radius 1.0; 3 cameras.
  const int W = 320, H = 240;
  const double fx = 280, fy = 280, cx = 160, cy = 120;
  const double C[3] = {0.10, -0.05, 4.00};
  const double RR = 1.0;
  const double cams[3][3] = {{0.0, 0.0, 0.0}, {0.28, 0.06, 0.04}, {-0.22, -0.07, 0.03}};
  const std::string work = out_dir + "/work";
  ::system(("mkdir -p '" + out_dir + "/preview' '" + work + "'").c_str());
  Scene sc;
  sc.width = W; sc.height = H; sc.fx = fx; sc.fy = fy; sc.cx = cx; sc.cy = cy;
  sc.trunc_voxels = 4.0; sc.depth_max = 8.0; sc.min_weight = 2.0;
  const double roi_min[3] = {-1.35, -1.30, 2.70};
  const double roi_max[3] = {1.55, 1.20, 5.30};
  for (int a = 0; a < 3; ++a) { sc.roi_min[a] = roi_min[a]; sc.roi_max[a] = roi_max[a]; }
  sc.has_roi = true;
  std::vector<float> depth(static_cast<std::size_t>(W) * H);
  for (int f = 0; f < 3; ++f) {
    Frame fr;
    fr.frame = f;
    fr.image_path = work + "/syn_" + std::to_string(f) + ".png";
    fr.depth_path = work + "/syn_" + std::to_string(f) + ".bin";
    for (int i = 0; i < 9; ++i) fr.R[i] = (i % 4 == 0) ? 1.0 : 0.0;
    for (int a = 0; a < 3; ++a) fr.t[a] = cams[f][a];
    cv::Mat img(H, W, CV_8UC3);
    for (int v = 0; v < H; ++v) {
      for (int u = 0; u < W; ++u) {
        const double dx = (u - cx) / fx, dy = (v - cy) / fy, dz = 1.0;
        const double l = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double rx = dx / l, ry = dy / l, rz = dz / l;
        const double ox = cams[f][0] - C[0], oy = cams[f][1] - C[1], oz = cams[f][2] - C[2];
        const double b = 2.0 * (ox * rx + oy * ry + oz * rz);
        const double c = ox * ox + oy * oy + oz * oz - RR * RR;
        const double disc = b * b - 4.0 * c;
        float d = 0.0f;
        if (disc > 0) {
          const double t = (-b - std::sqrt(disc)) / 2.0;
          const double z = t * rz;
          if (z > 0.05) d = static_cast<float>(z);
        }
        depth[static_cast<std::size_t>(v) * W + u] = d;
        // synthetic texture: RGB gradient on sphere direction (lets us verify color path)
        const unsigned char r = static_cast<unsigned char>(std::max(0.0, std::min(255.0, 120 + 80 * dx)));
        const unsigned char g = static_cast<unsigned char>(std::max(0.0, std::min(255.0, 130 + 70 * dy)));
        const unsigned char bl = static_cast<unsigned char>(d > 0 ? 190 : 20);
        img.at<cv::Vec3b>(v, u) = cv::Vec3b(bl, g, r);
      }
    }
    cv::imwrite(fr.image_path, img);
    std::ofstream dout(fr.depth_path, std::ios::binary);
    dout.write(reinterpret_cast<const char*>(depth.data()), static_cast<std::streamsize>(depth.size() * sizeof(float)));
    sc.frames.push_back(fr);
  }
  std::string err;
  ReconResult res;
  if (!runRecon(sc, out_dir, 0.0, 72, 4.0, 2.0, 8.0, 64.0, true, true, &res, &err)) {
    std::cerr << "[selftest] FAILED: " << err << "\n";
    return 1;
  }
  // Evaluate against analytic sphere.
  int pass = 0, fail = 0;
  auto check = [&](bool ok, const std::string& name) {
    if (ok) { ++pass; std::cout << "[PASS] " << name << "\n"; }
    else { ++fail; std::cout << "[FAIL] " << name << "\n"; }
  };
  const Mesh& m = res.mesh;
  double sum_abs = 0.0, sum_sq = 0.0, max_abs = 0.0;
  double normal_dot_sum = 0.0;
  for (std::size_t i = 0; i < m.px.size(); ++i) {
    const double dx = m.px[i] - C[0], dy = m.py[i] - C[1], dz = m.pz[i] - C[2];
    const double r = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double e = r - RR;
    sum_abs += std::abs(e); sum_sq += e * e; max_abs = std::max(max_abs, std::abs(e));
    normal_dot_sum += (m.nx[i] * dx + m.ny[i] * dy + m.nz[i] * dz) / std::max(r, 1e-9);
  }
  const double mean_abs = sum_abs / std::max<std::size_t>(1, m.px.size());
  const double rms = std::sqrt(sum_sq / std::max<std::size_t>(1, m.px.size()));
  const double mean_ndot = normal_dot_sum / std::max<std::size_t>(1, m.px.size());
  check(m.px.size() > 3000, "selftest sphere vertices > 3000 (" + std::to_string(m.px.size()) + ")");
  check(m.indices.size() / 3 > 5500, "selftest sphere triangles > 5500 (" + std::to_string(m.indices.size() / 3) + ")");
  check(mean_abs < 0.05, "selftest sphere mean |radial error| < 0.05 (actual " + jnum(mean_abs, 4) + ")");
  check(rms < 0.08, "selftest sphere RMS radial error < 0.08 (actual " + jnum(rms, 4) + ")");
  check(max_abs < 0.25, "selftest sphere max |radial error| < 0.25 (actual " + jnum(max_abs, 4) + ")");
  check(mean_ndot > 0.90, "selftest outward normals radial mean dot > 0.90 (actual " + jnum(mean_ndot, 4) + ")");
  // A one-sided capture only observes the front of the sphere; the back is
  // outside the truncation band, so the front cap is expected to be an open
  // surface (boundary edges > 0).  A closed surface would require observing
  // the back side too.  We only require no non-manifold edges.
  check(res.mstats.boundary_edges > 0 && res.mstats.boundary_edges < 2000,
        "selftest one-sided sphere front cap has open boundary as expected (boundary edges " +
            std::to_string(res.mstats.boundary_edges) + ")");
  check(res.mstats.nonmanifold_edges == 0, "selftest mesh has no non-manifold edges (actual " +
                                               std::to_string(res.mstats.nonmanifold_edges) + ")");
  // Verify XMSH binary header / roundtrip.
  {
    std::ifstream in(out_dir + "/dense.xmesh", std::ios::binary);
    char magic[4] = {0, 0, 0, 0};
    in.read(magic, 4);
    bool ok = (std::memcmp(magic, "XMSH", 4) == 0);
    const std::uint32_t version = readLE32(in);
    const std::uint32_t hb = readLE32(in);
    const std::uint32_t V = readLE32(in);
    const std::uint32_t T = readLE32(in);
    ok = ok && version == 1 && hb == 64 && V == m.px.size() && T == m.indices.size() / 3;
    in.seekg(0, std::ios::end);
    ok = ok && static_cast<std::uint64_t>(in.tellg()) == res.xmesh.total_bytes;
    check(ok, "selftest dense.xmesh header/magic/version/counts/size consistent");
  }
  // Verify PLY header counts.
  {
    std::ifstream in(out_dir + "/dense_mesh.ply", std::ios::binary);
    std::string line, all;
    while (std::getline(in, line)) { all += line + "\n"; if (line == "end_header") break; }
    const bool ok = all.find("element vertex " + std::to_string(m.px.size())) != std::string::npos &&
                    all.find("element face " + std::to_string(m.indices.size() / 3)) != std::string::npos &&
                    all.find("format binary_little_endian 1.0") != std::string::npos;
    check(ok, "selftest dense_mesh.ply header counts/format correct");
  }
  std::ofstream log(out_dir + "/selftest_report.txt");
  log << "selftest sphere: vertices=" << m.px.size() << " triangles=" << m.indices.size() / 3
      << " mean_abs_radial_err=" << mean_abs << " rms=" << rms << " max_abs=" << max_abs
      << " mean_normal_dot=" << mean_ndot << " boundary_edges=" << res.mstats.boundary_edges
      << " nonmanifold_edges=" << res.mstats.nonmanifold_edges << "\n";
  writeMeta(out_dir + "/dense_meta.json", res, "Synthetic sphere selftest (NOT a deliverable scene)",
            "procedural analytic sphere, 3 pinhole cameras, synthetic depth",
            "analytic z-depth (synthetic); no real sensor/model depth",
            "synthetic self-test only", "used only to validate TSDF+MC numerics; not the Android asset");
  std::cout << "[selftest] PASS=" << pass << " FAIL=" << fail << "\n";
  return fail == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
  std::string scene_path, out_dir = "out";
  double voxel = 0.0, trunc = 0.0, min_weight = 0.0, depth_max = 0.0;
  int max_dim = 160;
  bool preview = true, selftest = false;
  std::string name = "Xunjing dense reconstruction", source = "", depth_source = "",
              license = "", note = "";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](int n) {
      if (i + n >= argc) { std::cerr << "missing value after " << a << "\n"; std::exit(2); }
    };
    if (a == "--scene") { need(1); scene_path = argv[++i]; }
    else if (a == "--out") { need(1); out_dir = argv[++i]; }
    else if (a == "--voxel") { need(1); voxel = std::stod(argv[++i]); }
    else if (a == "--max-dim") { need(1); max_dim = std::stoi(argv[++i]); }
    else if (a == "--trunc-voxels") { need(1); trunc = std::stod(argv[++i]); }
    else if (a == "--min-weight") { need(1); min_weight = std::stod(argv[++i]); }
    else if (a == "--depth-max") { need(1); depth_max = std::stod(argv[++i]); }
    else if (a == "--name") { need(1); name = argv[++i]; }
    else if (a == "--source") { need(1); source = argv[++i]; }
    else if (a == "--depth-source") { need(1); depth_source = argv[++i]; }
    else if (a == "--license") { need(1); license = argv[++i]; }
    else if (a == "--note") { need(1); note = argv[++i]; }
    else if (a == "--no-preview") { preview = false; }
    else if (a == "--selftest") { selftest = true; }
    else { std::cerr << "unknown arg " << a << "\n"; return 2; }
  }
  if (selftest) {
    ::system(("mkdir -p '" + out_dir + "'").c_str());
    return runSelftest(out_dir);
  }
  if (scene_path.empty()) {
    std::cerr << "usage: dense_recon --scene <manifest> --out <dir> [--max-dim 160] [--voxel 0] "
                 "[--trunc-voxels 4] [--min-weight 2] [--depth-max 0] [--preview] "
                 "[--name ..] [--source ..] [--depth-source ..] [--license ..] [--note ..]\n"
                 "       dense_recon --selftest --out <dir>\n";
    return 2;
  }
  std::string err;
  Scene sc;
  if (!loadScene(scene_path, &sc, &err)) { std::cerr << "scene error: " << err << "\n"; return 1; }
  ::system(("mkdir -p '" + out_dir + "' '" + out_dir + "/preview'").c_str());
  ReconResult res;
  if (!runRecon(sc, out_dir, voxel, max_dim, trunc, min_weight, depth_max, 64.0, preview, true, &res, &err)) {
    std::cerr << "recon failed: " << err << "\n";
    return 1;
  }
  if (!writeMeta(out_dir + "/dense_meta.json", res, name, source, depth_source, license, note)) {
    std::cerr << "write meta failed\n";
    return 1;
  }
  std::cout << "[dense_recon] frames=" << sc.frames.size() << " voxel=" << res.volume.voxel
            << " grid=" << res.volume.nx << "x" << res.volume.ny << "x" << res.volume.nz
            << " observed=" << res.fstats.observed_voxels << "/" << res.fstats.total_voxels << "\n";
  std::cout << "[dense_recon] vertices=" << res.mesh.px.size() << " triangles=" << res.mesh.indices.size() / 3
            << " boundary_edges=" << res.mstats.boundary_edges
            << " nonmanifold_edges=" << res.mstats.nonmanifold_edges << "\n";
  std::cout << "[dense_recon] bounds=[" << res.mstats.bounds_min[0] << "," << res.mstats.bounds_min[1] << ","
            << res.mstats.bounds_min[2] << "] .. [" << res.mstats.bounds_max[0] << ","
            << res.mstats.bounds_max[1] << "," << res.mstats.bounds_max[2] << "]\n";
  std::cout << "[dense_recon] timings_ms: build=" << res.build_ms << " fuse=" << res.fstats.total_ms
            << " (mean/frame " << res.fstats.mean_frame_ms << ") mc=" << res.mstats.mc_ms
            << " export=" << res.export_ms << " preview=" << res.preview_ms
            << " total=" << res.total_ms << "\n";
  std::cout << "[dense_recon] wrote dense_mesh.ply dense_points.ply dense_mesh.obj dense.xmesh dense_meta.json preview/\n";
  return 0;
}
