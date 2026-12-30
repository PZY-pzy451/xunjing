// mono_vo_cli.cpp -- host CLI / benchmark harness for the pure monocular VO
// engine (task-15).  NOT part of the engine; the engine itself does no file
// I/O.  Reads Isaac P0 cam0 or EuRoC MH01 cam0 image sequences + calibration
// (hard-coded from the dataset's calibration files; no GT is read here),
// runs MonoVoEngine, writes TUM trajectory / per-frame CSV / run JSON.
//
// GT is only used later by scripts/evaluate_mono_vo.py.

#include "mono_vo_engine.h"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace xunjing::mono_vo;

namespace {

using Clock = std::chrono::steady_clock;

struct FrameMeta {
  int index = 0;
  int64_t ts_ns = 0;
  std::string left;
};

struct Preset {
  MonoVoCamera camera;
  MonoVoConfig cfg;
};

std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
  return s.substr(a, b - a);
}

std::vector<std::string> splitCsvLine(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char c : line) {
    if (c == ',') {
      out.push_back(trim(cur));
      cur.clear();
    } else if (c != '\r') {
      cur.push_back(c);
    }
  }
  out.push_back(trim(cur));
  return out;
}

MonoVoConfig makeIsaacConfig(MonoVoCamera& cam) {
  // Single source of truth: the preset lives in the engine API so the host
  // CLI, Android and the report all use the same native defaults.
  const MonoVoConfig c = monoVoPresetIsaac();
  cam = c.camera;
  return c;
}

MonoVoConfig makeEurocConfig(MonoVoCamera& cam) {
  const MonoVoConfig c = monoVoPresetEuroc();
  cam = c.camera;
  return c;
}

std::vector<FrameMeta> loadIsaacFrames(const std::string& root, int maxFrames) {
  std::ifstream in(root + "/sim_meta.csv");
  if (!in) throw std::runtime_error("cannot open " + root + "/sim_meta.csv");
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("empty sim_meta.csv");
  std::vector<std::string> hdr = splitCsvLine(line);
  auto col = [&](const std::string& name) -> int {
    for (size_t i = 0; i < hdr.size(); ++i)
      if (hdr[i] == name) return static_cast<int>(i);
    return -1;
  };
  const int c_idx = col("frame_index"), c_ts = col("timestamp_ns"), c_cam = col("cam0_file");
  if (c_idx < 0 || c_ts < 0 || c_cam < 0) throw std::runtime_error("sim_meta.csv missing expected columns");
  std::vector<FrameMeta> out;
  while (std::getline(in, line)) {
    if (trim(line).empty()) continue;
    auto v = splitCsvLine(line);
    if (static_cast<int>(v.size()) <= std::max({c_idx, c_ts, c_cam})) continue;
    FrameMeta fm;
    fm.index = std::stoi(v[c_idx]);
    fm.ts_ns = std::stoll(v[c_ts]);
    fm.left = root + "/" + v[c_cam];
    out.push_back(fm);
    if (maxFrames > 0 && static_cast<int>(out.size()) >= maxFrames) break;
  }
  return out;
}

std::vector<FrameMeta> loadEurocFrames(const std::string& root, int maxFrames) {
  std::ifstream in(root + "/cam0/data.csv");
  if (!in) throw std::runtime_error("cannot open " + root + "/cam0/data.csv");
  std::string line;
  std::vector<FrameMeta> out;
  int index = 0;
  while (std::getline(in, line)) {
    const std::string t = trim(line);
    if (t.empty()) continue;
    std::string s = t;
    if (s[0] == '#') {
      // header "#timestamp [ns],filename"
      if (s.find("timestamp") != std::string::npos) continue;
      s = s.substr(1);
    }
    auto v = splitCsvLine(s);
    if (v.size() < 2) continue;
    try {
      FrameMeta fm;
      fm.index = index++;
      fm.ts_ns = std::stoll(v[0]);
      fm.left = root + "/cam0/data/" + v[1];
      out.push_back(fm);
    } catch (const std::exception&) {
      continue;
    }
    if (maxFrames > 0 && static_cast<int>(out.size()) >= maxFrames) break;
  }
  return out;
}

// ---- task-57: xunjing dynamic-capture fixture loader (frames.csv + meta.json K/D) ----
bool jsonFindNumberAfter(const std::string& s, size_t start, const std::string& key, double& out) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat, start);
  if (p == std::string::npos) return false;
  p = s.find(':', p + pat.size());
  if (p == std::string::npos) return false;
  const char* b = s.c_str() + p + 1;
  char* e = nullptr;
  const double v = std::strtod(b, &e);
  if (e == b) return false;
  out = v;
  return true;
}

bool jsonFindNumbersAfter(const std::string& s, size_t start, const std::string& key, std::vector<double>& out) {
  const std::string pat = "\"" + key + "\"";
  size_t p = s.find(pat, start);
  if (p == std::string::npos) return false;
  const size_t lb = s.find('[', p);
  const size_t rb = s.find(']', lb == std::string::npos ? p : lb);
  if (lb == std::string::npos || rb == std::string::npos) return false;
  const char* cur = s.c_str() + lb + 1;
  const char* endAll = s.c_str() + rb;
  while (cur < endAll) {
    while (cur < endAll && (*cur == ' ' || *cur == '\t' || *cur == '\n' || *cur == '\r' || *cur == ',')) ++cur;
    if (cur >= endAll) break;
    char* e = nullptr;
    const double v = std::strtod(cur, &e);
    if (e == cur) break;
    out.push_back(v);
    cur = e;
  }
  return !out.empty();
}

// Load dynamic-capture meta.json camera intrinsics.  Default = meta K/D (fixture has
// the correctly scaled EuRoC K: fx=390.34383, fy=457.296, cx=312.5234, cy=248.375).
// --assumed-k => 560/560/320/240, D=0 (Android AVD "assumed" K; not what this fixture meta has).
void loadDyncapCamera(const std::string& root, const std::string& metaPath, bool assumedK,
                      double ovfx, double ovfy, double ovcx, double ovcy, bool distZero,
                      MonoVoCamera& cam) {
  cam.width = 640;
  cam.height = 480;
  cam.fx = 390.34382978723403;
  cam.fy = 457.296;
  cam.cx = 312.5234042553191;
  cam.cy = 248.375;
  cam.dist_coeffs = {-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05, 0.0};
  if (assumedK) {
    cam.fx = 560.0; cam.fy = 560.0; cam.cx = 320.0; cam.cy = 240.0;
    cam.dist_coeffs.clear();
  }
  const std::string mp = metaPath.empty() ? (root + "/meta.json") : metaPath;
  std::ifstream in(mp);
  if (in) {
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string js = ss.str();
    const size_t camPos = js.find("\"camera\"");
    const size_t intPos = (camPos == std::string::npos) ? 0 : js.find("\"intrinsics\"", camPos);
    const size_t base = (intPos == std::string::npos) ? 0 : intPos;
    double v = 0.0;
    if (!assumedK) {
      if (jsonFindNumberAfter(js, base, "fx", v)) cam.fx = v;
      if (jsonFindNumberAfter(js, base, "fy", v)) cam.fy = v;
      if (jsonFindNumberAfter(js, base, "cx", v)) cam.cx = v;
      if (jsonFindNumberAfter(js, base, "cy", v)) cam.cy = v;
      std::vector<double> D;
      if (jsonFindNumbersAfter(js, base, "distortion_coeffs", D) && !distZero) cam.dist_coeffs = D;
      else if (distZero) cam.dist_coeffs.clear();
      if (camPos != std::string::npos) {
        if (jsonFindNumberAfter(js, camPos, "width", v) && v >= 100) cam.width = static_cast<int>(v);
        if (jsonFindNumberAfter(js, camPos, "height", v) && v >= 100) cam.height = static_cast<int>(v);
      }
    }
  }
  if (ovfx > 0) cam.fx = ovfx;
  if (ovfy > 0) cam.fy = ovfy;
  if (ovcx > 0) cam.cx = ovcx;
  if (ovcy > 0) cam.cy = ovcy;
  if (distZero) cam.dist_coeffs.clear();
}

// frames.csv columns: frame_index,filename,image_timestamp_ns,sensor_timestamp_ns,...
// Primary timestamp = sensor_timestamp_ns (fallback image_timestamp_ns), unit ns.
// stride: feed every stride-th row (e.g. 2 => 10 fps from 20 fps); maxFrames counts fed frames.
std::vector<FrameMeta> loadDyncapFrames(const std::string& root, const std::string& framesCsv,
                                        int maxFrames, int stride) {
  const std::string fp = framesCsv.empty() ? (root + "/frames.csv") : framesCsv;
  std::ifstream in(fp);
  if (!in) throw std::runtime_error("cannot open " + fp);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("empty frames.csv");
  auto hdr = splitCsvLine(line);
  auto col = [&](const std::string& name) -> int {
    for (size_t i = 0; i < hdr.size(); ++i)
      if (hdr[i] == name) return static_cast<int>(i);
    return -1;
  };
  int c_idx = col("frame_index");
  int c_file = col("filename");
  int c_ts = col("sensor_timestamp_ns");
  if (c_ts < 0) c_ts = col("image_timestamp_ns");
  if (c_ts < 0) c_ts = col("timestamp_ns");
  if (c_file < 0 || c_ts < 0) throw std::runtime_error("frames.csv missing filename/timestamp columns");
  const int st = std::max(1, stride);
  std::vector<FrameMeta> out;
  int rowSeq = 0;
  while (std::getline(in, line)) {
    if (trim(line).empty()) continue;
    auto v = splitCsvLine(line);
    if (static_cast<int>(v.size()) <= std::max({c_file, c_ts, c_idx})) { ++rowSeq; continue; }
    const int thisRow = rowSeq++;
    if (thisRow % st != 0) continue;
    try {
      FrameMeta fm;
      fm.index = (c_idx >= 0) ? std::stoi(v[c_idx]) : thisRow;
      fm.ts_ns = std::stoll(v[c_ts]);
      fm.left = root + "/" + v[c_file];
      out.push_back(fm);
    } catch (const std::exception&) {
      continue;
    }
    if (maxFrames > 0 && static_cast<int>(out.size()) >= maxFrames) break;
  }
  return out;
}

void quatFromMat(const cv::Matx33d& R, double& qx, double& qy, double& qz, double& qw) {
  const double tr = R(0, 0) + R(1, 1) + R(2, 2);
  if (tr > 0.0) {
    const double S = std::sqrt(tr + 1.0) * 2.0;
    qw = 0.25 * S;
    qx = (R(2, 1) - R(1, 2)) / S;
    qy = (R(0, 2) - R(2, 0)) / S;
    qz = (R(1, 0) - R(0, 1)) / S;
  } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
    const double S = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2.0;
    qw = (R(2, 1) - R(1, 2)) / S;
    qx = 0.25 * S;
    qy = (R(0, 1) + R(1, 0)) / S;
    qz = (R(0, 2) + R(2, 0)) / S;
  } else if (R(1, 1) > R(2, 2)) {
    const double S = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2.0;
    qw = (R(0, 2) - R(2, 0)) / S;
    qx = (R(0, 1) + R(1, 0)) / S;
    qy = 0.25 * S;
    qz = (R(1, 2) + R(2, 1)) / S;
  } else {
    const double S = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2.0;
    qw = (R(1, 0) - R(0, 1)) / S;
    qx = (R(0, 2) + R(2, 0)) / S;
    qy = (R(1, 2) + R(2, 1)) / S;
    qz = 0.25 * S;
  }
}

void writeCalibJson(const std::string& path, const MonoVoOutput& out, const MonoVoConfig& cfg,
                    const std::string& dataset) {
  std::ofstream os(path);
  os << std::setprecision(12);
  os << "{\n  \"dataset\": \"" << dataset << "\",\n  \"width\": " << out.camera.width
     << ", \"height\": " << out.camera.height << ",\n";
  os << "  \"K_raw\": [" << cfg.camera.fx << ", 0, " << cfg.camera.cx << ", 0, " << cfg.camera.fy << ", "
     << cfg.camera.cy << ", 0, 0, 1],\n";
  os << "  \"dist_coeffs\": [";
  for (size_t i = 0; i < cfg.camera.dist_coeffs.size(); ++i) {
    if (i) os << ", ";
    os << cfg.camera.dist_coeffs[i];
  }
  os << "],\n  \"geometry_K\": [";
  for (int i = 0; i < 9; ++i) {
    if (i) os << ", ";
    os << out.geometry_K[i];
  }
  os << "],\n  \"features2d_coords\": \"raw input pixels (features2d) / undistorted pinhole (features2d_undistorted)\",\n";
  os << "  \"pose_convention\": \"T_wc camera->world, row-major R_wc, p_world=R_wc*p_cam+t_wc; world=init reference camera frame; scale arbitrary (init baseline=1.0)\"\n}\n";
}

// CSV of per-frame dynamic boxes (output of our YOLO post-processing):
//   frame,x1,y1,x2,y2,class_id,score[,normalized]
// `frame` is the 0-based processed frame index (same as frames.csv frame).
// Coordinates are pixel xyxy in the raw input image unless `normalized` is 1.
struct BoxFile {
  std::map<int, std::vector<MonoVoDynamicBox>> by_frame;
  int total_boxes = 0;
};

BoxFile loadDynamicBoxes(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open dynamic boxes file " + path);
  BoxFile out;
  std::string line;
  std::vector<std::string> hdr;
  int c_frame = -1, c_x1 = -1, c_y1 = -1, c_x2 = -1, c_y2 = -1, c_cls = -1, c_score = -1, c_norm = -1;
  while (std::getline(in, line)) {
    const std::string t = trim(line);
    if (t.empty() || t[0] == '#') continue;
    auto v = splitCsvLine(t);
    if (hdr.empty()) {
      hdr = v;
      auto find = [&](const std::string& name) -> int {
        for (size_t k = 0; k < hdr.size(); ++k)
          if (hdr[k] == name) return static_cast<int>(k);
        return -1;
      };
      c_frame = find("frame");
      c_x1 = find("x1"); c_y1 = find("y1"); c_x2 = find("x2"); c_y2 = find("y2");
      c_cls = find("class_id"); c_score = find("score"); c_norm = find("normalized");
      if (c_frame < 0 || c_x1 < 0 || c_y1 < 0 || c_x2 < 0 || c_y2 < 0)
        throw std::runtime_error("dynamic boxes csv needs columns frame,x1,y1,x2,y2");
      continue;
    }
    const int need = std::max({c_frame, c_x1, c_y1, c_x2, c_y2});
    if (static_cast<int>(v.size()) <= need) continue;
    MonoVoDynamicBox b;
    b.x1 = std::stof(v[c_x1]); b.y1 = std::stof(v[c_y1]);
    b.x2 = std::stof(v[c_x2]); b.y2 = std::stof(v[c_y2]);
    if (c_cls >= 0 && c_cls < static_cast<int>(v.size()) && !v[c_cls].empty()) b.class_id = std::atoi(v[c_cls].c_str());
    if (c_score >= 0 && c_score < static_cast<int>(v.size()) && !v[c_score].empty()) b.score = std::stof(v[c_score]);
    if (c_norm >= 0 && c_norm < static_cast<int>(v.size()) && !v[c_norm].empty()) b.normalized = (std::atoi(v[c_norm].c_str()) != 0);
    const int fr = std::atoi(v[c_frame].c_str());
    out.by_frame[fr].push_back(b);
    ++out.total_boxes;
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  std::string dataset, data_root, out_dir;
  int max_frames = 0;
  std::string dynamic_boxes_file, dynamic_mask_dir;
  std::string load_map, save_map;
  int dynamic_pad = -1;
  int slam_v2 = 0, skip_after_frame = -1, skip_count = 0;
  int start_frame = 0;
  int assumed_k = 0, dist_zero = 0, stride = 1;
  double ov_fx = 0.0, ov_fy = 0.0, ov_cx = 0.0, ov_cy = 0.0;
  std::string meta_file, frames_csv_file;
  int loop_closure = 0;
  std::string loop_db;

  // Parse args after presets are built below (simpler: store raw strings).
  struct RawOpt {
    int target_features = -1, min_distance = -1, klt_win = -1, klt_levels = -1, max_new = -1;
    double quality = -1.0, fb = -1.0, pnp_reproj = -1.0, keep_reproj = -1.0;
    double init_disparity = -1.0, init_tri_angle = -1.0;
    int init_points = -1, init_max_frames = -1, tri_angle = -1, tri_anchor_gap = -1, max_lost = -1;
    double tri_angle_d = -1.0, tri_reproj = -1.0;
    int local_ba = -1, ba_window = -1, ba_every = -1, ba_iters = -1, reloc = -1;
    double ba_huber = -1.0, ba_damping = -1.0;
    int reloc_kf_every = -1, reloc_kf_max = -1;
    int reloc_min_inliers = -1, reloc_min_matches = -1, reloc_try = -1, reloc_orb = -1;
    double reloc_ratio = -1.0;
    int ikd_reloc = -1;  // v25.0: --ikd-reloc 1|0 (default config true)
  } ro;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* w) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "mono_vo_cli: missing value for %s\n", w);
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--dataset") dataset = need("--dataset");
    else if (a == "--data-root") data_root = need("--data-root");
    else if (a == "--out") out_dir = need("--out");
    else if (a == "--max-frames") max_frames = std::atoi(need("--max-frames"));
    else if (a == "--target-features") ro.target_features = std::atoi(need("--target-features"));
    else if (a == "--min-distance") ro.min_distance = std::atoi(need("--min-distance"));
    else if (a == "--klt-win") ro.klt_win = std::atoi(need("--klt-win"));
    else if (a == "--klt-levels") ro.klt_levels = std::atoi(need("--klt-levels"));
    else if (a == "--max-new") ro.max_new = std::atoi(need("--max-new"));
    else if (a == "--quality") ro.quality = std::atof(need("--quality"));
    else if (a == "--fb-thresh") ro.fb = std::atof(need("--fb-thresh"));
    else if (a == "--pnp-reproj") ro.pnp_reproj = std::atof(need("--pnp-reproj"));
    else if (a == "--keep-reproj") ro.keep_reproj = std::atof(need("--keep-reproj"));
    else if (a == "--init-min-disparity") ro.init_disparity = std::atof(need("--init-min-disparity"));
    else if (a == "--init-min-angle") ro.init_tri_angle = std::atof(need("--init-min-angle"));
    else if (a == "--init-min-points") ro.init_points = std::atoi(need("--init-min-points"));
    else if (a == "--init-max-frames") ro.init_max_frames = std::atoi(need("--init-max-frames"));
    else if (a == "--tri-angle") ro.tri_angle_d = std::atof(need("--tri-angle"));
    else if (a == "--tri-reproj") ro.tri_reproj = std::atof(need("--tri-reproj"));
    else if (a == "--tri-anchor-gap") ro.tri_anchor_gap = std::atoi(need("--tri-anchor-gap"));
    else if (a == "--max-lost") ro.max_lost = std::atoi(need("--max-lost"));
    else if (a == "--dynamic-boxes-file") dynamic_boxes_file = need("--dynamic-boxes-file");
    else if (a == "--dynamic-mask-dir") dynamic_mask_dir = need("--dynamic-mask-dir");
    else if (a == "--dynamic-pad") dynamic_pad = std::atoi(need("--dynamic-pad"));
    else if (a == "--slam-v2") slam_v2 = 1;
    else if (a == "--local-ba") ro.local_ba = std::atoi(need("--local-ba"));
    else if (a == "--ba-window") ro.ba_window = std::atoi(need("--ba-window"));
    else if (a == "--ba-every") ro.ba_every = std::atoi(need("--ba-every"));
    else if (a == "--ba-iters") ro.ba_iters = std::atoi(need("--ba-iters"));
    else if (a == "--ba-huber") ro.ba_huber = std::atof(need("--ba-huber"));
    else if (a == "--ba-damping") ro.ba_damping = std::atof(need("--ba-damping"));
    else if (a == "--reloc") ro.reloc = std::atoi(need("--reloc"));
    else if (a == "--reloc-kf-every") ro.reloc_kf_every = std::atoi(need("--reloc-kf-every"));
    else if (a == "--reloc-kf-max") ro.reloc_kf_max = std::atoi(need("--reloc-kf-max"));
    else if (a == "--reloc-min-inliers") ro.reloc_min_inliers = std::atoi(need("--reloc-min-inliers"));
    else if (a == "--reloc-min-matches") ro.reloc_min_matches = std::atoi(need("--reloc-min-matches"));
    else if (a == "--reloc-try") ro.reloc_try = std::atoi(need("--reloc-try"));
    else if (a == "--reloc-orb") ro.reloc_orb = std::atoi(need("--reloc-orb"));
    else if (a == "--reloc-ratio") ro.reloc_ratio = std::atof(need("--reloc-ratio"));
    else if (a == "--ikd-reloc") ro.ikd_reloc = std::atoi(need("--ikd-reloc"));
    else if (a == "--skip-after") skip_after_frame = std::atoi(need("--skip-after"));
    else if (a == "--skip-count") skip_count = std::atoi(need("--skip-count"));
    else if (a == "--load-map") load_map = need("--load-map");
    else if (a == "--save-map") save_map = need("--save-map");
    else if (a == "--start-frame") start_frame = std::atoi(need("--start-frame"));
    else if (a == "--loop-closure") loop_closure = std::atoi(need("--loop-closure"));
    else if (a == "--loop-db") loop_db = need("--loop-db");
    else if (a == "--assumed-k") assumed_k = 1;
    else if (a == "--dist-zero") dist_zero = 1;
    else if (a == "--fx") ov_fx = std::atof(need("--fx"));
    else if (a == "--fy") ov_fy = std::atof(need("--fy"));
    else if (a == "--cx") ov_cx = std::atof(need("--cx"));
    else if (a == "--cy") ov_cy = std::atof(need("--cy"));
    else if (a == "--stride") stride = std::atoi(need("--stride"));
    else if (a == "--meta") meta_file = need("--meta");
    else if (a == "--frames-csv") frames_csv_file = need("--frames-csv");
    else if (a == "--help" || a == "-h") {
      std::printf(
          "mono_vo_cli --dataset isaac|euroc|dyncap --data-root DIR --out DIR [--max-frames N]\n"
          "  overrides: --target-features --fb-thresh --pnp-reproj --keep-reproj --quality\n"
          "             --init-min-disparity --init-min-angle --init-min-points --init-max-frames\n"
          "             --tri-angle --tri-reproj --tri-anchor-gap --max-lost --max-new --klt-win --klt-levels --min-distance\n"
          "  dynamic mask (task-30): --dynamic-boxes-file CSV (frame,x1,y1,x2,y2,class_id,score[,normalized])\n"
          "                         --dynamic-mask-dir DIR (per-frame {frame:06d}.png, nonzero=dynamic)\n"
          "                         --dynamic-pad PX (config.dynamic_box_pad_px)\n"
          "  SLAM v2 (task-36): --slam-v2 (BA+reloc preset); --local-ba 1|0 --reloc 1|0; --ba-window N --ba-every N --ba-iters N\n"
          "                     --ba-huber PX --ba-damping X --reloc-kf-every N --reloc-kf-max N\n"
          "  forced-loss test: --skip-after FRAME --skip-count N (skip feeding next N frames; tests relocalization)\n"
          "  map persistence (v2.1): --load-map FILE (prior map for cross-session/old-map relocalization; auto-enables reloc if --reloc not given)\n"
          "                          --save-map FILE (save landmarks + ORB keyframe DB after the run)\n"
          "  reloc tuning: --reloc-min-inliers N --reloc-min-matches N --reloc-try N --reloc-orb N --reloc-ratio X\n"
          "  slice test: --start-frame N (do not feed frames with original index < N; timestamps preserved; engine frame index restarts at 0)\n"
          "  loop closure (v2.2): --loop-closure 1 (record persistent cross-segment ORB loop DB; NO online correction in engine)\n"
          "                       --loop-db FILE (default OUT/loop_db.bin); offline verify+Sim3+pose-graph: scripts/loop_closure_euroc.py\n"
          "  dynamic-capture fixture (task-57): --dataset dyncap --data-root FIXTURE_DIR [--max-frames N] [--stride N]\n"
          "      reads frames.csv (sensor_timestamp_ns) + meta.json camera.intrinsics K/D; outputs ns-TUM (T_wc, qxyzw)\n"
          "      overrides: --assumed-k (560,560,320,240,D=0) --fx F --fy F --cx F --cy F --dist-zero --meta FILE --frames-csv FILE\n");
      return 0;
    } else {
      std::fprintf(stderr, "mono_vo_cli: unknown arg %s\n", a.c_str());
      return 2;
    }
  }
  if (data_root.empty() || out_dir.empty()) {
    std::fprintf(stderr, "mono_vo_cli: --data-root and --out are required\n");
    return 2;
  }
  if (dataset.empty()) dataset = "isaac";

  try {
    MonoVoCamera cam;
    MonoVoConfig cfg;
    if (dataset == "isaac") cfg = slam_v2 ? monoVoPresetIsaacSlam() : makeIsaacConfig(cam);
    else if (dataset == "euroc") cfg = slam_v2 ? monoVoPresetEurocSlam() : makeEurocConfig(cam);
    else if (dataset == "dyncap") {
      cfg = slam_v2 ? monoVoPresetEurocSlam() : monoVoPresetEuroc();
      loadDyncapCamera(data_root, meta_file, assumed_k != 0, ov_fx, ov_fy, ov_cx, ov_cy, dist_zero != 0, cam);
      cfg.camera = cam;
    } else throw std::runtime_error("unknown dataset (expected isaac|euroc|dyncap): " + dataset);
    if (slam_v2) cam = cfg.camera;

    // apply CLI overrides
    if (ro.target_features > 0) cfg.target_features = ro.target_features;
    if (ro.min_distance > 0) cfg.min_distance = ro.min_distance;
    if (ro.klt_win > 0) cfg.klt_win = ro.klt_win;
    if (ro.klt_levels >= 0) cfg.klt_max_levels = ro.klt_levels;
    if (ro.max_new > 0) cfg.max_new_features_per_frame = ro.max_new;
    if (ro.quality > 0) cfg.quality_level = ro.quality;
    if (ro.fb > 0) cfg.fb_thresh_px = ro.fb;
    if (ro.pnp_reproj > 0) cfg.pnp_reproj_px = ro.pnp_reproj;
    if (ro.keep_reproj > 0) cfg.keep_reproj_px = ro.keep_reproj;
    if (ro.init_disparity > 0) cfg.init_min_median_disparity_px = ro.init_disparity;
    if (ro.init_tri_angle >= 0) cfg.init_min_tri_angle_deg = ro.init_tri_angle;
    if (ro.init_points > 0) cfg.init_min_points = ro.init_points;
    if (ro.init_max_frames > 0) cfg.init_max_frames = ro.init_max_frames;
    if (ro.tri_angle_d >= 0) cfg.tri_min_angle_deg = ro.tri_angle_d;
    if (ro.tri_reproj > 0) cfg.tri_max_reproj_px = ro.tri_reproj;
    if (ro.tri_anchor_gap > 0) cfg.tri_min_anchor_gap_frames = ro.tri_anchor_gap;
    if (ro.max_lost > 0) cfg.max_lost_frames = ro.max_lost;
    if (dynamic_pad >= 0) cfg.dynamic_box_pad_px = dynamic_pad;
    if (ro.local_ba >= 0) cfg.enable_local_ba = (ro.local_ba != 0);
    if (ro.ba_window > 0) cfg.ba_window_frames = ro.ba_window;
    if (ro.ba_every > 0) cfg.ba_every_n_frames = ro.ba_every;
    if (ro.ba_iters > 0) cfg.ba_max_iterations = ro.ba_iters;
    if (ro.ba_huber > 0) cfg.ba_huber_px = ro.ba_huber;
    if (ro.ba_damping > 0) cfg.ba_damping = ro.ba_damping;
    if (ro.reloc >= 0) cfg.enable_relocalization = (ro.reloc != 0);
    if (ro.reloc_kf_every > 0) cfg.reloc_keyframe_every_frames = ro.reloc_kf_every;
    if (ro.reloc_kf_max > 0) cfg.reloc_keyframe_max = ro.reloc_kf_max;
    if (ro.reloc_min_inliers > 0) cfg.reloc_min_inliers = ro.reloc_min_inliers;
    if (ro.reloc_min_matches > 0) cfg.reloc_min_matches = ro.reloc_min_matches;
    if (ro.reloc_min_matches > 0 && ro.reloc_min_matches < cfg.reloc_min_inliers) cfg.reloc_min_matches = cfg.reloc_min_inliers;
    if (ro.reloc_try > 0) cfg.reloc_max_keyframes_try = ro.reloc_try;
    if (ro.reloc_orb >= 50) cfg.reloc_orb_features = ro.reloc_orb;
    if (ro.reloc_ratio > 0) cfg.reloc_ratio = ro.reloc_ratio;
    if (ro.ikd_reloc >= 0) cfg.enable_ikd_reloc_candidates = (ro.ikd_reloc != 0);
    if (loop_closure) cfg.enable_loop_closure = true;
    if (!load_map.empty() && ro.reloc < 0) cfg.enable_relocalization = true;
    if (!load_map.empty() && !cfg.enable_relocalization) {
      // load-map with explicit --reloc 0 is allowed (just validates/loads; prior unused), keep as requested
    }
    if (!dynamic_boxes_file.empty() && !dynamic_mask_dir.empty())
      throw std::runtime_error("use either --dynamic-boxes-file or --dynamic-mask-dir, not both");
    const auto wall0 = Clock::now();
    std::vector<FrameMeta> frames;
    if (dataset == "isaac") frames = loadIsaacFrames(data_root, max_frames);
    else if (dataset == "euroc") frames = loadEurocFrames(data_root, max_frames);
    else frames = loadDyncapFrames(data_root, frames_csv_file, max_frames, stride);
    if (frames.empty()) throw std::runtime_error("no frames loaded from " + data_root);
    if (dataset == "dyncap") {
      std::ofstream dc(out_dir + "/dyncap_run_config.json");
      dc << std::setprecision(12);
      dc << "{\n  \"dataset\": \"dyncap\",\n  \"synthetic_fixture\": true,\n"
         << "  \"data_root\": \"" << data_root << "\",\n"
         << "  \"meta_file\": \"" << (meta_file.empty() ? data_root + "/meta.json" : meta_file) << "\",\n"
         << "  \"frames_csv\": \"" << (frames_csv_file.empty() ? data_root + "/frames.csv" : frames_csv_file) << "\",\n"
         << "  \"k_mode\": \"" << (assumed_k ? "assumed_560_560_320_240_D0" : "meta_scaled_euroc_K") << "\",\n"
         << "  \"assumed_k\": " << (assumed_k ? "true" : "false") << ",\n"
         << "  \"dist_zero\": " << (dist_zero ? "true" : "false") << ",\n"
         << "  \"stride\": " << stride << ",\n  \"max_frames\": " << max_frames << ",\n"
         << "  \"fed_frames\": " << frames.size() << ",\n"
         << "  \"camera\": {\"width\": " << cam.width << ", \"height\": " << cam.height
         << ", \"fx\": " << cam.fx << ", \"fy\": " << cam.fy << ", \"cx\": " << cam.cx << ", \"cy\": " << cam.cy
         << ", \"dist_coeffs\": [";
      for (size_t k = 0; k < cam.dist_coeffs.size(); ++k) dc << (k ? ", " : "") << cam.dist_coeffs[k];
      dc << "]},\n  \"timestamp_column\": \"sensor_timestamp_ns\",\n  \"tum_timestamp\": \"ns\",\n"
         << "  \"tum_convention\": \"standard TUM: timestamp_ns tx ty tz qx qy qz qw; T_wc (camera->world); TRACKING frames only\",\n"
         << "  \"engine\": \"" << monoVoVersion() << "\"\n}\n";
    }
    MonoVoEngine engine(cfg);
    bool map_loaded_ok = false;
    std::string map_load_err;
    if (!load_map.empty()) {
      map_loaded_ok = engine.loadMap(load_map, &map_load_err);
      if (!map_loaded_ok) {
        std::fprintf(stderr, "[mono_vo] loadMap failed: %s\n", map_load_err.c_str());
        return 3;
      }
      std::printf("[mono_vo] prior map loaded: %s\n", load_map.c_str());
      std::fflush(stdout);
    }
    BoxFile dyn_boxes;
    if (!dynamic_boxes_file.empty()) dyn_boxes = loadDynamicBoxes(dynamic_boxes_file);

    std::ofstream traj(out_dir + "/trajectory_tum.txt");
    std::ofstream fcsv(out_dir + "/frames.csv");
    if (!traj || !fcsv) throw std::runtime_error("cannot write outputs to " + out_dir);
    traj << std::fixed << std::setprecision(9);
    fcsv << "frame,t,state,pose_valid,klt_survived,tracked_features,tracked_with_landmark,"
            "pnp_correspondences,pnp_inliers,new_features,new_landmarks,map_points,"
            "init_attempt_frames,total_init_frames,first_tracking_frame,resets_total,"
            "init_restarts_total,reset_this_frame,lost_this_frame,reproj_rmse_px,"
            "reproj_median_px,init_parallax_px,init_tri_angle_deg,process_ms,track_ms,pnp_ms,"
            "triangulation_ms,segment_id,segment_start_frame,approx_anchor_valid,"
            "dynamic_mask_applied,dynamic_boxes_used,dynamic_mask_px,klt_rejected_dynamic,dynamic_mask_ms,"
            "local_ba_ran,ba_iterations,ba_poses,ba_landmarks,ba_observations,ba_cost_before,ba_cost_after,ba_ms,"
            "local_ba_runs_total,reloc_attempted,relocalized,reloc_matches,reloc_inliers,reloc_keyframes_checked,"
            "reloc_ms,reloc_attempts_total,reloc_successes_total,keyframes_stored,"
            "prior_reloc_attempted,prior_relocalized,prior_reloc_matches,prior_reloc_inliers,prior_reloc_kfs,"
            "prior_reloc_ms,prior_reloc_attempts_total,prior_reloc_successes_total,map_recoveries_total,"
            "reloc_ikd_used,reloc_ikd_prior_kfs,reloc_ikd_landmarks,reloc_ikd_ms,"
            "map_loaded_landmarks,map_loaded_keyframes,loop_db_keyframes\n";
    fcsv << std::fixed << std::setprecision(5);

    int pose_frames = 0, err_frames = 0, last_state = -1;
    double sum_proc = 0.0, sum_pnp = 0.0, sum_track = 0.0, sum_tri = 0.0;
    int n_proc = 0;
    int dyn_frames = 0, dyn_boxes_sum = 0, dyn_rej_sum = 0;
    long long dyn_px_sum = 0;
    double dyn_ms_sum = 0.0;
    int max_segment_id = 0;
    int ikd_reloc_used_attempts = 0, ikd_reloc_prior_kfs_sum = 0, ikd_reloc_landmarks_sum = 0;
    double ikd_reloc_ms_sum = 0.0;
    MonoVoOutput last_out;
    for (size_t i = 0; i < frames.size(); ++i) {
      const FrameMeta& fm = frames[i];
      if (static_cast<int>(i) < start_frame) continue;
      cv::Mat gray = cv::imread(fm.left, cv::IMREAD_GRAYSCALE);
      if (gray.empty()) {
        std::fprintf(stderr, "[mono_vo] cannot read %s -- skipping\n", fm.left.c_str());
        ++err_frames;
        continue;
      }
      MonoVoOutput out;
      if (!dyn_boxes.by_frame.empty()) {
        const auto bit = dyn_boxes.by_frame.find(static_cast<int>(i));
        if (bit != dyn_boxes.by_frame.end() && !bit->second.empty())
          out = engine.process(gray, fm.ts_ns, bit->second);
        else
          out = engine.process(gray, fm.ts_ns);
      } else if (!dynamic_mask_dir.empty()) {
        char name[64];
        std::snprintf(name, sizeof(name), "%06zu.png", i);
        cv::Mat dm = cv::imread(dynamic_mask_dir + "/" + name, cv::IMREAD_GRAYSCALE);
        if (!dm.empty())
          out = engine.process(gray, fm.ts_ns, dm);
        else
          out = engine.process(gray, fm.ts_ns);
      } else {
        out = engine.process(gray, fm.ts_ns);
      }
      last_out = out;
      const double tsec = static_cast<double>(fm.ts_ns) * 1e-9;
      if (out.pose_valid) {
        ++pose_frames;
        double qx, qy, qz, qw;
        cv::Matx33d R;
        for (int r = 0; r < 3; ++r)
          for (int c = 0; c < 3; ++c) R(r, c) = out.R_wc[r * 3 + c];
        quatFromMat(R, qx, qy, qz, qw);
        const double t_tum = (dataset == "dyncap") ? static_cast<double>(fm.ts_ns) : tsec;
        traj << t_tum << ' ' << out.t_wc[0] << ' ' << out.t_wc[1] << ' ' << out.t_wc[2] << ' ' << qx << ' '
             << qy << ' ' << qz << ' ' << qw << '\n';
      }
      const auto& s = out.stats;
      fcsv << s.frame_index << ',' << tsec << ',' << monoVoStateName(static_cast<int>(out.state)) << ','
           << (out.pose_valid ? 1 : 0) << ',' << s.klt_survived << ',' << s.tracked_features << ','
           << s.tracked_with_landmark << ',' << s.pnp_correspondences << ',' << s.pnp_inliers << ','
           << s.new_features << ',' << s.new_landmarks << ',' << s.map_points << ','
           << s.init_attempt_frames << ',' << s.total_init_frames << ',' << s.first_tracking_frame << ','
           << s.resets_total << ',' << s.init_restarts_total << ',' << (s.reset_this_frame ? 1 : 0) << ','
           << (s.lost_this_frame ? 1 : 0) << ',' << s.reproj_rmse_px << ',' << s.reproj_median_px << ','
           << s.init_parallax_px << ',' << s.init_tri_angle_deg << ',' << s.process_ms << ','
           << s.track_ms << ',' << s.pnp_ms << ',' << s.triangulation_ms << ',' << s.segment_id << ','
           << s.segment_start_frame << ',' << (out.approx_anchor_valid ? 1 : 0) << ','
           << (s.dynamic_mask_applied ? 1 : 0) << ',' << s.dynamic_boxes_used << ','
           << s.dynamic_mask_px << ',' << s.klt_rejected_dynamic << ',' << s.dynamic_mask_ms << ','
           << (s.local_ba_ran ? 1 : 0) << ',' << s.ba_iterations << ',' << s.ba_poses << ','
           << s.ba_landmarks << ',' << s.ba_observations << ',' << s.ba_cost_before << ','
           << s.ba_cost_after << ',' << s.ba_ms << ',' << s.local_ba_runs_total << ','
           << (s.reloc_attempted ? 1 : 0) << ',' << (s.relocalized ? 1 : 0) << ',' << s.reloc_matches << ','
           << s.reloc_inliers << ',' << s.reloc_keyframes_checked << ',' << s.reloc_ms << ','
           << s.reloc_attempts_total << ',' << s.reloc_successes_total << ',' << s.keyframes_stored << ','
           << (s.prior_reloc_attempted ? 1 : 0) << ',' << (s.prior_relocalized ? 1 : 0) << ','
           << s.prior_reloc_matches << ',' << s.prior_reloc_inliers << ',' << s.prior_reloc_kfs << ','
           << s.prior_reloc_ms << ',' << s.prior_reloc_attempts_total << ',' << s.prior_reloc_successes_total << ','
           << s.map_recoveries_total << ',' << (s.reloc_ikd_used ? 1 : 0) << ',' << s.reloc_ikd_prior_kfs << ','
           << s.reloc_ikd_landmarks << ',' << s.reloc_ikd_ms << ','
           << s.map_loaded_landmarks << ',' << s.map_loaded_keyframes << ','
           << s.loop_db_keyframes << '\n';
      if (s.reloc_attempted && s.reloc_ikd_used) { ++ikd_reloc_used_attempts; ikd_reloc_prior_kfs_sum += s.reloc_ikd_prior_kfs; ikd_reloc_landmarks_sum += s.reloc_ikd_landmarks; }
      ikd_reloc_ms_sum += s.reloc_ikd_ms;
      sum_proc += s.process_ms;
      sum_pnp += s.pnp_ms;
      sum_track += s.track_ms;
      sum_tri += s.triangulation_ms;
      if (s.dynamic_mask_applied) {
        ++dyn_frames;
        dyn_boxes_sum += s.dynamic_boxes_used;
        dyn_rej_sum += s.klt_rejected_dynamic;
        dyn_px_sum += s.dynamic_mask_px;
        dyn_ms_sum += s.dynamic_mask_ms;
      }
      if (s.segment_id > max_segment_id) max_segment_id = s.segment_id;
      ++n_proc;
      if (static_cast<int>(out.state) != last_state || i == 0 || (i + 1) == frames.size() || i % 50 == 0) {
        std::printf("[mono_vo f%04zu] state=%-12s tracked=%d mapped=%d inl=%d map=%d resets=%d init_attempt=%d (%.1f ms)\n",
                    i, monoVoStateName(static_cast<int>(out.state)), s.tracked_features,
                    s.tracked_with_landmark, s.pnp_inliers, s.map_points, s.resets_total,
                    s.init_attempt_frames, s.process_ms);
        std::fflush(stdout);
      }
      last_state = static_cast<int>(out.state);
      if (skip_after_frame >= 0 && static_cast<int>(i) == skip_after_frame && skip_count > 0) {
        std::printf("[mono_vo] forced-loss test: skipping frames %zu..%zu (not fed to engine)\n", i + 1,
                    std::min(frames.size() - 1, i + static_cast<size_t>(skip_count)));
        i += static_cast<size_t>(skip_count);
      }
    }
    const auto wall1 = Clock::now();
    const double wall_sec = std::chrono::duration<double>(wall1 - wall0).count();
    bool map_saved = false;
    std::string map_save_err;
    if (!save_map.empty()) {
      map_saved = engine.saveMap(save_map, &map_save_err);
      if (!map_saved) {
        std::fprintf(stderr, "[mono_vo] saveMap failed: %s\n", map_save_err.c_str());
      } else {
        std::printf("[mono_vo] map saved: %s\n", save_map.c_str());
        std::fflush(stdout);
      }
    }
    bool loop_saved = false;
    std::string loop_save_err, loop_path;
    if (cfg.enable_loop_closure) {
      loop_path = loop_db.empty() ? (out_dir + "/loop_db.bin") : loop_db;
      loop_saved = engine.saveLoopDB(loop_path, &loop_save_err);
      if (!loop_saved) {
        std::fprintf(stderr, "[mono_vo] saveLoopDB failed: %s\n", loop_save_err.c_str());
      } else {
        std::printf("[mono_vo] loop DB saved: %s\n", loop_path.c_str());
        std::fflush(stdout);
      }
    }

    const MonoVoOutput& lo = last_out;
    const auto& ls = lo.stats;
    std::ofstream rj(out_dir + "/mono_vo_run.json");
    rj << std::setprecision(10);
    rj << "{\n";
    rj << "  \"engine\": \"" << monoVoVersion() << "\",\n";
    rj << "  \"api_version\": \"" << kMonoVoApiVersionMajor << '.' << kMonoVoApiVersionMinor << '.'
       << kMonoVoApiVersionPatch << "\",\n";
    rj << "  \"method\": \"self-developed pure monocular feature-reprojection VO (KLT + two-view essential init + PnP-RANSAC/LM + anchor triangulation)\",\n";
    rj << "  \"imu_fused\": false,\n";
    rj << "  \"dataset\": \"" << dataset << "\",\n";
    rj << "  \"data_root\": \"" << data_root << "\",\n";
    rj << "  \"max_frames\": " << max_frames << ",\n";
    rj << "  \"frames_processed\": " << n_proc << ", \"image_read_failures\": " << err_frames << ",\n";
    rj << "  \"pose_frames\": " << pose_frames << ",\n";
    rj << "  \"first_tracking_frame\": " << ls.first_tracking_frame << ",\n";
    rj << "  \"total_init_frames\": " << ls.total_init_frames << ",\n";
    rj << "  \"init_restarts_total\": " << ls.init_restarts_total << ",\n";
    rj << "  \"resets_total\": " << ls.resets_total << ",\n";
    rj << "  \"map_points_final\": " << ls.map_points << ",\n";
    rj << "  \"wall_seconds\": " << wall_sec << ",\n";
    rj << "  \"mean_process_ms\": " << (n_proc ? sum_proc / n_proc : 0.0) << ",\n";
    rj << "  \"mean_track_ms\": " << (n_proc ? sum_track / n_proc : 0.0) << ",\n";
    rj << "  \"mean_pnp_ms\": " << (n_proc ? sum_pnp / n_proc : 0.0) << ",\n";
    rj << "  \"mean_triangulation_ms\": " << (n_proc ? sum_tri / n_proc : 0.0) << ",\n";
    rj << "  \"slam_v2\": {\"local_ba_enabled\": " << (cfg.enable_local_ba ? "true" : "false")
       << ", \"relocalization_enabled\": " << (cfg.enable_relocalization ? "true" : "false")
       << ", \"local_ba_runs\": " << ls.local_ba_runs_total
       << ", \"local_ba_total_ms\": " << ls.local_ba_ms_total
       << ", \"local_ba_mean_ms\": " << (ls.local_ba_runs_total ? ls.local_ba_ms_total / ls.local_ba_runs_total : 0.0)
       << ", \"reloc_attempts\": " << ls.reloc_attempts_total
       << ", \"reloc_successes\": " << ls.reloc_successes_total
       << ", \"reloc_total_ms\": " << ls.reloc_ms_total
       << ", \"keyframes_stored\": " << ls.keyframes_stored << "},\n";
    rj << "  \"forced_skip\": {\"skip_after_frame\": " << skip_after_frame << ", \"skip_count\": " << skip_count << "},\n";
    rj << "  \"ikd_reloc_decisions\": {\"enabled\": " << (cfg.enable_ikd_reloc_candidates ? "true" : "false")
       << ", \"used_attempts\": " << ikd_reloc_used_attempts
       << ", \"prior_kfs_sum\": " << ikd_reloc_prior_kfs_sum
       << ", \"near_landmarks_sum\": " << ikd_reloc_landmarks_sum
       << ", \"ikd_ms_total\": " << ikd_reloc_ms_sum << "},\n";
    rj << "  \"map_persistence\": {\"load_path\": \"" << load_map << "\", \"save_path\": \"" << save_map
       << "\", \"map_loaded\": " << (map_loaded_ok ? "true" : "false")
       << ", \"map_loaded_landmarks\": " << ls.map_loaded_landmarks
       << ", \"map_loaded_keyframes\": " << ls.map_loaded_keyframes
       << ", \"prior_reloc_attempts\": " << ls.prior_reloc_attempts_total
       << ", \"prior_reloc_successes\": " << ls.prior_reloc_successes_total
       << ", \"prior_reloc_total_ms\": " << ls.prior_reloc_ms_total
       << ", \"map_recoveries\": " << ls.map_recoveries_total
       << ", \"saved\": " << (map_saved ? "true" : "false")
       << ", \"save_error\": \"" << map_save_err << "\"},\n";
    rj << "  \"loop_closure\": {\"enabled\": " << (cfg.enable_loop_closure ? "true" : "false")
       << ", \"loop_db_keyframes\": " << ls.loop_db_keyframes
       << ", \"loop_db_file\": \"" << loop_path << "\", \"saved\": " << (loop_saved ? "true" : "false")
       << ", \"save_error\": \"" << loop_save_err << "\", \"online_correction\": false},\n";
    rj << "  \"segments_total\": " << (ls.resets_total + 1) << ",\n";
    rj << "  \"reset_anchors_file\": \"reset_anchors.json\",\n";
    rj << "  \"dynamic_mask\": {\"boxes_file\": \"" << dynamic_boxes_file << "\", \"mask_dir\": \""
       << dynamic_mask_dir << "\", \"pad_px\": " << cfg.dynamic_box_pad_px
       << ", \"frames_with_mask\": " << dyn_frames
       << ", \"mean_boxes_per_masked_frame\": " << (dyn_frames ? static_cast<double>(dyn_boxes_sum) / dyn_frames : 0.0)
       << ", \"mean_klt_rejected_dynamic\": " << (dyn_frames ? static_cast<double>(dyn_rej_sum) / dyn_frames : 0.0)
       << ", \"mean_mask_px\": " << (dyn_frames ? static_cast<double>(dyn_px_sum) / dyn_frames : 0.0)
       << ", \"mean_mask_ms\": " << (dyn_frames ? dyn_ms_sum / dyn_frames : 0.0) << "},\n";
    rj << "  \"scale_convention\": \"arbitrary monocular scale: camera-centre distance between the two initialization views = 1.0 world unit; world = init reference camera frame; after auto reset a new world/scale starts\",\n";
    rj << "  \"pose_convention\": \"T_wc camera->world: p_world=R_wc*p_cam+t_wc; R_wc row-major in API, TUM quaternion xyzw\",\n";
    rj << "  \"config\": {\n";
    rj << "    \"width\": " << cfg.camera.width << ", \"height\": " << cfg.camera.height << ",\n";
    rj << "    \"fx\": " << cfg.camera.fx << ", \"fy\": " << cfg.camera.fy << ", \"cx\": " << cfg.camera.cx
       << ", \"cy\": " << cfg.camera.cy << ",\n";
    rj << "    \"dist_coeffs\": [";
    for (size_t k = 0; k < cfg.camera.dist_coeffs.size(); ++k) {
      if (k) rj << ", ";
      rj << cfg.camera.dist_coeffs[k];
    }
    rj << "],\n";
    rj << "    \"target_features\": " << cfg.target_features << ", \"quality_level\": " << cfg.quality_level
       << ", \"min_distance\": " << cfg.min_distance << ", \"block_size\": " << cfg.block_size << ",\n";
    rj << "    \"klt_win\": " << cfg.klt_win << ", \"klt_max_levels\": " << cfg.klt_max_levels
       << ", \"fb_thresh_px\": " << cfg.fb_thresh_px << ", \"max_new_features_per_frame\": "
       << cfg.max_new_features_per_frame << ",\n";
    rj << "    \"pnp_reproj_px\": " << cfg.pnp_reproj_px << ", \"keep_reproj_px\": " << cfg.keep_reproj_px
       << ", \"pnp_min_inliers\": " << cfg.pnp_min_inliers << ", \"pnp_ransac_iterations\": "
       << cfg.pnp_ransac_iterations << ",\n";
    rj << "    \"init_min_frames\": " << cfg.init_min_frames << ", \"init_ransac_thresh_px\": "
       << cfg.init_ransac_thresh_px << ", \"init_min_inlier_ratio\": " << cfg.init_min_inlier_ratio
       << ", \"init_min_points\": " << cfg.init_min_points << ", \"init_min_tracked\": "
       << cfg.init_min_tracked << ",\n";
    rj << "    \"init_min_median_disparity_px\": " << cfg.init_min_median_disparity_px
       << ", \"init_min_tri_angle_deg\": " << cfg.init_min_tri_angle_deg << ", \"init_max_frames\": "
       << cfg.init_max_frames << ",\n";
    rj << "    \"tri_min_anchor_gap_frames\": " << cfg.tri_min_anchor_gap_frames << ", \"tri_min_angle_deg\": "
       << cfg.tri_min_angle_deg << ", \"tri_max_reproj_px\": " << cfg.tri_max_reproj_px
       << ", \"tri_max_anchor_age\": " << cfg.tri_max_anchor_age << ",\n";
    rj << "    \"tri_min_depth\": " << cfg.tri_min_depth << ", \"tri_max_depth\": " << cfg.tri_max_depth
       << ", \"max_lost_frames\": " << cfg.max_lost_frames
       << ", \"dynamic_box_pad_px\": " << cfg.dynamic_box_pad_px << ",\n";
    rj << "    \"enable_local_ba\": " << (cfg.enable_local_ba ? "true" : "false")
       << ", \"ba_window_frames\": " << cfg.ba_window_frames << ", \"ba_every_n_frames\": "
       << cfg.ba_every_n_frames << ", \"ba_max_iterations\": " << cfg.ba_max_iterations
       << ", \"ba_huber_px\": " << cfg.ba_huber_px << ", \"ba_damping\": " << cfg.ba_damping
       << ", \"ba_outlier_px\": " << cfg.ba_outlier_px << ",\n";
    rj << "    \"enable_relocalization\": " << (cfg.enable_relocalization ? "true" : "false")
       << ", \"reloc_keyframe_every_frames\": " << cfg.reloc_keyframe_every_frames
       << ", \"reloc_keyframe_max\": " << cfg.reloc_keyframe_max << ", \"reloc_orb_features\": "
       << cfg.reloc_orb_features << ", \"reloc_min_matches\": " << cfg.reloc_min_matches
       << ", \"reloc_min_inliers\": " << cfg.reloc_min_inliers << ", \"reloc_reproj_px\": "
       << cfg.reloc_reproj_px << ", \"reloc_max_keyframes_try\": " << cfg.reloc_max_keyframes_try << "\n";
    rj << "  }\n";
    rj << "}\n";
    writeCalibJson(out_dir + "/calib_used.json", lo, cfg, dataset);
    {
      // Approximate cross-reset anchors: diagnostic only (see MonoVoResetAnchor).
      const auto anchors = engine.resetAnchors();
      std::ofstream ra(out_dir + "/reset_anchors.json");
      ra << std::setprecision(10);
      ra << "[\n";
      for (size_t k = 0; k < anchors.size(); ++k) {
        const auto& a = anchors[k];
        ra << "  {\"from_segment\": " << a.from_segment << ", \"to_segment\": " << a.to_segment
           << ", \"reset_frame\": " << a.reset_frame << ", \"origin_frame\": " << a.origin_frame
           << ", \"last_good_frame\": " << a.last_good_frame
           << ", \"gap_frames\": " << a.gap_frames << ",\n   \"R_old_new\": [";
        for (int j = 0; j < 9; ++j) {
          if (j) ra << ", ";
          ra << a.R_old_new[j];
        }
        ra << "],\n   \"t_old_new\": [" << a.t_old_new[0] << ", " << a.t_old_new[1] << ", " << a.t_old_new[2]
           << "], \"approximate\": true, \"note\": \"diagnostic only: new-segment camera coords -> previous segment world; equals last good old T_wc (assumes camera static during gap; does NOT reconcile arbitrary scales; NOT loop closure)\"}";
        ra << (k + 1 < anchors.size() ? ",\n" : "\n");
      }
      ra << "]\n";
    }

    std::printf("\nsummary: frames=%d pose_frames=%d (%.1f%%) | first_tracking_frame=%d total_init_frames=%d init_restarts=%d resets=%d | map=%d | mean_proc=%.1f ms mean_pnp=%.1f ms mean_track=%.1f ms mean_tri=%.1f ms | wall=%.2f s\n",
                n_proc, pose_frames, n_proc ? 100.0 * pose_frames / n_proc : 0.0, ls.first_tracking_frame,
                ls.total_init_frames, ls.init_restarts_total, ls.resets_total, ls.map_points,
                n_proc ? sum_proc / n_proc : 0.0, n_proc ? sum_pnp / n_proc : 0.0,
                n_proc ? sum_track / n_proc : 0.0, n_proc ? sum_tri / n_proc : 0.0, wall_sec);
    std::printf("wrote %s/trajectory_tum.txt, frames.csv, mono_vo_run.json, calib_used.json, reset_anchors.json\n", out_dir.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "mono_vo_cli: error: %s\n", e.what());
    return 1;
  }
}
