// stereo_vo.cpp -- minimal self-developed stereo feature-reprojection VO
// (task-11).  No code copied from VINS-Fusion / ORB-SLAM3; uses OpenCV
// primitives only (Shi-Tomasi corners, KLT optical flow, StereoSGBM for stereo
// landmark initialisation, solvePnPRansac / solvePnPRefineLM for reprojection
// pose estimation).
//
// Pipeline (per frame)
// --------------------
//   1. Left image: Shi-Tomasi corners (+ previous frame features tracked by KLT
//      with forward-backward check).
//   2. New stereo landmarks: left/right StereoSGBM disparity sampled around the
//      left feature (median of valid disparities in 7x7) -> z = fx*B/d ->
//      back-project to camera coordinates -> transform to world with current
//      pose.  (No descriptor matching; SGBM disparity is used only to initialise
//      the landmark depth.  This is a STEREO VO with depth-initialised
//      landmarks, not a full stereo BA.)
//   3. Pose: reprojection PnP-RANSAC (3D world landmarks <-> 2D left pixels)
//      with LM refinement; this is the "feature reprojection" pose estimator.
//   4. Keep inlier tracks; add new stereo landmarks; continue.
//
// This is PnP-only frame-to-map VO: NO local bundle adjustment, NO loop
// closure, and (in this binary) NO IMU.  It is deliberately a minimal VO
// baseline, not a full VIO; see README for the VO/VIO boundary.
//
// Datasets
// --------
//   --dataset isaac : Isaac P0 warehouse_smoke_01 (640x480, K fx=480, B=0.12,
//                     rectified ideal pinhole, no distortion)
//   --dataset euroc : EuRoC MH_01_easy raw cam0/cam1 (752x480, rad-tan
//                     distortion, rectified at runtime with stereoRectify)
//
// Outputs (in --out DIR)
//   trajectory_tum.txt   TUM camera trajectory (t tx ty tz qx qy qz qw)
//   frames.csv           per-frame tracking / PnP statistics
//   calib_used.json      calibration + rectification actually used (for eval)
//   vo_run.json          config, counts, timing
//
// Camera pose convention: T_wc maps camera optical coordinates to the VO world
// frame; world = first (rectified) left camera frame (identity at frame 0).
//

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <algorithm>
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
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

constexpr double kPi = 3.141592653589793238462643383279502884;

struct FrameMeta {
  int index = 0;
  double t = 0.0;
  std::string left;
  std::string right;
};

struct Calib {
  std::string dataset;
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double baseline = 0.0;
  bool rectify = false;

  // Rectified pinhole intrinsics used for PnP (distortion zero).
  cv::Mat K, D;
  // Raw stereo camera intrinsics for rectification (EuRoC only).
  cv::Mat K0, D0, K1, D1, R1cv, R2cv, P1cv, P2cv, Qcv;
  cv::Mat map0x, map0y, map1x, map1y;

  Matrix3d R_BS = Matrix3d::Identity();  // raw cam0 optical -> body (from calib)
  Vector3d t_BS = Vector3d::Zero();      // raw cam0 origin in body
  Matrix3d R1 = Matrix3d::Identity();    // raw cam0 -> rectified left rotation

  int sgbm_num_disparities = 96;
};

struct Pose {
  Matrix3d R = Matrix3d::Identity();  // camera -> world
  Vector3d t = Vector3d::Zero();
};

struct FrameStat {
  int index = 0;
  double t = 0.0;
  bool ok = false;
  int klt_survived = 0;
  int pnp_corr = 0;
  int inliers = 0;
  int new_landmarks = 0;
  int map_size = 0;
  int fail_streak = 0;
  bool reset = false;
  double pnp_ms = 0.0;
  double total_ms = 0.0;
};

std::string readText(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  for (char ch : line) {
    if (ch == ',') {
      out.push_back(cur);
      cur.clear();
    } else if (ch != '\r') {
      cur.push_back(ch);
    }
  }
  out.push_back(cur);
  return out;
}

struct Table {
  std::vector<std::string> header;
  std::vector<std::vector<std::string>> rows;
  int col(const std::string& name) const {
    for (std::size_t i = 0; i < header.size(); ++i)
      if (header[i] == name) return static_cast<int>(i);
    return -1;
  }
};

Table readCsv(const std::string& path, bool commentHash = false) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  Table t;
  std::string line;
  bool header_done = false;
  while (std::getline(in, line)) {
    if (line.empty() || line == "\r") continue;
    if (line[0] == '#') {
      if (commentHash && !header_done) {
        // EuRoC style: "#timestamp [ns],filename" -> use as header without '#'
        t.header = splitCsv(line.substr(1));
        header_done = true;
      }
      continue;
    }
    if (!header_done) {
      t.header = splitCsv(line);
      header_done = true;
      continue;
    }
    t.rows.push_back(splitCsv(line));
  }
  return t;
}

Calib makeIsaacCalib() {
  Calib c;
  c.dataset = "isaac";
  c.width = 640;
  c.height = 480;
  c.fx = 480.0;
  c.fy = 480.0;
  c.cx = 320.0;
  c.cy = 240.0;
  c.baseline = 0.12;
  c.rectify = false;
  c.K = (cv::Mat_<double>(3, 3) << 480.0, 0.0, 320.0, 0.0, 480.0, 240.0, 0.0, 0.0, 1.0);
  c.D = cv::Mat::zeros(1, 5, CV_64F);
  // From calib.json cam0 T_BS: p_B = R_BS p_S + t_BS (OpenCV optical -> body).
  c.R_BS << 0.0, 0.0, 1.0,
           -1.0, 0.0, 0.0,
            0.0, -1.0, 0.0;
  c.t_BS << 0.22, 0.06, 0.50;
  c.R1 = Matrix3d::Identity();
  c.sgbm_num_disparities = 96;
  return c;
}

cv::Mat matFromEigen(const Matrix3d& M) {
  cv::Mat m(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r)
    for (int cc = 0; cc < 3; ++cc) m.at<double>(r, cc) = M(r, cc);
  return m;
}

Calib makeEurocCalib() {
  Calib c;
  c.dataset = "euroc";
  c.width = 752;
  c.height = 480;
  c.rectify = true;
  // Raw intrinsics from datasets/Euroc/MH_01_easy/mav0/cam{0,1}/sensor.yaml
  c.K0 = (cv::Mat_<double>(3, 3) << 458.654, 0.0, 367.215, 0.0, 457.296, 248.375, 0.0, 0.0, 1.0);
  c.D0 = (cv::Mat_<double>(1, 5) << -0.28340811, 0.07395907, 0.00019359, 1.76187114e-05, 0.0);
  c.K1 = (cv::Mat_<double>(3, 3) << 457.587, 0.0, 379.999, 0.0, 456.134, 255.238, 0.0, 0.0, 1.0);
  c.D1 = (cv::Mat_<double>(1, 5) << -0.28368365, 0.07451284, -0.00010473, -3.55590700e-05, 0.0);
  // T_BS cam0 (row-major 4x4 from cam0/sensor.yaml): p_B = R_BS p_S + t_BS.
  Matrix3d R0;
  R0 << 0.0148655429818, -0.999880929698, 0.00414029679422,
        0.999557249008, 0.0149672133247, 0.025715529948,
        -0.0257744366974, 0.00375618835797, 0.999660727178;
  Vector3d t0(-0.0216401454975, -0.064676986768, 0.00981073058949);
  Matrix3d R1b;
  R1b << 0.0125552670891, -0.999755099723, 0.0182237714554,
         0.999598781151, 0.0130119051815, 0.0251588363115,
         -0.0253898008918, 0.0179005838253, 0.999517347078;
  Vector3d t1(-0.0198435579556, 0.0453689425024, 0.00786212447038);
  c.R_BS = R0;
  c.t_BS = t0;
  // p_cam1 = R_c1c0 * p_cam0 + t_c1c0 ; T_c1c0 = T_BS1^{-1} * T_BS0
  const Matrix3d Rc1c0 = R1b.transpose() * R0;
  const Vector3d tc1c0 = R1b.transpose() * (t0 - t1);
  cv::Mat Rcv = matFromEigen(Rc1c0);
  cv::Mat Tcv = (cv::Mat_<double>(3, 1) << tc1c0.x(), tc1c0.y(), tc1c0.z());
  cv::Mat R1cv, R2cv, P1cv, P2cv, Qcv;
  cv::stereoRectify(c.K0, c.D0, c.K1, c.D1, cv::Size(c.width, c.height), Rcv, Tcv, R1cv, R2cv,
                    P1cv, P2cv, Qcv, cv::CALIB_ZERO_DISPARITY, 0.0, cv::Size(c.width, c.height));
  c.R1cv = R1cv;
  c.R2cv = R2cv;
  c.P1cv = P1cv;
  c.P2cv = P2cv;
  c.Qcv = Qcv;
  c.K = P1cv(cv::Rect(0, 0, 3, 3)).clone();
  c.D = cv::Mat::zeros(1, 5, CV_64F);
  c.fx = c.K.at<double>(0, 0);
  c.fy = c.K.at<double>(1, 1);
  c.cx = c.K.at<double>(0, 2);
  c.cy = c.K.at<double>(1, 2);
  c.baseline = -P2cv.at<double>(0, 3) / c.fx;
  for (int r = 0; r < 3; ++r)
    for (int cc = 0; cc < 3; ++cc) c.R1(r, cc) = R1cv.at<double>(r, cc);
  cv::initUndistortRectifyMap(c.K0, c.D0, R1cv, P1cv, cv::Size(c.width, c.height), CV_32FC1, c.map0x,
                              c.map0y);
  cv::initUndistortRectifyMap(c.K1, c.D1, R2cv, P2cv, cv::Size(c.width, c.height), CV_32FC1, c.map1x,
                              c.map1y);
  c.sgbm_num_disparities = 96;
  return c;
}

struct Dataset {
  Calib calib;
  std::vector<FrameMeta> frames;
};

Dataset loadDataset(const std::string& dataset, const std::string& root, int maxFrames) {
  Dataset ds;
  if (dataset == "isaac") {
    ds.calib = makeIsaacCalib();
    const Table t = readCsv(root + "/sim_meta.csv");
    const int cf = t.col("frame_index"), ct = t.col("timestamp_ns"), c0 = t.col("cam0_file"),
              c1 = t.col("cam1_file");
    if (cf < 0 || ct < 0 || c0 < 0 || c1 < 0) throw std::runtime_error("sim_meta.csv columns missing");
    for (const auto& row : t.rows) {
      FrameMeta fm;
      fm.index = static_cast<int>(std::stod(row[cf]));
      fm.t = std::stod(row[ct]) * 1e-9;
      fm.left = root + "/" + row[c0];
      fm.right = root + "/" + row[c1];
      ds.frames.push_back(fm);
      if (maxFrames > 0 && static_cast<int>(ds.frames.size()) >= maxFrames) break;
    }
  } else if (dataset == "euroc") {
    ds.calib = makeEurocCalib();
    const Table t0 = readCsv(root + "/cam0/data.csv", true);
    const Table t1 = readCsv(root + "/cam1/data.csv", true);
    const int ct = t0.col("timestamp [ns]"), cf = t0.col("filename");
    const int ct1 = t1.col("timestamp [ns]"), cf1 = t1.col("filename");
    if (ct < 0 || cf < 0 || ct1 < 0 || cf1 < 0) throw std::runtime_error("euroc cam data header unexpected");
    const std::size_t n = std::min(t0.rows.size(), t1.rows.size());
    for (std::size_t i = 0; i < n; ++i) {
      FrameMeta fm;
      fm.index = static_cast<int>(i);
      fm.t = std::stod(t0.rows[i][ct]) * 1e-9;
      fm.left = root + "/cam0/data/" + t0.rows[i][cf];
      fm.right = root + "/cam1/data/" + t1.rows[i][cf1];
      ds.frames.push_back(fm);
      if (maxFrames > 0 && static_cast<int>(ds.frames.size()) >= maxFrames) break;
    }
  } else {
    throw std::runtime_error("unknown dataset: " + dataset + " (expected isaac|euroc)");
  }
  if (ds.frames.empty()) throw std::runtime_error("no frames loaded");
  return ds;
}

cv::Mat computeDisparity(const cv::Mat& left, const cv::Mat& right, const Calib& c) {
  cv::Ptr<cv::StereoSGBM> sgbm = cv::StereoSGBM::create(
      0, c.sgbm_num_disparities, 5, 8 * 25, 32 * 25, 1, 63, 10, 100, 2, cv::StereoSGBM::MODE_SGBM);
  cv::Mat disp16;
  sgbm->compute(left, right, disp16);
  cv::Mat disp;
  disp16.convertTo(disp, CV_32F, 1.0 / 16.0);
  return disp;
}

// Median stereo depth around a left feature position from SGBM disparity.
bool stereoDepthAt(const cv::Mat& disp, int u, int v, const Calib& c, double& z_out) {
  std::vector<float> ds;
  ds.reserve(49);
  for (int dy = -3; dy <= 3; ++dy) {
    for (int dx = -3; dx <= 3; ++dx) {
      const int x = u + dx, y = v + dy;
      if (x < 0 || y < 0 || x >= disp.cols || y >= disp.rows) continue;
      const float d = disp.at<float>(y, x);
      if (std::isfinite(d) && d >= 1.0f && d <= static_cast<float>(c.sgbm_num_disparities - 1)) {
        ds.push_back(d);
      }
    }
  }
  if (ds.size() < 10) return false;
  std::nth_element(ds.begin(), ds.begin() + ds.size() / 2, ds.end());
  const double d = ds[ds.size() / 2];
  if (!(d > 0.0)) return false;
  const double z = c.fx * c.baseline / d;
  const double zmax = (c.dataset == "euroc") ? 12.0 : 9.0;
  if (z < 0.45 || z > zmax) return false;
  z_out = z;
  return true;
}

std::vector<cv::Point2f> detectNewFeatures(const cv::Mat& gray,
                                          const std::vector<cv::Point2f>& existing, int want,
                                          int numDisp, int minDist = 10) {
  std::vector<cv::Point2f> out;
  if (want <= 0) return out;
  cv::Mat mask(gray.size(), CV_8UC1, cv::Scalar(255));
  const int b = 8;
  mask.rowRange(0, std::min(b, gray.rows)).setTo(0);
  mask.rowRange(std::max(0, gray.rows - b), gray.rows).setTo(0);
  mask.colRange(0, std::min(numDisp + 6, gray.cols)).setTo(0);
  mask.colRange(std::max(0, gray.cols - b), gray.cols).setTo(0);
  for (const auto& p : existing) {
    if (p.x >= 0 && p.y >= 0 && p.x < gray.cols && p.y < gray.rows) {
      cv::circle(mask, cv::Point(static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y))),
                 minDist, cv::Scalar(0), -1);
    }
  }
  std::vector<cv::Point2f> corners;
  cv::goodFeaturesToTrack(gray, corners, want, 0.03, minDist, mask, 7, false, 0.04);
  return corners;
}

Pose poseFromRt(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat Rcv;
  cv::Rodrigues(rvec, Rcv);
  Matrix3d Rcw;
  for (int r = 0; r < 3; ++r)
    for (int cc = 0; cc < 3; ++cc) Rcw(r, cc) = Rcv.at<double>(r, cc);
  const Vector3d tcw(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  Pose p;
  p.R = Rcw.transpose();
  p.t = -p.R * tcw;
  return p;
}

void rtFromPose(const Pose& p, cv::Mat& rvec, cv::Mat& tvec) {
  const Matrix3d Rcw = p.R.transpose();
  const Vector3d tcw = -Rcw * p.t;
  cv::Mat Rcv = matFromEigen(Rcw);
  cv::Rodrigues(Rcv, rvec);
  tvec = (cv::Mat_<double>(3, 1) << tcw.x(), tcw.y(), tcw.z());
}

struct Options {
  std::string dataset = "isaac";
  std::string data_root;
  std::string out_dir;
  int max_frames = 0;
  int target_features = 280;
  int min_corr = 15;
  int min_inliers = 12;
  double pnp_reproj_px = 2.5;
  double keep_reproj_px = 3.5;
  // Isaac P0 RTX frames have visible temporal rendering noise: its
  // forward-backward KLT error is ~2-4 px even when tracking is correct
  // (probe: 40->41 median FB 2.0px, 41->42 2.6px, 60->61 3.2px).  A tight
  // 0.8-1.5px gate destroyed the track set; 5px keeps ~85-100% and lets the
  // PnP-RANSAC step reject geometric outliers instead.
  double fb_thresh_px = 5.0;
  int max_new_per_frame = 120;
  int reset_after_fails = 3;
};

void writeOutputs(const Options& opt, const Calib& cal, const std::vector<FrameStat>& stats,
                  const std::vector<Pose>& poses, const std::vector<FrameMeta>& frames,
                  double wall_sec, int n_resets) {
  // trajectory_tum.txt
  {
    std::ofstream os(opt.out_dir + "/trajectory_tum.txt");
    if (!os) throw std::runtime_error("cannot write trajectory_tum.txt");
    os << std::fixed << std::setprecision(9);
    for (std::size_t i = 0; i < poses.size(); ++i) {
      const Quaterniond q(poses[i].R);
      os << frames[i].t << ' ' << poses[i].t.x() << ' ' << poses[i].t.y() << ' ' << poses[i].t.z()
         << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
  }
  // frames.csv
  {
    std::ofstream os(opt.out_dir + "/frames.csv");
    if (!os) throw std::runtime_error("cannot write frames.csv");
    os << "frame,t,ok,klt_survived,pnp_corr,inliers,new_landmarks,map_size,fail_streak,reset,pnp_ms,total_ms\n";
    os << std::fixed << std::setprecision(6);
    for (const auto& s : stats) {
      os << s.index << ',' << s.t << ',' << (s.ok ? 1 : 0) << ',' << s.klt_survived << ','
         << s.pnp_corr << ',' << s.inliers << ',' << s.new_landmarks << ',' << s.map_size << ','
         << s.fail_streak << ',' << (s.reset ? 1 : 0) << ',' << s.pnp_ms << ',' << s.total_ms
         << '\n';
    }
  }
  // calib_used.json
  {
    std::ofstream os(opt.out_dir + "/calib_used.json");
    if (!os) throw std::runtime_error("cannot write calib_used.json");
    os << std::setprecision(12);
    os << "{\n  \"dataset\": \"" << cal.dataset << "\",\n";
    os << "  \"width\": " << cal.width << ", \"height\": " << cal.height << ",\n";
    os << "  \"fx\": " << cal.fx << ", \"fy\": " << cal.fy << ", \"cx\": " << cal.cx
       << ", \"cy\": " << cal.cy << ", \"baseline_m\": " << cal.baseline << ",\n";
    os << "  \"rectified\": " << (cal.rectify ? "true" : "false") << ",\n";
    os << "  \"R_BS\": [";
    for (int r = 0; r < 3; ++r) {
      os << '[';
      for (int cc = 0; cc < 3; ++cc) {
        os << cal.R_BS(r, cc);
        if (cc < 2) os << ", ";
      }
      os << ']';
      if (r < 2) os << ", ";
    }
    os << "],\n  \"t_BS\": [" << cal.t_BS.x() << ", " << cal.t_BS.y() << ", " << cal.t_BS.z()
       << "],\n  \"R1\": [";
    for (int r = 0; r < 3; ++r) {
      os << '[';
      for (int cc = 0; cc < 3; ++cc) {
        os << cal.R1(r, cc);
        if (cc < 2) os << ", ";
      }
      os << ']';
      if (r < 2) os << ", ";
    }
    os << "]\n}\n";
  }
  // vo_run.json
  {
    std::ofstream os(opt.out_dir + "/vo_run.json");
    if (!os) throw std::runtime_error("cannot write vo_run.json");
    os << "{\n";
    os << "  \"method\": \"self-developed minimal stereo feature-reprojection VO (KLT + SGBM-depth landmarks + PnP-RANSAC/LM)\",\n";
    os << "  \"imu_fused\": false,\n";
    os << "  \"dataset\": \"" << opt.dataset << "\",\n";
    os << "  \"data_root\": \"" << opt.data_root << "\",\n";
    os << "  \"frames\": " << stats.size() << ",\n";
    os << "  \"max_frames\": " << opt.max_frames << ",\n";
    os << "  \"target_features\": " << opt.target_features << ",\n";
    os << "  \"min_corr\": " << opt.min_corr << ", \"min_inliers\": " << opt.min_inliers << ",\n";
    os << "  \"pnp_reproj_px\": " << opt.pnp_reproj_px << ", \"keep_reproj_px\": " << opt.keep_reproj_px
       << ",\n";
    os << "  \"fb_thresh_px\": " << opt.fb_thresh_px << ", \"max_new_per_frame\": "
       << opt.max_new_per_frame << ",\n";
    os << "  \"sgbm_num_disparities\": " << cal.sgbm_num_disparities << ",\n";
    os << "  \"reset_after_fails\": " << opt.reset_after_fails << ", \"resets\": " << n_resets << ",\n";
    os << "  \"wall_seconds\": " << wall_sec << "\n}\n";
  }
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* what) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "stereo_vo: missing value for %s\n", what);
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--dataset") opt.dataset = need("--dataset");
    else if (a == "--data-root") opt.data_root = need("--data-root");
    else if (a == "--out") opt.out_dir = need("--out");
    else if (a == "--max-frames") opt.max_frames = std::atoi(need("--max-frames"));
    else if (a == "--target-features") opt.target_features = std::atoi(need("--target-features"));
    else if (a == "--min-corr") opt.min_corr = std::atoi(need("--min-corr"));
    else if (a == "--min-inliers") opt.min_inliers = std::atoi(need("--min-inliers"));
    else if (a == "--pnp-reproj") opt.pnp_reproj_px = std::atof(need("--pnp-reproj"));
    else if (a == "--keep-reproj") opt.keep_reproj_px = std::atof(need("--keep-reproj"));
    else if (a == "--fb-thresh") opt.fb_thresh_px = std::atof(need("--fb-thresh"));
    else if (a == "--max-new") opt.max_new_per_frame = std::atoi(need("--max-new"));
    else if (a == "--help" || a == "-h") {
      std::printf("stereo_vo --dataset isaac|euroc --data-root DIR --out DIR [--max-frames N]\n");
      return 0;
    } else {
      std::fprintf(stderr, "stereo_vo: unknown arg %s\n", a.c_str());
      return 2;
    }
  }
  if (opt.data_root.empty() || opt.out_dir.empty()) {
    std::fprintf(stderr, "stereo_vo: --data-root and --out are required\n");
    return 2;
  }

  try {
    const auto wall0 = std::chrono::steady_clock::now();
    Dataset ds = loadDataset(opt.dataset, opt.data_root, opt.max_frames);
    const Calib& cal = ds.calib;
    std::printf("== stereo_vo: dataset=%s frames=%zu root=%s out=%s ==\n", opt.dataset.c_str(),
                ds.frames.size(), opt.data_root.c_str(), opt.out_dir.c_str());
    std::printf("calib: %dx%d fx=%.3f fy=%.3f cx=%.3f cy=%.3f baseline=%.5f rectify=%d R1_yaw_deg=%.4f\n",
                cal.width, cal.height, cal.fx, cal.fy, cal.cx, cal.cy, cal.baseline,
                cal.rectify ? 1 : 0,
                std::atan2(cal.R1(1, 0), cal.R1(0, 0)) * 180.0 / kPi);

    // ---- map / track state ----
    std::vector<Vector3d> landmarks;  // world 3D points
    std::vector<cv::Point2f> prevPts;
    std::vector<int> prevIds;
    cv::Mat prevGray;
    Pose prevPose;  // identity at frame 0
    Pose lastGoodPose;
    bool havePrev = false;
    int failStreak = 0;
    int nResets = 0;
    std::vector<Pose> poses;
    std::vector<FrameStat> stats;
    poses.reserve(ds.frames.size());
    stats.reserve(ds.frames.size());

    auto readGray = [&](const FrameMeta& fm, cv::Mat& left, cv::Mat& right) {
      cv::Mat l = cv::imread(fm.left, cv::IMREAD_GRAYSCALE);
      cv::Mat r = cv::imread(fm.right, cv::IMREAD_GRAYSCALE);
      if (l.empty() || r.empty()) throw std::runtime_error("cannot read " + fm.left + " / " + fm.right);
      if (l.cols != cal.width || l.rows != cal.height || r.cols != cal.width || r.rows != cal.height) {
        throw std::runtime_error("image size mismatch at frame " + std::to_string(fm.index));
      }
      if (cal.rectify) {
        cv::remap(l, left, cal.map0x, cal.map0y, cv::INTER_LINEAR);
        cv::remap(r, right, cal.map1x, cal.map1y, cv::INTER_LINEAR);
      } else {
        left = l;
        right = r;
      }
    };

    for (std::size_t fi = 0; fi < ds.frames.size(); ++fi) {
      const auto tFrame0 = std::chrono::steady_clock::now();
      const FrameMeta& fm = ds.frames[fi];
      FrameStat st;
      st.index = fm.index;
      st.t = fm.t;
      cv::Mat left, right;
      readGray(fm, left, right);
      const cv::Mat disp = computeDisparity(left, right, cal);
      const auto tPnp0 = std::chrono::steady_clock::now();

      if (fi == 0) {
        // ---- initialise: detect features + stereo depth -> landmarks at identity pose ----
        std::vector<cv::Point2f> corners = detectNewFeatures(left, {}, opt.target_features, cal.sgbm_num_disparities, 10);
        int nnew = 0;
        for (const auto& p : corners) {
          double z = 0.0;
          if (!stereoDepthAt(disp, static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)), cal, z))
            continue;
          const Vector3d pc((p.x - cal.cx) / cal.fx * z, (p.y - cal.cy) / cal.fy * z, z);
          landmarks.push_back(pc);  // identity pose: world == first camera frame
          prevPts.push_back(p);
          prevIds.push_back(static_cast<int>(landmarks.size()) - 1);
          ++nnew;
        }
        poses.push_back(Pose{});
        prevPose = Pose{};
        lastGoodPose = Pose{};
        havePrev = true;
        prevGray = left;
        st.ok = true;
        st.inliers = static_cast<int>(prevPts.size());
        st.new_landmarks = nnew;
        st.map_size = static_cast<int>(landmarks.size());
        st.pnp_ms = 0.0;
        st.total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tFrame0).count();
        stats.push_back(st);
        std::printf("[vo f000] init: features=%zu landmarks=%d (%.1f ms)\n", corners.size(), nnew, st.total_ms);
        continue;
      }

      // ---- KLT tracking with forward-backward check ----
      std::vector<cv::Point2f> curPts;
      std::vector<unsigned char> statusF, statusB;
      std::vector<float> errF, errB;
      const cv::Size win(31, 31);
      const cv::TermCriteria tc(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
      std::vector<cv::Point2f> backPts;
      if (!prevPts.empty()) {
        cv::calcOpticalFlowPyrLK(prevGray, left, prevPts, curPts, statusF, errF, win, 4, tc, 0, 1e-4);
        cv::calcOpticalFlowPyrLK(left, prevGray, curPts, backPts, statusB, errB, win, 4, tc, 0, 1e-4);
      }
      std::vector<cv::Point2f> keptPts;
      std::vector<int> keptIds;
      keptPts.reserve(prevPts.size());
      keptIds.reserve(prevIds.size());
      for (std::size_t k = 0; k < prevPts.size(); ++k) {
        if (!statusF[k] || !statusB[k]) continue;
        if (curPts[k].x < 4 || curPts[k].y < 4 || curPts[k].x >= cal.width - 4 || curPts[k].y >= cal.height - 4)
          continue;
        const cv::Point2f d = curPts[k] - backPts[k];
        if (std::sqrt(d.x * d.x + d.y * d.y) > opt.fb_thresh_px) continue;
        keptPts.push_back(curPts[k]);
        keptIds.push_back(prevIds[k]);
      }
      st.klt_survived = static_cast<int>(keptPts.size());

      // ---- PnP-RANSAC + LM reprojection pose ----
      std::vector<cv::Point3d> objPts;
      std::vector<cv::Point2d> imgPts;
      std::vector<int> objToKept;
      objPts.reserve(keptPts.size());
      imgPts.reserve(keptPts.size());
      for (std::size_t k = 0; k < keptPts.size(); ++k) {
        const int id = keptIds[k];
        if (id < 0 || id >= static_cast<int>(landmarks.size())) continue;
        const Vector3d& pw = landmarks[id];
        objPts.emplace_back(pw.x(), pw.y(), pw.z());
        imgPts.emplace_back(keptPts[k].x, keptPts[k].y);
        objToKept.push_back(static_cast<int>(k));
      }
      st.pnp_corr = static_cast<int>(objPts.size());
      bool pnpOk = false;
      Pose newPose = prevPose;
      std::vector<unsigned char> keepMask(keptPts.size(), 0);
      if (static_cast<int>(objPts.size()) >= opt.min_corr) {
        cv::Mat rvec, tvec;
        rtFromPose(prevPose, rvec, tvec);
        std::vector<int> inliers;
        try {
          const bool ok = cv::solvePnPRansac(objPts, imgPts, cal.K, cal.D, rvec, tvec, true, 300,
                                             opt.pnp_reproj_px, 0.999, inliers, cv::SOLVEPNP_ITERATIVE);
          if (ok && static_cast<int>(inliers.size()) >= opt.min_inliers) {
            std::vector<cv::Point3d> oi;
            std::vector<cv::Point2d> ii;
            oi.reserve(inliers.size());
            ii.reserve(inliers.size());
            for (int idx : inliers) {
              oi.push_back(objPts[idx]);
              ii.push_back(imgPts[idx]);
            }
            cv::solvePnPRefineLM(oi, ii, cal.K, cal.D, rvec, tvec);
            const Pose cand = poseFromRt(rvec, tvec);
            if (cand.R.allFinite() && cand.t.allFinite()) {
              // verify reprojection of all correspondences under refined pose
              std::vector<cv::Point2d> proj;
              cv::projectPoints(objPts, rvec, tvec, cal.K, cal.D, proj);
              int nInl = 0;
              for (std::size_t j = 0; j < objPts.size(); ++j) {
                const cv::Point2d dd = proj[j] - imgPts[j];
                if (std::sqrt(dd.x * dd.x + dd.y * dd.y) <= opt.keep_reproj_px) {
                  keepMask[objToKept[j]] = 1;
                  ++nInl;
                }
              }
              if (nInl >= opt.min_inliers) {
                newPose = cand;
                pnpOk = true;
                st.inliers = nInl;
              }
            }
          }
        } catch (const cv::Exception& e) {
          std::fprintf(stderr, "[vo f%03d] PnP exception: %s\n", fm.index, e.what());
        }
      }

      // ---- choose tracked set for next frame / handle failure ----
      std::vector<cv::Point2f> trackPts;
      std::vector<int> trackIds;
      if (pnpOk) {
        for (std::size_t k = 0; k < keptPts.size(); ++k) {
          if (keepMask[k]) {
            trackPts.push_back(keptPts[k]);
            trackIds.push_back(keptIds[k]);
          }
        }
        prevPose = newPose;
        lastGoodPose = newPose;
        failStreak = 0;
        st.ok = true;
      } else {
        ++failStreak;
        st.ok = false;
        // Hold last pose; keep all KLT-surviving tracks for another attempt.
        for (std::size_t k = 0; k < keptPts.size(); ++k) {
          if (keptIds[k] >= 0) {
            trackPts.push_back(keptPts[k]);
            trackIds.push_back(keptIds[k]);
          }
        }
        prevPose = lastGoodPose;
        st.fail_streak = failStreak;
        std::fprintf(stderr, "[vo f%03d] PnP FAILED (corr=%zu, failStreak=%d)\n", fm.index,
                     objPts.size(), failStreak);
      }

      // ---- recover: rebuild map at current frame if too many consecutive fails ----
      if (failStreak >= opt.reset_after_fails) {
        landmarks.clear();
        trackPts.clear();
        trackIds.clear();
        std::vector<cv::Point2f> corners = detectNewFeatures(left, {}, opt.target_features, cal.sgbm_num_disparities, 10);
        int nnew = 0;
        for (const auto& p : corners) {
          double z = 0.0;
          if (!stereoDepthAt(disp, static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)), cal, z))
            continue;
          const Vector3d pc((p.x - cal.cx) / cal.fx * z, (p.y - cal.cy) / cal.fy * z, z);
          const Vector3d pw = lastGoodPose.R * pc + lastGoodPose.t;
          landmarks.push_back(pw);
          trackPts.push_back(p);
          trackIds.push_back(static_cast<int>(landmarks.size()) - 1);
          ++nnew;
        }
        st.reset = true;
        st.new_landmarks = nnew;
        failStreak = 0;
        ++nResets;
        std::fprintf(stderr, "[vo f%03d] MAP RESET: %d landmarks at last good pose\n", fm.index, nnew);
      } else if (pnpOk) {
        // ---- map growth: new stereo landmarks from SGBM depth ----
        int want = opt.target_features - static_cast<int>(trackPts.size());
        if (want > 0) {
          want = std::min(want, opt.max_new_per_frame);
          std::vector<cv::Point2f> corners = detectNewFeatures(left, trackPts, want, cal.sgbm_num_disparities, 10);
          int nnew = 0;
          for (const auto& p : corners) {
            double z = 0.0;
            if (!stereoDepthAt(disp, static_cast<int>(std::lround(p.x)), static_cast<int>(std::lround(p.y)), cal, z))
              continue;
            const Vector3d pc((p.x - cal.cx) / cal.fx * z, (p.y - cal.cy) / cal.fy * z, z);
            const Vector3d pw = newPose.R * pc + newPose.t;
            if (!pw.allFinite()) continue;
            landmarks.push_back(pw);
            trackPts.push_back(p);
            trackIds.push_back(static_cast<int>(landmarks.size()) - 1);
            ++nnew;
          }
          st.new_landmarks = nnew;
        }
      }

      st.map_size = static_cast<int>(landmarks.size());
      st.pnp_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tPnp0).count();
      st.total_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tFrame0).count();
      poses.push_back(prevPose);
      stats.push_back(st);
      prevPts = std::move(trackPts);
      prevIds = std::move(trackIds);
      prevGray = left;
      prevPose = prevPose;

      if (fi < 8 || fi % 10 == 0 || fi + 1 == ds.frames.size()) {
        std::printf("[vo f%03d] ok=%d klt=%d corr=%d inl=%d new=%d map=%d |p|=%.3f fail=%d (%.1f ms)\n",
                    fm.index, st.ok ? 1 : 0, st.klt_survived, st.pnp_corr, st.inliers, st.new_landmarks,
                    st.map_size, prevPose.t.norm(), failStreak, st.total_ms);
      }
      if (fi % 100 == 0) std::fflush(stdout);
    }

    const auto wall1 = std::chrono::steady_clock::now();
    const double wallSec = std::chrono::duration<double>(wall1 - wall0).count();
    writeOutputs(opt, cal, stats, poses, ds.frames, wallSec, nResets);

    int nOk = 0, nFail = 0;
    double sumPnp = 0.0, sumTotal = 0.0;
    int minInl = 1000000, maxInl = 0;
    for (const auto& s : stats) {
      if (s.ok) ++nOk; else ++nFail;
      sumPnp += s.pnp_ms;
      sumTotal += s.total_ms;
      if (s.index > 0) {
        minInl = std::min(minInl, s.inliers);
        maxInl = std::max(maxInl, s.inliers);
      }
    }
    std::printf("\nsummary: frames=%zu pose_ok=%d pose_fail=%d resets=%d map=%zu | corr/inlier per ok frame: min=%d max=%d | mean_pnp=%.1f ms mean_total=%.1f ms | wall=%.2f s\n",
                stats.size(), nOk, nFail, nResets, landmarks.size(), minInl, maxInl,
                sumPnp / static_cast<double>(stats.size()), sumTotal / static_cast<double>(stats.size()),
                wallSec);
    std::printf("wrote %s/trajectory_tum.txt, frames.csv, calib_used.json, vo_run.json\n", opt.out_dir.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "stereo_vo: error: %s\n", e.what());
    return 1;
  }
}
