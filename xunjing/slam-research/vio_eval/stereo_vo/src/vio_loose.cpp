// vio_loose.cpp -- loosely-coupled stereo VO + IMU ESKF (task-11, if time).
//
// What this is (and is NOT)
// -------------------------
//   * Input: the self-developed stereo feature-reprojection VO trajectory
//     (stereo_vo binary, PnP-RANSAC/LM) + Isaac P0 PhysX IMU (200 Hz).
//   * IMU prediction: reuses the 15-dim error-state midpoint propagator and
//     F/Q of xunjing/slam/imu/imu_propagation.hpp (read-only include from
//     stereo-inertial-iekf; that project is NOT modified).
//   * Measurement: the VO camera pose converted to the body pose
//     (T_wb_meas = T_wc_vo * T_BS^{-1}) is used as a 6-DoF absolute pose
//     measurement in an error-state EKF update:
//         y = [p_meas - p; Log(R_est^T R_meas)],  H = [-I 0 0 0 0; 0 0 -I 0 0]
//         dx = -K y,  P <- (I-KH)P(I-KH)^T + K R K^T,  x <- x (+) dx.
//     This is LOOSELY-COUPLED VIO (pose-level fusion).  It is NOT a tightly
//     coupled feature-reprojection VIO: landmarks are not in the estimation
//     state and are not jointly optimised with IMU; no sliding window / BA.
//   * The VO world frame = first camera frame; gravity in that frame is
//     derived from the known cam0->body extrinsic (T_BS) and the body-frame
//     z-up convention (Isaac P0; calib.json), NOT from GT.
//   * Evaluated only afterwards against gt.csv via evaluate_vo.py.
//
// Datasets: Isaac P0 only (gravity convention known: body FLU z-up).
//
// Outputs (--out DIR):
//   trajectory_vio_tum.txt          loose VIO camera poses (TUM)
//   trajectory_vo_same_times.txt    VO poses at the same times (copy/reference)
//   trajectory_imu_openloop_tum.txt pure IMU open-loop camera poses
//   vio_updates.csv                 per-camera-frame innovation / correction
//   vio_loose_run.json              config & counts
//
// Usage:
//   vio_loose --data-root ../isaac_sim/out/warehouse_smoke_01
//             --vo-traj ../vio_eval/results/isaac_p0_vo/trajectory_tum.txt
//             --out ../vio_eval/results/isaac_p0_vio_loose
//

#include <Eigen/Core>
#include <Eigen/Geometry>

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

#include "xunjing/slam/imu/imu_propagation.hpp"
#include "xunjing/slam/math/so3.hpp"
#include "xunjing/slam/types.hpp"

using namespace xunjing::slam;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace {

using Mat6 = Eigen::Matrix<double, 6, 6>;
constexpr double kPi = 3.14159265358979323846;

struct VoPose {
  double t = 0.0;
  Matrix3d R_wc = Matrix3d::Identity();  // camera -> VO world
  Vector3d p_wc = Vector3d::Zero();
};

std::vector<VoPose> loadTum(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::vector<VoPose> out;
  std::string line;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    double t, tx, ty, tz, qx, qy, qz, qw;
    if (!(ss >> t >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
    Quaterniond q(qw, qx, qy, qz);
    q.normalize();
    VoPose p;
    p.t = t;
    p.p_wc = Vector3d(tx, ty, tz);
    p.R_wc = q.toRotationMatrix();
    out.push_back(p);
  }
  std::sort(out.begin(), out.end(), [](const VoPose& a, const VoPose& b) { return a.t < b.t; });
  return out;
}

std::vector<ImuSample> loadImu(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open " + path);
  std::string line;
  if (!std::getline(in, line)) throw std::runtime_error("empty imu.csv");
  // header: timestamp_ns,gx,gy,gz,ax,ay,az
  std::vector<ImuSample> out;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::vector<double> v;
    std::string cur;
    for (char c : line) {
      if (c == ',') {
        v.push_back(std::stod(cur));
        cur.clear();
      } else if (c != '\r') {
        cur.push_back(c);
      }
    }
    v.push_back(std::stod(cur));
    if (v.size() < 7) continue;
    ImuSample s;
    s.timestamp = v[0] * 1e-9;
    s.gyro = Vector3d(v[1], v[2], v[3]);
    s.accel = Vector3d(v[4], v[5], v[6]);
    out.push_back(s);
  }
  std::sort(out.begin(), out.end(), [](const ImuSample& a, const ImuSample& b) { return a.timestamp < b.timestamp; });
  return out;
}

// T_BS for Isaac P0 cam0: raw/rect camera optical -> body (calib_used: R_BS,t_BS; R1=I).
const Matrix3d kR_BS = (Matrix3d() << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0).finished();
const Vector3d kt_BS(0.22, 0.06, 0.50);

void writeTum(const std::string& path, const std::vector<VoPose>& poses) {
  std::ofstream os(path);
  if (!os) throw std::runtime_error("cannot write " + path);
  os << std::fixed << std::setprecision(9);
  for (const auto& p : poses) {
    const Quaterniond q(p.R_wc);
    os << p.t << ' ' << p.p_wc.x() << ' ' << p.p_wc.y() << ' ' << p.p_wc.z() << ' ' << q.x()
       << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
  }
}

struct Options {
  std::string data_root;
  std::string vo_traj;
  std::string out_dir;
  double sigma_pos = 0.010;   // VO pose measurement std [m]
  double sigma_rot = 0.005;   // VO pose measurement std [rad]
  double init_pos_std = 0.010;
  double init_vel_std = 0.020;
  double init_rot_std = 0.005;
  double init_bg_std = 0.0005;
  double init_ba_std = 0.005;
  double noise_gyro = 0.0005;   // filter IMU noise densities
  double noise_accel = 0.005;
  double noise_bg_rw = 1e-5;
  double noise_ba_rw = 1e-4;
};

// Camera pose from body pose: T_wc = T_wb * T_BS.
inline void cameraFromBody(const ImuState& s, Matrix3d& R_wc, Vector3d& p_wc) {
  R_wc = s.R * kR_BS;
  p_wc = s.p + s.R * kt_BS;
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](const char* w) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "vio_loose: missing %s\n", w);
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--data-root") opt.data_root = need("--data-root");
    else if (a == "--vo-traj") opt.vo_traj = need("--vo-traj");
    else if (a == "--out") opt.out_dir = need("--out");
    else if (a == "--sigma-pos") opt.sigma_pos = std::atof(need("--sigma-pos"));
    else if (a == "--sigma-rot") opt.sigma_rot = std::atof(need("--sigma-rot"));
    else if (a == "--noise-gyro") opt.noise_gyro = std::atof(need("--noise-gyro"));
    else if (a == "--noise-accel") opt.noise_accel = std::atof(need("--noise-accel"));
    else if (a == "--init-vel-std") opt.init_vel_std = std::atof(need("--init-vel-std"));
    else if (a == "--help" || a == "-h") {
      std::printf("vio_loose --data-root DIR --vo-traj TUM --out DIR [--sigma-pos M --sigma-rot RAD ...]\n");
      return 0;
    } else {
      std::fprintf(stderr, "vio_loose: unknown arg %s\n", a.c_str());
      return 2;
    }
  }
  if (opt.data_root.empty() || opt.vo_traj.empty() || opt.out_dir.empty()) {
    std::fprintf(stderr, "vio_loose: --data-root --vo-traj --out are required\n");
    return 2;
  }

  try {
    const auto wall0 = std::chrono::steady_clock::now();
    const std::vector<VoPose> vo = loadTum(opt.vo_traj);
    const std::vector<ImuSample> imu = loadImu(opt.data_root + "/imu.csv");
    if (vo.size() < 2 || imu.size() < 2) throw std::runtime_error("empty VO or IMU data");
    std::printf("== vio_loose (loosely-coupled: IMU ESKF + VO 6-DoF pose measurement) ==\n");
    std::printf("VO poses=%zu (t=%.3f..%.3f), IMU samples=%zu (t=%.3f..%.3f)\n", vo.size(), vo[0].t,
                vo.back().t, imu.size(), imu[0].timestamp, imu.back().timestamp);

    // ---- initial state: T_WB0 = T_WC0 * T_BS^{-1}; v=0; biases=0 ----
    const Matrix3d R_BS_T = kR_BS.transpose();
    ImuState st;
    st.R = vo[0].R_wc * R_BS_T;
    st.p = vo[0].p_wc - st.R * kt_BS;
    st.v = Vector3d::Zero();
    st.bg = Vector3d::Zero();
    st.ba = Vector3d::Zero();
    const ImuState init_state = st;
    // Gravity in VO world = R_WB0 * g_body, g_body = (0,0,-9.80665) (body z-up).
    const Vector3d gravity = st.R * Vector3d(0.0, 0.0, -kStandardGravity);

    ImuState open_state = st;

    Mat15 P = Mat15::Zero();
    P.block<3, 3>(kIdxP, kIdxP) = Mat3::Identity() * (opt.init_pos_std * opt.init_pos_std);
    P.block<3, 3>(kIdxV, kIdxV) = Mat3::Identity() * (opt.init_vel_std * opt.init_vel_std);
    P.block<3, 3>(kIdxTheta, kIdxTheta) = Mat3::Identity() * (opt.init_rot_std * opt.init_rot_std);
    P.block<3, 3>(kIdxBg, kIdxBg) = Mat3::Identity() * (opt.init_bg_std * opt.init_bg_std);
    P.block<3, 3>(kIdxBa, kIdxBa) = Mat3::Identity() * (opt.init_ba_std * opt.init_ba_std);

    ImuNoiseParams noise;
    noise.gyro_noise_density = opt.noise_gyro;
    noise.accel_noise_density = opt.noise_accel;
    noise.gyro_bias_random_walk = opt.noise_bg_rw;
    noise.accel_bias_random_walk = opt.noise_ba_rw;
    imu::ImuPropagator prop(noise, gravity);

    Mat6 Rm = Mat6::Zero();
    Rm.block<3, 3>(0, 0) = Mat3::Identity() * (opt.sigma_pos * opt.sigma_pos);
    Rm.block<3, 3>(3, 3) = Mat3::Identity() * (opt.sigma_rot * opt.sigma_rot);

    std::vector<VoPose> fused_poses, vo_same, open_poses;
    auto pushCam = [](std::vector<VoPose>& v, double t, const ImuState& s) {
      VoPose p;
      p.t = t;
      cameraFromBody(s, p.R_wc, p.p_wc);
      v.push_back(p);
    };
    pushCam(fused_poses, vo[0].t, st);
    vo_same.push_back(vo[0]);
    pushCam(open_poses, vo[0].t, open_state);

    // align first IMU sample index at/after VO start: use the last sample <= t0
    std::size_t k = 0;
    while (k + 1 < imu.size() && imu[k + 1].timestamp <= vo[0].t + 1e-9) ++k;

    struct UpdateStat {
      double t;
      double innov_pos;
      double innov_rot_deg;
      double dx_pos;
      double dx_rot_deg;
      double traceP;
    };
    std::vector<UpdateStat> update_stats;
    int n_updates = 0, n_imu_steps = 0;

    for (std::size_t ci = 1; ci < vo.size(); ++ci) {
      const double tc = vo[ci].t;
      // ---- IMU propagation up to camera timestamp ----
      while (k + 1 < imu.size() && imu[k + 1].timestamp <= tc + 1e-9) {
        const imu::ImuPropagationResult pr = prop.propagate(st, P, imu[k], imu[k + 1]);
        st = pr.state;
        P = 0.5 * (pr.P + pr.P.transpose());
        open_state = imu::integrateMidpoint(open_state, imu[k], imu[k + 1], gravity);
        ++k;
        ++n_imu_steps;
      }

      // ---- measurement: VO camera pose -> body pose: T_wb_meas = T_wc_vo * T_BS^{-1} ----
      const Matrix3d R_wb_meas = vo[ci].R_wc * R_BS_T;
      const Vector3d p_wb_meas = vo[ci].p_wc - R_wb_meas * kt_BS;
      const Vector3d y_p = p_wb_meas - st.p;
      const Vector3d y_rot = so3::log(st.R.transpose() * R_wb_meas);  // est -> meas

      // H (6x15) = [ -I 0 0 0 0 ; 0 0 -I 0 0 ]; residual r(δx) ~ y + H δx
      Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
      H.block<3, 3>(0, kIdxP) = -Mat3::Identity();
      H.block<3, 3>(3, kIdxTheta) = -Mat3::Identity();
      const Mat6 S = H * P * H.transpose() + Rm;
      const Eigen::Matrix<double, 15, 6> K = P * H.transpose() * S.inverse();
      Eigen::Matrix<double, 6, 1> r;
      r << y_p, y_rot;
      const Vec15 dx = -K * r;
      // covariance update (Joseph form)
      const Mat15 IKH = Mat15::Identity() - K * H;
      P = IKH * P * IKH.transpose() + K * Rm * K.transpose();
      P = 0.5 * (P + P.transpose());
      st = imu::applyErrorState(st, ImuError::fromVector(dx));
      ++n_updates;

      UpdateStat us;
      us.t = tc;
      us.innov_pos = y_p.norm();
      us.innov_rot_deg = y_rot.norm() * 180.0 / kPi;
      us.dx_pos = dx.segment<3>(kIdxP).norm();
      us.dx_rot_deg = dx.segment<3>(kIdxTheta).norm() * 180.0 / kPi;
      us.traceP = P.trace();
      update_stats.push_back(us);

      pushCam(fused_poses, tc, st);
      vo_same.push_back(vo[ci]);
      pushCam(open_poses, tc, open_state);
    }

    writeTum(opt.out_dir + "/trajectory_vio_tum.txt", fused_poses);
    writeTum(opt.out_dir + "/trajectory_vo_same_times.txt", vo_same);
    writeTum(opt.out_dir + "/trajectory_imu_openloop_tum.txt", open_poses);

    {
      std::ofstream os(opt.out_dir + "/vio_updates.csv");
      os << "t,innov_pos_m,innov_rot_deg,dx_pos_m,dx_rot_deg,traceP\n";
      os << std::fixed << std::setprecision(6);
      for (const auto& u : update_stats)
        os << u.t << ',' << u.innov_pos << ',' << u.innov_rot_deg << ',' << u.dx_pos << ','
           << u.dx_rot_deg << ',' << u.traceP << '\n';
    }

    const auto wall1 = std::chrono::steady_clock::now();
    const double wall_sec = std::chrono::duration<double>(wall1 - wall0).count();
    double mean_innov_pos = 0.0, mean_innov_rot = 0.0, mean_dx_pos = 0.0, mean_dx_rot = 0.0;
    for (const auto& u : update_stats) {
      mean_innov_pos += u.innov_pos;
      mean_innov_rot += u.innov_rot_deg;
      mean_dx_pos += u.dx_pos;
      mean_dx_rot += u.dx_rot_deg;
    }
    const double den = update_stats.empty() ? 1.0 : static_cast<double>(update_stats.size());
    mean_innov_pos /= den;
    mean_innov_rot /= den;
    mean_dx_pos /= den;
    mean_dx_rot /= den;
    {
      std::ofstream os(opt.out_dir + "/vio_loose_run.json");
      os << std::setprecision(10);
      os << "{\n";
      os << "  \"method\": \"loosely-coupled VIO: 15-dim IMU ESKF prediction + absolute VO camera-pose measurement (6-DoF), no landmark states\",\n";
      os << "  \"tightly_coupled\": false,\n";
      os << "  \"dataset\": \"isaac\",\n";
      os << "  \"vo_traj\": \"" << opt.vo_traj << "\",\n";
      os << "  \"vo_poses\": " << vo.size() << ",\n";
      os << "  \"imu_samples\": " << imu.size() << ",\n";
      os << "  \"imu_steps\": " << n_imu_steps << ",\n";
      os << "  \"pose_updates\": " << n_updates << ",\n";
      os << "  \"sigma_pos_m\": " << opt.sigma_pos << ", \"sigma_rot_rad\": " << opt.sigma_rot << ",\n";
      os << "  \"imu_noise_gyro\": " << opt.noise_gyro << ", \"imu_noise_accel\": " << opt.noise_accel << ",\n";
      os << "  \"initial_body_pose_in_vo_world\": {\"p\": [" << init_state.p.x() << ", "
         << init_state.p.y() << ", " << init_state.p.z() << "], \"R\": [";
      for (int r = 0; r < 3; ++r) {
        os << '[';
        for (int cc = 0; cc < 3; ++cc) {
          os << init_state.R(r, cc);
          if (cc < 2) os << ", ";
        }
        os << ']';
        if (r < 2) os << ", ";
      }
      os << "]},\n";
      os << "  \"gravity_in_vo_world\": [" << gravity.x() << ", " << gravity.y() << ", " << gravity.z() << "],\n";
      os << "  \"mean_innovation_pos_m\": " << mean_innov_pos << ", \"mean_innovation_rot_deg\": " << mean_innov_rot << ",\n";
      os << "  \"mean_correction_pos_m\": " << mean_dx_pos << ", \"mean_correction_rot_deg\": " << mean_dx_rot << ",\n";
      os << "  \"wall_seconds\": " << wall_sec << "\n}\n";
    }

    std::printf("updates=%d imu_steps=%d | mean innovation pos=%.4f m rot=%.4f deg | mean correction pos=%.4f m rot=%.4f deg | wall=%.2f s\n",
                n_updates, n_imu_steps, mean_innov_pos, mean_innov_rot, mean_dx_pos, mean_dx_rot, wall_sec);
    std::printf("wrote %s/trajectory_vio_tum.txt, trajectory_vo_same_times.txt, trajectory_imu_openloop_tum.txt, vio_updates.csv, vio_loose_run.json\n",
                opt.out_dir.c_str());
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "vio_loose: error: %s\n", e.what());
    return 1;
  }
}
