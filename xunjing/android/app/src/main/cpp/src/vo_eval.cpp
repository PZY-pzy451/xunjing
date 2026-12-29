// Native evaluation of stereo_vo output against Isaac P0 GT (Eigen only, no OpenCV).
// Mirrors stereo_vo/scripts/evaluate_vo.py for the main metrics; the Python evaluator
// remains the authoritative cross-check on the host.
#include "vo_eval.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace xunjing::vo {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTolIsaac = 0.004;

struct PoseRow {
    double t = 0.0;
    Vector3d p = Vector3d::Zero();
    Matrix3d R = Matrix3d::Identity();
};

std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (const char ch : line) {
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

bool parseDouble(const std::string& text, double& out) {
    try {
        std::size_t used = 0;
        const double v = std::stod(text, &used);
        if (used == 0 || !std::isfinite(v)) return false;
        out = v;
        return true;
    } catch (...) {
        return false;
    }
}

Matrix3d quatXyzwToR(double qx, double qy, double qz, double qw) {
    Eigen::Quaterniond q(qw, qx, qy, qz);
    q.normalize();
    return q.toRotationMatrix();
}

double rotAngleDeg(const Matrix3d& R) {
    const double c = std::max(-1.0, std::min(1.0, (R.trace() - 1.0) * 0.5));
    return std::acos(c) * 180.0 / kPi;
}

double percentile(std::vector<double> values, double p) {
    if (values.empty()) return 0.0;
    std::sort(values.begin(), values.end());
    const double pos = p * static_cast<double>(values.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = static_cast<std::size_t>(std::ceil(pos));
    const double frac = pos - static_cast<double>(lo);
    return values[lo] + (values[hi] - values[lo]) * frac;
}

bool loadGt(const std::string& path, std::vector<PoseRow>& rows, std::string& err) {
    std::ifstream in(path);
    if (!in) {
        err = "cannot open GT file: " + path;
        return false;
    }
    std::string line;
    if (!std::getline(in, line)) {
        err = "empty GT file: " + path;
        return false;
    }
    const std::vector<std::string> header = splitCsv(line);
    auto col = [&header](const std::string& name) -> int {
        for (std::size_t i = 0; i < header.size(); ++i)
            if (header[i] == name) return static_cast<int>(i);
        return -1;
    };
    const int ci = col("timestamp_ns"), ctx = col("tx"), cty = col("ty"), ctz = col("tz");
    const int cqx = col("qx"), cqy = col("qy"), cqz = col("qz"), cqw = col("qw");
    if (ci < 0 || ctx < 0 || cty < 0 || ctz < 0 || cqx < 0 || cqy < 0 || cqz < 0 || cqw < 0) {
        err = "GT header missing expected columns: " + path;
        return false;
    }
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        const std::vector<std::string> v = splitCsv(line);
        const std::size_t need = static_cast<std::size_t>(
            std::max({ci, ctx, cty, ctz, cqx, cqy, cqz, cqw}));
        if (v.size() <= need) continue;
        double tns = 0.0, tx = 0.0, ty = 0.0, tz = 0.0, qx = 0.0, qy = 0.0, qz = 0.0, qw = 0.0;
        if (!parseDouble(v[ci], tns) || !parseDouble(v[ctx], tx) || !parseDouble(v[cty], ty) ||
            !parseDouble(v[ctz], tz) || !parseDouble(v[cqx], qx) || !parseDouble(v[cqy], qy) ||
            !parseDouble(v[cqz], qz) || !parseDouble(v[cqw], qw)) {
            continue;
        }
        PoseRow r;
        r.t = tns * 1e-9;
        r.p = Vector3d(tx, ty, tz);
        r.R = quatXyzwToR(qx, qy, qz, qw);
        rows.push_back(r);
    }
    if (rows.empty()) {
        err = "no GT rows parsed: " + path;
        return false;
    }
    std::sort(rows.begin(), rows.end(), [](const PoseRow& a, const PoseRow& b) { return a.t < b.t; });
    return true;
}

bool loadTrajectory(const std::string& path, std::vector<PoseRow>& rows, std::string& err) {
    std::ifstream in(path);
    if (!in) {
        err = "cannot open trajectory: " + path;
        return false;
    }
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        double t = 0.0, tx = 0.0, ty = 0.0, tz = 0.0, qx = 0.0, qy = 0.0, qz = 0.0, qw = 0.0;
        if (!(ss >> t >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
        if (!std::isfinite(t) || !std::isfinite(tx) || !std::isfinite(qw)) continue;
        PoseRow r;
        r.t = t;
        r.p = Vector3d(tx, ty, tz);
        r.R = quatXyzwToR(qx, qy, qz, qw);
        rows.push_back(r);
    }
    if (rows.empty()) {
        err = "no trajectory rows parsed: " + path;
        return false;
    }
    std::sort(rows.begin(), rows.end(), [](const PoseRow& a, const PoseRow& b) { return a.t < b.t; });
    return true;
}

struct RpeResult {
    int n_pairs = 0;
    double trans_rmse_m = 0.0;
    double rot_rmse_deg = 0.0;
};

RpeResult computeRpe(const std::vector<double>& ts, const std::vector<Vector3d>& pg,
                     const std::vector<Matrix3d>& Rg, const std::vector<Vector3d>& pe,
                     const std::vector<Matrix3d>& Re, double dt, double tol = 0.03) {
    std::vector<double> te;
    std::vector<double> re;
    const std::size_t n = ts.size();
    std::size_t j = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double target = ts[i] + dt;
        j = std::max(j, i + 1);
        while (j < n && ts[j] < target - tol) ++j;
        if (j >= n) break;
        if (std::abs((ts[j] - ts[i]) - dt) > tol) continue;
        const Vector3d tg = Rg[i].transpose() * (pg[j] - pg[i]);
        const Matrix3d Rgrel = Rg[i].transpose() * Rg[j];
        const Vector3d tee = Re[i].transpose() * (pe[j] - pe[i]);
        const Matrix3d Rerel = Re[i].transpose() * Re[j];
        te.push_back((tee - tg).norm());
        re.push_back(rotAngleDeg(Rgrel.transpose() * Rerel));
    }
    RpeResult out;
    out.n_pairs = static_cast<int>(te.size());
    if (te.empty()) return out;
    double sum_t = 0.0, sum_r = 0.0;
    for (std::size_t k = 0; k < te.size(); ++k) {
        sum_t += te[k] * te[k];
        sum_r += re[k] * re[k];
    }
    out.trans_rmse_m = std::sqrt(sum_t / static_cast<double>(te.size()));
    out.rot_rmse_deg = std::sqrt(sum_r / static_cast<double>(re.size()));
    return out;
}

}  // namespace

EvalMetrics evaluateIsaacVo(const std::string& trajectory_tum_path, const std::string& gt_csv_path) {
    EvalMetrics m;
    try {
        std::vector<PoseRow> gt_body;
        std::vector<PoseRow> est;
        std::string err;
        if (!loadGt(gt_csv_path, gt_body, err)) {
            m.error = err;
            return m;
        }
        if (!loadTrajectory(trajectory_tum_path, est, err)) {
            m.error = err;
            return m;
        }

        // Isaac P0 cam0 -> body extrinsics (identical to makeIsaacCalib() in stereo_vo.cpp).
        Matrix3d R_BS;
        R_BS << 0.0, 0.0, 1.0,
                -1.0, 0.0, 0.0,
                 0.0, -1.0, 0.0;
        const Vector3d t_BS(0.22, 0.06, 0.50);
        // GT camera optical pose: T_WC = T_WB * T_BS (R1 = identity for Isaac).
        std::vector<Vector3d> p_gt(gt_body.size());
        std::vector<Matrix3d> R_gt(gt_body.size());
        for (std::size_t i = 0; i < gt_body.size(); ++i) {
            p_gt[i] = gt_body[i].p + gt_body[i].R * t_BS;
            R_gt[i] = gt_body[i].R * R_BS;
        }

        // Nearest-timestamp matching within tolerance.
        std::vector<std::size_t> match_est;
        std::vector<std::size_t> match_gt;
        for (std::size_t ei = 0; ei < est.size(); ++ei) {
            const PoseRow& e = est[ei];
            std::size_t lo = 0, hi = gt_body.size();
            while (lo < hi) {
                const std::size_t mid = (lo + hi) / 2;
                if (gt_body[mid].t < e.t) lo = mid + 1;
                else hi = mid;
            }
            std::size_t best = lo < gt_body.size() ? lo : gt_body.size() - 1;
            if (lo > 0 && std::abs(gt_body[lo - 1].t - e.t) <= std::abs(gt_body[best].t - e.t))
                best = lo - 1;
            if (std::abs(gt_body[best].t - e.t) <= kTolIsaac) {
                match_est.push_back(ei);
                match_gt.push_back(best);
            }
        }

        m.n_est_poses = static_cast<int>(est.size());
        m.n_matched = static_cast<int>(match_est.size());
        m.match_tolerance_s = kTolIsaac;
        m.coverage_fraction = est.empty() ? 0.0 : static_cast<double>(match_est.size()) / static_cast<double>(est.size());
        m.est_duration_s = est.back().t - est.front().t;
        if (match_est.size() < 3) {
            m.error = "too few matched estimates: " + std::to_string(match_est.size()) + "/" + std::to_string(est.size());
            return m;
        }

        std::vector<Vector3d> pe, pg;
        std::vector<Matrix3d> Re, Rg;
        std::vector<double> ts;
        for (std::size_t k = 0; k < match_est.size(); ++k) {
            const PoseRow& e = est[match_est[k]];
            pe.push_back(e.p);
            Re.push_back(e.R);
            ts.push_back(e.t);
            pg.push_back(p_gt[match_gt[k]]);
            Rg.push_back(R_gt[match_gt[k]]);
        }

        // SE(3) Umeyama alignment (no scale).
        Vector3d mu_e = Vector3d::Zero(), mu_g = Vector3d::Zero();
        for (std::size_t k = 0; k < pe.size(); ++k) {
            mu_e += pe[k];
            mu_g += pg[k];
        }
        mu_e /= static_cast<double>(pe.size());
        mu_g /= static_cast<double>(pg.size());
        Matrix3d H = Matrix3d::Zero();
        for (std::size_t k = 0; k < pe.size(); ++k) {
            H += (pe[k] - mu_e) * (pg[k] - mu_g).transpose();
        }
        Eigen::JacobiSVD<Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        const Matrix3d U = svd.matrixU();
        const Matrix3d V = svd.matrixV();
        const double d = ((V * U.transpose()).determinant() < 0.0) ? -1.0 : 1.0;
        Matrix3d D = Matrix3d::Identity();
        D(2, 2) = d;
        const Matrix3d R_al = V * D * U.transpose();
        const Vector3d t_al = mu_g - R_al * mu_e;
        std::vector<Vector3d> pe_al(pe.size());
        std::vector<Matrix3d> Re_al(pe.size());
        for (std::size_t k = 0; k < pe.size(); ++k) {
            pe_al[k] = R_al * pe[k] + t_al;
            Re_al[k] = R_al * Re[k];
        }

        // Position/rotation errors after alignment.
        std::vector<double> pos_err(pe.size()), rot_err(pe.size());
        for (std::size_t k = 0; k < pe.size(); ++k) {
            pos_err[k] = (pe_al[k] - pg[k]).norm();
            rot_err[k] = rotAngleDeg(Rg[k].transpose() * Re_al[k]);
        }
        double sum_sq = 0.0, sum = 0.0, mn = pos_err[0], mx = pos_err[0];
        for (const double e : pos_err) {
            sum += e;
            sum_sq += e * e;
            mn = std::min(mn, e);
            mx = std::max(mx, e);
        }
        const double n = static_cast<double>(pos_err.size());
        m.ate_rmse_m = std::sqrt(sum_sq / n);
        m.ate_mean_m = sum / n;
        m.ate_median_m = percentile(pos_err, 0.5);
        m.ate_p95_m = percentile(pos_err, 0.95);
        m.ate_min_m = mn;
        m.ate_max_m = mx;
        m.terminal_error_m = pos_err.back();
        double var = 0.0;
        for (const double e : pos_err) var += (e - m.ate_mean_m) * (e - m.ate_mean_m);
        m.ate_std_m = std::sqrt(var / n);
        double late_sq = 0.0;
        const std::size_t late0 = static_cast<std::size_t>(0.75 * static_cast<double>(pos_err.size()));
        for (std::size_t k = late0; k < pos_err.size(); ++k) late_sq += pos_err[k] * pos_err[k];
        m.late_quarter_ate_rmse_m = std::sqrt(late_sq / static_cast<double>(pos_err.size() - late0));

        double rsum = 0.0, rsum_sq = 0.0, rmax = 0.0;
        for (const double e : rot_err) {
            rsum += e;
            rsum_sq += e * e;
            rmax = std::max(rmax, e);
        }
        m.rot_mean_deg = rsum / n;
        m.rot_rmse_deg = std::sqrt(rsum_sq / n);
        m.rot_median_deg = percentile(rot_err, 0.5);
        m.rot_max_deg = rmax;

        // Orientation-anchored secondary alignment.
        const Matrix3d R_ao = Rg[0] * Re[0].transpose();
        Vector3d t_ao = Vector3d::Zero();
        for (std::size_t k = 0; k < pe.size(); ++k) t_ao += pg[k] - R_ao * pe[k];
        t_ao /= n;
        double ao_sq = 0.0, aor_sq = 0.0, aor_max = 0.0;
        for (std::size_t k = 0; k < pe.size(); ++k) {
            const Vector3d p_ao = R_ao * pe[k] + t_ao;
            const double e = (p_ao - pg[k]).norm();
            const double re = rotAngleDeg(Rg[k].transpose() * (R_ao * Re[k]));
            ao_sq += e * e;
            aor_sq += re * re;
            aor_max = std::max(aor_max, re);
        }
        m.ate_rmse_orientation_anchored_m = std::sqrt(ao_sq / n);
        m.rot_rmse_deg_orientation_anchored = std::sqrt(aor_sq / n);
        m.rot_max_deg_orientation_anchored = aor_max;

        // Path lengths (GT path over matched poses; est path of aligned poses).
        double gt_path = 0.0, est_path = 0.0;
        for (std::size_t k = 1; k < pe.size(); ++k) {
            gt_path += (pg[k] - pg[k - 1]).norm();
            est_path += (pe_al[k] - pe_al[k - 1]).norm();
        }
        m.gt_path_length_m = gt_path;
        m.est_path_length_m = est_path;

        // Collinearity diagnostic (2nd/1st singular value of centred GT positions).
        Eigen::MatrixXd Xc(3, static_cast<Eigen::Index>(pg.size()));
        for (std::size_t k = 0; k < pg.size(); ++k) Xc.col(static_cast<Eigen::Index>(k)) = pg[k] - mu_g;
        Eigen::JacobiSVD<Eigen::MatrixXd> svd_c(Xc, Eigen::ComputeThinU | Eigen::ComputeThinV);
        const Eigen::VectorXd sv = svd_c.singularValues();
        m.path_collinearity_diagnostic = (sv.size() >= 2 && sv[0] > 0.0) ? sv[1] / sv[0] : 0.0;

        const RpeResult r05 = computeRpe(ts, pg, Rg, pe_al, Re_al, 0.5);
        const RpeResult r10 = computeRpe(ts, pg, Rg, pe_al, Re_al, 1.0);
        m.rpe_05_n_pairs = r05.n_pairs;
        m.rpe_05_trans_rmse_m = r05.trans_rmse_m;
        m.rpe_05_rot_rmse_deg = r05.rot_rmse_deg;
        m.rpe_10_n_pairs = r10.n_pairs;
        m.rpe_10_trans_rmse_m = r10.trans_rmse_m;
        m.rpe_10_rot_rmse_deg = r10.rot_rmse_deg;

        m.diverged_flag = (m.ate_rmse_m > 1.5 || m.ate_max_m > 5.0);
        m.ok = true;
        return m;
    } catch (const std::exception& e) {
        m.error = std::string("std::exception: ") + e.what();
        return m;
    } catch (...) {
        m.error = "unknown evaluation exception";
        return m;
    }
}

}  // namespace xunjing::vo
