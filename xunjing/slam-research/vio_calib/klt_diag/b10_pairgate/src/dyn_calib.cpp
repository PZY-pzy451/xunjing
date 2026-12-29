// xunjing_dyn_calib_cpp — implementation. C++17 + Eigen3 + stdlib only.
#include "dyn_calib/dyn_calib.hpp"

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace xunjing {
namespace dyncalib {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr const char* kVersion = "xunjing_dyn_calib_cpp 1.0.0 (C++17 + Eigen; hand-eye R/td/bias + QC; t not estimated)";

// ------------------------------------------------------------------ small utils
std::string trim(const std::string& s) {
    size_t a = 0, b = s.size();
    while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}
std::string lower(std::string s) { for (auto& c : s) c = (char)std::tolower((unsigned char)c); return s; }
std::vector<std::string> split_lines(const std::string& text) {
    std::vector<std::string> out; std::string cur;
    for (char c : text) { if (c == '\n') { if (!cur.empty() && cur.back() == '\r') cur.pop_back(); out.push_back(cur); cur.clear(); } else cur.push_back(c); }
    if (!cur.empty()) { if (cur.back() == '\r') cur.pop_back(); out.push_back(cur); }
    return out;
}
std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out; std::string cur;
    for (char c : s) { if (c == sep) { out.push_back(trim(cur)); cur.clear(); } else cur.push_back(c); }
    out.push_back(trim(cur)); return out;
}
std::vector<std::string> split_ws(const std::string& s) {
    std::vector<std::string> out; std::string cur;
    for (char c : s) { if (c == ' ' || c == '\t' || c == ',') { if (!cur.empty()) { out.push_back(cur); cur.clear(); } } else cur.push_back(c); }
    if (!cur.empty()) out.push_back(cur); return out;
}
std::string read_file(const std::string& path, bool* ok = nullptr) {
    std::ifstream f(path, std::ios::binary);
    if (!f) { if (ok) *ok = false; return ""; }
    std::ostringstream ss; ss << f.rdbuf(); if (ok) *ok = true; return ss.str();
}
std::string fmt(double v, int prec = 10) {
    if (!std::isfinite(v)) return "null";
    std::ostringstream ss; ss << std::setprecision(prec) << v;
    std::string s = ss.str();
    if (s == "-0") s = "0";
    return s;
}
std::string jstr(const std::string& s) {
    std::string o = "\"";
    for (unsigned char c : s) {
        switch (c) {
            case '"': o += "\\\""; break; case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break; case '\r': o += "\\r"; break; case '\t': o += "\\t"; break;
            default:
                if (c < 0x20) { char b[8]; std::snprintf(b, sizeof b, "\\u%04x", c); o += b; }
                else o.push_back((char)c);
        }
    }
    return o + "\"";
}
double median(std::vector<double> v) {
    if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(v.begin(), v.end()); size_t n = v.size();
    return (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
double percentile(std::vector<double> v, double p) {
    if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::sort(v.begin(), v.end()); double x = p / 100.0 * (v.size() - 1);
    size_t a = (size_t)std::floor(x), b = (size_t)std::ceil(x);
    return v[a] + (v[b] - v[a]) * (x - (double)a);
}
double mean(const std::vector<double>& v) { double s = 0; for (double x : v) s += x; return v.empty() ? 0.0 : s / v.size(); }
double variance(const std::vector<double>& v) { double m = mean(v), s = 0; for (double x : v) s += (x - m) * (x - m); return v.empty() ? 0.0 : s / v.size(); }
long long llround_d(double x) { return (long long)std::llround(x); }

// ------------------------------------------------------------------ tiny JSON reader (objects/arrays/strings/numbers/bool/null)
struct JVal {
    enum Type { NUL, BOOL, NUM, STR, ARR, OBJ } type = NUL;
    bool b = false; double num = 0; std::string str;
    std::vector<JVal> arr; std::map<std::string, JVal> obj;
    const JVal* get(const std::string& k) const {
        if (type != OBJ) return nullptr; auto it = obj.find(k); return it == obj.end() ? nullptr : &it->second;
    }
    std::string as_str(const std::string& def = "") const { return type == STR ? str : def; }
    double as_num(double def = 0) const { return type == NUM ? num : def; }
    bool as_bool(bool def = false) const { return type == BOOL ? b : def; }
};
struct JParser {
    const std::string& s; size_t i = 0; bool ok = true;
    explicit JParser(const std::string& t) : s(t) {}
    void ws() { while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) ++i; }
    std::string parse_str() {
        std::string o; if (i >= s.size() || s[i] != '"') { ok = false; return o; } ++i;
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\' && i + 1 < s.size()) {
                char c = s[++i];
                switch (c) { case 'n': o += '\n'; break; case 't': o += '\t'; break; case 'r': o += '\r'; break; case 'b': o += '\b'; break; case 'f': o += '\f'; break; case 'u': { if (i + 4 < s.size()) { unsigned code = (unsigned)std::strtoul(s.substr(i + 1, 4).c_str(), nullptr, 16); i += 4; if (code < 0x80) o.push_back((char)code); else o.push_back('?'); } break; } default: o.push_back(c); }
            } else o.push_back(s[i]);
            ++i;
        }
        if (i < s.size()) ++i; else ok = false;
        return o;
    }
    JVal parse_val(int depth = 0) {
        JVal v; ws(); if (i >= s.size() || depth > 64) { ok = false; return v; }
        char c = s[i];
        if (c == '{') {
            v.type = JVal::OBJ; ++i; ws();
            if (i < s.size() && s[i] == '}') { ++i; return v; }
            while (i < s.size()) {
                ws(); std::string k = parse_str(); ws();
                if (i >= s.size() || s[i] != ':') { ok = false; break; } ++i;
                v.obj[k] = parse_val(depth + 1); ws();
                if (i < s.size() && s[i] == ',') { ++i; continue; }
                if (i < s.size() && s[i] == '}') { ++i; break; }
                ok = false; break;
            }
        } else if (c == '[') {
            v.type = JVal::ARR; ++i; ws();
            if (i < s.size() && s[i] == ']') { ++i; return v; }
            while (i < s.size()) {
                v.arr.push_back(parse_val(depth + 1)); ws();
                if (i < s.size() && s[i] == ',') { ++i; continue; }
                if (i < s.size() && s[i] == ']') { ++i; break; }
                ok = false; break;
            }
        } else if (c == '"') { v.type = JVal::STR; v.str = parse_str(); }
        else if (s.compare(i, 4, "true") == 0) { v.type = JVal::BOOL; v.b = true; i += 4; }
        else if (s.compare(i, 5, "false") == 0) { v.type = JVal::BOOL; v.b = false; i += 5; }
        else if (s.compare(i, 4, "null") == 0) { v.type = JVal::NUL; i += 4; }
        else {
            size_t st = i;
            while (i < s.size() && (std::isdigit((unsigned char)s[i]) || s[i] == '-' || s[i] == '+' || s[i] == '.' || s[i] == 'e' || s[i] == 'E')) ++i;
            if (i == st) { ok = false; return v; }
            v.type = JVal::NUM; v.num = std::strtod(s.substr(st, i - st).c_str(), nullptr);
        }
        return v;
    }
};
bool parse_json(const std::string& text, JVal& out) {
    JParser p(text); out = p.parse_val(); p.ws(); return p.ok && p.i >= text.size();
}

// ------------------------------------------------------------------ SO(3) helpers
Eigen::Matrix3d skew(const Eigen::Vector3d& w) {
    Eigen::Matrix3d S; S << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0; return S;
}
Eigen::Matrix3d expSO3(const Eigen::Vector3d& w) {
    double th = w.norm();
    if (th < 1e-12) return Eigen::Matrix3d::Identity() + skew(w);
    return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
Eigen::Vector3d logSO3(const Eigen::Matrix3d& R) {
    Eigen::AngleAxisd aa(R);
    double a = aa.angle();
    if (a < 1e-14) return Eigen::Vector3d::Zero();
    if (a > kPi - 1e-6) { // near pi: robust eigen approach
        Eigen::Matrix3d M = 0.5 * (R + Eigen::Matrix3d::Identity());
        Eigen::Vector3d v = M.col(0); if (v.norm() < 1e-9) v = M.col(1); if (v.norm() < 1e-9) v = M.col(2);
        v.normalize(); return a * v;
    }
    return a * aa.axis();
}
double geodesic_deg(const Eigen::Matrix3d& Ra, const Eigen::Matrix3d& Rb) {
    return std::atan2(logSO3(Ra.transpose() * Rb).norm(), 1.0) * 180.0 / kPi;
}
std::array<double, 3> euler_xyz_deg(const Eigen::Matrix3d& R) {
    // R = Rz(z) * Ry(y) * Rx(x), y in [-90,90] (SciPy as_euler("xyz") branch; avoids Eigen eulerAngles alternate branch)
    double sy = std::max(-1.0, std::min(1.0, -R(2, 0)));
    double y = std::asin(sy), x = std::atan2(R(2, 1), R(2, 2)), z = std::atan2(R(1, 0), R(0, 0));
    return {x * 180.0 / kPi, y * 180.0 / kPi, z * 180.0 / kPi};
}

// ------------------------------------------------------------------ data
struct CamPose { long long t_ns = 0; Eigen::Matrix3d R = Eigen::Matrix3d::Identity(); Eigen::Vector3d p = Eigen::Vector3d::Zero(); };
struct ImuData {
    std::vector<long long> t_gyr_ns, t_acc_ns;
    std::vector<Eigen::Vector3d> gyr, acc;
    std::string format;
};
struct MetaInfo {
    std::string data_origin = "unknown";
    bool has_is_real = false, is_real = false, is_emulator = false;
    int ts_source = -1; std::string ts_source_name;
    bool has_meta = false;
    std::string schema, notes, app_version;
    bool has_intrinsics = false;
};
struct OptionsParsed : Options {};

// Parse timestamp text -> int64 ns (absolute). Accepts integer ns or seconds.
long long parse_time_ns(double raw, bool seconds_only = false) {
    if (seconds_only) return llround_d(raw * 1e9);
    if (std::fabs(raw) > 1e11) return llround_d(raw); // integer ns (epoch or elapsed)
    return llround_d(raw * 1e9);                      // seconds
}
bool parse_tum(const std::string& text, const Options& opt, std::vector<CamPose>& out, std::string& err) {
    out.clear();
    for (const auto& line0 : split_lines(text)) {
        std::string line = trim(line0); if (line.empty() || line[0] == '#') continue;
        auto v = split_ws(line); if (v.size() < 8) continue;
        double raw_t = 0;
        try { raw_t = std::stod(v[0]); } catch (...) { continue; }
        double tx, ty, tz, qx, qy, qz, qw;
        try {
            if (opt.tum_layout == "tqw") { qx = std::stod(v[1]); qy = std::stod(v[2]); qz = std::stod(v[3]); qw = std::stod(v[4]); tx = std::stod(v[5]); ty = std::stod(v[6]); tz = std::stod(v[7]); }
            else { tx = std::stod(v[1]); ty = std::stod(v[2]); tz = std::stod(v[3]); qx = std::stod(v[4]); qy = std::stod(v[5]); qz = std::stod(v[6]); qw = std::stod(v[7]); }
        } catch (...) { continue; }
        CamPose c; c.p << tx, ty, tz;
        Eigen::Quaterniond q(qw, qx, qy, qz);
        if (q.norm() < 1e-9) continue;
        q.normalize(); c.R = q.toRotationMatrix();
        long long t_ns;
        if (opt.tum_time_origin == "rel") {
            // relative timestamps may be integer ns (0..1e11) or seconds; use a lower threshold than absolute ns detection
            if (std::fabs(raw_t) > 1e6) t_ns = opt.traj_start_ns + llround_d(raw_t);
            else t_ns = opt.traj_start_ns + llround_d(raw_t * 1e9);
        } else t_ns = parse_time_ns(raw_t);
        c.t_ns = t_ns; out.push_back(c);
    }
    if (out.size() < 3) { err = "too few TUM poses (<3)"; return false; }
    std::sort(out.begin(), out.end(), [](const CamPose& a, const CamPose& b) { return a.t_ns < b.t_ns; });
    std::vector<CamPose> ded; for (auto& c : out) { if (ded.empty() || c.t_ns != ded.back().t_ns) ded.push_back(c); }
    out.swap(ded);
    return true;
}

int find_col(const std::vector<std::string>& h, std::initializer_list<const char*> names) {
    for (auto n : names) for (size_t i = 0; i < h.size(); ++i) if (h[i] == n) return (int)i;
    return -1;
}
bool parse_imu(const std::string& text, ImuData& out, std::string& err) {
    out = ImuData();
    auto lines = split_lines(text);
    size_t li = 0; while (li < lines.size() && trim(lines[li]).empty()) ++li;
    if (li >= lines.size()) { err = "imu CSV empty"; return false; }
    auto hdr = split(lines[li], ','); for (auto& h : hdr) h = lower(trim(h));
    ++li;
    int it = find_col(hdr, {"timestamp_ns", "ts_ns", "t_ns", "timestamp", "time_ns"});
    int isen = find_col(hdr, {"sensor", "type", "source"});
    auto get_ns = [](const std::string& s) -> long long {
        double v = std::stod(s);
        if (std::fabs(v) > 1e8) return llround_d(v); // ns
        return llround_d(v * 1e9);
    };
    if (isen >= 0) {
        int ix = find_col(hdr, {"x"}), iy = find_col(hdr, {"y"}), iz = find_col(hdr, {"z"});
        if (it < 0 || ix < 0 || iy < 0 || iz < 0) { err = "imu.csv long format requires timestamp_ns,sensor,x,y,z"; return false; }
        out.format = "long";
        for (; li < lines.size(); ++li) {
            if (trim(lines[li]).empty() || trim(lines[li])[0] == '#') continue;
            auto r = split(lines[li], ',');
            if ((int)r.size() <= std::max({it, isen, ix, iy, iz})) continue;
            std::string kind = lower(r[isen]);
            try {
                long long t = get_ns(r[it]);
                Eigen::Vector3d p(std::stod(r[ix]), std::stod(r[iy]), std::stod(r[iz]));
                if (kind.find("acc") != std::string::npos) { out.t_acc_ns.push_back(t); out.acc.push_back(p); }
                else if (kind.find("gyr") != std::string::npos) { out.t_gyr_ns.push_back(t); out.gyr.push_back(p); }
            } catch (...) { continue; }
        }
    } else {
        int ia = find_col(hdr, {"ax", "acc_x"}), ig = find_col(hdr, {"gx", "gyr_x", "gyro_x", "wx"});
        if (it < 0) { err = "imu.csv: timestamp column not found"; return false; }
        if (ig >= 0) {
            out.format = "wide";
            for (; li < lines.size(); ++li) {
                auto r = split(lines[li], ','); if ((int)r.size() <= ig + 2 || (int)r.size() <= it) continue;
                try {
                    long long t = get_ns(r[it]);
                    Eigen::Vector3d g(std::stod(r[ig]), std::stod(r[ig + 1]), std::stod(r[ig + 2]));
                    out.t_gyr_ns.push_back(t); out.gyr.push_back(g);
                    if (ia >= 0 && (int)r.size() > ia + 2) { Eigen::Vector3d a(std::stod(r[ia]), std::stod(r[ia + 1]), std::stod(r[ia + 2])); out.t_acc_ns.push_back(t); out.acc.push_back(a); }
                } catch (...) { continue; }
            }
        } else {
            // simple gyro csv: timestamp_ns,gx,gy,gz (or first 3 numeric cols after timestamp)
            out.format = "gyro3";
            for (; li < lines.size(); ++li) {
                auto r = split(lines[li], ','); if ((int)r.size() < it + 4) continue;
                try { out.t_gyr_ns.push_back(get_ns(r[it])); out.gyr.emplace_back(std::stod(r[it + 1]), std::stod(r[it + 2]), std::stod(r[it + 3])); } catch (...) { continue; }
            }
        }
    }
    auto sort_u = [](std::vector<long long>& t, std::vector<Eigen::Vector3d>& d) {
        std::vector<size_t> o(t.size()); std::iota(o.begin(), o.end(), 0);
        std::sort(o.begin(), o.end(), [&](size_t a, size_t b) { return t[a] < t[b]; });
        std::vector<long long> t2; std::vector<Eigen::Vector3d> d2;
        for (size_t k : o) { if (!t2.empty() && t[k] == t2.back()) continue; t2.push_back(t[k]); d2.push_back(d[k]); }
        t.swap(t2); d.swap(d2);
    };
    sort_u(out.t_gyr_ns, out.gyr); sort_u(out.t_acc_ns, out.acc);
    if (out.gyr.size() < 20) { err = "too few gyro samples (<20) in imu CSV"; return false; }
    return true;
}

MetaInfo parse_meta(const std::string& text) {
    MetaInfo m; if (text.empty()) return m;
    JVal root; if (!parse_json(text, root) || root.type != JVal::OBJ) return m;
    m.has_meta = true;
    if (auto p = root.get("data_origin")) m.data_origin = p->as_str("unknown");
    if (auto p = root.get("is_real_mobile_capture")) { m.has_is_real = true; m.is_real = p->as_bool(false); }
    if (auto p = root.get("is_emulator")) m.is_emulator = p->as_bool(false);
    if (auto p = root.get("schema")) m.schema = p->as_str();
    if (auto p = root.get("notes")) m.notes = p->as_str();
    if (auto p = root.get("app")) if (auto v = p->get("version")) m.app_version = v->as_str();
    if (auto c = root.get("camera")) {
        if (auto p = c->get("timestamp_source")) { if (p->type == JVal::NUM) m.ts_source = (int)p->num; else if (p->type == JVal::STR) { std::string s = lower(p->str); m.ts_source = (s.find("realtime") != std::string::npos) ? 1 : 0; } }
        if (auto p = c->get("timestamp_source_name")) m.ts_source_name = p->as_str();
        if (c->get("intrinsics")) m.has_intrinsics = true;
    }
    return m;
}

// ------------------------------------------------------------------ QC
struct StaticBiasInfo {
    bool ok = false; size_t i0 = 0; double gyro_norm_std = 0; double gyro_norm_median = 0; Eigen::Vector3d bias = Eigen::Vector3d::Zero();
    double accel_norm_median = std::numeric_limits<double>::quiet_NaN();
};
StaticBiasInfo static_bias(const std::vector<long long>& t_ns, const std::vector<Eigen::Vector3d>& g,
                           const std::vector<long long>& t_acc_ns, const std::vector<Eigen::Vector3d>& acc) {
    StaticBiasInfo r; size_t n = t_ns.size(); if (n < 10) return r;
    std::vector<double> dt; for (size_t i = 1; i < n; ++i) dt.push_back((t_ns[i] - t_ns[i - 1]) * 1e-9);
    double med_dt = median(dt); if (med_dt <= 0) return r;
    size_t win = std::max<size_t>(5, (size_t)std::llround(1.0 / med_dt));
    if (win > n) win = n;
    size_t step = std::max<size_t>(1, win / 4);
    double best = 1e300; size_t bi = 0;
    for (size_t i = 0; i + win <= n; i += step) {
        std::vector<double> mag(win), vx(win), vy(win), vz(win);
        for (size_t k = 0; k < win; ++k) { const auto& w = g[i + k]; vx[k] = w.x(); vy[k] = w.y(); vz[k] = w.z(); mag[k] = w.norm(); }
        double sc = variance(mag) + variance(vx) + variance(vy) + variance(vz);
        if (sc < best) { best = sc; bi = i; }
    }
    std::vector<double> mag(win); Eigen::Vector3d mb = Eigen::Vector3d::Zero();
    for (size_t k = 0; k < win; ++k) { mag[k] = g[bi + k].norm(); mb += g[bi + k]; }
    mb /= (double)win;
    r.ok = true; r.i0 = bi; r.gyro_norm_std = std::sqrt(variance(mag)); r.gyro_norm_median = median(mag); r.bias = mb;
    // accel norm median within the gyro static window (+-0.1 s)
    if (!t_acc_ns.empty()) {
        long long a0 = t_ns[bi], a1 = t_ns[bi + win - 1];
        std::vector<double> an;
        for (size_t k = 0; k < t_acc_ns.size(); ++k) if (t_acc_ns[k] >= a0 && t_acc_ns[k] <= a1) an.push_back(acc[k].norm());
        if (!an.empty()) r.accel_norm_median = median(an);
    }
    return r;
}

struct Check { std::string name, value, level, msg; };
struct QcOut {
    std::string overall = "fail"; bool ready = false;
    std::vector<Check> checks; std::vector<std::string> fails, warns;
    int n_cam = 0; double traj_fps = 0, traj_duration = 0, gap_p50 = 0, gap_p95 = 0, gap_max = 0;
    int n_gyro = 0, n_accel = 0; double gyro_rate = 0, accel_rate = 0, gyro_gap_max = 0;
    double gyro_p95 = 0, gyro_mean = 0, gyro_max = 0, gyro_gt005 = 0, gyro_gt02 = 0;
    std::array<double, 3> gyro_axis_std{}, gyro_axis_mean{}, accel_axis_std{};
    double accel_norm_mean = 0; bool has_accel = false;
    double margin_before = 0, margin_after = 0;
    double stat_start_rel = 0;
    StaticBiasInfo stat; bool static_accepted = false;
    bool has_traj = false;
};
QcOut compute_qc(const std::vector<CamPose>& traj, const ImuData& imu, const MetaInfo& meta, const Options& opt) {
    QcOut q;
    q.has_traj = traj.size() >= 3;
    q.n_gyro = (int)imu.gyr.size(); q.n_accel = (int)imu.acc.size(); q.has_accel = q.n_accel >= 10;
    std::vector<double> tg; for (auto t : imu.t_gyr_ns) tg.push_back(t * 1e-9);
    std::vector<double> gdt; for (size_t i = 1; i < tg.size(); ++i) gdt.push_back(tg[i] - tg[i - 1]);
    double gdur = tg.back() - tg.front();
    q.gyro_rate = gdur > 0 ? (tg.size() - 1) / gdur : 0;
    q.gyro_gap_max = gdt.empty() ? 0 : *std::max_element(gdt.begin(), gdt.end());
    std::vector<double> gn; std::vector<double> gx, gy, gz;
    for (auto& w : imu.gyr) { gn.push_back(w.norm()); gx.push_back(w.x()); gy.push_back(w.y()); gz.push_back(w.z()); }
    q.gyro_mean = mean(gn); q.gyro_p95 = percentile(gn, 95); q.gyro_max = *std::max_element(gn.begin(), gn.end());
    int n5 = 0, n2 = 0; for (double v : gn) { if (v > 0.05) ++n5; if (v > 0.2) ++n2; }
    q.gyro_gt005 = (double)n5 / gn.size(); q.gyro_gt02 = (double)n2 / gn.size();
    q.gyro_axis_std = {std::sqrt(variance(gx)), std::sqrt(variance(gy)), std::sqrt(variance(gz))};
    q.gyro_axis_mean = {mean(gx), mean(gy), mean(gz)};
    if (q.has_accel) {
        std::vector<double> an; std::vector<double> ax, ay, az; std::vector<double> adt;
        for (auto& a : imu.acc) { an.push_back(a.norm()); ax.push_back(a.x()); ay.push_back(a.y()); az.push_back(a.z()); }
        q.accel_norm_mean = mean(an);
        q.accel_axis_std = {std::sqrt(variance(ax)), std::sqrt(variance(ay)), std::sqrt(variance(az))};
        double adur = (imu.t_acc_ns.back() - imu.t_acc_ns.front()) * 1e-9;
        q.accel_rate = adur > 0 ? (imu.acc.size() - 1) / adur : 0;
    }
    std::vector<double> tc; for (auto& c : traj) tc.push_back(c.t_ns * 1e-9);
    std::vector<double> cdt;
    if (q.has_traj) {
        q.n_cam = (int)traj.size(); for (size_t i = 1; i < tc.size(); ++i) cdt.push_back(tc[i] - tc[i - 1]);
        q.traj_duration = tc.back() - tc.front();
        q.traj_fps = q.traj_duration > 0 ? (tc.size() - 1) / q.traj_duration : 0;
        q.gap_p50 = median(cdt); q.gap_p95 = percentile(cdt, 95); q.gap_max = *std::max_element(cdt.begin(), cdt.end());
        q.margin_before = tc.front() - tg.front(); q.margin_after = tg.back() - tc.back();
    }
    q.stat = static_bias(imu.t_gyr_ns, imu.gyr, imu.t_acc_ns, imu.acc);
    q.stat_start_rel = q.stat.ok ? (imu.t_gyr_ns[q.stat.i0] * 1e-9 - (q.has_traj ? tc.front() : tg.front())) : 0.0;
    q.static_accepted = q.stat.ok && q.stat.gyro_norm_std < 0.08;
    if (q.static_accepted && q.has_accel && std::isfinite(q.stat.accel_norm_median)) q.static_accepted = q.static_accepted && std::fabs(q.stat.accel_norm_median - 9.81) < 1.0;

    auto add = [&](const std::string& name, const std::string& val, bool pass, bool warn_only, const std::string& msg) {
        Check c; c.name = name; c.value = val; c.msg = msg; c.level = pass ? "pass" : (warn_only ? "warn" : "fail");
        if (c.level == "fail") q.fails.push_back(name); if (c.level == "warn") q.warns.push_back(name);
        q.checks.push_back(c);
    };
    if (q.has_traj) {
        add("camera.poses", std::to_string(q.n_cam), q.n_cam >= 300, q.n_cam >= 80, ">=300 poses 理想; <80 基本不可用");
        add("camera.fps", fmt(q.traj_fps, 4), q.traj_fps >= 15.0, q.traj_fps >= 8.0, ">=15 fps 理想; 8-15 warn; <8 fail");
        add("camera.gap_p95_ms", fmt(q.gap_p95 * 1000, 2), q.gap_p95 <= 0.15, true, "<=150 ms 理想");
        add("camera.duration_s", fmt(q.traj_duration, 2), q.traj_duration >= 20.0, q.traj_duration >= 10.0, ">=20 s; 推荐 60-90 s");
    } else {
        add("camera.poses", "0 (no TUM trajectory)", false, false, "需要相机轨迹 TUM（mono_vo/ORB）才能估 R/td");
    }
    add("imu.gyro_rate_hz", fmt(q.gyro_rate, 2), q.gyro_rate >= 99.0, q.gyro_rate >= 40.0, ">=100 Hz 良好(容差99); 40-99 warn; <40 fail");
    if (q.has_accel) add("imu.accel_rate_hz", fmt(q.accel_rate, 2), q.accel_rate >= 99.0, q.accel_rate >= 40.0, "同 gyro");
    add("imu.gyro_gap_max_ms", fmt(q.gyro_gap_max * 1000, 2), q.gyro_gap_max <= 0.12, q.gyro_gap_max <= 0.25, "<=120 ms 理想");
    if (q.has_traj) {
        add("imu.coverage_margin_before_s", fmt(q.margin_before, 3), q.margin_before >= 0.3, q.margin_before >= 0.0, "IMU 应比相机早开始 >=0.3 s");
        add("imu.coverage_margin_after_s", fmt(q.margin_after, 3), q.margin_after >= 0.3, q.margin_after >= 0.0, "IMU 应比相机晚结束 >=0.3 s");
    }
    bool src_known = meta.ts_source >= 0 || !meta.ts_source_name.empty();
    bool src_ok = (meta.ts_source == 1) || lower(meta.ts_source_name).find("realtime") != std::string::npos;
    if (src_known) add("timebase.camera_timestamp_source", (meta.ts_source >= 0 ? std::to_string(meta.ts_source) : std::string("?")) + "/" + meta.ts_source_name, src_ok, false, "需 REALTIME(1) 与 SensorEvent.timestamp 同基");
    else add("timebase.camera_timestamp_source", "not specified in meta", false, true, "meta 未提供 camera.timestamp_source；无法确认同钟（请传 meta.json）");
    add("excitation.gyro_p95_rad_s", fmt(q.gyro_p95, 4), q.gyro_p95 >= 0.5, q.gyro_p95 >= 0.2, ">=0.5 rad/s 充分; 0.2-0.5 弱; <0.2 R/td 不可观");
    int n_axis = 0; for (double s : q.gyro_axis_std) if (s > 0.05) ++n_axis;
    add("excitation.gyro_axes_std_gt_0.05", std::to_string(n_axis), n_axis >= 2, n_axis >= 1, ">=2 轴有旋转激励");
    if (q.has_accel) {
        double asum = q.accel_axis_std[0] + q.accel_axis_std[1] + q.accel_axis_std[2];
        add("excitation.accel_std_norm", fmt(asum, 4), asum >= 0.8, asum >= 0.25, "线加速度激励; t 还需米制平移/6轴运动");
    }
    add("static.window_ge_1s", q.stat.ok ? fmt(q.stat.i0 > 0 ? (tg[q.stat.i0] - tg.front()) : 0.0, 2) : "none", q.static_accepted, true, ">=1 s 低运动窗有助零偏初始化");
    bool emu = meta.is_emulator || lower(meta.data_origin).find("emulator") != std::string::npos;
    if (emu) add("meta.emulator_capture", meta.data_origin, false, true, "模拟器采集（AVD 虚拟传感器/虚拟场景）仅作采集/格式验证，不能作真实 R/td 标定");
    if (meta.has_is_real && !meta.is_real && !emu) add("meta.non_real_capture", meta.data_origin, false, true, "非真机数据（fixture/模拟）；仅验证用");
    q.overall = q.fails.empty() ? (q.warns.empty() ? "pass" : "warn") : "fail";
    q.ready = q.fails.empty();
    return q;
}

// ------------------------------------------------------------------ hand-eye
struct PairSet {
    std::vector<int> k, j;
    std::vector<Eigen::Matrix3d> A;
    std::vector<Eigen::Vector3d> logA;
    std::vector<double> t1, t2, ang_deg, dt;
};
PairSet make_pairs(const std::vector<double>& t, const std::vector<Eigen::Matrix3d>& R, double lag) {
    PairSet P; size_t n = t.size(); if (n < 3) return P;
    std::vector<double> dts; for (size_t i = 1; i < n; ++i) dts.push_back(t[i] - t[i - 1]);
    double med = median(dts); double gap_thr = std::max(0.016, 1.8 * med);
    std::vector<std::pair<int, int>> ranges; int a = 0;
    for (size_t i = 0; i < dts.size(); ++i) if (dts[i] > gap_thr) { ranges.push_back({a, (int)i}); a = (int)i + 1; }
    ranges.push_back({a, (int)n - 1});
    double tol = std::max(0.02, 0.35 * lag);
    for (auto& rg : ranges) {
        int ra = rg.first, rb = rg.second; if (rb - ra < 2) continue;
        for (int k = ra; k < rb; ++k) {
            double target = t[k] + lag;
            auto it = std::lower_bound(t.begin() + ra, t.begin() + rb + 1, target);
            int cand[2] = {(int)(it - t.begin()) - 1, (int)(it - t.begin())};
            int jj = -1; double best = 1e300;
            for (int c : cand) { if (c < ra || c > rb || c <= k) continue; double d = std::fabs(t[c] - target); if (d < best) { best = d; jj = c; } }
            if (jj < 0) continue;
            if (std::fabs((t[jj] - t[k]) - lag) > tol) continue;
            Eigen::Matrix3d A = R[k].transpose() * R[jj];
            double ang = std::acos(std::max(-1.0, std::min(1.0, (A.trace() - 1.0) * 0.5))) * 180.0 / kPi;
            if (ang < 1.5 || ang > 45.0) continue;
            P.k.push_back(k); P.j.push_back(jj); P.A.push_back(A); P.logA.push_back(logSO3(A)); P.t1.push_back(t[k]); P.t2.push_back(t[jj]); P.ang_deg.push_back(ang); P.dt.push_back(t[jj] - t[k]);
        }
    }
    return P;
}

struct GyroInt {
    std::vector<double> t, cumx, cumy, cumz;
    void init(const std::vector<long long>& t_ns, const std::vector<Eigen::Vector3d>& g, long long t_ref_ns) {
        t.resize(t_ns.size()); cumx.assign(t.size(), 0); cumy.assign(t.size(), 0); cumz.assign(t.size(), 0);
        for (size_t i = 0; i < t_ns.size(); ++i) t[i] = (t_ns[i] - t_ref_ns) * 1e-9;
        for (size_t i = 1; i < t.size(); ++i) {
            double dt = t[i] - t[i - 1];
            cumx[i] = cumx[i - 1] + 0.5 * (g[i].x() + g[i - 1].x()) * dt;
            cumy[i] = cumy[i - 1] + 0.5 * (g[i].y() + g[i - 1].y()) * dt;
            cumz[i] = cumz[i - 1] + 0.5 * (g[i].z() + g[i - 1].z()) * dt;
        }
    }
    static double interp(const std::vector<double>& t, const std::vector<double>& c, double x) {
        if (x <= t.front()) return c.front(); if (x >= t.back()) return c.back();
        auto it = std::lower_bound(t.begin(), t.end(), x); size_t hi = it - t.begin(); size_t lo = hi - 1;
        double w = (x - t[lo]) / (t[hi] - t[lo]); return c[lo] + w * (c[hi] - c[lo]);
    }
    Eigen::Vector3d integral(double a, double b) const {
        return {interp(t, cumx, b) - interp(t, cumx, a), interp(t, cumy, b) - interp(t, cumy, a), interp(t, cumz, b) - interp(t, cumz, a)};
    }
};

Eigen::Matrix3d kabsch_rot(const std::vector<Eigen::Vector3d>& B, const std::vector<Eigen::Vector3d>& A) {
    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < B.size(); ++i) H += B[i] * A[i].transpose();
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU(), V = svd.matrixV();
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity(); D(2, 2) = ((V * U.transpose()).determinant() < 0) ? -1.0 : 1.0;
    return V * D * U.transpose();
}

template <class ResidFn>
struct LmOut { Eigen::VectorXd x; double cost = 1e300; int iters = 0; bool converged = false; };
// Generic IRLS Levenberg-Marquardt for soft_l1 (c=f_scale) on 3-vector residuals.
template <class ResidFn>
LmOut<ResidFn> lm_optimize(const Eigen::VectorXd& x0, int nvar, ResidFn resid, double c, int max_iter, const std::vector<double>& eps) {
    auto robust_cost = [&](const std::vector<Eigen::Vector3d>& r) {
        double s = 0; for (auto& v : r) { double q = v.squaredNorm() / (c * c); s += 2 * c * c * (std::sqrt(1 + q) - 1); } return s / std::max<size_t>(1, r.size());
    };
    Eigen::VectorXd x = x0; std::vector<Eigen::Vector3d> r = resid(x); double cost = robust_cost(r); double lambda = 1e-3; int iter = 0;
    LmOut<ResidFn> out; out.converged = false;
    for (; iter < max_iter; ++iter) {
        int m = 3 * (int)r.size();
        Eigen::MatrixXd J(m, nvar);
        for (int j = 0; j < nvar; ++j) {
            Eigen::VectorXd xp = x; xp[j] += eps[j]; auto rp = resid(xp);
            for (size_t i = 0; i < r.size(); ++i) J.block<3, 1>(3 * i, j) = (rp[i] - r[i]) / eps[j];
        }
        Eigen::MatrixXd H = Eigen::MatrixXd::Zero(nvar, nvar); Eigen::VectorXd g = Eigen::VectorXd::Zero(nvar);
        for (size_t i = 0; i < r.size(); ++i) {
            double s = r[i].norm(); double w = 1.0 / std::sqrt(1.0 + (s / c) * (s / c));
            auto Ji = J.block(3 * i, 0, 3, nvar);
            H.noalias() += w * (Ji.transpose() * Ji);
            g.noalias() += w * (Ji.transpose() * r[i]);
        }
        double gnorm = g.cwiseAbs().maxCoeff(); if (gnorm < 1e-13) { out.converged = true; break; }
        Eigen::MatrixXd Hd = H; for (int j = 0; j < nvar; ++j) Hd(j, j) += lambda * std::max(H(j, j), 1e-12);
        Eigen::VectorXd delta = -Hd.ldlt().solve(g);
        bool finite = delta.allFinite(); if (!finite) { lambda *= 10; if (lambda > 1e9) break; continue; }
        Eigen::VectorXd xn = x + delta; auto rn = resid(xn); double cn = robust_cost(rn);
        if (std::isfinite(cn) && cn < cost) {
            double rel = (cost - cn) / std::max(cost, 1e-300); x = xn; r = rn; cost = cn; lambda = std::max(lambda * 0.3, 1e-12);
            if (delta.cwiseAbs().maxCoeff() < 1e-10 || rel < 1e-14) { out.converged = true; break; }
        } else { lambda *= 10; if (lambda > 1e9) break; }
    }
    out.x = x; out.cost = cost; out.iters = iter; return out;
}

struct FitOut { Eigen::VectorXd x; double cost = 1e300; double median_resid_deg = 0; int iters = 0; bool ok = false; };

FitOut fit_td(const PairSet& P, const std::vector<Eigen::Vector3d>& theta_raw, double td, const Eigen::Vector3d& bg0, double c, int max_iter) {
    int N = (int)P.A.size();
    // theta_raw is raw integral (no bias); subtract bg0 for init
    std::vector<Eigen::Vector3d> th(N); for (int i = 0; i < N; ++i) th[i] = theta_raw[i] - bg0 * P.dt[i];
    Eigen::VectorXd xinit(6); xinit.head<3>() = logSO3(kabsch_rot(th, P.logA)); xinit.tail<3>() = bg0;
    auto resid = [&](const Eigen::VectorXd& x) {
        Eigen::Matrix3d Rci = expSO3(x.head<3>()); Eigen::Vector3d bg = x.tail<3>();
        std::vector<Eigen::Vector3d> r(N);
        for (int i = 0; i < N; ++i) { Eigen::Vector3d t = theta_raw[i] - bg * P.dt[i]; Eigen::Matrix3d B = expSO3(t); Eigen::Matrix3d pred = Rci * B * Rci.transpose(); r[i] = logSO3(pred.transpose() * P.A[i]); }
        return r;
    };
    auto o = lm_optimize(xinit, 6, resid, c, max_iter, {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6});
    FitOut f; f.x = o.x; f.cost = o.cost; f.iters = o.iters; f.ok = o.x.allFinite();
    auto r = resid(o.x); std::vector<double> rn; for (auto& v : r) rn.push_back(v.norm() * 180.0 / kPi);
    f.median_resid_deg = median(rn);
    (void)td;
    return f;
}

// Subset of pairs [a,b) (pairs are stored in temporal order).
PairSet subset_pairs(const PairSet& P, size_t a, size_t b) {
    PairSet Q; Q.k.assign(P.k.begin() + a, P.k.begin() + b); Q.j.assign(P.j.begin() + a, P.j.begin() + b);
    Q.A.assign(P.A.begin() + a, P.A.begin() + b); Q.logA.assign(P.logA.begin() + a, P.logA.begin() + b);
    Q.t1.assign(P.t1.begin() + a, P.t1.begin() + b); Q.t2.assign(P.t2.begin() + a, P.t2.begin() + b);
    Q.ang_deg.assign(P.ang_deg.begin() + a, P.ang_deg.begin() + b); Q.dt.assign(P.dt.begin() + a, P.dt.begin() + b);
    return Q;
}

// Joint 7-parameter (phi, bg, td) IRLS LM refit on an arbitrary pair set (used by pair bootstrap and split-half td).
FitOut fit_joint_pairs(const PairSet& Q, const GyroInt& gi, double c, const Eigen::VectorXd& x0, int max_iter) {
    const int N = (int)Q.A.size();
    auto resid = [&](const Eigen::VectorXd& x) {
        Eigen::Matrix3d Rci = expSO3(x.head<3>()); Eigen::Vector3d bg = x.segment<3>(3); double td = x[6];
        std::vector<Eigen::Vector3d> r(N);
        for (int i = 0; i < N; ++i) {
            Eigen::Vector3d th = gi.integral(Q.t1[i] + td, Q.t2[i] + td) - bg * Q.dt[i];
            Eigen::Matrix3d B = expSO3(th); Eigen::Matrix3d pred = Rci * B * Rci.transpose();
            r[i] = logSO3(pred.transpose() * Q.A[i]);
        }
        return r;
    };
    auto o = lm_optimize(x0, 7, resid, c, max_iter, {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-5});
    FitOut f; f.x = o.x; f.cost = o.cost; f.iters = o.iters; f.ok = o.x.allFinite();
    if (N > 0 && N <= 2000) { // median is only diagnostic for bootstrap/half fits; skip for very large N to save time
        auto r = resid(o.x); std::vector<double> rn; rn.reserve(N); for (auto& v : r) rn.push_back(v.norm() * 180.0 / kPi);
        f.median_resid_deg = median(rn);
    }
    return f;
}

struct HandEye {
    bool ok = false;
    int n_pairs = 0; double lag_s = 0.2;
    // task-69 B23: pair-level gyro angle gate diagnostics
    int n_pairs_raw = 0; double pair_gate_deg = 0.0; int pair_gate_considered = 0, pair_gate_rejected = 0; double pair_gate_mean_abs_diff_deg = 0.0;
    double t_range0 = 0, t_range1 = 0;
    Eigen::Matrix3d R_ci = Eigen::Matrix3d::Identity();
    double td_ms = 0, td_norm_ms = 0; std::vector<double> td_ci;
    Eigen::Vector3d bg = Eigen::Vector3d::Zero(), bg0 = Eigen::Vector3d::Zero();
    double res_median = 0, res_mean = 0, res_p90 = 0, res_max = 0, res_frac_lt2 = 0;
    double split_R_diff = 0, split_med0 = 0, split_med1 = 0; double ci_span = 0;
    bool converged = false; int joint_iters = 0; double final_cost = 0;
    std::vector<std::array<double, 3>> grid; // td_ms, cost, median_resid_deg
    // ---- td uncertainty v2 (B18): pair bootstrap 95% CI + split-half td difference; legacy td_ci (heuristic) kept unchanged. ----
    int boot_n = 0, boot_valid = 0; unsigned long long boot_seed = 0; double boot_elapsed_ms = 0;
    int boot_block = 1;
    bool has_boot = false; std::vector<double> boot_ci; double boot_span_ms = 0, boot_std_ms = 0, boot_median_ms = 0, boot_min_ms = 0, boot_max_ms = 0;
    bool ci_ood = false; std::vector<std::string> ci_ood_reasons;
    bool has_half_td = false; double half_td_ms[2] = {0, 0}; double half_td_diff_ms = 0; double half_td_elapsed_ms = 0; int half_pairs[2] = {0, 0};
    bool has_combined = false; double combined_span_ms = 0, combined_lo = 0, combined_hi = 0; bool combined_pass12 = false;
};
HandEye run_handeye(const std::vector<double>& t, const std::vector<Eigen::Matrix3d>& R, const ImuData& imu, long long t_ref_ns, const Options& opt) {
    HandEye H; H.lag_s = opt.lag_s;
    PairSet P = make_pairs(t, R, opt.lag_s); H.n_pairs_raw = (int)P.A.size(); H.pair_gate_deg = opt.pair_gate_deg;
    GyroInt gi; gi.init(imu.t_gyr_ns, imu.gyr, t_ref_ns);
    auto sb = static_bias(imu.t_gyr_ns, imu.gyr, imu.t_acc_ns, imu.acc);
    H.bg0 = sb.ok ? sb.bias : Eigen::Vector3d::Zero();
    // task-69 B23: pair-level gyro-angle consistency gate.  Keep camera angles / time signal intact;
    // only drop pairs whose |angle(R_i^T R_j) - |integral(gyro - static_bias)| over [t1,t2]| > gateDeg.
    // Uses B10's own static-bias init (H.bg0) and GyroInt at td=0; only rotation magnitude, no axes.
    if (opt.pair_gate_deg > 0.0 && !P.A.empty()) {
        PairSet Q; double sumd = 0.0;
        for (size_t m = 0; m < P.A.size(); ++m) {
            Eigen::Vector3d th = gi.integral(P.t1[m], P.t2[m]) - H.bg0 * P.dt[m];
            double ga = std::sqrt(th.squaredNorm()) * 180.0 / kPi;
            double ad = std::fabs(P.ang_deg[m] - ga);
            H.pair_gate_considered++; sumd += ad;
            if (ga > 0.0 && ad > opt.pair_gate_deg) { H.pair_gate_rejected++; continue; }
            Q.k.push_back(P.k[m]); Q.j.push_back(P.j[m]); Q.A.push_back(P.A[m]); Q.logA.push_back(P.logA[m]);
            Q.t1.push_back(P.t1[m]); Q.t2.push_back(P.t2[m]); Q.ang_deg.push_back(P.ang_deg[m]); Q.dt.push_back(P.dt[m]);
        }
        H.pair_gate_mean_abs_diff_deg = sumd / std::max(1, H.pair_gate_considered);
        P = std::move(Q);
    }
    H.n_pairs = (int)P.A.size();
    if (H.n_pairs < 30) { H.ok = false; return H; }
    H.t_range0 = *std::min_element(P.t1.begin(), P.t1.end()); H.t_range1 = *std::max_element(P.t2.begin(), P.t2.end());
    double c = opt.f_scale_rad;
    double tdmax = opt.td_max_ms * 1e-3, step = opt.td_step_ms * 1e-3;
    std::vector<double> grids; for (double td = -tdmax; td <= tdmax + 1e-12; td += step) grids.push_back(td);
    H.grid.clear(); double bestcost = 1e300; size_t best_i = 0; std::vector<FitOut> fits;
    for (size_t gi_i = 0; gi_i < grids.size(); ++gi_i) {
        double td = grids[gi_i];
        std::vector<Eigen::Vector3d> theta_raw(P.A.size()); for (size_t i = 0; i < P.A.size(); ++i) theta_raw[i] = gi.integral(P.t1[i] + td, P.t2[i] + td);
        FitOut f = fit_td(P, theta_raw, td, H.bg0, c, 40);
        H.grid.push_back({td * 1000.0, f.cost, f.median_resid_deg});
        fits.push_back(f);
        if (f.cost < bestcost) { bestcost = f.cost; best_i = gi_i; }
    }
    // joint 7-param LM (R, bg, td)
    auto joint_resid = [&](const Eigen::VectorXd& x) {
        Eigen::Matrix3d Rci = expSO3(x.head<3>()); Eigen::Vector3d bg = x.segment<3>(3); double td = x[6];
        std::vector<Eigen::Vector3d> r(P.A.size());
        for (size_t i = 0; i < P.A.size(); ++i) { Eigen::Vector3d th = gi.integral(P.t1[i] + td, P.t2[i] + td) - bg * P.dt[i]; Eigen::Matrix3d B = expSO3(th); Eigen::Matrix3d pred = Rci * B * Rci.transpose(); r[i] = logSO3(pred.transpose() * P.A[i]); }
        return r;
    };
    Eigen::VectorXd x0(7); x0.head<6>() = fits[best_i].x; x0[6] = grids[best_i];
    auto jo = lm_optimize(x0, 7, joint_resid, c, 150, {1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-6, 1e-5});
    H.R_ci = expSO3(jo.x.head<3>()); H.bg = jo.x.segment<3>(3); H.td_ms = jo.x[6] * 1000.0;
    H.converged = jo.converged; H.joint_iters = jo.iters; H.final_cost = jo.cost;
    auto rfin = joint_resid(jo.x); std::vector<double> rn; for (auto& v : rfin) rn.push_back(v.norm() * 180.0 / kPi);
    H.res_median = median(rn); H.res_mean = mean(rn); H.res_p90 = percentile(rn, 90); H.res_max = *std::max_element(rn.begin(), rn.end());
    int lt2 = 0; for (double v : rn) if (v < 2.0) ++lt2; H.res_frac_lt2 = (double)lt2 / rn.size();
    // td grid heuristic CI
    double minc = 1e300; for (auto& g : H.grid) minc = std::min(minc, g[1]);
    double thr = minc * 1.05 + 1e-9; int first = -1, last = -1;
    for (size_t i = 0; i < H.grid.size(); ++i) if (H.grid[i][1] <= thr) { if (first < 0) first = (int)i; last = (int)i; }
    if (first >= 0) { H.td_ci = {H.grid[first][0], H.grid[last][0]}; }
    // td from angular-speed magnitude only
    std::vector<double> speed_cam(P.A.size()); for (size_t i = 0; i < P.A.size(); ++i) speed_cam[i] = P.logA[i].norm() / P.dt[i];
    double best_sp = 1e300, best_td = 0;
    for (double tdg : grids) {
        std::vector<double> errs;
        for (size_t i = 0; i < P.A.size(); ++i) { Eigen::Vector3d th = gi.integral(P.t1[i] + tdg, P.t2[i] + tdg) - H.bg * P.dt[i]; double sp = th.norm() / P.dt[i]; errs.push_back(std::fabs(sp - speed_cam[i])); }
        double sc = 0; for (double e : errs) sc += std::min(e, 0.5) * std::min(e, 0.5); sc /= errs.size();
        if (sc < best_sp) { best_sp = sc; best_td = tdg; }
    }
    H.td_norm_ms = best_td * 1000.0;
    // split half
    size_t mid = P.A.size() / 2;
    auto half_fit = [&](size_t a, size_t b) -> FitOut {
        PairSet Q; Q.logA.assign(P.logA.begin() + a, P.logA.begin() + b); Q.A.assign(P.A.begin() + a, P.A.begin() + b);
        Q.t1.assign(P.t1.begin() + a, P.t1.begin() + b); Q.t2.assign(P.t2.begin() + a, P.t2.begin() + b); Q.dt.assign(P.dt.begin() + a, P.dt.begin() + b);
        double td = H.td_ms * 1e-3; std::vector<Eigen::Vector3d> tr(Q.A.size()); for (size_t i = 0; i < Q.A.size(); ++i) tr[i] = gi.integral(Q.t1[i] + td, Q.t2[i] + td);
        return fit_td(Q, tr, td, H.bg0, c, 80);
    };
    FitOut f0 = half_fit(0, mid), f1 = half_fit(mid, P.A.size());
    Eigen::Matrix3d R0 = expSO3(f0.x.head<3>()), R1 = expSO3(f1.x.head<3>());
    H.split_R_diff = std::atan2(logSO3(R0.transpose() * R1).norm(), 1.0) * 180.0 / kPi;
    H.split_med0 = f0.median_resid_deg; H.split_med1 = f1.median_resid_deg;
    H.ci_span = H.td_ci.size() == 2 ? H.td_ci[1] - H.td_ci[0] : 0;
    // ---- td uncertainty v2 (B18): split-half td difference (each half independently re-estimates R, bg, td) ----
    {
        auto t0h = std::chrono::steady_clock::now();
        auto estimate_half = [&](size_t a, size_t b, int slot, double& out_ms) -> bool {
            PairSet Q = subset_pairs(P, a, b); H.half_pairs[slot] = (int)Q.A.size();
            if (Q.A.size() < 30) return false;
            double bestc = 1e300; size_t bi = 0; std::vector<FitOut> hf; hf.reserve(grids.size());
            for (double tdg : grids) {
                std::vector<Eigen::Vector3d> tr(Q.A.size());
                for (size_t i = 0; i < Q.A.size(); ++i) tr[i] = gi.integral(Q.t1[i] + tdg, Q.t2[i] + tdg);
                FitOut f = fit_td(Q, tr, tdg, H.bg0, c, 40);
                hf.push_back(f);
                if (f.cost < bestc) { bestc = f.cost; bi = hf.size() - 1; }
            }
            Eigen::VectorXd xh(7); xh.head<6>() = hf[bi].x; xh[6] = grids[bi];
            FitOut jf = fit_joint_pairs(Q, gi, c, xh, 120);
            if (!jf.ok || !std::isfinite(jf.x[6])) return false;
            out_ms = jf.x[6] * 1000.0;
            return true;
        };
        double h0 = 0, h1 = 0;
        bool ok0 = estimate_half(0, mid, 0, h0), ok1 = estimate_half(mid, P.A.size(), 1, h1);
        if (ok0 && ok1) { H.has_half_td = true; H.half_td_ms[0] = h0; H.half_td_ms[1] = h1; H.half_td_diff_ms = std::fabs(h0 - h1); }
        H.half_td_elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0h).count();
    }
    // ---- td uncertainty v2 (B18): pair bootstrap 95% CI (iid pair resampling with replacement; full 7-param refit warm-started) ----
    if (opt.bootstrap_n > 0 && P.A.size() >= 30) {
        auto t0b = std::chrono::steady_clock::now();
        int B = opt.bootstrap_n; H.boot_n = B; H.boot_seed = opt.bootstrap_seed;
        const int blk = std::max(1, opt.bootstrap_block_pairs); H.boot_block = blk;
        std::mt19937_64 rng(opt.bootstrap_seed);
        std::uniform_int_distribution<int> ud(0, (int)P.A.size() - 1);
        Eigen::VectorXd xfull = jo.x; // warm start at full-sample joint solution
        std::vector<double> tdbs; tdbs.reserve(B);
        const double lim = opt.td_max_ms * 1.5;
        for (int b = 0; b < B; ++b) {
            PairSet Q; const size_t N = P.A.size();
            Q.k.reserve(N); Q.j.reserve(N); Q.A.reserve(N); Q.logA.reserve(N); Q.t1.reserve(N); Q.t2.reserve(N); Q.ang_deg.reserve(N); Q.dt.reserve(N);
            auto append_pair = [&](int idx) {
                Q.k.push_back(P.k[idx]); Q.j.push_back(P.j[idx]); Q.A.push_back(P.A[idx]); Q.logA.push_back(P.logA[idx]);
                Q.t1.push_back(P.t1[idx]); Q.t2.push_back(P.t2[idx]); Q.ang_deg.push_back(P.ang_deg[idx]); Q.dt.push_back(P.dt[idx]);
            };
            if (blk <= 1) { for (size_t i = 0; i < N; ++i) append_pair(ud(rng)); }
            else { // circular moving-block bootstrap: blocks of consecutive pairs preserve local temporal correlation
                while (Q.A.size() < N) { int s0 = ud(rng); for (int t = 0; t < blk && Q.A.size() < N; ++t) append_pair((s0 + t) % (int)N); }
            }
            FitOut bf = fit_joint_pairs(Q, gi, c, xfull, 25);
            if (bf.ok && std::isfinite(bf.x[6])) { double tm = bf.x[6] * 1000.0; if (std::fabs(tm) <= lim) tdbs.push_back(tm); }
        }
        H.boot_valid = (int)tdbs.size();
        if (!tdbs.empty()) {
            std::sort(tdbs.begin(), tdbs.end());
            H.boot_min_ms = tdbs.front(); H.boot_max_ms = tdbs.back();
            H.boot_median_ms = median(tdbs); H.boot_std_ms = std::sqrt(variance(tdbs));
            double lo = percentile(tdbs, 2.5), hi = percentile(tdbs, 97.5);
            H.boot_ci = {lo, hi}; H.boot_span_ms = hi - lo; H.has_boot = true;
        }
        H.ci_ood = !H.has_boot || H.boot_valid < (int)std::ceil(0.8 * B) || H.boot_ci[0] < -opt.td_max_ms || H.boot_ci[1] > opt.td_max_ms;
        if (!H.has_boot) H.ci_ood_reasons.push_back("bootstrap produced no valid replicates");
        else {
            if (H.boot_valid < (int)std::ceil(0.8 * B)) H.ci_ood_reasons.push_back("too few valid bootstrap replicates");
            if (H.boot_ci[0] < -opt.td_max_ms || H.boot_ci[1] > opt.td_max_ms) H.ci_ood_reasons.push_back("bootstrap CI extends beyond td grid range (out-of-distribution)");
        }
        H.boot_elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0b).count();
    }
    // ---- conservative combination: legacy heuristic span, bootstrap95 span, |split-half td diff|; ALL must be <= 12 ms and !ci_ood ----
    {
        double heur_lo = H.td_ci.size() == 2 ? H.td_ci[0] : (H.td_ms - opt.td_max_ms);
        double heur_hi = H.td_ci.size() == 2 ? H.td_ci[1] : (H.td_ms + opt.td_max_ms);
        double lo = std::min(heur_lo, H.td_ms), hi = std::max(heur_hi, H.td_ms);
        double span = heur_hi - heur_lo;
        if (H.has_boot) { lo = std::min(lo, H.boot_ci[0]); hi = std::max(hi, H.boot_ci[1]); span = std::max(span, H.boot_span_ms); }
        if (H.has_half_td) { lo = std::min({lo, H.half_td_ms[0], H.half_td_ms[1]}); hi = std::max({hi, H.half_td_ms[0], H.half_td_ms[1]}); span = std::max(span, H.half_td_diff_ms); }
        H.has_combined = true; H.combined_span_ms = span; H.combined_lo = lo; H.combined_hi = hi;
        H.combined_pass12 = std::isfinite(span) && span <= 12.0 && !H.ci_ood;
    }
    H.ok = jo.x.allFinite() && std::isfinite(H.res_median) && H.n_pairs >= 30;
    return H;
}

// ------------------------------------------------------------------ JSON output
std::string vec3_json(const Eigen::Vector3d& v) { return "[" + fmt(v.x()) + "," + fmt(v.y()) + "," + fmt(v.z()) + "]"; }
std::string mat3_json(const Eigen::Matrix3d& R) {
    std::string s = "[";
    for (int i = 0; i < 3; ++i) { s += "["; for (int j = 0; j < 3; ++j) { s += fmt(R(i, j), 10); if (j < 2) s += ","; } s += "]"; if (i < 2) s += ","; }
    return s + "]";
}
std::string qc_to_json(const QcOut& q, const MetaInfo& meta) {
    std::ostringstream o; o << "{\n";
    o << "  \"overall\": " << jstr(q.overall) << ",\n  \"ready_for_R_td\": " << (q.ready ? "true" : "false") << ",\n";
    o << "  \"fails\": ["; for (size_t i = 0; i < q.fails.size(); ++i) { if (i) o << ","; o << jstr(q.fails[i]); } o << "],\n";
    o << "  \"warns\": ["; for (size_t i = 0; i < q.warns.size(); ++i) { if (i) o << ","; o << jstr(q.warns[i]); } o << "],\n";
    o << "  \"checks\": [\n";
    for (size_t i = 0; i < q.checks.size(); ++i) { const auto& c = q.checks[i]; o << "    {\"check\": " << jstr(c.name) << ", \"value\": " << jstr(c.value) << ", \"level\": " << jstr(c.level) << ", \"msg\": " << jstr(c.msg) << "}" << (i + 1 < q.checks.size() ? "," : "") << "\n"; }
    o << "  ],\n";
    o << "  \"summary\": {\"n_cam_poses\": " << q.n_cam << ", \"traj_fps\": " << fmt(q.traj_fps, 4) << ", \"traj_duration_s\": " << fmt(q.traj_duration, 4)
      << ", \"frame_gap_p50_ms\": " << fmt(q.gap_p50 * 1000, 3) << ", \"frame_gap_p95_ms\": " << fmt(q.gap_p95 * 1000, 3) << ", \"frame_gap_max_ms\": " << fmt(q.gap_max * 1000, 3)
      << ", \"n_gyro\": " << q.n_gyro << ", \"n_accel\": " << q.n_accel << ", \"gyro_rate_hz\": " << fmt(q.gyro_rate, 3) << ", \"accel_rate_hz\": " << fmt(q.accel_rate, 3)
      << ", \"gyro_gap_max_ms\": " << fmt(q.gyro_gap_max * 1000, 3) << ", \"gyro_p95_rad_s\": " << fmt(q.gyro_p95, 5) << ", \"gyro_mean_rad_s\": " << fmt(q.gyro_mean, 5) << ", \"gyro_max_rad_s\": " << fmt(q.gyro_max, 5)
      << ", \"gyro_axis_std\": [" << fmt(q.gyro_axis_std[0], 5) << "," << fmt(q.gyro_axis_std[1], 5) << "," << fmt(q.gyro_axis_std[2], 5) << "]"
      << ", \"accel_norm_mean\": " << fmt(q.accel_norm_mean, 5) << ", \"accel_axis_std\": [" << fmt(q.accel_axis_std[0], 5) << "," << fmt(q.accel_axis_std[1], 5) << "," << fmt(q.accel_axis_std[2], 5) << "]"
      << ", \"margin_before_s\": " << fmt(q.margin_before, 4) << ", \"margin_after_s\": " << fmt(q.margin_after, 4) << "},\n";
    o << "  \"static_window\": {\"found\": " << (q.stat.ok ? "true" : "false") << ", \"accepted\": " << (q.static_accepted ? "true" : "false");
    if (q.stat.ok) o << ", \"start_s_rel\": " << fmt(q.stat_start_rel, 3) << ", \"gyro_norm_std_rad_s\": " << fmt(q.stat.gyro_norm_std, 5) << ", \"gyro_mean_rad_s\": " << vec3_json(q.stat.bias) << ", \"accel_norm_median\": " << fmt(q.stat.accel_norm_median, 4);
    o << "},\n";
    o << "  \"timebase\": {\"camera_timestamp_source\": " << (meta.ts_source >= 0 ? std::to_string(meta.ts_source) : "null") << ", \"camera_timestamp_source_name\": " << jstr(meta.ts_source_name) << ", \"same_clock_note\": \"camera TUM timestamps must share elapsedRealtime/REALTIME epoch with imu.csv; capture_elapsed check is in Python package preflight\"},\n";
    o << "  \"data_origin\": " << jstr(meta.data_origin) << ", \"is_real_mobile_capture\": " << (meta.has_is_real ? (meta.is_real ? "true" : "false") : "null") << ", \"is_emulator\": " << (meta.is_emulator ? "true" : "false") << "\n";
    o << "}";
    return o.str();
}
std::string handeye_to_json(const HandEye& H) {
    if (!H.ok) return "null";
    auto e = euler_xyz_deg(H.R_ci);
    Eigen::Quaterniond q = Eigen::Quaterniond(H.R_ci).normalized();
    std::ostringstream o; o << "{\n";
    o << "    \"ok\": true,\n    \"method\": \"gyro hand-eye AX=XB (R_ci, gyro bias, td) + td grid search + IRLS LM soft_l1; split-half stability\",\n";
    o << "    \"n_pairs\": " << H.n_pairs << ", \"lag_s\": " << fmt(H.lag_s, 4) << ", \"pair_time_range_s\": [" << fmt(H.t_range0, 6) << ", " << fmt(H.t_range1, 6) << "],\n";
    o << "    \"n_pairs_raw\": " << H.n_pairs_raw << ", \"pair_gate_deg\": " << fmt(H.pair_gate_deg, 4) << ", \"pair_gate_considered\": " << H.pair_gate_considered << ", \"pair_gate_rejected\": " << H.pair_gate_rejected << ", \"pair_gate_mean_abs_diff_deg\": " << fmt(H.pair_gate_mean_abs_diff_deg, 6) << ",\n";
    o << "    \"R_cam_imu\": " << mat3_json(H.R_ci) << ",\n";
    o << "    \"R_cam_imu_euler_xyz_deg\": [" << fmt(e[0], 6) << ", " << fmt(e[1], 6) << ", " << fmt(e[2], 6) << "],\n";
    o << "    \"R_cam_imu_quat_xyzw\": [" << fmt(q.x(), 8) << ", " << fmt(q.y(), 8) << ", " << fmt(q.z(), 8) << ", " << fmt(q.w(), 8) << "],\n";
    o << "    \"td_est_ms\": " << fmt(H.td_ms, 5) << ", \"td_norm_est_ms\": " << fmt(H.td_norm_ms, 5) << ", \"td_grid_heuristic_ci_ms\": ";
    if (H.td_ci.size() == 2) o << "[" << fmt(H.td_ci[0], 2) << ", " << fmt(H.td_ci[1], 2) << "]"; else o << "null";
    o << ",\n    \"gyro_bias_est_rad_s\": " << vec3_json(H.bg) << ", \"static_bias_init_rad_s\": " << vec3_json(H.bg0) << ",\n";
    o << "    \"residuals_deg\": {\"median\": " << fmt(H.res_median, 6) << ", \"mean\": " << fmt(H.res_mean, 6) << ", \"p90\": " << fmt(H.res_p90, 6) << ", \"max\": " << fmt(H.res_max, 6) << ", \"frac_lt_2deg\": " << fmt(H.res_frac_lt2, 5) << "},\n";
    o << "    \"split_half\": {\"R_diff_deg\": " << fmt(H.split_R_diff, 6) << ", \"half_medians_deg\": [" << fmt(H.split_med0, 6) << ", " << fmt(H.split_med1, 6) << "], \"td_grid_span_ms\": " << fmt(H.ci_span, 3) << "},\n";
    // ---- td uncertainty v2 (B18): bootstrap + split-half td; legacy td_grid_heuristic_ci_ms preserved above ----
    o << "    \"td_bootstrap_ci_ms\": ";
    if (H.has_boot) o << "[" << fmt(H.boot_ci[0], 4) << ", " << fmt(H.boot_ci[1], 4) << "]"; else o << "null";
    o << ",\n    \"td_bootstrap_ci_span_ms\": " << (H.has_boot ? fmt(H.boot_span_ms, 4) : "null") << ",\n";
    o << "    \"td_bootstrap\": {\"method\": \"" << (H.boot_block > 1 ? "circular moving-block bootstrap of consecutive pairs (block=" + std::to_string(H.boot_block) + " pairs), warm-started full 7-param (R,bg,td) IRLS LM refit, soft_l1" : "pair bootstrap (iid pairs with replacement), warm-started full 7-param (R,bg,td) IRLS LM refit, soft_l1") << "\", \"block_pairs\": " << H.boot_block << ", \"n_boot\": " << H.boot_n << ", \"valid\": " << H.boot_valid << ", \"seed\": " << H.boot_seed
      << ", \"ci95_ms\": "; if (H.has_boot) o << "[" << fmt(H.boot_ci[0], 4) << ", " << fmt(H.boot_ci[1], 4) << "]"; else o << "null";
    o << ", \"ci95_span_ms\": " << (H.has_boot ? fmt(H.boot_span_ms, 4) : "null") << ", \"median_ms\": " << (H.has_boot ? fmt(H.boot_median_ms, 4) : "null")
      << ", \"std_ms\": " << (H.has_boot ? fmt(H.boot_std_ms, 4) : "null") << ", \"min_ms\": " << (H.has_boot ? fmt(H.boot_min_ms, 4) : "null") << ", \"max_ms\": " << (H.has_boot ? fmt(H.boot_max_ms, 4) : "null")
      << ", \"elapsed_ms\": " << fmt(H.boot_elapsed_ms, 2) << "},\n";
    o << "    \"td_split_half\": {\"method\": \"each half independently: td grid + joint 7-param LM refit\", \"td_half_ms\": ";
    if (H.has_half_td) o << "[" << fmt(H.half_td_ms[0], 4) << ", " << fmt(H.half_td_ms[1], 4) << "]"; else o << "null";
    o << ", \"diff_signed_ms\": " << (H.has_half_td ? fmt(H.half_td_ms[0] - H.half_td_ms[1], 4) : "null") << ", \"abs_diff_ms\": " << (H.has_half_td ? fmt(H.half_td_diff_ms, 4) : "null")
      << ", \"half_pairs\": [" << H.half_pairs[0] << ", " << H.half_pairs[1] << "], \"elapsed_ms\": " << fmt(H.half_td_elapsed_ms, 2) << "},\n";
    o << "    \"td_split_half_diff_ms\": " << (H.has_half_td ? fmt(H.half_td_diff_ms, 4) : "null") << ",\n";
    o << "    \"ci_ood\": " << (H.ci_ood ? "true" : "false") << ", \"ci_ood_reasons\": [";
    for (size_t i_ = 0; i_ < H.ci_ood_reasons.size(); ++i_) { if (i_) o << ", "; o << jstr(H.ci_ood_reasons[i_]); } o << "],\n";
    o << "    \"td_ci_method\": \"legacy_grid_heuristic + pair_bootstrap_iid_95 + split_half_td; conservative PASS requires heuristic_span<=12ms AND bootstrap95_span<=12ms AND split_half_abs_diff<=12ms AND !ci_ood\",\n";
    o << "    \"td_uncertainty\": {\"rule\": \"conservative AND (all three spans <= 12 ms) and ci_ood=false; combined_span = max(heuristic_span, bootstrap95_span, split_half_abs_diff); no truncation\", \"heuristic_span_ms\": " << fmt(H.ci_span, 4)
      << ", \"bootstrap95_span_ms\": " << (H.has_boot ? fmt(H.boot_span_ms, 4) : "null") << ", \"split_half_abs_diff_ms\": " << (H.has_half_td ? fmt(H.half_td_diff_ms, 4) : "null")
      << ", \"combined_span_ms\": " << fmt(H.combined_span_ms, 4) << ", \"combined_ci_ms\": [" << fmt(H.combined_lo, 4) << ", " << fmt(H.combined_hi, 4) << "], \"pass_12ms\": " << (H.combined_pass12 ? "true" : "false")
      << ", \"threshold_ms\": 12.0},\n";
    o << "    \"converged\": " << (H.converged ? "true" : "false") << ", \"iterations\": " << H.joint_iters << ", \"final_robust_cost\": " << fmt(H.final_cost, 10) << ",\n";
    o << "    \"td_convention\": \"t_imu = t_cam_stamp + td (VINS convention)\",\n";
    o << "    \"R_convention\": \"R_cam_imu = R_CI (cam <- imu): p_cam = R_CI p_imu; T_cam_imu = [R_CI | t]; t NOT estimated\"\n  }";
    return o.str();
}

std::string td_curve_csv(const HandEye& H) {
    std::ostringstream o; o << "td_ms,cost,median_resid_deg\n";
    for (auto& g : H.grid) o << fmt(g[0], 4) << "," << fmt(g[1], 12) << "," << fmt(g[2], 8) << "\n";
    return o.str();
}

struct RunCtx {
    Options opt; std::string traj_text, imu_text, meta_text, traj_label;
};

RunResult execute(const RunCtx& ctx) {
    using clk = std::chrono::steady_clock; auto t0 = clk::now();
    RunResult res; res.ok = false;
    std::ostringstream o;
    try {
        ImuData imu; std::string err;
        if (!parse_imu(ctx.imu_text, imu, err)) { res.status = "input_error"; res.error = err; res.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(err) + "}"; return res; }
        MetaInfo meta = parse_meta(ctx.meta_text);
        std::vector<CamPose> traj; bool traj_ok = false; std::string terr;
        if (!ctx.traj_text.empty()) {
            traj_ok = parse_tum(ctx.traj_text, ctx.opt, traj, terr);
            if (!traj_ok && traj.empty()) { // parse failure -> input_error only if text non-empty but malformed
                res.status = "input_error"; res.error = "TUM parse: " + terr;
                res.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(res.error) + "}"; return res;
            }
        }
        // sanity: camera & IMU epoch alignment
        long long t_ref = traj_ok ? traj.front().t_ns : imu.t_gyr_ns.front();
        if (traj_ok) {
            double d = (double)(traj.front().t_ns - imu.t_gyr_ns.front()) * 1e-9;
            if (std::fabs(d) > 1e6) {
                std::ostringstream e; e << "camera TUM and IMU timestamps are not in the same epoch (difference " << d << " s). TUM must use the same absolute elapsedRealtime/REALTIME epoch as imu.csv (or pass --tum-time-origin rel --traj-start-ns).";
                res.status = "input_error"; res.error = e.str();
                res.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(res.error) + "}"; return res;
            }
        }
        QcOut qc = compute_qc(traj, imu, meta, ctx.opt);
        std::vector<double> tc_rel; std::vector<Eigen::Matrix3d> Rc;
        if (traj_ok) for (auto& c : traj) { tc_rel.push_back((c.t_ns - t_ref) * 1e-9); Rc.push_back(c.R); }
        HandEye H; bool have_he = false;
        std::string status, err2;
        if (!traj_ok) { status = "camera_traj_missing"; err2 = "no camera trajectory (TUM empty/unparseable) -> cannot estimate R/td"; }
        else if (!qc.ready) { status = "qc_failed_no_calibration"; err2 = "QC overall=" + qc.overall + " (fails: "; for (size_t i = 0; i < qc.fails.size(); ++i) { if (i) err2 += ","; err2 += qc.fails[i]; } err2 += ") -> R/td not estimated (unobservable/untrustworthy)"; }
        else {
            H = run_handeye(tc_rel, Rc, imu, t_ref, ctx.opt);
            if (H.ok) { have_he = true; status = "ok"; }
            else { status = "handeye_failed"; err2 = "hand-eye did not produce a valid solution (n_pairs=" + std::to_string(H.n_pairs) + "; need >=30 pairs and enough rotation excitation)"; }
        }
        auto t1 = clk::now(); double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        std::vector<std::string> fail_reasons;
        if (!traj_ok) fail_reasons.push_back("camera trajectory missing: TUM not provided or unusable (mono_vo/ORB found no visual track)");
        for (auto& f : qc.fails) fail_reasons.push_back("qc." + f + " failed");
        if (!err2.empty() && status == "handeye_failed") fail_reasons.push_back(err2);
        o << "{\n  \"schema\": \"xunjing.dyncallib.result.v1\",\n  \"core\": " << jstr(kVersion) << ",\n";
        o << "  \"status\": " << jstr(status) << ",\n  \"fail_reasons\": [";
        for (size_t i = 0; i < fail_reasons.size(); ++i) { if (i) o << ", "; o << jstr(fail_reasons[i]); } o << "],\n";
        o << "  \"input\": {\"traj_source\": " << jstr(ctx.traj_label) << ", \"n_cam_poses\": " << (int)traj.size() << ", \"n_gyro\": " << (int)imu.gyr.size() << ", \"n_accel\": " << (int)imu.acc.size()
          << ", \"imu_format\": " << jstr(imu.format) << ", \"traj_time_start_ns\": " << (traj_ok ? traj.front().t_ns : 0) << ", \"traj_time_end_ns\": " << (traj_ok ? traj.back().t_ns : 0)
          << ", \"imu_time_start_ns\": " << imu.t_gyr_ns.front() << ", \"imu_time_end_ns\": " << imu.t_gyr_ns.back() << "},\n";
    o << "  \"options\": {\"lag_s\": " << fmt(ctx.opt.lag_s, 4) << ", \"td_max_ms\": " << fmt(ctx.opt.td_max_ms, 3) << ", \"td_step_ms\": " << fmt(ctx.opt.td_step_ms, 3) << ", \"f_scale_rad\": " << fmt(ctx.opt.f_scale_rad, 5) << ", \"pair_gate_deg\": " << fmt(ctx.opt.pair_gate_deg, 4)
          << ", \"tum_layout\": " << jstr(ctx.opt.tum_layout) << ", \"tum_time_origin\": " << jstr(ctx.opt.tum_time_origin) << "},\n";
        o << "  \"meta\": {\"schema\": " << jstr(meta.schema) << ", \"data_origin\": " << jstr(meta.data_origin) << ", \"is_real_mobile_capture\": " << (meta.has_is_real ? (meta.is_real ? "true" : "false") : "null")
          << ", \"is_emulator\": " << (meta.is_emulator ? "true" : "false") << ", \"camera_timestamp_source\": " << (meta.ts_source >= 0 ? std::to_string(meta.ts_source) : "null") << ", \"camera_timestamp_source_name\": " << jstr(meta.ts_source_name) << "},\n";
        o << "  \"qc\": " << qc_to_json(qc, meta) << ",\n";
        o << "  \"handeye\": " << (have_he ? handeye_to_json(H) : "null") << ",\n";
        o << "  \"translation\": null,\n  \"translation_note\": \"t_cam_imu NOT estimated: monocular camera trajectory has unknown metric scale; t needs a metric body trajectory (VIO/stereo/GT) and is exploratory even then.\",\n";
        o << "  \"performance\": {\"elapsed_ms\": " << fmt(ms, 2) << ", \"host\": \"C++17 + Eigen (no OpenCV/scipy)\"},\n";
        o << "  \"limitations\": [\"R_cam_imu and td only; gyro bias estimated jointly; no t_cam_imu (monocular unknown scale)\", \"Requires camera TUM (T_wc) from mono_vo/ORB/mono-inertial and raw gyro in same absolute elapsedRealtime/REALTIME epoch\", \"R/td need sufficient 6-axis rotation excitation; QC fail -> no estimate (never fabricated)\", \"Emulator/AVD virtual IMU is static and virtual scene low-texture -> capture/format validation only, NOT calibration\", \"Real Mi8SE capture not tested yet\"]\n}\n";
        res.ok = true; res.status = status; res.json = o.str();
        return res;
    } catch (const std::exception& e) {
        res.ok = false; res.status = "input_error"; res.error = std::string("exception: ") + e.what();
        res.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(res.error) + "}";
        return res;
    }
}

} // namespace

// ------------------------------------------------------------------ public API
bool options_from_json(const std::string& json, Options& opt, std::string* err) {
    if (trim(json).empty()) return true;
    JVal v; if (!parse_json(json, v) || v.type != JVal::OBJ) { if (err) *err = "optionsJson is not a JSON object"; return false; }
    if (auto p = v.get("lag_s")) opt.lag_s = p->as_num(opt.lag_s);
    if (auto p = v.get("td_max_ms")) opt.td_max_ms = p->as_num(opt.td_max_ms);
    if (auto p = v.get("td_step_ms")) opt.td_step_ms = p->as_num(opt.td_step_ms);
    if (auto p = v.get("f_scale_rad")) opt.f_scale_rad = p->as_num(opt.f_scale_rad);
    if (auto p = v.get("pair_gate_deg")) opt.pair_gate_deg = p->as_num(opt.pair_gate_deg);
    if (auto p = v.get("bootstrap_n")) opt.bootstrap_n = (int)p->as_num((double)opt.bootstrap_n);
    if (auto p = v.get("bootstrap_seed")) opt.bootstrap_seed = (unsigned long long)p->as_num((double)opt.bootstrap_seed);
    if (auto p = v.get("bootstrap_block_pairs")) opt.bootstrap_block_pairs = (int)p->as_num((double)opt.bootstrap_block_pairs);
    if (auto p = v.get("tum_layout")) opt.tum_layout = p->as_str(opt.tum_layout);
    if (auto p = v.get("tum_time_origin")) opt.tum_time_origin = p->as_str(opt.tum_time_origin);
    if (auto p = v.get("traj_start_ns")) opt.traj_start_ns = (long long)p->as_num((double)opt.traj_start_ns);
    return true;
}

RunResult run_from_strings(const std::string& traj_tum_text, const std::string& imu_csv_text, const std::string& meta_json_text,
                           const Options& opt, const std::string& traj_source_label) {
    RunCtx c; c.opt = opt; c.traj_text = traj_tum_text; c.imu_text = imu_csv_text; c.meta_text = meta_json_text; c.traj_label = traj_source_label;
    if (c.traj_label.empty()) c.traj_label = traj_tum_text.empty() ? "(none)" : "(inline TUM text)";
    return execute(c);
}

RunResult run_from_files(const std::string& traj_path, const std::string& imu_path, const std::string& meta_path, const Options& opt) {
    RunCtx c; c.opt = opt;
    bool ok = true;
    c.imu_text = read_file(imu_path, &ok);
    if (!ok || c.imu_text.empty()) { RunResult r; r.status = "input_error"; r.error = "cannot read imu CSV: " + imu_path; r.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(r.error) + "}"; return r; }
    if (!traj_path.empty()) { c.traj_text = read_file(traj_path, &ok); if (!ok) { RunResult r; r.status = "input_error"; r.error = "cannot read TUM: " + traj_path; r.json = "{\"schema\":\"xunjing.dyncallib.result.v1\",\"status\":\"input_error\",\"error\":" + jstr(r.error) + "}"; return r; } c.traj_label = traj_path; }
    if (!meta_path.empty()) c.meta_text = read_file(meta_path, &ok);
    return execute(c);
}

std::string version() { return kVersion; }

// Synthetic self-test: generate a 20 s camera trajectory + 100 Hz gyro with known R_ci/bias/td=0; run hand-eye.
bool self_test(std::string* report) {
    std::ostringstream rep;
    // ground truth
    Eigen::Matrix3d R_gt = (Eigen::AngleAxisd(5.0 * kPi / 180.0, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(-10.0 * kPi / 180.0, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(-90.0 * kPi / 180.0, Eigen::Vector3d::UnitZ())).toRotationMatrix();
    Eigen::Vector3d bg_gt(0.011, -0.018, 0.027);
    const double base_ns = 9.2e13; const double dt_cam = 0.05, T = 20.0; int ncam = (int)(T / dt_cam) + 1;
    auto omega_c = [](double t) { return Eigen::Vector3d(0.55 * std::sin(0.85 * t) + 0.15, 0.45 * std::sin(1.07 * t + 0.5), 0.60 * std::sin(0.63 * t + 1.0)); };
    std::vector<Eigen::Matrix3d> Rcw(ncam); Rcw[0] = Eigen::Matrix3d::Identity();
    for (int i = 1; i < ncam; ++i) Rcw[i] = Rcw[i - 1] * expSO3(omega_c((i - 0.5) * dt_cam) * dt_cam); // midpoint omega
    std::vector<double> tc(ncam); for (int i = 0; i < ncam; ++i) tc[i] = i * dt_cam;
    // gyro @100 Hz in imu frame: w_imu = R_ci^T w_cam + bias
    ImuData imu; int ng = (int)(T / 0.01) + 1;
    for (int i = 0; i < ng; ++i) { double t = i * 0.01; Eigen::Vector3d w = R_gt.transpose() * omega_c(t) + bg_gt; imu.t_gyr_ns.push_back((long long)(base_ns + t * 1e9)); imu.gyr.push_back(w); }
    Options opt; opt.lag_s = 0.2; opt.td_max_ms = 20; opt.td_step_ms = 1.0;
    HandEye H = run_handeye(tc, Rcw, imu, (long long)base_ns, opt);
    double Rerr = geodesic_deg(H.R_ci, R_gt);
    bool pass = H.ok && Rerr < 0.8 && std::fabs(H.td_ms) < 2.0;
    rep << "selftest: ok=" << (H.ok ? "true" : "false") << " n_pairs=" << H.n_pairs << " Rerr_deg=" << fmt(Rerr, 4) << " td_ms=" << fmt(H.td_ms, 3) << " bias_err=" << fmt((H.bg - bg_gt).norm(), 5) << " pass=" << (pass ? "true" : "false");
    if (report) *report = rep.str();
    return pass;
}

} // namespace dyncalib
} // namespace xunjing
