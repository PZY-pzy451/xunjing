// dyn_calib_cli — host / Android-shell CLI for xunjing_dyn_calib_cpp.
// Usage: dyn_calib_cli --imu imu.csv [--traj camera_trajectory_tum.txt] [--meta meta.json] --out DIR [options]
#include "dyn_calib/dyn_calib.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace xunjing::dyncalib;

static void usage() {
    std::cout <<
        "dyn_calib_cli (xunjing_dyn_calib_cpp) — camera-IMU hand-eye R/td/bias + QC (t NOT estimated)\n"
        "  --traj PATH            camera trajectory TUM  [standard: timestamp tx ty tz qx qy qz qw = T_wc]  (optional: omit for QC-only)\n"
        "  --imu PATH             imu.csv long format (timestamp_ns,...,sensor,x,y,z) or gyro CSV (required)\n"
        "  --meta PATH            session meta.json (optional; used for timestamp_source / data_origin QC)\n"
        "  --out DIR              output directory (writes result.json, run_meta.txt)\n"
        "  --lag 0.2              camera rotation pair lag (s)\n"
        "  --td-max-ms 30         td grid range [-max,+max] ms\n"
        "  --td-step-ms 1         td grid step ms\n"
        "  --bootstrap-n 200      pair-bootstrap replicates for td 95% CI (0 disables; default 200)\n"
        "  --bootstrap-seed 20261229  deterministic RNG seed (recorded in JSON)\n"
        "  --bootstrap-block-pairs 1  block length for circular moving-block bootstrap (1 = iid pair bootstrap; >1 sensitivity)\n"
        "  --tum-layout tum|tqw   TUM column order: tum = t tx ty tz qx qy qz qw (default); tqw = t qx qy qz qw tx ty tz\n"
        "  --tum-time-origin abs|rel   TUM timestamps absolute elapsed epoch (default) or relative to first pose\n"
        "  --traj-start-ns N      absolute elapsedRealtime ns of first pose (only with --tum-time-origin rel)\n"
        "  --options-json '{...}' JSON options (lag_s, td_max_ms, td_step_ms, f_scale_rad, tum_layout, tum_time_origin, traj_start_ns)\n"
        "  --selftest             run built-in synthetic numerical self-test\n"
        "  --version              print version\n"
        "Exit codes: 0 pipeline ran (even QC fail; see status in result.json); 2 input error; 1 selftest fail.\n";
}

int main(int argc, char** argv) {
    std::map<std::string, std::string> a;
    for (int i = 1; i < argc; ++i) {
        std::string k = argv[i];
        if (k == "--selftest" || k == "--version" || k == "--help" || k == "-h") { a[k] = "1"; continue; }
        if (i + 1 >= argc) { std::cerr << "missing value for " << k << "\n"; return 2; }
        a[k] = argv[++i];
    }
    if (a.count("--help") || a.count("-h")) { usage(); return 0; }
    if (a.count("--version")) { std::cout << version() << "\n"; return 0; }
    if (a.count("--selftest")) {
        std::string rep; bool ok = self_test(&rep);
        std::cout << rep << "\n";
        return ok ? 0 : 1;
    }
    if (!a.count("--out")) { std::cerr << "--out is required\n"; usage(); return 2; }
    if (!a.count("--imu")) { std::cerr << "--imu is required\n"; usage(); return 2; }
    Options opt; std::string err;
    if (a.count("--options-json")) { if (!options_from_json(a["--options-json"], opt, &err)) { std::cerr << err << "\n"; return 2; } }
    if (a.count("--lag")) opt.lag_s = std::atof(a["--lag"].c_str());
    if (a.count("--td-max-ms")) opt.td_max_ms = std::atof(a["--td-max-ms"].c_str());
    if (a.count("--td-step-ms")) opt.td_step_ms = std::atof(a["--td-step-ms"].c_str());
    if (a.count("--bootstrap-n")) opt.bootstrap_n = std::atoi(a["--bootstrap-n"].c_str());
    if (a.count("--bootstrap-seed")) opt.bootstrap_seed = (unsigned long long)std::strtoull(a["--bootstrap-seed"].c_str(), nullptr, 10);
    if (a.count("--bootstrap-block-pairs")) opt.bootstrap_block_pairs = std::atoi(a["--bootstrap-block-pairs"].c_str());
    if (a.count("--tum-layout")) opt.tum_layout = a["--tum-layout"];
    if (a.count("--tum-time-origin")) opt.tum_time_origin = a["--tum-time-origin"];
    if (a.count("--traj-start-ns")) opt.traj_start_ns = std::atoll(a["--traj-start-ns"].c_str());
    std::string outdir = a["--out"];
    std::string cmd = "mkdir -p \"" + outdir + "\"";
    if (std::system(cmd.c_str()) != 0) { std::cerr << "cannot create out dir " << outdir << "\n"; return 2; }
    RunResult r = run_from_files(a.count("--traj") ? a["--traj"] : "", a["--imu"], a.count("--meta") ? a["--meta"] : "", opt);
    {
        std::ofstream f(outdir + "/result.json", std::ios::binary);
        f << r.json;
    }
    {
        std::ofstream f(outdir + "/run_meta.txt");
        f << "core=" << version() << "\nstatus=" << r.status << "\nok=" << (r.ok ? "true" : "false") << "\n";
        if (!r.error.empty()) f << "error=" << r.error << "\n";
        f << "traj=" << (a.count("--traj") ? a["--traj"] : "(none)") << "\nimu=" << a["--imu"] << "\nmeta=" << (a.count("--meta") ? a["--meta"] : "(none)") << "\n";
    }
    std::cout << "[dyn_calib] status=" << r.status << " ok=" << (r.ok ? "true" : "false");
    if (!r.error.empty()) std::cout << " error=" << r.error;
    std::cout << " out=" << outdir << "\n";
    if (!r.ok) return 2;
    // short readable summary from JSON (string scan, no second parser needed)
    auto grab = [&](const std::string& key) -> std::string {
        size_t p = r.json.find("\"" + key + "\":"); if (p == std::string::npos) return "";
        p += key.size() + 3; while (p < r.json.size() && r.json[p] == ' ') ++p;
        size_t e = p; while (e < r.json.size() && r.json[e] != ',' && r.json[e] != '\n' && r.json[e] != '}') ++e;
        return r.json.substr(p, e - p);
    };
    std::cout << "  qc_overall=" << grab("overall") << " ready=" << grab("ready_for_R_td")
              << " td_est_ms=" << grab("td_est_ms") << " R_euler_xyz_deg=" << grab("R_cam_imu_euler_xyz_deg") << "\n";
    return 0;
}
