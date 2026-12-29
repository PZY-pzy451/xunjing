#!/usr/bin/env python3
"""task-61: aggregate diagnosis / sweeps / scaling into results/klt_diag/summary_klt_diag.json."""
import json, os, sys
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); VIO=os.path.dirname(KD)
RES=os.path.join(VIO,"results","klt_diag")
sys.path.insert(0,HERE)
import diagnose_klt_tums as dk

def jl(p):
    return json.load(open(p)) if os.path.exists(p) else None

def main():
    tb,pg,Rg,Rgt=dk.load_gt()
    paths={"device_v12":os.path.join(VIO,"..","..","android","artifacts","v12.0.0-ondevice-orbcalib","device-run","camera_trajectory_tum_klt.txt"),
           "host_klt_124":os.path.join(VIO,"..","..","android","build-logs","slam-12.0.0-ondevice-orbcalib","out_klt_124","traj_klt.txt"),
           "host_klt_g25":os.path.join(VIO,"..","..","android","build-logs","slam-12.0.0-ondevice-orbcalib","out_klt_g124_25","traj_klt.txt"),
           "host_klt_g10":os.path.join(RES,"klt_g10_lag124","traj_klt.txt"),
           "host_klt_g5":os.path.join(RES,"klt_g5_lag124","traj_klt.txt"),
           "orb_slam3_ref":os.path.join(VIO,"results","dynamic_capture_test","run_50hz_orb","camera_trajectory_tum.txt")}
    gtm={}
    for k,p in paths.items():
        if not os.path.exists(p): continue
        e=dk.eval_tum(p,tb,pg,Rg); gtm[k]={"rotOA":e["rotOA"],"rpe_rot":e["rpe_rot"],"sum_rel_deg":e["sum_rel_deg"],"poses":e["poses"],"gt_matched":e["gt_matched"]}
    diag=jl(os.path.join(RES,"diagnosis_klt.json")) or {}
    sweep=jl(os.path.join(RES,"b10_sweep","sweep_results.json")) or []
    scaled=jl(os.path.join(RES,"scaled","scale_results.json")) or {}
    gate=jl(os.path.join(RES,"gate_sweep","results.json")) or []
    gated=jl(os.path.join(RES,"gated_best","results.json")) or []
    out={
      "task":"task-61 v12 device KLT TUM diagnosis + limited improvements (host; not Android changes)",
      "date":"2026-12-29",
      "verdict":"NO PASS / NO QUALIFYING PATCH: host B10 CLI on device TUM reproduces device metrics exactly (pairs 304, R_err 1.168 deg, td -5.00 ms, CI 45 ms, resid med 0.479, p90 3.588, split 2.249, converged false) -> failure is trajectory quality, not B10/Java/timestamp. Device KLT TUM differs from host KLT prototype (orientation diff median 29.8 deg, max 57.1 deg; RPE0.2 RMSE 2.48 vs 1.84; sum rel-angle ratio 2.04 vs 1.83) -> device trajectory noisier/more divergent. Best host candidate (gyro-gated KLT gate 10 + B10 f_scale_rad=0.002, lag 0.2): R_err 0.362 deg, td -0.34 ms, split 0.725 deg, p90 2.78 deg, RPE ok, BUT CI 29 ms (>12) and resid med 0.438 deg (>0.4) -> still FAIL; gate-25 + f0.002 gives CI 24 ms / resid 0.419 deg / split 1.756 / R_err 0.598 / td +0.48 ms -> also FAIL. CI<=12 ms never reached (floor 24-29 ms gated; 34-60 ms ungated); ORB-SLAM3 reference CI=2 ms (clean trajectory) proves CI is trajectory-quality dependent. Keep v12 config; do not lower QC thresholds. Next: reduce trajectory jitter/drift (gyro-aided rotation, global BA/VIO, ORB-SLAM3-style), or revisit data excitation/B10 CI definition (not by lowering QC).",
      "b10_reproduction": diag.get("b10_reproduction"),
      "device_vs_host124": diag.get("device_vs_host124"),
      "gt_trajectory_metrics": gtm,
      "scaling_test": {"verdict":"FAILED: relative-rotation angle scaling s<1 reduces rotOA only to 18-22 deg and destroys B10 (td shifts to -8..-134 ms, pairs drop to 159-250, R_err 1.4-3.5 deg). Evidence that KLT angle-sum inflation 1.83-2.04x is high-frequency jitter, not uniform over-rotation: gyro integrated total ~344 deg (bias-corrected) vs ORB 318/GT 292, and 0.2s camera/gyro magnitude ratio ~0.99 -> true step magnitudes match gyro; scaling breaks them. s=0.5-0.6 does NOT help.", "results": scaled},
      "b10_options": {"f_scale_rad":{"default":0.02,"best":0.002,"effect":"host klt124: R_err 0.986->0.319-0.556, td -1.47->-0.81..-0.82, CI 44->32-34, split 0.66->0.80-0.91; device: R_err 1.168->0.666-0.757, td -5.00->-3.54..-3.81, CI 45->34-36, split 2.249->2.02-2.06, converged false->true; still not pass (CI, split, td)."},
                          "lag":{"sweep":[0.10,0.15,0.20,0.25,0.30,0.40,0.50],"result":"no CI improvement (device 44-60 ms, host 42-60 ms); lag 0.25 device f0.005: split 1.818, R_err 0.884, td -4.26 ms, CI 35 ms, resid 0.530, p90 3.795; still fail."},
                          "td_grid":{"td-max-ms 10":"CI truncates to 20 ms (still >12; boundary effect; NOT a legitimate fix)","step 0.5":"no material change"},
                          "f_scale_plus_gyro_gate":{"host_g10_f0.002":{"R_err":0.362,"td":-0.34,"CI":29.0,"resM":0.438,"p90":2.78,"split":0.725,"conv":True,"pairs":307},
                                                     "host_g25_f0.002":{"R_err":0.598,"td":0.48,"CI":24.0,"resM":0.419,"p90":1.687,"split":1.756,"conv":True,"pairs":299},
                                                     "host_g25_f0.005":{"R_err":0.833,"td":0.62,"CI":25.0,"resM":0.423,"p90":1.691,"split":1.761,"conv":True,"pairs":299},
                                                     "note":"closest host candidates; all fail CI<=12 (24-29 ms) & resid med slightly >0.4; gyro gating not in v12 Android frontend; NOT a pass. gyro-gated KLT uses IMU magnitude gate only (no axes/td)."}},
      "sweep_rows": sweep, "gate_rows": gate, "gated_rows": gated,
      "next_directions":["Reduce KLT rotation jitter/drift toward ORB-SLAM3-level (rotOA 0.38 deg, CI 2 ms): gyro-aided rotation constraints (use gyro axes/td, i.e. VIO/IMU-aided), global BA / keyframe map, or on-device ORB-SLAM3-style pipeline.",
                          "B10 CI heuristic (td-grid 5% cost width) is trajectory-quality dependent: ORB-SLAM3 CI 2 ms vs KLT 24-60 ms on same data; improving trajectory is the legitimate route to CI<=12 ms.",
                          "Do not lower QC thresholds; do not use td-max truncation to claim CI pass.",
                          "Android device KLT differs from host prototype; export per-frame KLT edge stats/inliers to find noise source (threading/OpenCV version/NEON/RANSAC) and fix determinism."],
    }
    json.dump(out,open(os.path.join(RES,"summary_klt_diag.json"),"w"),indent=2)
    print("wrote",os.path.join(RES,"summary_klt_diag.json"))
    for k,v in gtm.items():
        ro=v["rotOA"]; print("%-16s rotOA med=%.2f max=%.2f | RPE0.2 rmse=%.2f | sum ratio=%.2f"%(k,ro["median"],ro["max"],v["rpe_rot"]["0.2"]["rmse"] or -1,v["sum_rel_deg"]["ratio"]))
if __name__=="__main__": main()
