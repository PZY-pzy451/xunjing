#!/usr/bin/env python3
"""task-66: aggregate angle-normalization results into results/klt_diag/summary_klt_angle_norm.json."""
import json, os
HERE=os.path.dirname(os.path.abspath(__file__)); KD=os.path.abspath(os.path.join(HERE,"..")); RES=os.path.join(os.path.dirname(KD),"results","klt_diag")
tum=json.load(open(os.path.join(RES,"gyro_norm","tum_level_results.json")))
edge=json.load(open(os.path.join(RES,"edge_norm","edge_norm_results.json")))
out={"task":"task-66 KLT relative-rotation per-step/edge gyro-angle normalization (preserve axis, set angle=gyro integral angle; not VIO/no R_ci) — NEGATIVE for B10 calibration",
     "date":"2026-12-29",
     "verdict":"NEGATIVE / do NOT integrate: normalization fixes cumulative over-rotation (device rotOA 27.30->6.68-11.59 deg, RPE0.2 2.48->0.73-1.37, sum-angle ratio 2.04->1.06-1.48) BUT corrupts B10 td: td_err -5.00 -> +1.18..+2.41ms (device TUM-level), host +3.3..+5.7ms, even ORB-SLAM3 td -0.29 -> +5.09ms; split 2.25 -> 3.8-4.5 deg (device TUM-level), CI 45 -> 19-24ms (>12); R_err .66-.72 improved but td/split/CI fail. Edge-level host KLT: rotOA 28.5->13.7-15.5, td +3.4..+5.6ms, split 2.0-2.64 (lags1248 split 1.205 but td +5.62, CI 27, rotOA 22), CI 21-31 -> no config meets R/td/split/CI. No Android patch; keep v14 (KLT unchanged + g25 gate (device 0 rejects) + B10 f_scale=.002); do not lower thresholds. Only possible offline use: absolute rotation trajectory/rotOA smoothing (TUM-level, clamp 0.33-3 or 0.25-4; still not <5 deg, not for calibration/td/CI).",
     "formula":"R_rel' = Exp(Log(R_rel) * clamp(ga/a, rmin, rmax)); a=angle(R_rel) deg; ga=bias-corrected gyro integrated angle deg (same bias/integral/lower_bound as v14 gyroAngleDeg); td ignored; preserve axis.",
     "reason":"B10 td is identified from the magnitude/time alignment between camera relative-rotation profile and gyro-integrated profile. Replacing camera angles by gyro angles imposes td=0 and erases that signal -> td unidentifiable/biases (+1.2..+5.7ms), robust weighting/half-split degrades -> split/CI worse. ORB-SLAM3 also broken (td -0.29->+5.09ms), direct proof.",
     "device_v14_tum_level":{k:v for k,v in tum["trajs"]["device_v14"]["variants"].items()},
     "device_v14_base":tum["trajs"]["device_v14"]["base"],
     "host_g25_tum_level":tum["trajs"]["host_klt_g25"]["variants"],
     "orb_slam3_tum_level":tum["trajs"]["orb_slam3"]["variants"],
     "edge_level_host":{k:{"eval":v.get("eval"),"b10_f.002":v.get("b10_f.002"),"b10_f.02":v.get("b10_f.02")} for k,v in edge["variants"].items()},
     "next_directions":["Do not use angle normalization in calibration frontend; keep v14.",
                        "td and rotation angle must be estimated jointly (e.g. add global/edge scale s as a parameter in B10 joint optimization, or VIO with gyro axes+td), not by prior magnitude replacement.",
                        "Offline-only possible: TUM-level gyro-angle-renormalized rotation trajectory for visualization/rotOA (device rotOA 27->7 deg, RPE .73-1.03; not <5; not for td/CI).",
                        "Plate randomness: host KLT runs show RANSAC/KLT run-to-run variance; same config g25 rejected 0 edges in this batch (matches device); split differences across hosts may be nondeterministic."],
     "files":{"report":"vio_calib/klt_diag/REPORT_KLT_ANGLE_NORM.md","readme":"vio_calib/results/klt_diag/README_KLT_ANGLE_NORM.md",
              "tum_results":"results/klt_diag/gyro_norm/tum_level_results.json","edge_results":"results/klt_diag/edge_norm/edge_norm_results.json",
              "scripts":["klt_diag/scripts/gyro_norm_tum.py","klt_diag/scripts/edge_norm_host.py","klt_diag/scripts/summarize_angle_norm.py"],
              "host_norm_source":"klt_diag/host_klt_norm/klt_relrot_avg_norm.cpp"},
     "not_done":["No Android patch (negative result); no device implementation/test of normalization; no joint s+td optimization yet; GT only offline; synthetic fixture single run."]}
json.dump(out,open(os.path.join(RES,"summary_klt_angle_norm.json"),"w"),indent=2)
print("wrote",os.path.join(RES,"summary_klt_angle_norm.json"))
d=out["device_v14_tum_level"]
for k in ("noclamp","clamp0.33_3","clamp0.25_4"):
    v=d[k]; e=v["eval"]; b=v["b10_f.002"]
    print("%-12s rotOA=%.2f RPE=%.2f ratio=%.2f | R=%.3f td=%.2f CI=%.1f res=%.3f p90=%.3f split=%.3f conv=%s"%(k,e["rotOA_med"],e["rpe02_rmse"],e["sum_ratio"],b["R_err"],b["td_err"],b["CI"],b["resM"],b["p90"],b["split"],b["conv"]))
