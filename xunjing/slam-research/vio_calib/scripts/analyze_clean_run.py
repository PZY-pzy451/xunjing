#!/usr/bin/env python3
"""Analyze a Round3 clean VINS mono+IMU full-sequence run (full_clean_base / full_clean_tdonly).
Reads only from the given workspace results dir; writes clean_analysis.json there."""
import argparse, json, re, datetime
from pathlib import Path
import numpy as np

ANSI = re.compile(r"\x1b\[[0-9;]*m")


def wall2iso(x):
    return datetime.datetime.fromtimestamp(x).strftime("%Y-%m-%d %H:%M:%S")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    args = ap.parse_args()
    d = Path(args.run_dir)
    out = {"run_dir": str(d)}
    meta = {}
    if (d / "run_meta.txt").exists():
        for line in (d / "run_meta.txt").read_text(encoding="utf-8", errors="replace").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                meta[k.strip()] = v.strip()
    out["run_meta"] = meta
    cfg = {}
    if (d / "config_used.yaml").exists():
        txt = (d / "config_used.yaml").read_text(encoding="utf-8", errors="replace")
        for key in ("estimate_extrinsic", "estimate_td", "td", "max_cnt", "max_solver_time", "max_num_iterations", "freq", "multiple_thread", "acc_n", "gyr_n"):
            m = re.search(rf"(?m)^{key}:\s*([^\s#]+)", txt)
            if m:
                cfg[key] = m.group(1)
    out["config_key_params"] = cfg
    out["load_before"] = (d / "load_before.txt").read_text(encoding="utf-8", errors="replace").splitlines()[:8] if (d / "load_before.txt").exists() else None

    log = ANSI.sub("", (d / "vins_stdout.log").read_text(encoding="utf-8", errors="replace"))
    init_begin, init_finish, bias_lines = [], [], []
    unstable, tds = [], []
    for line in log.splitlines():
        m = re.search(r"\[(\d+\.\d+)\]:\s*(.*)", line)
        ts = float(m.group(1)) if m else None
        msg = m.group(2) if m else line
        if "init begins" in line and ts:
            init_begin.append(ts)
        if "Initialization finish!" in line and ts:
            init_finish.append(ts)
        if "gyroscope bias initial calibration" in line:
            bias_lines.append(msg.strip())
        if "numerical unstable in preintegration" in line:
            unstable.append(ts if ts else -1.0)
        if ts:
            mt = re.search(r": td ([-\d.eE+]+)", line)
            if mt:
                tds.append([ts, float(mt.group(1))])
    out["init"] = {"begin_wall": init_begin, "begin_iso": [wall2iso(x) for x in init_begin],
                   "finish_wall": init_finish, "finish_iso": [wall2iso(x) for x in init_finish],
                   "count_finish": len(init_finish), "gyro_bias_init": bias_lines[-3:]}
    out["unstable_warnings"] = {"count": len(unstable),
                                "first_iso": wall2iso(unstable[0]) if unstable else None,
                                "last_iso": wall2iso(unstable[-1]) if unstable else None,
                                "span_s": round(unstable[-1] - unstable[0], 3) if len(unstable) > 1 else 0.0}
    if tds:
        tv = [x[1] for x in tds]
        out["td"] = {"n_samples": len(tds), "first_ms": tv[0] * 1000, "last_ms": tv[-1] * 1000,
                     "min_ms": min(tv) * 1000, "max_ms": max(tv) * 1000,
                     "mean_last_50_ms": float(np.mean(tv[-50:])) * 1000,
                     "series_decimated_rel_s_ms": [[round(tds[i][0] - tds[0][0], 2), round(tds[i][1] * 1000, 4)]
                                                   for i in range(0, len(tds), max(1, len(tds) // 20))]}
    a = np.loadtxt(d / "vio.csv", delimiter=",", usecols=range(11))
    t = a[:, 0] * 1e-9
    p = a[:, 1:4]
    dt = np.diff(t)
    out["trajectory"] = {"n_rows": int(len(t)), "t_span_s": [float(t[0]), float(t[-1])], "duration_s": float(t[-1] - t[0]),
                         "dt_median_s": float(np.median(dt)), "max_gap_s": float(dt.max()) if len(dt) else None,
                         "n_gaps_gt_0.15s": int((dt > 0.15).sum()), "max_pos_norm_m": float(np.linalg.norm(p, axis=1).max()),
                         "path_len_m": float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())}
    for name in ("metrics.json", "diagnose.json"):
        if (d / name).exists():
            j = json.loads((d / name).read_text(encoding="utf-8"))
            if name == "metrics.json":
                out["eval"] = {k: j.get(k) for k in ("n_est_poses", "n_matched", "ate_rmse_m", "ate_mean_m", "ate_median_m", "ate_max_m",
                                                      "ate_p95_m", "ate_rmse_sim3_m", "sim3_scale_diagnostic", "rot_rmse_deg",
                                                      "coverage_fraction_of_gt_duration", "first_pose_delay_vs_gt_start_s", "diverged_flag", "rpe")}
            else:
                out["diagnose"] = {k: j.get(k) for k in ("orientation_offset_first_deg", "orientation_offset_drift_deg",
                                                         "divergence_onset", "max_pos_m", "vins_path_len_m", "gt_body_path_len_m", "prefix_eval")}
    (d / "clean_analysis.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in out.items() if k not in ("diagnose", "eval", "load_before")}, indent=2, ensure_ascii=False))
    if "eval" in out:
        e = out["eval"]
        print("EVAL:", {k: e.get(k) for k in ("n_matched", "ate_rmse_m", "ate_max_m", "ate_rmse_sim3_m", "rot_rmse_deg", "diverged_flag")})
        print("RPE:", {k: (round(v["trans_rmse_m"], 4), round(v["rot_rmse_deg"], 4)) for k, v in e["rpe"].items()})
    if "diagnose" in out:
        print("ONSET:", out["diagnose"].get("divergence_onset"))
        for p in out["diagnose"].get("prefix_eval", []):
            print("PREFIX", p["prefix_s"], round(p["ate_rmse_m"], 4), "n", p["n_matched"])


if __name__ == "__main__":
    main()
