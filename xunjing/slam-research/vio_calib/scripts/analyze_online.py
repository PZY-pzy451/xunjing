#!/usr/bin/env python3
"""Parse VINS online-calibration run log: td trace, warnings, final extrinsic_parameter.csv vs EuRoC GT."""
import re, json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as Rot

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "results" / "mh01_online"
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def parse_extrinsic(path):
    txt = Path(path).read_text(encoding="utf-8", errors="replace")
    m = re.search(r"body_T_cam0:\s*!!opencv-matrix.*?data:\s*\[(.*?)\]", txt, re.S)
    vals = [float(x) for x in m.group(1).replace("\n", " ").split(",") if x.strip()]
    return np.array(vals).reshape(4, 4)


def main():
    log = ANSI.sub("", (RUN / "vins_stdout.log").read_text(encoding="utf-8", errors="replace"))
    tds, unstables = [], []
    init_finish, init_begin = [], []
    for line in log.splitlines():
        m = re.search(r"\[(\d+\.\d+)\]: td ([-\d.eE+]+)", line)
        if m:
            tds.append((float(m.group(1)), float(m.group(2))))
        if "numerical unstable in preintegration" in line:
            m2 = re.search(r"\[(\d+\.\d+)\]", line)
            if m2:
                unstables.append(float(m2.group(1)))
        if "Initialization finish!" in line:
            m2 = re.search(r"\[(\d+\.\d+)\]", line)
            if m2:
                init_finish.append(float(m2.group(1)))
        if "init begins" in line:
            m2 = re.search(r"\[(\d+\.\d+)\]", line)
            if m2:
                init_begin.append(float(m2.group(1)))
    out = {
        "run": "mh01_online",
        "config": "estimate_extrinsic=1, estimate_td=1, initial guess = EuRoC T_BS, td=0",
        "n_td_samples": len(tds),
        "td_first": tds[0] if tds else None,
        "td_last": tds[-1] if tds else None,
        "td_series_decimated": tds[:: max(1, len(tds) // 20)] if tds else [],
        "td_min": min(t[1] for t in tds) if tds else None,
        "td_max": max(t[1] for t in tds) if tds else None,
        "n_unstable_warnings": len(unstables),
        "unstable_wall_first": unstables[0] if unstables else None,
        "unstable_wall_last": unstables[-1] if unstables else None,
        "unstable_wall_span_s": (unstables[-1] - unstables[0]) if unstables else None,
        "init_finish_wall": init_finish,
        "n_init_finish": len(init_finish),
        "init_begin_wall": init_begin,
    }
    ext = None
    ep = RUN / "extrinsic_parameter.csv"
    if ep.exists():
        T_hat = parse_extrinsic(ep)
        T_gt = np.array([
            [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975],
            [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768],
            [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949],
            [0, 0, 0, 1.0]])
        Rerr = T_hat[:3, :3].T @ T_gt[:3, :3]
        out["extrinsic_final"] = {
            "body_T_cam0_est": T_hat.tolist(),
            "body_T_cam0_gt": T_gt.tolist(),
            "rotation_error_deg": float(np.degrees(np.linalg.norm(Rot.from_matrix(Rerr).as_rotvec()))),
            "translation_est_m": T_hat[:3, 3].tolist(),
            "translation_gt_m": T_gt[:3, 3].tolist(),
            "translation_error_m": float(np.linalg.norm(T_hat[:3, 3] - T_gt[:3, 3])),
        }
        ext = out["extrinsic_final"]
    (RUN / "online_log_analysis.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(out, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
