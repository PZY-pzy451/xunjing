#!/usr/bin/env python3
"""Parse td-only VINS run (extrinsic fixed to EuRoC T_BS, estimate_td=1) on first 100 s of MH01."""
import re, json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "results" / "mh01_tdonly"
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def main():
    log = ANSI.sub("", (RUN / "vins_stdout.log").read_text(encoding="utf-8", errors="replace"))
    tds, unstable = [], 0
    init_finish = []
    for line in log.splitlines():
        m = re.search(r"\[(\d+\.\d+)\]: td ([-\d.eE+]+)", line)
        if m:
            tds.append((float(m.group(1)), float(m.group(2))))
        if "numerical unstable in preintegration" in line:
            unstable += 1
        if "Initialization finish!" in line:
            m2 = re.search(r"\[(\d+\.\d+)\]", line)
            if m2:
                init_finish.append(float(m2.group(1)))
    a = np.loadtxt(RUN / "vio.csv", delimiter=",", usecols=range(11))
    tout = a[:, 0] * 1e-9
    out = {
        "run": "mh01_tdonly (first 100 s of MH01; estimate_extrinsic=0 fixed EuRoC T_BS; estimate_td=1; td init 0)",
        "n_pose_rows": int(len(a)), "pose_time_span_s": [float(tout[0]), float(tout[-1])],
        "n_td_samples": len(tds),
        "td_first": tds[0] if tds else None,
        "td_last": tds[-1] if tds else None,
        "td_mean_last_50": float(np.mean([t[1] for t in tds[-50:]])) if tds else None,
        "td_min": float(min(t[1] for t in tds)) if tds else None,
        "td_max": float(max(t[1] for t in tds)) if tds else None,
        "td_series_decimated": tds[:: max(1, len(tds) // 20)] if tds else [],
        "n_unstable_warnings": unstable,
        "init_finish_wall": init_finish,
    }
    (RUN / "td_analysis.json").write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in out.items() if k != "td_series_decimated"}, indent=2, ensure_ascii=False))
    print("decimated:", [(round(t[0] - tds[0][0], 1), round(t[1] * 1000, 3)) for t in out["td_series_decimated"]] if tds else [])


if __name__ == "__main__":
    main()
