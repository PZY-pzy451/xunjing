"""Supplementary diagnostics for MiDaS evaluation (task-32):
  * error by GT depth range for the meaningful ORACLE per-frame INVERSE-DEPTH affine
    (1/z = a*disp + b) — the affine-in-z bins in metrics.json are degenerate and kept
    only as a requested diagnostic; see REPORT.md.
  * ORACLE inverse-depth-affine metrics restricted to the train/test frame subsets so
    they can be compared apples-to-apples with the global train-fitted scale results.
Also reports per-frame oracle inverse-depth affine parameter ranges.
Output: results/supplement_oracle_invd.json
Run (from dense_eval_isaac/): D:\\isaacsim\\6.2.0\\python.bat scripts\\supplement_invd_bins.py
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import numpy as np

N = 100
W, H = 640, 480


def metrics(p, g):
    p = p.astype(np.float64); g = g.astype(np.float64)
    e = p - g; ae = np.abs(e); ratio = np.maximum(p / g, g / p)
    return {"n_pixels": int(p.size), "mae_m": float(ae.mean()), "rmse_m": float(np.sqrt(np.mean(e ** 2))), "abs_rel": float(np.mean(ae / g)),
            "sq_rel": float(np.mean(e ** 2 / g)), "delta1": float(np.mean(ratio < 1.25)), "delta2": float(np.mean(ratio < 1.25 ** 2)),
            "delta3": float(np.mean(ratio < 1.25 ** 3)), "log10_rmse": float(np.sqrt(np.mean((np.log10(p) - np.log10(g)) ** 2))),
            "bias_m": float(e.mean()), "p90_abs_err_m": float(np.percentile(ae, 90))}


def macro(rows, keys=("mae_m", "rmse_m", "abs_rel", "delta1", "delta2", "delta3", "log10_rmse", "p90_abs_err_m")):
    return {k: {"mean": float(np.mean([r[k] for r in rows])), "median": float(np.median([r[k] for r in rows]))} for k in keys}


def main():
    here = Path(__file__).resolve()
    de = here.parents[1]
    root = de.parent
    dd = root / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
    pfm = {int(r["frame"]): r for r in csv.DictReader(open(de / "results" / "per_frame_metrics.csv", newline="", encoding="utf-8"))}
    zdir = de / "out" / "midas_depthpass_cam0_256" / "depth_rel"
    out = {"task": "supplement: oracle inverse-depth affine range bins + subset-conditional oracle", "model": "MiDaS v2.1 small 256 on depth-pass cam0 RGB"}
    # ---------- load per-frame predictions, keep ROI arrays for bins
    per = []
    bins = [(0.0, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 8.0), (8.0, 12.0)]
    bin_acc = {b: {"p": [], "g": []} for b in bins}
    for k in range(N):
        gt = np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy").astype(np.float32)
        zr = np.load(zdir / f"{k:06d}.npy").astype(np.float32)
        valid = np.isfinite(gt) & (gt > 0) & np.isfinite(zr) & (zr > 0)
        r = pfm[k]
        a, b = float(r["oracle_invd_a"]), float(r["oracle_invd_b"])
        disp = 1.0 / np.maximum(zr, 1e-12)
        pred = np.clip(1.0 / np.maximum(a * disp + b, 1e-6), 0.05, 50.0)
        m = valid & np.isfinite(pred) & (pred > 0)
        met = metrics(pred[m], gt[m])
        met["frame"] = k; met["pred"] = pred; met["gt"] = gt; met["mask"] = m
        per.append(met)
        for lo, hi in bins:
            mm = m & (gt >= lo) & (gt < hi)
            if mm.any():
                bin_acc[(lo, hi)]["p"].append(pred[mm]); bin_acc[(lo, hi)]["g"].append(gt[mm])
    # save per-frame oracle invd metrics (duplicated subset for convenience)
    out["oracle_invd_macro_all_100"] = macro(per)
    out["oracle_invd_by_gt_range"] = []
    tot = sum(len(np.concatenate(bin_acc[b]["p"])) for b in bins if bin_acc[b]["p"])
    for lo, hi in bins:
        if not bin_acc[(lo, hi)]["p"]:
            continue
        p = np.concatenate(bin_acc[(lo, hi)]["p"]); g = np.concatenate(bin_acc[(lo, hi)]["g"])
        met = metrics(p, g)
        met["gt_range_m"] = [lo, hi]; met["frac_pixels"] = float(p.size / tot)
        out["oracle_invd_by_gt_range"].append(met)
    split_defs = {"interleaved_even_train_odd_test": {"train": [k for k in range(0, N, 2)], "test": [k for k in range(1, N, 2)]},
                  "chronological_0_49_train_50_99_test": {"train": list(range(0, 50)), "test": list(range(50, 100))}}
    out["oracle_invd_on_split_subsets"] = {}
    for sn, sd in split_defs.items():
        out["oracle_invd_on_split_subsets"][sn] = {part: macro([per[k] for k in fr]) for part, fr in sd.items()}
    # per-frame invd params
    aa = np.array([float(pfm[k]["oracle_invd_a"]) for k in range(N)]); bb = np.array([float(pfm[k]["oracle_invd_b"]) for k in range(N)])
    out["per_frame_invd_params"] = {"a_min_median_max": [float(aa.min()), float(np.median(aa)), float(aa.max())],
                                    "b_min_median_max": [float(bb.min()), float(np.median(bb)), float(bb.max())],
                                    "a_cv": float(aa.std() / aa.mean()), "b_cv": float(bb.std() / bb.mean())}
    (de / "results" / "supplement_oracle_invd.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print("range bins (oracle inverse-depth affine):")
    for r in out["oracle_invd_by_gt_range"]:
        print(f"  {r['gt_range_m'][0]:.0f}-{r['gt_range_m'][1]:.0f}m n={r['n_pixels']} frac={r['frac_pixels']:.3f} MAE={r['mae_m']:.3f} RMSE={r['rmse_m']:.3f} AbsRel={r['abs_rel']:.3f} d1={r['delta1']:.3f}")
    print("oracle invd on split subsets:")
    for sn, v in out["oracle_invd_on_split_subsets"].items():
        print(" ", sn, {part: (round(d["mae_m"]["mean"], 3), round(d["abs_rel"]["mean"], 3), round(d["delta1"]["mean"], 3)) for part, d in v.items()})
    print("per-frame invd params:", out["per_frame_invd_params"])


if __name__ == "__main__":
    main()
