"""Quantitative monocular-depth evaluation for Isaac P0 `warehouse_smoke_01` GT depth (task-32).

Primary run : MiDaS v2.1 small 256 (OpenCV DNN, existing dense_depth ONNX) on the depth-pass
              cam0 RGB (exact same render pass as GT z-depth).
Secondary   : MiDaS on the original P0 cam0 RGB (sensitivity to the ~1/255 exposure difference),
              MiDaS on cam1 depth-pass RGB, Depth Anything V2 Small static518 on a 20-frame subset.

For each run:
  * raw relative ordering: per-frame Spearman(disp, 1/z_gt) over valid pixels (stride-2 grid)
  * per-frame ORACLE alignments (use GT -> upper bound, clearly labelled):
        affine_z      z_pred = a*z_rel + b               (primary requested "per-frame affine")
        scale_z       z_pred = s*z_rel
        affine_invd   1/z_pred = a*disp + b
  * train/test global scale/affine (NO test GT used for fitting):
        interleaved split (even frames train, odd frames test)
        chronological split (frames 0..49 train, 50..99 test)
        fit on train pixels, evaluate held-out test frames
  * absolute metrics: MAE, RMSE, AbsRel, SqRel, delta1/2/3, log10 RMSE, bias, p90 |err|
  * error by GT depth range bins; coverage; per-frame CSV; figures.

Run (from dense_eval_isaac/):
  D:\\isaacsim\\6.2.0\\python.bat scripts\\evaluate_depth.py
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.stats import spearmanr

N = 100
W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
BASELINE = 0.12
DELTA2 = 1.25 ** 2
DELTA3 = 1.25 ** 3


def depth_metrics(pred, gt, mask):
    """Standard monocular-depth metrics on valid pixels."""
    p = pred[mask].astype(np.float64)
    g = gt[mask].astype(np.float64)
    e = p - g
    ae = np.abs(e)
    ratio = np.maximum(p / g, g / p)
    return {
        "n_pixels": int(p.size),
        "mae_m": float(ae.mean()),
        "rmse_m": float(np.sqrt(np.mean(e ** 2))),
        "abs_rel": float(np.mean(ae / g)),
        "sq_rel": float(np.mean(e ** 2 / g)),
        "delta1": float(np.mean(ratio < 1.25)),
        "delta2": float(np.mean(ratio < DELTA2)),
        "delta3": float(np.mean(ratio < DELTA3)),
        "log10_rmse": float(np.sqrt(np.mean((np.log10(p) - np.log10(g)) ** 2))),
        "bias_m": float(e.mean()),
        "p90_abs_err_m": float(np.percentile(ae, 90)),
        "max_abs_err_m": float(ae.max()),
    }


def fit_affine(x, y):
    """LS fit y ~ a*x + b. Returns (a,b)."""
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    n = x.size
    mx, my = x.mean(), y.mean()
    var = np.mean(x * x) - mx * mx
    cov = np.mean(x * y) - mx * my
    a = cov / var
    b = my - a * mx
    return float(a), float(b)


def fit_scale(x, y):
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    return float(np.sum(x * y) / np.sum(x * x))


def clipped(z, lo=0.05, hi=50.0):
    return np.clip(z, lo, hi)


def apply_affine_z(zrel, a, b):
    return clipped(a * zrel + b)


def apply_scale_z(zrel, s):
    return clipped(s * zrel)


def apply_inv_affine(zrel, a, b):
    disp = 1.0 / np.maximum(zrel, 1e-12)
    denom = a * disp + b
    return clipped(1.0 / np.maximum(denom, 1e-6))


def load_gt(depth_dir: Path, side: str):
    gts, valid = [], []
    for k in range(N):
        d = np.load(depth_dir / "depth_gt" / side / f"{k:06d}.npy")
        gts.append(d.astype(np.float32))
        valid.append(np.isfinite(d) & (d > 0))
    return gts, valid


def load_midas(midas_dir: Path, frames):
    zrels = {}
    for k in frames:
        p = midas_dir / "depth_rel" / f"{k:06d}.npy"
        if not p.is_file():
            raise FileNotFoundError(p)
        z = np.load(p).astype(np.float32)
        if z.shape != (H, W):
            raise RuntimeError(f"{p}: shape {z.shape}")
        zrels[k] = z
    return zrels


def evaluate_run(label, gts, valid_masks, zrels, frames, out_dir: Path, splits=True, bins=True):
    """Returns (summary dict, per-frame rows, fitted params). All frames in `frames` are evaluated."""
    per_frame = []
    # ---------- raw ordering + per-frame oracle alignment
    for k in frames:
        gt = gts[k]
        zr = zrels[k]
        m = valid_masks[k] & np.isfinite(zr) & (zr > 0)
        # stride-4 grid for Spearman (reduces autocorrelation influence & runtime; 25,600 px/frame)
        m2 = m[::4, ::4]
        disp2 = (1.0 / np.maximum(zr, 1e-12))[::4, ::4]
        invz2 = (1.0 / gt)[::4, ::4]
        rho = float(spearmanr(disp2[m2], invz2[m2]).statistic)
        m4 = m[::4, ::4]
        zr4, gt4 = zr[::4, ::4][m4], gt[::4, ::4][m4]
        # per-frame oracle fits (use all valid pixels for metrics; stride-4 for fit -> virtually identical, faster)
        s_k = fit_scale(zr4, gt4)
        a_k, b_k = fit_affine(zr4, gt4)
        disp4 = 1.0 / np.maximum(zr4, 1e-12)
        ai_k, bi_k = fit_affine(disp4, 1.0 / gt4)
        # evaluate oracle fits on ALL valid pixels
        preds = {
            "oracle_affine_z": apply_affine_z(zr, a_k, b_k),
            "oracle_scale_z": apply_scale_z(zr, s_k),
            "oracle_affine_invd": apply_inv_affine(zr, ai_k, bi_k),
        }
        row = {"frame": k, "gt_valid_frac": float(valid_masks[k].mean()), "eval_mask_frac": float(m.mean()),
               "spearman_disp_invz": rho, "oracle_scale_s": s_k, "oracle_affine_a": a_k, "oracle_affine_b": b_k,
               "oracle_invd_a": ai_k, "oracle_invd_b": bi_k}
        for name, pred in preds.items():
            mm = m & np.isfinite(pred) & (pred > 0)
            met = depth_metrics(pred, gt, mm)
            for key, val in met.items():
                if key != "n_pixels":
                    row[f"{name}_{key}"] = val
            row[f"{name}_n"] = met["n_pixels"]
        per_frame.append(row)
    per_frame.sort(key=lambda r: r["frame"])
    pf = {r["frame"]: r for r in per_frame}

    def macro(prefix, frames_sub):
        keys = ["mae_m", "rmse_m", "abs_rel", "sq_rel", "delta1", "delta2", "delta3", "log10_rmse", "bias_m", "p90_abs_err_m"]
        out = {}
        for key in keys:
            vals = [pf[k][f"{prefix}_{key}"] for k in frames_sub]
            out[key] = {"mean": float(np.mean(vals)), "median": float(np.median(vals)), "min": float(np.min(vals)), "max": float(np.max(vals))}
        out["pixels_macro_mean"] = float(np.mean([pf[k][f"{prefix}_n"] for k in frames_sub]))
        return out

    # ---------- micro (pooled pixels) for the three oracle variants over `frames`
    micro = {}
    for name in ("oracle_affine_z", "oracle_scale_z", "oracle_affine_invd"):
        preds = []
        gts_ = []
        ms_ = []
        for k in frames:
            gt = gts[k]
            zr = zrels[k]
            m = valid_masks[k] & np.isfinite(zr) & (zr > 0)
            if name == "oracle_affine_z":
                pred = apply_affine_z(zr, pf[k]["oracle_affine_a"], pf[k]["oracle_affine_b"])
            elif name == "oracle_scale_z":
                pred = apply_scale_z(zr, pf[k]["oracle_scale_s"])
            else:
                pred = apply_inv_affine(zr, pf[k]["oracle_invd_a"], pf[k]["oracle_invd_b"])
            ok = m & np.isfinite(pred) & (pred > 0)
            preds.append(pred[ok])
            gts_.append(gt[ok])
            ms_.append(ok)
        preds = np.concatenate(preds); gts_ = np.concatenate(gts_)
        # pooled metrics (avoid giant temporaries: compute in chunks)
        n = preds.size
        se = 0.0; sae = 0.0; sabsrel = 0.0; ssqrel = 0.0; slog = 0.0; c1 = c2 = c3 = 0; sbias = 0.0
        for st in range(0, n, 2_000_000):
            p = preds[st:st + 2_000_000].astype(np.float64); g = gts_[st:st + 2_000_000].astype(np.float64)
            e = p - g; ae = np.abs(e); ratio = np.maximum(p / g, g / p)
            se += float(np.sum(e ** 2)); sae += float(np.sum(ae)); sabsrel += float(np.sum(ae / g)); ssqrel += float(np.sum(e ** 2 / g))
            slog += float(np.sum((np.log10(p) - np.log10(g)) ** 2)); c1 += int(np.sum(ratio < 1.25)); c2 += int(np.sum(ratio < DELTA2)); c3 += int(np.sum(ratio < DELTA3))
            sbias += float(np.sum(e))
        micro[name] = {"n_pixels": int(n), "mae_m": sae / n, "rmse_m": math.sqrt(se / n), "abs_rel": sabsrel / n, "sq_rel": ssqrel / n,
                       "delta1": c1 / n, "delta2": c2 / n, "delta3": c3 / n, "log10_rmse": math.sqrt(slog / n), "bias_m": sbias / n}

    # ---------- per-frame oracle params distribution (scale instability)
    s_vals = np.array([pf[k]["oracle_scale_s"] for k in frames])
    a_vals = np.array([pf[k]["oracle_affine_a"] for k in frames])
    b_vals = np.array([pf[k]["oracle_affine_b"] for k in frames])
    ai_vals = np.array([pf[k]["oracle_invd_a"] for k in frames])
    bi_vals = np.array([pf[k]["oracle_invd_b"] for k in frames])
    rho_vals = np.array([pf[k]["spearman_disp_invz"] for k in frames])

    summary = {
        "label": label,
        "frames_evaluated": len(frames),
        "raw_relative_ordering": {
            "spearman_disp_vs_inv_z_gt": {"mean": float(rho_vals.mean()), "median": float(np.median(rho_vals)), "min": float(rho_vals.min()), "max": float(rho_vals.max()),
                                            "p10": float(np.percentile(rho_vals, 10)), "p90": float(np.percentile(rho_vals, 90))},
            "note": "disp = 1/z_rel (higher=closer) vs 1/z_gt (higher=closer) on stride-4 grid (25,600 px/frame); scale-free ordering only. delta1 on raw depth is NOT meaningful because MiDaS output has arbitrary per-frame scale; delta1/2/3 are reported after alignment.",
        },
        "oracle_per_frame": {
            "note": "ORACLE: per-frame parameters fitted on that frame's GT depth (uses test GT) -> upper bound, NOT deployable.",
            "affine_z": {"params": "z = a*z_rel + b, per frame LS on stride-4 grid, evaluated on all valid pixels", "macro": macro("oracle_affine_z", frames), "micro": micro["oracle_affine_z"],
                         "a_range": [float(a_vals.min()), float(a_vals.max())], "b_range": [float(b_vals.min()), float(b_vals.max())]},
            "scale_z": {"params": "z = s*z_rel", "macro": macro("oracle_scale_z", frames), "micro": micro["oracle_scale_z"],
                        "s_range": [float(s_vals.min()), float(s_vals.max())], "s_median": float(np.median(s_vals)),
                        "s_p10_p90": [float(np.percentile(s_vals, 10)), float(np.percentile(s_vals, 90))], "s_cv": float(s_vals.std() / s_vals.mean())},
            "affine_inv_depth": {"params": "1/z = a*disp + b (disp=1/z_rel), per frame LS", "macro": macro("oracle_affine_invd", frames), "micro": micro["oracle_affine_invd"],
                                 "a_range": [float(ai_vals.min()), float(ai_vals.max())], "b_range": [float(bi_vals.min()), float(bi_vals.max())]},
        },
        "coverage": {
            "gt_valid_frac_mean": float(np.mean([valid_masks[k].mean() for k in frames])),
            "gt_valid_frac_min": float(min(valid_masks[k].mean() for k in frames)),
            "eval_mask_frac_mean": float(np.mean([pf[k]["eval_mask_frac"] for k in frames])),
            "midas_valid_frac": 1.0,
            "note": "GT valid = finite & >0 (invalid are +inf background rays). MiDaS dense output finite 100%. Eval mask = GT valid & MiDaS valid.",
        },
    }

    # ---------- range bins (using oracle affine_z prediction)
    if bins:
        edges = [(0.0, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 8.0), (8.0, 12.0)]
        bin_rows = []
        for lo, hi in edges:
            pe, ge = [], []
            for k in frames:
                gt = gts[k]; zr = zrels[k]
                m = valid_masks[k] & np.isfinite(zr) & (zr > 0) & (gt >= lo) & (gt < hi)
                if not m.any():
                    continue
                pred = apply_affine_z(zr, pf[k]["oracle_affine_a"], pf[k]["oracle_affine_b"])
                pe.append(pred[m]); ge.append(gt[m])
            if not pe:
                continue
            p = np.concatenate(pe).astype(np.float64); g = np.concatenate(ge).astype(np.float64)
            e = p - g; ae = np.abs(e); ratio = np.maximum(p / g, g / p)
            bin_rows.append({"gt_range_m": [lo, hi], "n_pixels": int(p.size),
                             "frac_pixels": float(p.size / (sum(r["n_pixels"] for r in pe) if False else 1)),  # fixed below
                             "mae_m": float(ae.mean()), "rmse_m": float(np.sqrt(np.mean(e ** 2))), "abs_rel": float(np.mean(ae / g)),
                             "delta1": float(np.mean(ratio < 1.25)), "delta2": float(np.mean(ratio < DELTA2)), "bias_m": float(e.mean())})
        tot = sum(r["n_pixels"] for r in bin_rows)
        for r in bin_rows:
            r["frac_pixels"] = float(r["n_pixels"] / tot)
        summary["error_by_gt_range_oracle_affine_z"] = bin_rows

    # ---------- train/test global scale/affine (no test GT used for fitting)
    if splits:
        split_defs = {
            "interleaved_even_train_odd_test": {"train": [k for k in frames if k % 2 == 0], "test": [k for k in frames if k % 2 == 1]},
            "chronological_0_49_train_50_99_test": {"train": [k for k in frames if k < 50], "test": [k for k in frames if k >= 50]},
        }
        splits_out = {}
        for sname, sd in split_defs.items():
            tr, te = sd["train"], sd["test"]
            # training pixels: stride-4 grid
            zr_tr, gt_tr = [], []
            for k in tr:
                m = valid_masks[k][::4, ::4] & np.isfinite(zrels[k][::4, ::4]) & (zrels[k][::4, ::4] > 0)
                zr_tr.append(zrels[k][::4, ::4][m].astype(np.float64)); gt_tr.append(gts[k][::4, ::4][m].astype(np.float64))
            zr_tr = np.concatenate(zr_tr); gt_tr = np.concatenate(gt_tr)
            disp_tr = 1.0 / np.maximum(zr_tr, 1e-12)
            s_g = fit_scale(zr_tr, gt_tr)
            a_g, b_g = fit_affine(zr_tr, gt_tr)
            ai_g, bi_g = fit_affine(disp_tr, 1.0 / gt_tr)
            out = {"train_frames": tr, "test_frames": te,
                   "fit_pixels": int(zr_tr.size),
                   "fit_global_scale_s": s_g, "fit_global_affine_z": {"a": a_g, "b": b_g}, "fit_global_affine_inv_depth": {"a": ai_g, "b": bi_g}}
            for mode, fn in (
                ("global_scale_z", lambda zr, k: apply_scale_z(zr, s_g)),
                ("global_affine_z", lambda zr, k: apply_affine_z(zr, a_g, b_g)),
                ("global_affine_inv_depth", lambda zr, k: apply_inv_affine(zr, ai_g, bi_g)),
            ):
                vals = {}
                for part, fset in (("train", tr), ("test", te)):
                    rows = []
                    for k in fset:
                        gt = gts[k]; zr = zrels[k]
                        m = valid_masks[k] & np.isfinite(zr) & (zr > 0)
                        pred = fn(zr, k)
                        ok = m & np.isfinite(pred) & (pred > 0)
                        rows.append(depth_metrics(pred, gt, ok))
                    agg = {}
                    for key in ("mae_m", "rmse_m", "abs_rel", "sq_rel", "delta1", "delta2", "delta3", "log10_rmse", "bias_m", "p90_abs_err_m"):
                        agg[key] = {"mean": float(np.mean([r[key] for r in rows])), "median": float(np.median([r[key] for r in rows]))}
                    vals[part] = agg
                out[mode] = vals
            splits_out[sname] = out
        summary["train_test_global_alignment"] = {
            "note": "Scale/affine fitted ONLY on training-frame pixels (stride-4, with GT); test frames evaluated with the fixed global parameters, no test GT used. Disjoint frame sets; same scene/trajectory (not a new environment) -> measures scale generalisation across time, not cross-scene.",
            "splits": splits_out,
        }

    return summary, per_frame, {"per_frame_by_k": pf}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=None, help="xunjing/slam-research (default two levels up from this script)")
    ap.add_argument("--out-dir", type=Path, default=None, help="dense_eval_isaac dir (default two levels up)")
    args = ap.parse_args()
    here = Path(__file__).resolve()
    de = (args.out_dir or here.parents[1]).resolve()
    root = (args.root or de.parent).resolve()
    p0 = root / "isaac_sim" / "out" / "warehouse_smoke_01"
    dd = root / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
    results = de / "results"
    figures = de / "figures"
    results.mkdir(parents=True, exist_ok=True)
    figures.mkdir(parents=True, exist_ok=True)

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from PIL import Image

    t_start = time.perf_counter()
    log = lambda s: print(f"[EVAL {time.strftime('%H:%M:%S')}] {s}", flush=True)
    log(f"primary depth-pass RGB + GT depth from {dd}")

    gts0, valid0 = load_gt(dd, "cam0")
    gts1, valid1 = load_gt(dd, "cam1")
    frames = list(range(N))
    midas_depth = load_midas(de / "out" / "midas_depthpass_cam0_256", frames)
    midas_p0 = load_midas(de / "out" / "midas_cam0_256", frames)
    midas_depth_c1 = load_midas(de / "out" / "midas_depthpass_cam1_256", frames)

    metrics = {
        "task": "task-32 B量化 Isaac GT depth + MiDaS evaluation",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "data": {
            "p0_dataset": str(p0), "depth_gt_dataset": str(dd),
            "gt_depth": "Isaac Sim 6.2.0 RTX RayTracedLighting distance_to_image_plane (z-depth, metres); rendered from P0 scene.usda with P0 poses; see isaac_sim/out/warehouse_smoke_01_depth/depth_gt_manifest.json + validation_report.json",
            "rgb_for_primary": "isaac_sim/out/warehouse_smoke_01_depth/rgb/cam0 (same render pass as GT depth; mean |diff| vs P0 RGB ~1.04/255, PSNR ~42.7 dB; poses identical)",
            "frames": 100, "camera": "cam0 (left, +Y)", "gt_valid_frac": float(np.mean([v.mean() for v in valid0])),
        },
        "models": {
            "midas": {"name": "MiDaS v2.1 small 256 (midas_v21_small.onnx)", "license": "MIT", "runtime": "OpenCV DNN 4.10 CPU in WSL2 (existing dense_depth/build/depth_cli; 2 threads)",
                      "infer_ms": 56.3, "output": "raw 256x256 relative inverse depth (higher=closer); depth_rel=1/max(upsample(raw),1e-3) 640x480 (higher=farther, arbitrary per-frame scale)"},
            "dav2_optional": {"name": "Depth Anything V2 Small static518 (depth_anything_v2_small_static518.onnx)", "license": "Apache-2.0", "subset": "20 frames every 5th (0,5,...,95), cam0 depth-pass RGB", "runtime": "same depth_cli"},
        },
        "protocol": {
            "valid_mask": "GT finite & >0; MiDaS finite & >0 (100% valid); eval mask = intersection (mean 99.858% pixels)",
            "raw_ordering": "per-frame Spearman(disp, 1/z_gt), disp=1/z_rel, stride-4 grid (25,600 px); scale-free.",
            "oracle": "per-frame parameters fitted on THAT frame's GT depth -> upper bound / diagnostic; NOT a deployable method. Primary requested: oracle affine z = a*z_rel+b; also per-frame pure scale and affine in inverse depth.",
            "train_test": "global scale/affine fitted on training frames only (stride-4 pixels, GT from train frames), evaluated on disjoint held-out test frames without test GT; splits: interleaved (even train/odd test) and chronological (0-49 train/50-99 test). Same scene & trajectory -> scale generalisation over time only, not cross-scene.",
            "metric_definitions": {"MAE": "mean |pred-gt| [m]", "RMSE": "sqrt mean (pred-gt)^2 [m]", "AbsRel": "mean |pred-gt|/gt", "SqRel": "mean (pred-gt)^2/gt", "delta_k": "fraction max(pred/gt, gt/pred) < 1.25^k", "log10_rmse": "sqrt mean (log10 pred - log10 gt)^2"},
            "no_test_gt_leak": "oracle metrics use GT for fitting and are labelled ORACLE; train/test metrics never fit on test frames; GT depth is used only for evaluation/calibration analysis, never as an online algorithm input.",
        },
        "gt_depth_stats": {
            "valid_frac_cam0": [float(min(v.mean() for v in valid0)), float(np.mean([v.mean() for v in valid0])), float(max(v.mean() for v in valid0))],
            "valid_depth_range_m": [float(min(g[v].min() for g, v in zip(gts0, valid0))), float(max(g[v].max() for g, v in zip(gts0, valid0)))],
            "per_frame_mean_range_m": [float(min(g[v].mean() for g, v in zip(gts0, valid0))), float(max(g[v].mean() for g, v in zip(gts0, valid0)))],
            "invalid_pixels_per_frame_range": [int(min((~v).sum() for v in valid0)), int(max((~v).sum() for v in valid0))],
            "source": "distance_to_image_plane = z-depth metres; validated by radial/z ratio 3.1e-4, floor-plane 0 violations, SIFT disparity residual median 0.11px / med abs ~0.4px (see isaac_sim/out/warehouse_smoke_01_depth/validation_report.json)",
        },
    }

    all_runs = {}
    # ---------------- primary: MiDaS on depth-pass RGB (cam0)
    log("evaluating MiDaS on depth-pass cam0 RGB (primary) ...")
    s_primary, pf_primary, _ = evaluate_run("midas_v21_small_256_depthpass_cam0", gts0, valid0, midas_depth, frames, de)
    metrics["primary_midas_on_depthpass_cam0"] = s_primary
    all_runs["primary"] = (s_primary, pf_primary)

    # ---------------- sensitivity: MiDaS on original P0 RGB (cam0)
    log("evaluating MiDaS on P0 cam0 RGB (sensitivity) ...")
    s_p0, pf_p0, _ = evaluate_run("midas_v21_small_256_p0rgb_cam0", gts0, valid0, midas_p0, frames, de)
    metrics["sensitivity_midas_on_p0_rgb_cam0"] = s_p0

    # ---------------- supplementary: MiDaS on depth-pass RGB (cam1) vs cam1 GT
    log("evaluating MiDaS on depth-pass cam1 RGB ...")
    s_c1, pf_c1, _ = evaluate_run("midas_v21_small_256_depthpass_cam1", gts1, valid1, midas_depth_c1, frames, de)
    metrics["supplementary_cam1_midas_on_depthpass_cam1"] = s_c1

    # ---------------- optional DA V2 on 20-frame subset
    da_dir = de / "out" / "dav2_depthpass_cam0_20"
    da_frames = [k for k in range(0, N, 5) if (da_dir / "depth_rel" / f"{k:06d}.npy").is_file()]
    da_summary = None
    if da_frames:
        log(f"evaluating DA V2 subset ({len(da_frames)} frames) ...")
        da_z = load_midas(da_dir, da_frames)
        s_da, pf_da, _ = evaluate_run("dav2_small_static518_depthpass_cam0_subset20", gts0, valid0, da_z, da_frames, de, splits=False, bins=False)
        # matched MiDaS stats on same 20 frames
        matched = {}
        for name in ("oracle_affine_z", "oracle_scale_z", "oracle_affine_invd"):
            rows = [r for r in pf_primary if r["frame"] in da_frames]
            keys = ["mae_m", "rmse_m", "abs_rel", "delta1", "delta2", "delta3"]
            matched[name] = {f"{k}_mean": float(np.mean([r[f"{name}_{k}"] for r in rows])) for k in keys}
        da_summary = {"frames": da_frames, "dav2": s_da, "midas_same_20_frames": {"oracle_macro": matched,
                     "spearman_mean": float(np.mean([r["spearman_disp_invz"] for r in pf_primary if r["frame"] in da_frames])),
                     "spearman_median": float(np.median([r["spearman_disp_invz"] for r in pf_primary if r["frame"] in da_frames]))},
                     "dav2_spearman_mean": s_da["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["mean"],
                     "note": "optional small subset (20 frames, every 5th); same depth-pass RGB; single MiDaS/DA inference pass; DA is ~1s/frame vs MiDaS ~56ms/frame on this host"}
        metrics["optional_dav2_small_static518_subset20"] = da_summary
    else:
        log("DA V2 outputs not found; skipping optional DA evaluation")

    # ---------------- write per-frame CSV (primary)
    def write_csv(path, rows, extra_frames=None):
        keys = sorted({k for r in rows for k in r.keys()})
        # keep stable order: frame first then original insertion order
        order = ["frame", "gt_valid_frac", "eval_mask_frac", "spearman_disp_invz", "oracle_scale_s", "oracle_affine_a", "oracle_affine_b",
                 "oracle_invd_a", "oracle_invd_b"]
        for name in ("oracle_affine_z", "oracle_scale_z", "oracle_affine_invd"):
            for key in ("mae_m", "rmse_m", "abs_rel", "sq_rel", "delta1", "delta2", "delta3", "log10_rmse", "bias_m", "p90_abs_err_m", "n"):
                order.append(f"{name}_{key}")
        order += [k for k in keys if k not in order]
        with open(path, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=order, extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow(r)
    write_csv(results / "per_frame_metrics.csv", pf_primary)
    write_csv(results / "per_frame_metrics_cam1.csv", pf_c1)
    # sensitivity diff table
    with open(results / "sensitivity_p0_vs_depthpass.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame", "spearman_depthpass", "spearman_p0", "mae_oracle_affine_depthpass", "mae_oracle_affine_p0"])
        for a, b in zip(pf_primary, pf_p0):
            w.writerow([a["frame"], a["spearman_disp_invz"], b["spearman_disp_invz"], a["oracle_affine_z_mae_m"], b["oracle_affine_z_mae_m"]])
    if da_summary:
        write_csv(results / "per_frame_metrics_dav2_subset20.csv", pf_da)

    # ---------------- save metrics (before figures so data is safe)
    def slim(summary):
        return summary
    metrics["runtime_s"] = round(time.perf_counter() - t_start, 2)
    (results / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=1), encoding="utf-8")
    log("metrics.json written; building figures ...")

    # ===================================================================== figures
    plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 110})
    cmap = plt.get_cmap("turbo")

    def colorize(d):
        x = np.clip((np.where(np.isfinite(d), d, 12.0) - 1.0) / (11.5 - 1.0), 0, 1)
        c = cmap(x)[..., :3]
        c[~np.isfinite(d)] = 0.02
        return (c * 255).astype(np.uint8)

    # ---- comparison grid: frames 0, 50, 99: RGB | GT z-depth | MiDaS oracle affine | abs error
    sel = [0, 50, 99]
    fig, axes = plt.subplots(len(sel), 4, figsize=(15.4, 3.2 * len(sel)))
    for ri, k in enumerate(sel):
        rgb = np.asarray(Image.open(dd / "rgb" / "cam0" / f"{k:06d}.png").convert("RGB"))
        gt = gts0[k]; zr = midas_depth[k]
        r = {x["frame"]: x for x in pf_primary}[k]
        pred = apply_affine_z(zr, r["oracle_affine_a"], r["oracle_affine_b"])
        m = valid0[k] & np.isfinite(zr) & (zr > 0) & np.isfinite(pred) & (pred > 0)
        err = np.abs(pred - gt)
        axes[ri, 0].imshow(rgb); axes[ri, 0].set_title(f"frame {k:03d}  RGB (depth-pass cam0)")
        axes[ri, 1].imshow(colorize(gt)); axes[ri, 1].set_title("GT z-depth [m] (turbo 1..11.5)")
        axes[ri, 2].imshow(colorize(pred)); axes[ri, 2].set_title("MiDaS 256 -> oracle per-frame affine z [m]")
        im = axes[ri, 3].imshow(err, cmap="magma", vmin=0, vmax=1.5)
        axes[ri, 3].set_title(f"|err| [m]  MAE {r['oracle_affine_z_mae_m']:.3f}  RMSE {r['oracle_affine_z_rmse_m']:.3f}")
        for ci in range(4):
            axes[ri, ci].axis("off")
        if ri == len(sel) - 1:
            cb = fig.colorbar(im, ax=axes[ri, 3], fraction=0.046, pad=0.03); cb.set_label("|err| [m]")
    fig.suptitle("MiDaS v2.1 small 256 vs Isaac GT z-depth — ORACLE per-frame affine scale (uses GT; upper bound)", fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.98])
    fig.savefig(figures / "comparison_frames_rgb_gt_midas_err.png", dpi=125); plt.close(fig)
    log("figure comparison_frames_rgb_gt_midas_err.png")

    # ---- raw vs inverse-depth scatter for frames 0, 50, 99 (subsampled)
    fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.1))
    for ax, k in zip(axes, sel):
        gt = gts0[k]; zr = midas_depth[k]; r = {x["frame"]: x for x in pf_primary}[k]
        m = valid0[k][::3, ::3] & np.isfinite(zr[::3, ::3]) & (zr[::3, ::3] > 0)
        g = gt[::3, ::3][m]; zrs = zr[::3, ::3][m]
        pred_aff = apply_affine_z(zrs, r["oracle_affine_a"], r["oracle_affine_b"])
        pred_inv = apply_inv_affine(zrs, r["oracle_invd_a"], r["oracle_invd_b"])
        ax.scatter(g, pred_aff, s=1.2, alpha=0.25, color="#1f77b4", label="oracle affine z")
        ax.scatter(g, pred_inv, s=1.2, alpha=0.2, color="#d62728", label="oracle affine inv-depth")
        lim = [0.5, 12.0]; ax.plot(lim, lim, "k--", lw=0.8)
        ax.set_xlim(lim); ax.set_ylim(lim); ax.set_xlabel("GT z-depth [m]"); ax.set_ylabel("MiDaS-aligned depth [m]")
        ax.set_title(f"frame {k:03d}  rho={r['spearman_disp_invz']:.3f}  affine MAE={r['oracle_affine_z_mae_m']:.2f}m  inv MAE={r['oracle_affine_invd_mae_m']:.2f}m")
        ax.legend(fontsize=7, markerscale=4)
    fig.suptitle("MiDaS aligned depth vs GT z-depth (subsampled pixels) — per-frame ORACLE alignment", fontsize=10)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    fig.savefig(figures / "scatter_gt_vs_midas_oracle.png", dpi=125); plt.close(fig)
    log("figure scatter_gt_vs_midas_oracle.png")

    # ---- per-frame metrics: spearman, oracle MAE/RMSE, oracle AbsRel / delta1
    fr = np.array([r["frame"] for r in pf_primary])
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 6.8))
    ax = axes[0, 0]
    ax.plot(fr, [r["spearman_disp_invz"] for r in pf_primary], color="#1f77b4", lw=1.3)
    ax.axhline(s_primary["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["mean"], color="#d62728", ls="--", lw=0.9, label=f"mean {s_primary['raw_relative_ordering']['spearman_disp_vs_inv_z_gt']['mean']:.4f}")
    ax.set_title("Raw relative ordering: Spearman(disp, 1/z_gt) per frame"); ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("Spearman rho"); ax.legend(fontsize=7)
    ax = axes[0, 1]
    ax.plot(fr, [r["oracle_affine_z_mae_m"] for r in pf_primary], color="#1f77b4", lw=1.2, label="oracle affine z: MAE [m]")
    ax.plot(fr, [r["oracle_affine_z_rmse_m"] for r in pf_primary], color="#ff7f0e", lw=1.2, label="oracle affine z: RMSE [m]")
    ax.plot(fr, [r["oracle_scale_z_mae_m"] for r in pf_primary], color="#2ca02c", lw=0.9, ls="--", label="oracle pure scale: MAE [m]")
    ax.plot(fr, [r["oracle_affine_invd_mae_m"] for r in pf_primary], color="#d62728", lw=0.9, ls=":", label="oracle affine inv-depth: MAE [m]")
    ax.set_title("Per-frame ORACLE alignment errors"); ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("metres"); ax.legend(fontsize=7)
    ax = axes[1, 0]
    ax.plot(fr, [r["oracle_affine_z_abs_rel"] for r in pf_primary], color="#1f77b4", lw=1.2, label="oracle affine z: AbsRel")
    ax.plot(fr, [r["oracle_scale_z_abs_rel"] for r in pf_primary], color="#2ca02c", lw=0.9, ls="--", label="oracle pure scale: AbsRel")
    ax.plot(fr, [r["oracle_affine_invd_abs_rel"] for r in pf_primary], color="#d62728", lw=0.9, ls=":", label="oracle affine inv-depth: AbsRel")
    ax.set_title("Per-frame ORACLE AbsRel"); ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("AbsRel"); ax.legend(fontsize=7)
    ax = axes[1, 1]
    ax.plot(fr, [r["oracle_affine_z_delta1"] for r in pf_primary], color="#1f77b4", lw=1.2, label="oracle affine z: delta1")
    ax.plot(fr, [r["oracle_affine_z_delta2"] for r in pf_primary], color="#1f77b4", lw=0.8, ls="--", label="oracle affine z: delta2")
    ax.plot(fr, [r["oracle_scale_z_delta1"] for r in pf_primary], color="#2ca02c", lw=0.9, ls="--", label="oracle pure scale: delta1")
    ax.set_title("Per-frame ORACLE delta1 / delta2"); ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("fraction"); ax.legend(fontsize=7)
    fig.suptitle("MiDaS v2.1 small 256 on Isaac P0 warehouse (cam0, 100 frames) — per-frame metrics", fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(figures / "per_frame_metrics.png", dpi=125); plt.close(fig)
    log("figure per_frame_metrics.png")

    # ---- scale instability: per-frame oracle pure-scale s_k and affine a_k; train/test global fits
    fig, axes = plt.subplots(1, 2, figsize=(13.0, 4.0))
    s_vals = np.array([r["oracle_scale_s"] for r in pf_primary])
    a_vals = np.array([r["oracle_affine_a"] for r in pf_primary])
    ax = axes[0]
    ax.plot(fr, s_vals, color="#1f77b4", lw=1.2, label="oracle per-frame pure scale s_k")
    ax.axhline(s_primary["oracle_per_frame"]["scale_z"]["s_median"], color="#1f77b4", ls="--", lw=0.8, label=f"median s={s_primary['oracle_per_frame']['scale_z']['s_median']:.3f}")
    sp = s_primary["train_test_global_alignment"]["splits"]
    for nm, col in (("interleaved_even_train_odd_test", "#d62728"), ("chronological_0_49_train_50_99_test", "#2ca02c")):
        ax.axhline(sp[nm]["fit_global_scale_s"], color=col, ls=":", lw=1.0, label=f"{nm.split('_')[0]} global s={sp[nm]['fit_global_scale_s']:.3f}")
    ax.set_title(f"Per-frame ORACLE pure scale s (z=s*z_rel): p10..p90 {s_primary['oracle_per_frame']['scale_z']['s_p10_p90'][0]:.2f}..{s_primary['oracle_per_frame']['scale_z']['s_p10_p90'][1]:.2f}, CV {s_primary['oracle_per_frame']['scale_z']['s_cv']:.3f}")
    ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("s (z_rel -> metres)"); ax.legend(fontsize=7)
    ax = axes[1]
    ax.plot(fr, a_vals, color="#9467bd", lw=1.2, label="oracle per-frame affine a_k")
    ax.set_yscale("log"); ax.set_xlabel("frame (20 Hz)"); ax.set_ylabel("a_k (log scale)"); ax.legend(fontsize=7)
    ax.set_title("Per-frame ORACLE affine slope a_k (z = a*z_rel + b) — scale is NOT constant across frames")
    fig.suptitle("MiDaS scale instability across frames (GT-fitted per-frame parameters; ORACLE diagnostics)", fontsize=10)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(figures / "scale_instability.png", dpi=125); plt.close(fig)
    log("figure scale_instability.png")

    # ---- error by GT range
    if "error_by_gt_range_oracle_affine_z" in s_primary:
        b = s_primary["error_by_gt_range_oracle_affine_z"]
        labels = [f"{r['gt_range_m'][0]:.0f}-{r['gt_range_m'][1]:.0f}m" for r in b]
        x = np.arange(len(b)); wd = 0.25
        fig, axes = plt.subplots(1, 3, figsize=(13.5, 3.8))
        axes[0].bar(x - wd, [r["mae_m"] for r in b], wd, label="MAE [m]", color="#1f77b4")
        axes[0].bar(x + wd, [r["rmse_m"] for r in b], wd, label="RMSE [m]", color="#ff7f0e")
        axes[0].set_xticks(x); axes[0].set_xticklabels(labels); axes[0].set_title("ORACLE affine z error by GT depth range"); axes[0].legend(fontsize=7)
        axes[1].bar(x, [r["abs_rel"] for r in b], color="#2ca02c"); axes[1].set_xticks(x); axes[1].set_xticklabels(labels); axes[1].set_title("AbsRel by GT depth range")
        axes[2].bar(x, [r["delta1"] for r in b], color="#9467bd"); axes[2].set_xticks(x); axes[2].set_xticklabels(labels); axes[2].set_title("delta1 by GT depth range"); axes[2].set_ylim(0, 1.02)
        for ax in axes:
            ax.set_xlabel("GT z-depth bin"); ax.grid(alpha=0.3, axis="y")
        fig.suptitle("MiDaS error vs GT depth range (per-frame ORACLE affine z; all 100 frames)", fontsize=10)
        fig.tight_layout(rect=[0, 0, 1, 0.94])
        fig.savefig(figures / "error_by_gt_range.png", dpi=125); plt.close(fig)
        log("figure error_by_gt_range.png")

    # ---- optional DA vs MiDaS bars on 20 frames
    if da_summary:
        def mm(d, name, key):
            return d[name]["macro"][key]["mean"] if name in d else None
        m_da = da_summary["dav2"]["oracle_per_frame"]; m_mi = da_summary["midas_same_20_frames"]["oracle_macro"]
        groups = ["oracle_affine_z", "oracle_scale_z", "oracle_affine_invd"]
        fig, axes = plt.subplots(1, 3, figsize=(13.5, 3.8))
        for ax, key in zip(axes, ("mae_m", "rmse_m", "abs_rel")):
            vd = [mm(m_da, g.replace("oracle_", "").replace("affine_invd", "affine_inv_depth"), key) for g in groups]
            vm = [m_mi[g][f"{key}_mean"] for g in groups]
            x = np.arange(len(groups))
            ax.bar(x - 0.18, vm, 0.36, label="MiDaS v2.1 small 256", color="#1f77b4")
            ax.bar(x + 0.18, vd, 0.36, label="Depth Anything V2 Small 518", color="#ff7f0e")
            ax.set_xticks(x); ax.set_xticklabels([g.replace("oracle_", "").replace("_", "\n") for g in groups]); ax.set_title(key); ax.legend(fontsize=7)
        fig.suptitle(f"Optional: DA V2 Small static518 vs MiDaS on {len(da_summary['frames'])}-frame subset (cam0, ORACLE per-frame alignment)", fontsize=10)
        fig.tight_layout(rect=[0, 0, 1, 0.94])
        fig.savefig(figures / "da_vs_midas_subset20.png", dpi=125); plt.close(fig)
        log("figure da_vs_midas_subset20.png")

    log("DONE")
    # print headline table
    p = s_primary
    print("\n=== HEADLINE (MiDaS on depth-pass cam0, 100 frames) ===")
    print("raw Spearman(disp,1/z): mean %.4f median %.4f min %.4f max %.4f" % (p["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["mean"], p["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["median"], p["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["min"], p["raw_relative_ordering"]["spearman_disp_vs_inv_z_gt"]["max"]))
    for name in ("affine_z", "scale_z", "affine_inv_depth"):
        m = p["oracle_per_frame"][name]["macro"]
        print(f"ORACLE {name:16s} MAE {m['mae_m']['mean']:.3f} RMSE {m['rmse_m']['mean']:.3f} AbsRel {m['abs_rel']['mean']:.3f} d1 {m['delta1']['mean']:.3f} d2 {m['delta2']['mean']:.3f} d3 {m['delta3']['mean']:.3f}")
    for sname, s in p["train_test_global_alignment"]["splits"].items():
        print(f"SPLIT {sname}")
        for mode in ("global_scale_z", "global_affine_z", "global_affine_inv_depth"):
            te = s[mode]["test"]; trn = s[mode]["train"]
            print(f"   {mode:24s} TEST MAE {te['mae_m']['mean']:.3f} RMSE {te['rmse_m']['mean']:.3f} AbsRel {te['abs_rel']['mean']:.3f} d1 {te['delta1']['mean']:.3f} | TRAIN MAE {trn['mae_m']['mean']:.3f} AbsRel {trn['abs_rel']['mean']:.3f}")


if __name__ == "__main__":
    main()
