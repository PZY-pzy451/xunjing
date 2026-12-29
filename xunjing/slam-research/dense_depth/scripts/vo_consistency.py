#!/usr/bin/env python3
"""Monocular-depth vs VO sparse-map consistency + per-frame scale/shift alignment.

Only VO outputs are used (no GT): v3.1 map.json trajectory frames 7..119 (Rwc/twc,
camera->world) + 780 map_points xyz (world, relative units) + EuRoC K/D. For each
frame, project all map points through K/D (radtan), sample the depth model output
at those pixels, and robustly fit the relation between VO depth z_vo and model depth.

Model outputs:
  raw disp      : relative inverse depth (higher = closer)
  z_rel = 1/disp: relative depth (higher = farther, arbitrary per-frame scale)

Three alignments are fit per frame with RANSAC + least-squares refit on inliers:
  A  z_vo = s * z_rel + t               (affine depth)
  B  z_vo = s * z_rel                   (pure scale)
  C  disp = a * (1/z_vo) + b  -> z_vo = a / (disp - b)   (affine inverse depth)
Best form selected by inlier count then median relative error (threshold 0.25).
Also a global (all-frames) fit is computed for comparison to expose cross-frame
scale inconsistency. Outputs:
  results/vo_consistency/<tag>/per_frame.json, summary.json, scatter_*.png, scale_*.png
  <model-out-dir>/scale_params.json
  <model-out-dir>/aligned_vo/frame_XXX.npy  (VO relative units; only frames with poses/fits)
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP_JSON = r"D:\视觉仓储\xunjing\android\artifacts\v3.1.0-hybrid-detector\device-run\mono_maps\map_20261228_102517\map.json"
REPLAY_JSON = r"D:\视觉仓储\xunjing\android\app\src\main\assets\mono\replay_euroc_mh01\replay.json"
INLIER_REL = 0.25
RNG = np.random.RandomState(20261228)


def project_points(pts_world, Rwc, twc, K, D, W, H):
    """Project world points to pixels (radtan distortion). Returns uv, zc."""
    p = (pts_world - twc[None, :]) @ Rwc  # Rwc^T (pw - twc) = (pw-tw)^T Rwc
    z = p[:, 2]
    good = z > 1e-4
    x = p[:, 0] / np.where(good, z, 1.0)
    y = p[:, 1] / np.where(good, z, 1.0)
    k1, k2, p1, p2 = D[:4]
    r2 = x * x + y * y
    radial = 1 + k1 * r2 + k2 * r2 * r2
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    u = K[0, 0] * xd + K[0, 2]
    v = K[1, 1] * yd + K[1, 2]
    inside = good & (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1) & (z < 200.0)
    return u, v, z, inside


def bilinear_sample(img, u, v):
    x0 = np.floor(u).astype(int)
    y0 = np.floor(v).astype(int)
    x1 = np.clip(x0 + 1, 0, img.shape[1] - 1)
    y1 = np.clip(y0 + 1, 0, img.shape[0] - 1)
    x0 = np.clip(x0, 0, img.shape[1] - 1)
    y0 = np.clip(y0, 0, img.shape[0] - 1)
    wx = u - np.floor(u)
    wy = v - np.floor(v)
    a = img[y0, x0] * (1 - wx) * (1 - wy) + img[y0, x1] * wx * (1 - wy)
    b = img[y1, x0] * (1 - wx) * wy + img[y1, x1] * wx * wy
    return a + b


def rel_err(pred, true):
    return (pred - true) / np.maximum(np.abs(true), 1e-9)


def ransac_linear(x, y, iters=600, thresh=INLIER_REL):
    """Fit y = a*x + b robustly. Returns a,b,inlier_mask."""
    n = len(x)
    if n < 4:
        return None
    best = None
    for _ in range(iters):
        i, j = RNG.choice(n, 2, replace=False)
        dx = x[j] - x[i]
        if abs(dx) < 1e-12:
            continue
        a = (y[j] - y[i]) / dx
        b = y[i] - a * x[i]
        if not (a > 0):
            continue
        pred = a * x + b
        inl = np.abs(rel_err(pred, y)) < thresh
        score = int(inl.sum())
        if best is None or score > best[0]:
            best = (score, a, b, inl)
    if best is None or best[0] < 4:
        return None
    _, a, b, inl = best
    # refit LS on inliers (2 rounds)
    for _ in range(2):
        if inl.sum() < 3:
            break
        A = np.stack([x[inl], np.ones(inl.sum())], axis=1)
        sol, *_ = np.linalg.lstsq(A, y[inl], rcond=None)
        a, b = float(sol[0]), float(sol[1])
        if not (a > 0):
            return None
        pred = a * x + b
        inl = np.abs(rel_err(pred, y)) < thresh
    return a, b, inl


def ransac_pure_scale(x, y, thresh=INLIER_REL):
    n = len(x)
    if n < 2:
        return None
    ratios = y / np.maximum(x, 1e-12)
    s0 = float(np.median(ratios))
    best = None
    for s in [s0] + [float(RNG.choice(ratios)) for _ in range(400)]:
        if not np.isfinite(s) or s <= 0:
            continue
        inl = np.abs(rel_err(s * x, y)) < thresh
        score = int(inl.sum())
        if best is None or score > best[0]:
            best = (score, s, inl)
    if best is None or best[0] < 2:
        return None
    _, s, inl = best
    s = float(np.median(y[inl] / x[inl]))
    inl = np.abs(rel_err(s * x, y)) < thresh
    return s, 0.0, inl


def ransac_inverse(disp, zvo, iters=600, thresh=INLIER_REL):
    """Fit disp = a*(1/z_vo) + b  => z = a/(disp-b)."""
    invz = 1.0 / np.maximum(zvo, 1e-9)
    n = len(disp)
    if n < 4:
        return None
    best = None
    for _ in range(iters):
        i, j = RNG.choice(n, 2, replace=False)
        dx = invz[j] - invz[i]
        if abs(dx) < 1e-12:
            continue
        a = (disp[j] - disp[i]) / dx
        b = disp[i] - a * invz[i]
        if not (a > 0):
            continue
        denom = disp - b
        if np.any(denom <= 1e-6):
            # allow some non-positive denom as outliers
            pred = np.where(denom > 1e-6, a / np.maximum(denom, 1e-6), -1e9)
        else:
            pred = a / denom
        inl = np.abs(rel_err(pred, zvo)) < thresh
        score = int(inl.sum())
        if best is None or score > best[0]:
            best = (score, a, b, inl)
    if best is None or best[0] < 4:
        return None
    _, a, b, inl = best
    for _ in range(2):
        if inl.sum() < 3:
            break
        A = np.stack([invz[inl], np.ones(inl.sum())], axis=1)
        sol, *_ = np.linalg.lstsq(A, disp[inl], rcond=None)
        a, b = float(sol[0]), float(sol[1])
        if not (a > 0):
            return None
        denom = disp - b
        pred = np.where(denom > 1e-6, a / np.maximum(denom, 1e-6), -1e9)
        inl = np.abs(rel_err(pred, zvo)) < thresh
    return a, b, inl


def fit_metrics(zvo, pred, inl):
    y = zvo[inl]; p = pred[inl]
    if len(y) == 0:
        return None
    re = rel_err(p, y)
    med = float(np.median(np.abs(re)))
    rmse = float(np.sqrt(np.mean((p - y) ** 2)))
    # correlations on inliers
    def corr(a, b):
        if len(a) < 3 or np.std(a) < 1e-12 or np.std(b) < 1e-12:
            return None
        return float(np.corrcoef(a, b)[0, 1])
    pear = corr(p, y)
    # spearman via ranks
    def rank(a):
        order = np.argsort(a); r = np.empty(len(a)); r[order] = np.arange(len(a)); return r
    spear = corr(rank(p), rank(y))
    return {"median_abs_rel_err": med, "rmse_vo": rmse, "pearson": pear, "spearman": spear}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth-dir", required=True, help="dir containing raw/ depth_rel/ depth_png/ meta.json (e.g. out/euroc120/midas_v21_small_256)")
    ap.add_argument("--tag", default="midas_v21_small_256")
    ap.add_argument("--aligned-dir", default="", help="output aligned depth dir (default <depth-dir>/aligned_vo)")
    ap.add_argument("--write-aligned", action="store_true")
    ap.add_argument("--out-root", default=os.path.join(ROOT, "results", "vo_consistency"))
    args = ap.parse_args()
    depth_dir = args.depth_dir if os.path.isabs(args.depth_dir) else os.path.join(ROOT, args.depth_dir)
    out_dir = os.path.join(args.out_root, args.tag)
    os.makedirs(out_dir, exist_ok=True)
    aligned_dir = args.aligned_dir or os.path.join(depth_dir, "aligned_vo")
    if args.write_aligned:
        os.makedirs(aligned_dir, exist_ok=True)

    mp = json.load(open(MAP_JSON, encoding="utf-8"))
    rp = json.load(open(REPLAY_JSON, encoding="utf-8"))
    K = np.array(mp["calibration"]["K"], dtype=np.float64)
    D = np.array(mp["calibration"]["D"], dtype=np.float64)
    W, H = rp["width"], rp["height"]
    frames = {t["frame"]: t for t in mp["trajectory"]}
    pts = np.array([p["xyz"] for p in mp["map_points"]], dtype=np.float64)
    print(f"map: frames={len(frames)} ({min(frames)}..{max(frames)}) map_points={len(pts)}; K={K[0,0]:.2f},{K[1,1]:.2f}; D={D.tolist()}")
    meta = json.load(open(os.path.join(depth_dir, "meta.json"), encoding="utf-8"))

    per_frame = []
    # collect global samples for global fits
    all_z_rel, all_zvo, all_disp, all_frame = [], [], [], []
    for fr in sorted(frames):
        raw_p = os.path.join(depth_dir, "raw", f"frame_{fr:03d}.npy")
        zrel_p = os.path.join(depth_dir, "depth_rel", f"frame_{fr:03d}.npy")
        if not (os.path.exists(raw_p) and os.path.exists(zrel_p)):
            continue
        raw = np.load(raw_p).astype(np.float64)
        zrel = np.load(zrel_p).astype(np.float64)
        if raw.shape != (256, 256):  # upsample raw disp to 480x752 consistently (for DA V2: 518x518)
            import cv2
            raw_up = cv2.resize(raw.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float64)
        else:
            import cv2
            raw_up = cv2.resize(raw.astype(np.float32), (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float64)
        # For dav2 raw is 518x518; cv2.resize handles. Ensure raw_up and zrel are from same model output.
        t = frames[fr]
        Rwc = np.array(t["Rwc"], dtype=np.float64).reshape(3, 3)
        twc = np.array(t["twc"], dtype=np.float64)
        u, v, zc, inside = project_points(pts, Rwc, twc, K, D, W, H)
        idx = np.where(inside)[0]
        if len(idx) < 3:
            per_frame.append({"frame": fr, "visible": int(len(idx)), "ok": False, "reason": "too few visible map points"})
            continue
        zvo = zc[idx]
        uu, vv = u[idx], v[idx]
        zrel_s = bilinear_sample(zrel, uu, vv)
        disp_s = bilinear_sample(raw_up, uu, vv)
        good = np.isfinite(zrel_s) & np.isfinite(disp_s) & (zrel_s > 0) & (zvo > 0)
        zvo, uu, vv, zrel_s, disp_s = zvo[good], uu[good], vv[good], zrel_s[good], disp_s[good]
        n = len(zvo)
        rec = {"frame": fr, "visible": int(n)}
        if n < 6:
            rec.update({"ok": False, "reason": "too few samples"})
            per_frame.append(rec); continue
        fits = {}
        fa = ransac_linear(zrel_s, zvo)
        if fa:
            s, tt, inl = fa
            pred = s * zrel_s + tt
            m = fit_metrics(zvo, pred, inl)
            if m is not None:
                fits["affine_depth"] = {"s": float(s), "t": float(tt), "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}
        fb = ransac_pure_scale(zrel_s, zvo)
        if fb:
            s, tt, inl = fb
            pred = s * zrel_s
            m = fit_metrics(zvo, pred, inl)
            if m is not None:
                fits["pure_scale"] = {"s": float(s), "t": 0.0, "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}
        fc = ransac_inverse(disp_s, zvo)
        if fc:
            a, b, inl = fc
            pred = np.where(disp_s - b > 1e-6, a / np.maximum(disp_s - b, 1e-6), -1e9)
            m = fit_metrics(zvo, pred, inl)
            if m is not None:
                fits["inverse_depth"] = {"a": float(a), "b": float(b), "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}
        # choose best: require >=6 inliers, physically positive scale, good correlation & error
        # (affine depth fits on narrow depth ranges can get high inlier count with a wrong slope;
        #  Pearson >= 0.5 + rel error <= 0.25 guards against those; inverse-depth/pure-scale
        #  are the two physically expected forms for MiDaS/Depth-Anything inverse depth).
        def usable(v):
            return (v["inliers"] >= 6 and v["median_abs_rel_err"] <= 0.25
                    and (v["pearson"] is None or v["pearson"] >= 0.5)
                    and v.get("s", 1.0) > 0 and v.get("a", 1.0) > 0)
        valid = {k: v for k, v in fits.items() if usable(v)}
        if not valid:
            valid = {k: v for k, v in fits.items() if v["inliers"] >= 6}
        if valid:
            best_k = max(valid, key=lambda k: (valid[k]["inliers"], -valid[k]["median_abs_rel_err"]))
            b = valid[best_k]
            good = (b["inliers"] >= 8 and b["median_abs_rel_err"] <= 0.30
                    and (b["pearson"] is None or b["pearson"] >= 0.5))
            rec.update({"ok": True, "good": bool(good), "best_form": best_k, "best": b, "fits": fits})
            if best_k in ("affine_depth", "pure_scale"):
                pred_pts = b["s"] * zrel_s + b["t"]
            else:
                den = disp_s - b["b"]
                pred_pts = np.where(den > 1e-6, b["a"] / np.maximum(den, 1e-6), np.nan)
            pp = pred_pts[np.isfinite(pred_pts) & (pred_pts > 0)]
            if len(pp) > 0:
                rec["s_eff"] = float(np.median(pp) / max(np.median(zrel_s), 1e-12))
        else:
            rec.update({"ok": False, "reason": "no fit with >=6 inliers", "fits": fits})
        per_frame.append(rec)
        all_z_rel.append(zrel_s); all_zvo.append(zvo); all_disp.append(disp_s); all_frame.append(np.full(len(zvo), fr))
        # write aligned depth (best form)
        if args.write_aligned and rec.get("ok") and rec.get("good"):
            b = rec["best"]
            if rec["best_form"] in ("affine_depth", "pure_scale"):
                pred_all = b["s"] * zrel + b["t"]
            else:  # inverse_depth uses raw_up disp
                a, bb = b["a"], b["b"]
                pred_all = np.where(raw_up - bb > 1e-6, a / np.maximum(raw_up - bb, 1e-6), np.nan)
                # fallback where non-positive denom: linear quantile mapping
                bad = ~np.isfinite(pred_all) | (pred_all <= 0)
                if bad.any():
                    zb = zrel[bad]
                    pred_all[bad] = b["a"] / max(1e-3, float(np.median(raw_up[~bad])) - bb) if (~bad).any() else 0
            pred_all = np.nan_to_num(pred_all, nan=0.0, posinf=0.0, neginf=0.0)
            # clip to physically plausible VO range [0.2 * p1(zvo inliers), 5 * p99], else positive
            lo = max(1e-4, float(np.percentile(zvo, 1)) * 0.3)
            hi = min(float(np.percentile(zvo, 99)) * 5.0, 100.0)
            pred_all = np.clip(pred_all, lo, hi).astype(np.float32)
            np.save(os.path.join(aligned_dir, f"frame_{fr:03d}.npy"), pred_all)

    # global fits
    global_fits = {}
    if all_zvo:
        z_rel = np.concatenate(all_z_rel); zvo = np.concatenate(all_zvo); disp = np.concatenate(all_disp); frs = np.concatenate(all_frame)
        fa = ransac_linear(z_rel, zvo)
        if fa:
            s, t, inl = fa; m = fit_metrics(zvo, s * z_rel + t, inl)
            if m is not None: global_fits["affine_depth"] = {"s": float(s), "t": float(t), "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}
        fb = ransac_pure_scale(z_rel, zvo)
        if fb:
            s, t, inl = fb; m = fit_metrics(zvo, s * z_rel, inl)
            if m is not None: global_fits["pure_scale"] = {"s": float(s), "t": 0.0, "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}
        fc = ransac_inverse(disp, zvo)
        if fc:
            a, b, inl = fc; pred = np.where(disp - b > 1e-6, a / np.maximum(disp - b, 1e-6), -1e9)
            m = fit_metrics(zvo, pred, inl)
            if m is not None: global_fits["inverse_depth"] = {"a": float(a), "b": float(b), "inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()), **m}

    ok_frames = [r for r in per_frame if r.get("ok")]
    # aggregate selected forms
    forms = ["affine_depth", "pure_scale", "inverse_depth"]
    form_stats = {}
    for f in forms:
        recs = [r for r in ok_frames if r["best_form"] == f]  # only where chosen
        allrec = [r["fits"][f] for r in per_frame if "fits" in r and f in r["fits"]]
        if allrec:
            form_stats[f] = {
                "frames_with_fit": len(allrec),
                "median_inliers": float(np.median([x["inliers"] for x in allrec])),
                "median_inlier_ratio": float(np.median([x["inlier_ratio"] for x in allrec])),
                "median_abs_rel_err": float(np.median([x["median_abs_rel_err"] for x in allrec])),
                "p90_abs_rel_err": float(np.percentile([x["median_abs_rel_err"] for x in allrec], 90)),
                "median_pearson": float(np.median([x["pearson"] for x in allrec if x["pearson"] is not None])),
            }
    chosen = [r for r in ok_frames if r.get("good")]
    s_vals = [r["s_eff"] for r in chosen if "s_eff" in r]
    t_vals = [r["best"].get("t", 0.0) for r in chosen if r["best_form"] in ("affine_depth", "pure_scale")]
    all_frames = [r["frame"] for r in per_frame]
    summary = {
        "schema": "xunjing.dense_depth.vo_consistency/1",
        "tag": args.tag, "depth_dir": os.path.relpath(depth_dir, ROOT).replace(os.sep, "/"),
        "map_json": MAP_JSON, "replay_json": REPLAY_JSON,
        "note": "VO-only scale alignment (no GT used). VO poses/map points are relative scale (not metric). Inlier threshold = 25% relative depth error. Best form per frame chosen among affine_depth, pure_scale, inverse_depth.",
        "num_frames_with_pose": len(frames), "num_frames_processed": len(per_frame),
        "num_frames_ok": len(ok_frames), "num_frames_good_for_alignment": len(chosen),
        "inlier_rel_thresh": INLIER_REL,
        "form_stats": form_stats,
        "global_fits": global_fits,
        "per_frame_scale": {
            "s_median": float(np.median(s_vals)) if s_vals else None,
            "s_p10": float(np.percentile(s_vals, 10)) if s_vals else None,
            "s_p90": float(np.percentile(s_vals, 90)) if s_vals else None,
            "s_cv": float(np.std(s_vals) / np.mean(s_vals)) if s_vals else None,
            "s_p90_over_p10": float(np.percentile(s_vals, 90) / np.percentile(s_vals, 10)) if s_vals else None,
            "t_median": float(np.median(t_vals)) if t_vals else None,
        },
        "frames": per_frame,
    }
    json.dump(summary, open(os.path.join(out_dir, "vo_consistency.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # scale params for consumers (all frames with poses; fallback = global best form)
    gbest = None
    if global_fits:
        gbest = max(global_fits, key=lambda k: (global_fits[k]["inliers"], -global_fits[k]["median_abs_rel_err"]))
    params = {
        "schema": "xunjing.dense_depth.scale_params/1", "depth_dir": os.path.relpath(depth_dir, ROOT).replace(os.sep, "/"),
        "note": "Per-frame VO scale alignment (VO-only; relative units, NOT metric). aligned_vo/frame_XXX.npy = z_vo_est = s*z_rel + t for best form (or inverse-depth; see form). Frames without ok fit have no aligned file; fallback use global fit or skip.",
        "inlier_rel_thresh": INLIER_REL, "global_fit": {"form": gbest, **(global_fits.get(gbest, {}) if gbest else {})},
        "aligned_depth_convention": "float32 [480,752], VO relative_unit, larger=farther; derived only from model depth + per-frame VO sparse point fit; do NOT treat as metric.",
        "frames": {},
    }
    for r in per_frame:
        fr = r["frame"]
        if r.get("ok"):
            b = r["best"]
            common = {"ok": True, "good": bool(r.get("good", False)), "inliers": b["inliers"], "inlier_ratio": b["inlier_ratio"],
                      "median_abs_rel_err": b["median_abs_rel_err"], "pearson": b["pearson"], "s_eff": r.get("s_eff")}
            if r["best_form"] in ("affine_depth", "pure_scale"):
                params["frames"][f"{fr:03d}"] = {**common, "form": r["best_form"], "s": b["s"], "t": b["t"], "aligned": f"aligned_vo/frame_{fr:03d}.npy" if (args.write_aligned and r.get("good")) else None}
            else:
                params["frames"][f"{fr:03d}"] = {**common, "form": r["best_form"], "a": b["a"], "b": b["b"], "aligned": f"aligned_vo/frame_{fr:03d}.npy" if (args.write_aligned and r.get("good")) else None}
        else:
            params["frames"][f"{fr:03d}"] = {"ok": False, "reason": r.get("reason", "")}
    json.dump(params, open(os.path.join(depth_dir, "scale_params.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # plots
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        # scatter for a few frames
        pick = [r for r in ok_frames if "affine_depth" in r["fits"]][::max(1, len(ok_frames) // 4)][:4]
        if pick:
            fig, axes = plt.subplots(1, len(pick), figsize=(4.2 * len(pick), 4.0))
            if len(pick) == 1:
                axes = [axes]
            for ax, r in zip(axes, pick):
                fr = r["frame"]
                zrel = np.load(os.path.join(depth_dir, "depth_rel", f"frame_{fr:03d}.npy")).astype(np.float64)
                raw = np.load(os.path.join(depth_dir, "raw", f"frame_{fr:03d}.npy")).astype(np.float64)
                t = frames[fr]
                u, v, zc, inside = project_points(pts, np.array(t["Rwc"]).reshape(3, 3), np.array(t["twc"]), K, D, W, H)
                idx = np.where(inside)[0]
                zr = bilinear_sample(zrel, u[idx], v[idx]); zv = zc[idx]
                zrp = bilinear_sample(raw, u[idx] / W * (raw.shape[1] - 1), v[idx] / H * (raw.shape[0] - 1))
                m = np.isfinite(zr) & (zr > 0) & (zv > 0)
                ax.scatter(zr[m], zv[m], s=8, alpha=0.5, color="#4c78a8")
                b = r["best"]
                if r["best_form"] in ("affine_depth", "pure_scale"):
                    xs = np.linspace(0, np.percentile(zr[m], 98), 100)
                    ax.plot(xs, b["s"] * xs + b["t"], color="#e45756", lw=1.5, label=f"{r['best_form']} s={b['s']:.1f}")
                ax.set_title(f"frame {fr}: vo z vs z_rel ({r['best_form']}, inl {b['inliers']}/{r['visible']})", fontsize=8)
                ax.set_xlabel("z_rel (model, arbitrary)"); ax.set_ylabel("z_vo (VO relative unit)")
                ax.grid(alpha=0.25)
            fig.tight_layout(); fig.savefig(os.path.join(out_dir, "scatter_depth_vs_vo.png"), dpi=130); plt.close(fig)
        if s_vals:
            fig, ax = plt.subplots(figsize=(8, 3.2))
            ax.plot([r["frame"] for r in chosen], s_vals, "o-", ms=3, lw=1, color="#4c78a8")
            ax.set_xlabel("frame"); ax.set_ylabel("per-frame scale s (z_vo ≈ s·z_rel + t)"); ax.grid(alpha=0.3)
            ax.set_title(f"Per-frame VO scale alignment — {args.tag}: s median {np.median(s_vals):.1f}, CV {np.std(s_vals)/np.mean(s_vals):.2f} (VO relative units, not metric)")
            fig.tight_layout(); fig.savefig(os.path.join(out_dir, "scale_per_frame.png"), dpi=130); plt.close(fig)
    except Exception as e:
        print("plot warn:", e)

    print(f"=== {args.tag} VO consistency ===")
    print(f"frames processed={len(per_frame)} ok={len(ok_frames)} good_for_alignment={len(chosen)}")
    for f, st in form_stats.items():
        print(f"  {f}: frames={st['frames_with_fit']} median_inliers={st['median_inliers']:.1f} median_inlier_ratio={st['median_inlier_ratio']:.2f} median_abs_rel_err={st['median_abs_rel_err']:.3f} median_pearson={st['median_pearson']:.3f}")
    for f, st in global_fits.items():
        print(f"  GLOBAL {f}: inliers={st['inliers']} inlier_ratio={st['inlier_ratio']:.2f} median_abs_rel_err={st['median_abs_rel_err']:.3f} pearson={st['pearson']:.3f}")
    print("  per-frame scale:", {k: (round(v, 3) if isinstance(v, float) else v) for k, v in summary["per_frame_scale"].items()})
    print("wrote", out_dir, "and", os.path.join(depth_dir, "scale_params.json"))


if __name__ == "__main__":
    main()
