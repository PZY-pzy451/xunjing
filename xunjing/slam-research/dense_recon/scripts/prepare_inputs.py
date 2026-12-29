#!/usr/bin/env python3
"""Prepare undistorted keyframes + aligned dense depth + ROI for dense_recon.

Reads:
  * v3.1 map.json (poses Rwc/twc + 780 VO map points)   [--map]
  * replay.json (K, D, width, height) + EuRoC frames    [--replay-dir]
  * dense_depth outputs (task-25), raw or aligned       [--depth-dir]

Writes:
  work/images/frame_XXX.png     undistorted grayscale/colour keyframes
  work/depth/frame_XXX.bin      float32 [H,W] aligned depth in VO relative units (0 = invalid)
  work/scene.txt                manifest consumed by dense_recon
  work/alignment_report.json    per-frame fit/validation details
  out/depth_alignment.json      same summary for the final asset
  out/preview/depth_*.png       sample depth visualisations / keyframes

Depth scale alignment (never uses GT): for each pose frame, VO map points are
projected with the original K,D; raw model depth is sampled at those pixels
and a robust RANSAC + least-squares model maps raw model values -> VO depth:
    inverse: 1/z_vo = a*raw + b   (higher raw = closer; Depth Anything/MiDaS style)
    linear : z_vo = a*raw + b
    scale  : z_vo = a*raw
The model with the best robust inlier support across frames is used globally.
"""

import argparse
import glob
import json
import math
import os
import sys
from datetime import datetime, timezone

import cv2
import numpy as np


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(ROOT)


def now_iso():
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def load_replay(replay_dir):
    rp = json.load(open(os.path.join(replay_dir, "replay.json"), encoding="utf-8"))
    K = np.array([[rp["fx"], 0, rp["cx"]], [0, rp["fy"], rp["cy"]], [0, 0, 1]], dtype=np.float64)
    D = np.array(rp["dist"], dtype=np.float64)
    return rp, K, D


def load_map(map_path):
    m = json.load(open(map_path, encoding="utf-8"))
    poses = {}
    for t in m["trajectory"]:
        poses[int(t["frame"])] = (
            np.array(t["Rwc"], dtype=np.float64).reshape(3, 3),
            np.array(t["twc"], dtype=np.float64),
            int(t["ts_ns"]),
        )
    pts = np.array([p["xyz"] for p in m["map_points"]], dtype=np.float64)
    return m, poses, pts


def load_depth_file(path, W, H):
    if path.endswith(".npy"):
        d = np.load(path)
        d = np.squeeze(d).astype(np.float32)
    else:
        d = cv2.imread(path, cv2.IMREAD_UNCHANGED)
        if d is None:
            return None
        d = d.astype(np.float32)
        if d.ndim == 3:
            d = d[:, :, 0]
    if d.shape != (H, W):
        d = cv2.resize(d, (W, H), interpolation=cv2.INTER_NEAREST)
    return d


def discover_depth(args):
    """Return (depth_dir, file_kind, kind_hint)."""
    if args.depth_dir:
        d = os.path.abspath(args.depth_dir)
        kind = args.depth_kind
        if kind == "auto":
            dl = d.lower()
            if "aligned" in dl:
                kind = "aligned"
            elif "depth_rel" in dl:
                kind = "relative"
            elif os.path.basename(d).lower() in ("raw", "inverse_depth", "disp"):
                kind = "inverse"
        return d, kind
    base = os.path.abspath(args.dense_depth_out)
    aligned_patterns = [
        (os.path.join(base, "euroc120", "*", "aligned"), "aligned"),
        (os.path.join(base, "euroc120", "*", "aligned_depth"), "aligned"),
        (os.path.join(base, "euroc120", "*", "aligned_vo"), "aligned"),
        (os.path.join(base, "euroc120", "*", "scale_alignment", "aligned"), "aligned"),
        (os.path.join(base, "**", "aligned"), "aligned"),
        (os.path.join(base, "**", "aligned_vo"), "aligned"),
    ]
    raw_patterns = [
        (os.path.join(base, "euroc120", "*", "depth_rel"), "auto"),
        (os.path.join(base, "euroc120", "*", "depth"), "auto"),
        (os.path.join(base, "euroc120", "*", "raw"), "auto"),
        (os.path.join(base, "euroc120", "*"), "auto"),
        (os.path.join(base, "euroc120"), "auto"),
        (os.path.join(base, "**", "depth_rel"), "auto"),
        (os.path.join(base, "**", "depth"), "auto"),
    ]
    best = None
    # Default (reproducible final asset): use task-25's raw relative depth
    # (`depth_rel`) and align it here with per-frame RANSAC to VO map points.
    # If no raw depth directory is present, fall back to task-25 aligned_vo
    # (can also be selected explicitly with --depth-dir .../aligned_vo).
    for group in (raw_patterns, aligned_patterns):
        for pat, hint in group:
            for d in glob.glob(pat, recursive=True):
                if not os.path.isdir(d):
                    continue
                files = glob.glob(os.path.join(d, "frame_*.npy")) + glob.glob(os.path.join(d, "frame_*.png"))
                if len(files) > (best[2] if best else 0):
                    best = (d, hint, len(files))
        if best is not None and group is raw_patterns and best[2] >= 30:
            break
    if best is None:
        raise SystemExit(
            "no dense depth found under %s; pass --depth-dir (raw or aligned .npy/.png) once task-25 lands" % base
        )
    d, kind, n = best
    if kind == "auto":
        dl = d.lower()
        if "aligned" in dl:
            kind = "aligned"
        elif "depth_rel" in dl:
            kind = "relative"
        elif os.path.basename(d).lower() in ("raw", "inverse_depth", "disp"):
            kind = "inverse"
    # Peek at nearby meta for semantic hints (only advisory; auto-fit also runs).
    return d, kind


def depth_meta_text(depth_dir):
    txt = ""
    for base in [depth_dir, os.path.dirname(depth_dir), os.path.dirname(os.path.dirname(depth_dir))]:
        for f in glob.glob(os.path.join(base, "meta.json")) + glob.glob(os.path.join(base, "*.json")):
            try:
                if os.path.getsize(f) > 400000:
                    continue
                txt += " " + open(f, encoding="utf-8", errors="ignore").read().lower()
            except Exception:
                pass
    return txt


def project_map_points(Rwc, twc, K, D, pts, W, H):
    Rcw = Rwc.T
    tcw = -Rcw @ twc
    rvec, _ = cv2.Rodrigues(Rcw)
    uv, _ = cv2.projectPoints(pts.reshape(-1, 1, 3), rvec, tcw.reshape(3, 1), K, D)
    uv = uv.reshape(-1, 2)
    zc = (Rcw @ pts.T).T + tcw
    ok = (zc[:, 2] > 0.05) & (uv[:, 0] >= 1) & (uv[:, 0] < W - 1) & (uv[:, 1] >= 1) & (uv[:, 1] < H - 1)
    return uv[ok], zc[ok, 2]


def _fit_linear_ls(x, y):
    A = np.stack([x, np.ones_like(x)], axis=1)
    sol, *_ = np.linalg.lstsq(A, y, rcond=None)
    return float(sol[0]), float(sol[1])


def _eval_model(model, a, b, raw):
    if model == "inverse":
        denom = a * raw + b
        return np.where(denom > 1e-4, 1.0 / np.maximum(denom, 1e-4), np.nan)
    if model == "linear":
        return a * raw + b
    return a * raw


def robust_align(raw, zvo, model, rng, thr=0.18, iters=600):
    """RANSAC + LS fit of raw model depth -> VO depth for one frame."""
    n = raw.size
    if n < 4:
        return None
    if model == "inverse":
        x = raw.astype(np.float64)
        y = 1.0 / zvo.astype(np.float64)
    else:
        x = raw.astype(np.float64)
        y = zvo.astype(np.float64)
    best = None
    # deterministic candidate from all points first
    try:
        if model == "scale":
            a0 = float(np.sum(x * y) / np.sum(x * x)); cands = [(a0, 0.0)]
        else:
            cands = [_fit_linear_ls(x, y)]
    except Exception:
        cands = []
    for a, b in cands:
        z = _eval_model(model, a, b, raw)
        good = np.isfinite(z) & (z > 0)
        err = np.where(good, np.abs(z - zvo) / np.maximum(zvo, 1e-9), 1e9)
        inl = err <= thr
        best = (int(inl.sum()), float(np.median(err[inl])) if inl.any() else 1e9, a, b, inl)
    for _ in range(iters):
        if model == "scale":
            i = int(rng.integers(0, n))
            if x[i] == 0:
                continue
            a = float(y[i] / x[i]); b = 0.0
        else:
            i, j = rng.choice(n, size=2, replace=False)
            dx = x[j] - x[i]
            if abs(dx) < 1e-9:
                continue
            a = float((y[j] - y[i]) / dx)
            b = float(y[i] - a * x[i])
        if not (np.isfinite(a) and np.isfinite(b)) or a <= 0:
            continue
        z = _eval_model(model, a, b, raw)
        good = np.isfinite(z) & (z > 0)
        err = np.where(good, np.abs(z - zvo) / np.maximum(zvo, 1e-9), 1e9)
        inl = err <= thr
        cnt = int(inl.sum())
        if cnt == 0:
            continue
        med = float(np.median(err[inl]))
        if best is None or cnt > best[0] or (cnt == best[0] and med < best[1]):
            best = (cnt, med, a, b, inl)
    if best is None:
        return None
    cnt, med, a, b, inl = best
    # least squares refit on inliers (1 or 2 params)
    xi, yi = x[inl], y[inl]
    if xi.size >= 2:
        if model == "scale":
            a = float(np.sum(xi * yi) / max(np.sum(xi * xi), 1e-12)); b = 0.0
        else:
            a, b = _fit_linear_ls(xi, yi)
    # Direction constraints: for z-like raw values depth increases with raw;
    # for inverse-depth raw values 1/z increases with raw.  A wrong-sign slope
    # is a local overfit (narrow z_vo range) and extrapolates catastrophically.
    if not np.isfinite(a) or a <= 0:
        return None
    z = _eval_model(model, a, b, raw)
    good = np.isfinite(z) & (z > 0)
    err = np.where(good, np.abs(z - zvo) / np.maximum(zvo, 1e-9), 1e9)
    inl2 = err <= thr
    cnt2 = int(inl2.sum())
    if cnt2 >= 3:
        med2 = float(np.median(err[inl2])); mean2 = float(np.mean(err[inl2]))
        return {
            "model": model, "a": float(a), "b": float(b), "n_points": int(n),
            "n_inliers": cnt2, "inlier_ratio": cnt2 / float(n),
            "median_rel_error": med2, "mean_rel_error": mean2, "threshold": thr,
        }
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default=os.path.join(
        RESEARCH, "..", "android", "artifacts", "v3.1.0-hybrid-detector", "device-run",
        "mono_maps", "map_20261228_102517", "map.json"))
    ap.add_argument("--replay-dir", default=os.path.join(
        RESEARCH, "..", "android", "app", "src", "main", "assets", "mono", "replay_euroc_mh01"))
    ap.add_argument("--dense-depth-out", default=os.path.join(RESEARCH, "dense_depth", "out"))
    ap.add_argument("--depth-dir", default="")
    ap.add_argument("--depth-kind", choices=["auto", "aligned", "relative", "inverse"], default="auto")
    ap.add_argument("--align-model", choices=["auto", "linear", "scale", "inverse"], default="auto",
                    help="raw-depth -> VO-depth mapping; default auto-chooses per-frame/global by inlier support")
    ap.add_argument("--out", default=os.path.join(ROOT, "work"))
    ap.add_argument("--frame-step", type=int, default=2)
    ap.add_argument("--first-frame", type=int, default=7)
    ap.add_argument("--last-frame", type=int, default=119)
    ap.add_argument("--depth-max", type=float, default=40.0)
    ap.add_argument("--fit-threshold", type=float, default=0.18)
    ap.add_argument("--roi-pct-low", type=float, default=1.0)
    ap.add_argument("--roi-pct-high", type=float, default=99.0)
    ap.add_argument("--roi-margin-frac", type=float, default=0.04)
    ap.add_argument("--roi-min", type=float, nargs=3, default=None)
    ap.add_argument("--roi-max", type=float, nargs=3, default=None)
    ap.add_argument("--seed", type=int, default=20261228)
    ap.add_argument("--min-weight", type=float, default=2.0)
    ap.add_argument("--trunc-voxels", type=float, default=4.0)
    args = ap.parse_args()

    out_work = os.path.abspath(args.out)
    os.makedirs(os.path.join(out_work, "images"), exist_ok=True)
    os.makedirs(os.path.join(out_work, "depth"), exist_ok=True)
    out_assets = os.path.join(ROOT, "out")
    os.makedirs(os.path.join(out_assets, "preview"), exist_ok=True)

    rp, K, D = load_replay(args.replay_dir)
    W, H = int(rp["width"]), int(rp["height"])
    m, poses, vo_pts = load_map(args.map)
    depth_dir, kind = discover_depth(args)
    depth_files = {}
    for f in sorted(glob.glob(os.path.join(depth_dir, "frame_*.*"))):
        ext = os.path.splitext(f)[1].lower()
        if ext not in (".npy", ".png"):
            continue
        idx = int(os.path.basename(f).split("_")[1].split(".")[0])
        depth_files[idx] = f
    print(f"[prepare] map={args.map}")
    print(f"[prepare] depth_dir={depth_dir} kind_hint={kind} files={len(depth_files)}")
    if len(depth_files) < 20:
        raise SystemExit("too few depth files found: %d" % len(depth_files))
    meta_txt = depth_meta_text(depth_dir)
    hint_inverse = any(k in meta_txt for k in ["inverse depth", "inverse_depth", "disparity", "higher=closer", "higher = closer", "higher is closer", "inverse"])

    stats = [f for f in poses if args.first_frame <= f <= args.last_frame and f in depth_files]
    print(f"[prepare] pose frames in range with depth: {len(stats)} ({stats[0]}..{stats[-1]})")

    # ------------------------------------------------------------------
    # 1) if raw: per-frame RANSAC alignment; else validate aligned depths
    # ------------------------------------------------------------------
    rng = np.random.default_rng(args.seed)
    frames_info = []
    raw_cache = {}
    for f in stats:
        raw = load_depth_file(depth_files[f], W, H)
        if raw is None:
            continue
        raw_cache[f] = raw
        Rwc, twc, _ = poses[f]
        uv, zvo = project_map_points(Rwc, twc, K, D, vo_pts, W, H)
        if uv.shape[0] < 6:
            frames_info.append({"frame": f, "n_pairs": int(uv.shape[0]), "valid": False, "reason": "too_few_map_points"})
            continue
        ui = np.clip(np.round(uv[:, 0]).astype(int), 0, W - 1)
        vi = np.clip(np.round(uv[:, 1]).astype(int), 0, H - 1)
        raw_s = raw[vi, ui].astype(np.float64)
        use = np.isfinite(raw_s) & (raw_s > 0)
        raw_s, zvo_s = raw_s[use], zvo[use]
        info = {"frame": f, "n_pairs": int(raw_s.size)}
        if kind == "aligned":
            pred = raw_s
            err = np.abs(pred - zvo_s) / np.maximum(zvo_s, 1e-9)
            inl = err <= args.fit_threshold
            info.update({
                "model": "aligned", "a": 1.0, "b": 0.0, "n_points": int(raw_s.size),
                "n_inliers": int(inl.sum()), "inlier_ratio": float(inl.mean()) if raw_s.size else 0.0,
                "median_rel_error": float(np.median(err[inl])) if inl.any() else 1e9,
                "mean_rel_error": float(np.mean(err[inl])) if inl.any() else 1e9,
                "threshold": args.fit_threshold, "valid": True,
            })
        else:
            fits = {}
            if args.align_model != "auto":
                candidate_models = [args.align_model]
            elif kind == "relative":
                candidate_models = ["linear", "scale"]
            elif kind == "inverse":
                candidate_models = ["inverse", "linear"]
            else:
                candidate_models = ["inverse", "linear", "scale"]
            for model in candidate_models:
                r = robust_align(raw_s, zvo_s, model, rng, thr=args.fit_threshold)
                if r is not None:
                    fits[model] = r
            if not fits:
                info.update({"valid": False, "reason": "no_fit"})
            else:
                # rank: inlier count, then median error
                best_model = max(fits, key=lambda k: (fits[k]["n_inliers"], -fits[k]["median_rel_error"]))
                r = fits[best_model]
                info.update(r)
                info["valid"] = True
                info["fits"] = {k: {"n_inliers": v["n_inliers"], "median_rel_error": v["median_rel_error"],
                                     "a": v["a"], "b": v["b"]} for k, v in fits.items()}
                if hint_inverse and "inverse" not in fits:
                    info["note"] = "meta hinted inverse depth but inverse fit unavailable"
        frames_info.append(info)

    # choose a single global model for raw depth
    if kind != "aligned":
        model_counts = {"inverse": 0, "linear": 0, "scale": 0}
        model_scores = {"inverse": 0.0, "linear": 0.0, "scale": 0.0}
        for info in frames_info:
            if info.get("valid") and info.get("model") in model_counts:
                model_counts[info["model"]] += 1
                model_scores[info["model"]] += info.get("n_inliers", 0) * max(0.0, 1.0 - info.get("median_rel_error", 1.0))
        global_model = max(model_scores, key=lambda k: (model_counts[k], model_scores[k]))
        print(f"[prepare] per-frame model votes={model_counts} scores={model_scores} -> global={global_model}")
        # Refit every frame with the chosen global model (keeps mapping form consistent)
        for info in frames_info:
            f = info["frame"]
            if f not in raw_cache:
                continue
            raw = raw_cache[f]
            Rwc, twc, _ = poses[f]
            uv, zvo = project_map_points(Rwc, twc, K, D, vo_pts, W, H)
            ui = np.clip(np.round(uv[:, 0]).astype(int), 0, W - 1)
            vi = np.clip(np.round(uv[:, 1]).astype(int), 0, H - 1)
            raw_s = raw[vi, ui].astype(np.float64)
            use = np.isfinite(raw_s) & (raw_s > 0)
            r = robust_align(raw_s[use], zvo[use], global_model, rng, thr=args.fit_threshold)
            if r is not None:
                info.clear()
                info.update(r)
                info["frame"] = f
                info["valid"] = True
            else:
                info.clear()
                info.update({"frame": f, "valid": False, "reason": "refit_failed"})
        # interpolate a,b for invalid frames from nearest valid frames; if none, mark unavailable
        valid_frames = sorted([i["frame"] for i in frames_info if i.get("valid")])
        if not valid_frames:
            raise SystemExit("no depth frame could be aligned to VO points")
        for info in frames_info:
            if info.get("valid"):
                continue
            f = info["frame"]
            if f not in raw_cache:
                continue
            lo = max([v for v in valid_frames if v < f], default=None)
            hi = min([v for v in valid_frames if v > f], default=None)
            if lo is None and hi is None:
                continue
            src = lo if lo is not None else hi
            if lo is not None and hi is not None:
                other = [v for v in valid_frames if v in (lo, hi)]
            # copy params from nearest valid frame
            base = next(i for i in frames_info if i["frame"] == src)
            info.update({
                "model": base["model"], "a": base["a"], "b": base["b"], "n_points": 0,
                "n_inliers": 0, "inlier_ratio": 0.0, "median_rel_error": None,
                "mean_rel_error": None, "threshold": args.fit_threshold, "valid": True,
                "interpolated_from_frame": src, "reason_original": info.get("reason", ""),
            })
        global_model_name = global_model
    else:
        global_model_name = "aligned"

    # ------------------------------------------------------------------
    # 2) select keyframes, undistort, write images/depth, ROI
    # ------------------------------------------------------------------
    key_idx = [f for f in stats if (f - args.first_frame) % max(1, args.frame_step) == 0]
    info_by_frame = {i["frame"]: i for i in frames_info}
    mapx, mapy = cv2.initUndistortRectifyMap(K, D, None, K, (W, H), cv2.CV_32FC1)
    keyframes = []
    world_pts_samples = []
    depth_valid_frac = []
    for f in key_idx:
        if f not in raw_cache:
            continue
        info = info_by_frame.get(f)
        if info is None or not info.get("valid"):
            continue
        raw = raw_cache[f]
        if info["model"] == "aligned":
            z = raw.astype(np.float64)
            valid = np.isfinite(z) & (z > 0.05) & (z <= args.depth_max)
        else:
            z = _eval_model(info["model"], info["a"], info["b"], raw.astype(np.float64))
            valid = np.isfinite(z) & (z > 0.05) & (z <= args.depth_max)
        z = np.where(valid, z, 0.0).astype(np.float32)
        depth_valid_frac.append(float(valid.mean()))

        img = cv2.imread(os.path.join(args.replay_dir, "frame_%03d.jpg" % f), cv2.IMREAD_COLOR)
        if img is None:
            img = cv2.imread(os.path.join(args.replay_dir, "frame_%03d.png" % f), cv2.IMREAD_COLOR)
        if img is None:
            raise SystemExit("missing image for frame %d in %s" % (f, args.replay_dir))
        if img.shape[1] != W or img.shape[0] != H:
            img = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
        # save original (distorted) grayscale/color keyframe for reference too
        img_u = cv2.remap(img, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        cv2.imwrite(os.path.join(out_work, "images", "frame_%03d.png" % f), img_u)
        z_u = cv2.remap(z, mapx, mapy, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        z_u = np.where(z_u > args.depth_max, 0.0, z_u).astype(np.float32)
        z_u.tofile(os.path.join(out_work, "depth", "frame_%03d.bin" % f))

        Rwc, twc, ts = poses[f]
        # backproject a subsample of undistorted depth for ROI estimation
        uu, vv = np.meshgrid(np.arange(0, W, 4), np.arange(0, H, 4))
        zz = z_u[vv, uu].astype(np.float64)
        good = zz > 0.05
        if good.any():
            xc = (uu[good] - args.cx if False else (uu[good] - rp["cx"])) * zz[good] / rp["fx"]
            yc = (vv[good] - rp["cy"]) * zz[good] / rp["fy"]
            pc = np.stack([xc, yc, zz[good]], axis=1)
            pw = (Rwc @ pc.T).T + twc
            world_pts_samples.append(pw)
        keyframes.append({"frame": f, "image": "images/frame_%03d.png" % f,
                          "depth": "depth/frame_%03d.bin" % f, "ts_ns": ts})

    world_all = np.concatenate(world_pts_samples, axis=0) if world_pts_samples else np.zeros((0, 3))
    if world_all.shape[0] < 100:
        raise SystemExit("not enough valid aligned depth points for ROI")

    if args.roi_min is not None and args.roi_max is not None:
        roi_min = np.array(args.roi_min, dtype=np.float64)
        roi_max = np.array(args.roi_max, dtype=np.float64)
    else:
        lo = np.percentile(world_all, args.roi_pct_low, axis=0)
        hi = np.percentile(world_all, args.roi_pct_high, axis=0)
        span = np.maximum(hi - lo, 1e-3)
        margin = args.roi_margin_frac * float(np.max(span))
        roi_min = lo - margin
        roi_max = hi + margin

    # write manifest
    with open(os.path.join(out_work, "scene.txt"), "w", encoding="utf-8") as fo:
        fo.write("# dense_recon scene manifest v1 (generated by prepare_inputs.py)\n")
        fo.write("width %d\nheight %d\n" % (W, H))
        fo.write("fx %.9g\nfy %.9g\ncx %.9g\ncy %.9g\n" % (rp["fx"], rp["fy"], rp["cx"], rp["cy"]))
        fo.write("trunc_voxels %.6g\ndepth_max %.6g\nmin_weight %.6g\n" % (args.trunc_voxels, args.depth_max, args.min_weight))
        fo.write("roi_min %.9g %.9g %.9g\n" % tuple(roi_min))
        fo.write("roi_max %.9g %.9g %.9g\n" % tuple(roi_max))
        fo.write("frames %d\n" % len(keyframes))
        for kf in keyframes:
            f = kf["frame"]
            Rwc, twc, _ = poses[f]
            fo.write("frame %d %s %s" % (f, os.path.join(out_work, "images", "frame_%03d.png" % f),
                                         os.path.join(out_work, "depth", "frame_%03d.bin" % f)))
            fo.write(" " + " ".join("%.9g" % v for v in Rwc.reshape(-1)))
            fo.write(" " + " ".join("%.9g" % v for v in twc) + "\n")

    # report
    valid_infos = [i for i in frames_info if i.get("valid")]
    inlier_ratios = [i["inlier_ratio"] for i in valid_infos if i.get("n_points", 0) > 0]
    med_errs = [i["median_rel_error"] for i in valid_infos if i.get("median_rel_error") is not None]
    report = {
        "schema": "xunjing.dense_recon.depth_alignment.v1",
        "created_utc": now_iso(),
        "source_map": os.path.abspath(args.map),
        "depth_dir": depth_dir,
        "depth_kind": "aligned_vo_units" if kind == "aligned" else "raw_model_relative",
        "global_model": global_model_name,
        "fit_threshold_relative": args.fit_threshold,
        "frames_with_pose_and_depth": len(stats),
        "keyframes_used": len(keyframes),
        "frame_step": args.frame_step,
        "alignment_summary": {
            "valid_frames": len(valid_infos),
            "mean_inlier_ratio": float(np.mean(inlier_ratios)) if inlier_ratios else None,
            "median_inlier_ratio": float(np.median(inlier_ratios)) if inlier_ratios else None,
            "median_of_median_rel_error": float(np.median(med_errs)) if med_errs else None,
            "max_median_rel_error": float(np.max(med_errs)) if med_errs else None,
            "note": "per-frame RANSAC fit of model raw depth -> VO world depth using visible VO map points; no GT used; inlier threshold %.2f relative" % args.fit_threshold,
        },
        "frames": frames_info,
        "roi": {"min": roi_min.tolist(), "max": roi_max.tolist(),
                "percentile_low": args.roi_pct_low, "percentile_high": args.roi_pct_high,
                "margin_frac": args.roi_margin_frac,
                "world_sample_count": int(world_all.shape[0]),
                "world_sample_percentiles": {
                    "p01": np.percentile(world_all, 1, axis=0).tolist(),
                    "p50": np.percentile(world_all, 50, axis=0).tolist(),
                    "p99": np.percentile(world_all, 99, axis=0).tolist()}},
        "depth_valid_fraction_after_clip": float(np.mean(depth_valid_frac)) if depth_valid_frac else 0.0,
        "depth_max_units": args.depth_max,
        "depth_range_units": {"min": 0.05, "max": args.depth_max},
    }
    with open(os.path.join(out_work, "alignment_report.json"), "w", encoding="utf-8") as fo:
        json.dump(report, fo, ensure_ascii=False, indent=2)
    os.makedirs(out_assets, exist_ok=True)
    with open(os.path.join(out_assets, "depth_alignment.json"), "w", encoding="utf-8") as fo:
        json.dump(report, fo, ensure_ascii=False, indent=2)

    # preview: undistorted keyframe + colourised depth for 3 sample frames
    sample_frames = [keyframes[0]["frame"], keyframes[len(keyframes) // 2]["frame"], keyframes[-1]["frame"]]
    for f in sample_frames:
        img_u = cv2.imread(os.path.join(out_work, "images", "frame_%03d.png" % f), cv2.IMREAD_COLOR)
        z_u = np.fromfile(os.path.join(out_work, "depth", "frame_%03d.bin" % f), dtype=np.float32).reshape(H, W)
        if img_u is not None:
            cv2.imwrite(os.path.join(out_assets, "preview", "keyframe_%03d.png" % f), img_u)
        zn = np.clip(z_u, 0, np.percentile(z_u[z_u > 0], 98) if (z_u > 0).any() else 1.0)
        norm = cv2.normalize(zn, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        col = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO if hasattr(cv2, "COLORMAP_TURBO") else cv2.COLORMAP_JET)
        col[z_u <= 0] = 0
        cv2.imwrite(os.path.join(out_assets, "preview", "depth_%03d.png" % f), col)

    print("[prepare] keyframes=%d depth_valid_mean=%.4f" % (len(keyframes), report["depth_valid_fraction_after_clip"]))
    print("[prepare] model=%s valid_frames=%d mean_inlier_ratio=%s median_of_median_err=%s" % (
        global_model_name, report["alignment_summary"]["valid_frames"],
        report["alignment_summary"]["mean_inlier_ratio"], report["alignment_summary"]["median_of_median_rel_error"]))
    print("[prepare] world samples=%d roi_min=%s roi_max=%s" % (world_all.shape[0], roi_min.round(3).tolist(), roi_max.round(3).tolist()))
    print("[prepare] world p01=%s p50=%s p99=%s" % (
        np.percentile(world_all, 1, axis=0).round(2).tolist(),
        np.percentile(world_all, 50, axis=0).round(2).tolist(),
        np.percentile(world_all, 99, axis=0).round(2).tolist()))
    print("[prepare] scene written:", os.path.join(out_work, "scene.txt"))


if __name__ == "__main__":
    main()
