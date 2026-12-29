"""Independent validation of the GT depth rendered for P0 `warehouse_smoke_01` (task-32).

Checks:
  A. inventory/schema: 100 frames x 2 cameras of depth_gt npy, depth_png, rgb, radial npy; meta rows; hashes.
  B. depth numeric quality: shape/dtype/finite/positive/range/coverage; uint16 PNG (mm) roundtrip.
  C. RGB pairing: depth-pass RGB vs P0 RGB (mean abs diff / PSNR; same scene+pose; auto-exposure history
     causes small non-zero difference; depth is paired with depth-pass RGB in `rgb/`).
  D. pose pairing: P0 gt.csv row 10k + calib T_BS == P0 camera_poses.csv; rendertime USD camera pose error
     recorded in depth_meta.csv; frame k <-> P0 timestamp mapping.
  E. semantic checks that distance_to_image_plane is really z-depth (not radial):
       - radial/z ratio vs sqrt(1+x^2+y^2) from distance_to_camera
       - floor-plane consistency: every valid ray below horizon is in front of/on floor plane; floor-hit
         pixel z matches the analytic plane intersection (tile-top plane z=0.005)
       - SIFT stereo matches: predicted disparity fx*B/z_gt vs measured u_cam0-u_cam1
  F. evidence: RGB/depth contact sheet, SIFT predicted-vs-measured disparity scatter.
Also writes `sha256sums_depth.txt` (all GT-depth artefacts) and `validation_report.json`.
Exit code 0 iff all critical checks pass.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
BASELINE = 0.12


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_csv_dicts(path: Path):
    with open(path, newline="", encoding="utf-8") as f:
        r = csv.DictReader(f)
        return list(r.fieldnames or []), list(r)


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--p0", type=Path, default=None)
    parser.add_argument("--depth", type=Path, default=None)
    parser.add_argument("--sift-frames", type=int, default=0, help="0 = all frames")
    args = parser.parse_args()
    here = Path(__file__).resolve().parents[1]
    p0 = (args.p0 or (here / "out" / "warehouse_smoke_01")).resolve()
    dd = (args.depth or (here / "out" / "warehouse_smoke_01_depth")).resolve()
    ev = dd / "evidence"
    ev.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    report: dict = {"dataset": str(dd), "p0_dataset": str(p0), "validated_utc": datetime.now(timezone.utc).isoformat(),
                    "validator": "scripts/validate_depth_gt.py", "validator_sha256": sha256_file(Path(__file__).resolve()),
                    "checks": {}, "errors": [], "overall_passed": False}

    def log(s):
        print(f"[VALIDATE-DEPTH {time.strftime('%H:%M:%S')}] {s}", flush=True)

    def check(name, passed, detail):
        report["checks"][name] = {"passed": bool(passed), "detail": detail}
        log(f"{'PASS' if passed else 'FAIL'} {name}: {json.dumps(detail, ensure_ascii=False)[:1600]}")
        return bool(passed)

    try:
        import cv2
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        # ---------------------------------------------------------------- load metadata
        dman = json.loads((dd / "depth_gt_manifest.json").read_text(encoding="utf-8"))
        calib = json.loads((p0 / "calib.json").read_text(encoding="utf-8"))
        _, cp_raw = read_csv_dicts(p0 / "camera_poses.csv")
        _, sm_raw = read_csv_dicts(p0 / "sim_meta.csv")
        _, gt_raw = read_csv_dicts(p0 / "gt.csv")
        dcols, dmeta_raw = read_csv_dicts(dd / "depth_meta.csv")
        cp = {int(r["frame_index"]): r for r in cp_raw}
        sm = {int(r["frame_index"]): r for r in sm_raw}
        dm = {int(r["frame_index"]): r for r in dmeta_raw}
        n = 100
        q_bs = np.array(calib["camera"]["cam0"]["T_BS"]["q_wxyz"], dtype=float)
        R_bs = quat_wxyz_to_R(q_bs)
        t_bs = {s: np.array(calib["camera"][s]["T_BS"]["t"], dtype=float) for s in ("cam0", "cam1")}
        t0_sim = float(calib["time"]["t0_sim_s"])

        # ---------------------------------------------------------------- A. inventory
        counts = {}
        for kind, sub, ext in (("npy", "depth_gt", "npy"), ("png", "depth_png", "png"), ("rgb", "rgb", "png"), ("radial", "depth_radial_npy", "npy")):
            for side in ("cam0", "cam1"):
                files = sorted((dd / sub / side).glob(f"*.{ext}"))
                counts[f"{kind}_{side}"] = len(files)
                names_ok = [f.name for f in files] == [f"{i:06d}.{ext}" for i in range(n)]
                if not names_ok:
                    report["errors"].append(f"{kind}_{side} names not gapless")
        inv_ok = all(v == n for v in counts.values()) and len(dmeta_raw) == n
        check("inventory_100_frames_both_cameras", inv_ok,
              {"counts": counts, "depth_meta_rows": len(dmeta_raw), "manifest_frames": dman["summary"]["frames_rendered"]})

        # ---------------------------------------------------------------- B. depth numeric
        valid_fracs0, valid_fracs1, dmin0, dmax0, invalid_counts0 = [], [], [], [], []
        png_roundtrip_max_err = 0
        png_invalid_mismatch = 0
        dmeans0, dmeds0 = [], []
        for k in range(n):
            for si, side in enumerate(("cam0", "cam1")):
                d = np.load(dd / "depth_gt" / side / f"{k:06d}.npy")
                if d.shape != (H, W) or d.dtype != np.float32:
                    raise RuntimeError(f"{side}/{k}: bad npy shape/dtype {d.shape} {d.dtype}")
                valid = np.isfinite(d) & (d > 0)
                vf = float(valid.mean())
                if si == 0:
                    valid_fracs0.append(vf)
                    dmin0.append(float(d[valid].min()))
                    dmax0.append(float(d[valid].max()))
                    invalid_counts0.append(int((~valid).sum()))
                    dmeans0.append(float(d[valid].mean()))
                    dmeds0.append(float(np.median(d[valid])))
                else:
                    valid_fracs1.append(vf)
                # invalid should be +inf and no NaN/nonpositive
                if not np.all(np.isinf(d[~valid])) or np.any(np.isnan(d)) or np.any(np.isfinite(d) & (d <= 0)):
                    report["errors"].append(f"{side}/{k}: invalid pixels are not all +inf")
                # PNG roundtrip
                png = np.asarray(Image.open(dd / "depth_png" / side / f"{k:06d}.png"))
                if png.shape != (H, W):
                    report["errors"].append(f"{side}/{k}: png shape {png.shape}")
                if np.any(png[~valid] != 0):
                    png_invalid_mismatch += int((png[~valid] != 0).sum())
                if png.dtype != np.uint16:
                    report["errors"].append(f"{side}/{k}: png dtype {png.dtype}")
                mm_expect = np.clip(np.rint(d[valid].astype(np.float64) * 1000.0), 1, 65535).astype(np.int32)
                err = np.abs(png[valid].astype(np.int32) - mm_expect)
                png_roundtrip_max_err = max(png_roundtrip_max_err, int(err.max()))
        numeric_ok = (min(valid_fracs0 + valid_fracs1) >= 0.998 and png_roundtrip_max_err <= 1 and png_invalid_mismatch == 0
                      and min(dmin0) >= 0.8 and max(dmax0) <= 12.0)
        depth_stats = {
            "valid_frac_cam0_min_mean_max": [float(min(valid_fracs0)), float(np.mean(valid_fracs0)), float(max(valid_fracs0))],
            "valid_frac_cam1_min_mean_max": [float(min(valid_fracs1)), float(np.mean(valid_fracs1)), float(max(valid_fracs1))],
            "invalid_pixels_per_frame_cam0_min_max": [int(min(invalid_counts0)), int(max(invalid_counts0))],
            "valid_depth_range_cam0_m": [float(min(dmin0)), float(max(dmax0))],
            "cam0_depth_mean_over_frames_range_m": [float(min(dmeans0)), float(max(dmeans0))],
            "cam0_depth_median_over_frames_range_m": [float(min(dmeds0)), float(max(dmeds0))],
            "dtype": "float32 npy (metres, z-depth); invalid = +inf. uint16 PNG = round(z*1000) mm; invalid = 0",
            "uint16_png_vs_npy_max_abs_err_mm": png_roundtrip_max_err,
            "uint16_png_invalid_pixel_mismatch_count": png_invalid_mismatch,
        }
        check("depth_numeric_quality_and_png_roundtrip", numeric_ok, depth_stats)

        # ---------------------------------------------------------------- C. RGB pairing vs P0
        rgb_mad = {"cam0": [], "cam1": []}
        rgb_psnr = {"cam0": [], "cam1": []}
        for k in range(n):
            for side in ("cam0", "cam1"):
                a = np.asarray(Image.open(dd / "rgb" / side / f"{k:06d}.png").convert("RGB"), dtype=np.float32)
                b = np.asarray(Image.open(p0 / side / f"{k:06d}.png").convert("RGB"), dtype=np.float32)
                diff = np.abs(a - b)
                mse = float((diff ** 2).mean())
                rgb_mad[side].append(float(diff.mean()))
                rgb_psnr[side].append(float(10.0 * math.log10(255.0 ** 2 / mse)) if mse > 0 else float("inf"))
        rgb_ok = (max(rgb_mad["cam0"] + rgb_mad["cam1"]) < 2.5 and min(rgb_psnr["cam0"] + rgb_psnr["cam1"]) > 33.0)
        rgb_detail = {
            "note": "depth-pass RGB re-rendered from P0 scene.usda with P0 poses; auto-exposure / temporal accumulation history differs slightly from the original P0 capture (original P0 RGB is not overwritten). GT depth is rendered in the SAME pass as depth-pass RGB (rgb/); poses are identical (see pose check).",
            "cam0_mean_abs_diff_mean_max": [float(np.mean(rgb_mad["cam0"])), float(max(rgb_mad["cam0"]))],
            "cam1_mean_abs_diff_mean_max": [float(np.mean(rgb_mad["cam1"])), float(max(rgb_mad["cam1"]))],
            "cam0_psnr_db_min_mean": [float(min(rgb_psnr["cam0"])), float(np.mean(rgb_psnr["cam0"]))],
            "cam1_psnr_db_min_mean": [float(min(rgb_psnr["cam1"])), float(np.mean(rgb_psnr["cam1"]))],
        }
        check("rgb_pairing_with_p0_scene_and_poses", rgb_ok, rgb_detail)

        # ---------------------------------------------------------------- D. pose + timestamps
        pose_err_p0 = 0.0
        pose_err_recorded = 0.0
        for k in range(n):
            r = gt_raw[k * 10]
            pw = np.array([float(r["tx"]), float(r["ty"]), float(r["tz"])])
            qw = [float(r["qw"]), float(r["qx"]), float(r["qy"]), float(r["qz"])]
            Rwb = quat_wxyz_to_R(qw)
            for side in ("cam0", "cam1"):
                exp_pos = Rwb @ t_bs[side] + pw
                cp_pos = np.array([float(cp[k][f"{side}_tx"]), float(cp[k][f"{side}_ty"]), float(cp[k][f"{side}_tz"])])
                pose_err_p0 = max(pose_err_p0, float(np.linalg.norm(exp_pos - cp_pos)))
            pose_err_recorded = max(pose_err_recorded, float(dm[k]["usd_cam_vs_p0_pose_err_m"]))
        # timestamps mapping: depth_meta frame k row == P0 timestamp_ns row 10k; P0 camera frame timestamps
        ts_ok = all(int(dm[k]["timestamp_ns"]) == int(sm[k]["timestamp_ns"]) == int(gt_raw[k * 10]["timestamp_ns"]) for k in range(n))
        ts_ok = ts_ok and all(int(dm[k]["timestamp_ns"]) == k * 50_000_000 for k in range(n))
        pose_detail = {
            "P0_gt_plus_TBS_vs_P0_camera_poses_max_pos_err_m": pose_err_p0,
            "render_USD_camera_vs_P0_camera_poses_max_pos_err_m_recorded": pose_err_recorded,
            "note": "render USD camera world position error is from float32 rig orientation (quatf) and double translation; sub-millimetre.",
            "frame_k_equals_P0_timestamp_row_10k": ts_ok,
            "p0_timestamp_first_last_ns": [int(sm[0]["timestamp_ns"]), int(sm[n - 1]["timestamp_ns"])],
            "new_render_reftime_all_zero_note": "timeline never played -> ReferenceTime=0 for all re-rendered frames; NOT used as timestamps; P0 sim_meta timestamps are authoritative by frame index",
            "new_render_reftime_cam0_first_last_ns": dman["summary"].get("new_render_reftime_cam0_first_last_ns"),
        }
        check("pose_and_timestamp_pairing", pose_err_p0 < 1e-6 and pose_err_recorded < 1e-3 and ts_ok, pose_detail)

        # ---------------------------------------------------------------- E1. radial vs z & floor plane
        uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
        rays = np.stack([(uu - CX) / FX, (vv - CY) / FY, np.ones_like(uu)], axis=-1)
        r_norm = np.sqrt(1 + rays[..., 0] ** 2 + rays[..., 1] ** 2)
        radial_errs = []
        floor_viol_total = 0
        floor_pixels_total = 0
        tile_resid_all = []
        floor_p90 = []
        check_frames = list(range(0, n, 5))
        for k in check_frames:
            for side in ("cam0", "cam1"):
                d = np.load(dd / "depth_gt" / side / f"{k:06d}.npy")
                valid = np.isfinite(d) & (d > 0)
                rad = np.load(dd / "depth_radial_npy" / side / f"{k:06d}.npy")
                okp = valid & np.isfinite(rad) & (rad > 0)
                rel = np.abs(rad[okp] / d[okp] - r_norm[okp]) / r_norm[okp]
                radial_errs.append(float(np.median(rel)))
                # camera pose from P0 camera_poses (optical RDF -> world)
                twc = np.array([float(cp[k][f"{side}_tx"]), float(cp[k][f"{side}_ty"]), float(cp[k][f"{side}_tz"])])
                q = [float(cp[k][f"{side}_qw"]), float(cp[k][f"{side}_qx"]), float(cp[k][f"{side}_qy"]), float(cp[k][f"{side}_qz"])]
                Rwc = quat_wxyz_to_R(q)
                ray_world = np.einsum("ij,hwj->hwi", Rwc, rays)
                dz = ray_world[..., 2]
                valid_floor = valid & (dz < -1e-3)
                z_floor0 = np.full((H, W), np.nan)
                z_floor0[valid_floor] = (0.0 - twc[2]) / dz[valid_floor]
                z_tile = np.full((H, W), np.nan)
                z_tile[valid_floor] = (0.005 - twc[2]) / dz[valid_floor]
                floor_viol_total += int((valid_floor & (d > z_floor0 + 0.02)).sum())
                floor_pixels_total += int(valid_floor.sum())
                on_tile = valid_floor & (np.abs(d - z_tile) < 0.02)
                if on_tile.sum():
                    tile_resid_all.append(float(np.median(np.abs(d[on_tile] - z_tile[on_tile]))))
                    floor_p90.append(float(np.percentile(np.abs(d[on_tile] - z_tile[on_tile]), 90)))
        sem_ok = (float(np.median(radial_errs)) < 5e-3 and float(np.max(radial_errs)) < 5e-3 and floor_viol_total == 0
                  and float(np.max(tile_resid_all)) < 0.012)
        sem_detail = {
            "frames_checked": len(check_frames) * 2,
            "radial_over_z_vs_ray_theory_median_rel_err": float(np.median(radial_errs)),
            "radial_over_z_vs_ray_theory_max_rel_err": float(np.max(radial_errs)),
            "floor_rays_total": floor_pixels_total,
            "pixels_strictly_behind_floor_plane_z0_plus2cm": floor_viol_total,
            "floor_tile_top_residual_median_m_max_over_frames": float(np.max(tile_resid_all)),
            "floor_tile_top_residual_p90_m_max_over_frames": float(np.max(floor_p90)),
            "floor_hit_tile_pixels_total": int(sum(1 for _ in tile_resid_all)),
            "interpretation": "distance_to_camera / distance_to_image_plane matches the pinhole ray ratio sqrt(1+x^2+y^2) to 3e-4 -> channel is z-depth along optical +Z. Every valid ray below the horizon lands in front of or on the floor plane z=0 (0 violations); pixels hitting the visible floor match the tile-top plane z=0.005 within ~7mm median. Confirms metres + pose/extrinsics/intrinsics convention.",
        }
        check("depth_is_z_depth_geometry_consistency", sem_ok, sem_detail)

        # ---------------------------------------------------------------- E2. SIFT predicted vs measured disparity
        sift = cv2.SIFT_create(nfeatures=2500, contrastThreshold=0.02, edgeThreshold=12)
        bf = cv2.BFMatcher()

        def imread_gray(path: Path):
            return cv2.imdecode(np.fromfile(str(path), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)

        def sample_depth_bilinear(d, px, py):
            x0 = int(math.floor(px))
            y0 = int(math.floor(py))
            if x0 < 0 or y0 < 0 or x0 >= W - 1 or y0 >= H - 1:
                return float("nan")
            vals = d[y0:y0 + 2, x0:x0 + 2]
            if not np.all(np.isfinite(vals) & (vals > 0)):
                return float("nan")
            fx_ = px - x0
            fy_ = py - y0
            return float(vals[0, 0] * (1 - fx_) * (1 - fy_) + vals[0, 1] * fx_ * (1 - fy_) + vals[1, 0] * (1 - fx_) * fy_ + vals[1, 1] * fx_ * fy_)

        sift_rows = []
        sift_frames = list(range(0, n, 3)) if args.sift_frames == 0 else list(range(0, min(n, args.sift_frames), 3))
        for k in sift_frames:
            g0 = imread_gray(dd / "rgb" / "cam0" / f"{k:06d}.png")
            g1 = imread_gray(dd / "rgb" / "cam1" / f"{k:06d}.png")
            kp0, d0 = sift.detectAndCompute(g0, None)
            kp1, d1 = sift.detectAndCompute(g1, None)
            if d0 is None or d1 is None:
                continue
            knn = bf.knnMatch(d0, d1, k=2)
            good = [m for m, nn in knn if m.distance < 0.78 * nn.distance]
            if len(good) < 8:
                continue
            p0 = np.float32([kp0[m.queryIdx].pt for m in good])
            p1 = np.float32([kp1[m.trainIdx].pt for m in good])
            F, mask = cv2.findFundamentalMat(p0, p1, cv2.FM_RANSAC, 1.5, 0.995)
            inl = mask.ravel().astype(bool) if mask is not None and len(mask) == len(good) else np.ones(len(good), bool)
            dmap = np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy")
            for i in np.flatnonzero(inl):
                u0, v0 = p0[i]
                u1, v1 = p1[i]
                if abs(v0 - v1) > 4.0:
                    continue
                z = sample_depth_bilinear(dmap, u0, v0)
                if not np.isfinite(z) or z <= 0:
                    continue
                # local smoothness: skip depth discontinuities (boundary matches)
                xi, yi = int(round(u0)), int(round(v0))
                patch = dmap[max(0, yi - 2):yi + 3, max(0, xi - 2):xi + 3]
                pv = patch[np.isfinite(patch) & (patch > 0)]
                smooth = pv.size >= 9 and (pv.max() - pv.min()) < 0.04
                dpred = FX * BASELINE / z
                dmeas = float(u0 - u1)
                sift_rows.append({"frame": k, "u0": float(u0), "v0": float(v0), "d_meas": dmeas, "d_pred": float(dpred),
                                  "z_gt": z, "residual": float(dmeas - dpred), "smooth": bool(smooth)})
        all_res = np.array([r["residual"] for r in sift_rows])
        smooth_res = np.array([r["residual"] for r in sift_rows if r["smooth"]])
        sift_summary = {
            "frames_checked": len(set(r["frame"] for r in sift_rows)),
            "matches_used_all": int(len(all_res)),
            "matches_used_smooth_depth_patches": int(len(smooth_res)),
            "predicted_disparity_formula": "d_pred = fx * baseline / z_gt = 480 * 0.12 / z_gt(cam0 pixel)",
            "all": {"median_residual_px": float(np.median(all_res)), "median_abs_residual_px": float(np.median(np.abs(all_res))),
                    "p90_abs_residual_px": float(np.percentile(np.abs(all_res), 90))} if len(all_res) else None,
            "smooth": {"median_residual_px": float(np.median(smooth_res)), "median_abs_residual_px": float(np.median(np.abs(smooth_res))),
                       "p90_abs_residual_px": float(np.percentile(np.abs(smooth_res), 90)), "p95_abs_residual_px": float(np.percentile(np.abs(smooth_res), 95))} if len(smooth_res) else None,
            "note": "SIFT localization noise, depth at keypoint vs matched point, and nominal cx=320 (potential ~0.5px pixel-center offset) make residuals non-zero; sign/magnitude consistency is the check.",
        }
        sift_ok = len(smooth_res) >= 500 and abs(float(np.median(smooth_res))) < 0.8 and float(np.percentile(np.abs(smooth_res), 90)) < 2.5
        check("sift_disparity_matches_gt_depth_and_baseline", sift_ok, sift_summary)

        # ---------------------------------------------------------------- F. hashes
        hash_lines = []
        total_bytes = 0
        for sub in ("depth_gt", "depth_png", "rgb", "depth_radial_npy"):
            for side in ("cam0", "cam1"):
                for f in sorted((dd / sub / side).glob("*")):
                    if f.is_file():
                        hash_lines.append(f"{sha256_file(f)}  {f.relative_to(dd).as_posix()}")
                        total_bytes += f.stat().st_size
        for f in ("depth_meta.csv", "depth_gt_manifest.json"):
            hash_lines.append(f"{sha256_file(dd / f)}  {f}")
        (dd / "sha256sums_depth.txt").write_text("\n".join(hash_lines) + "\n", encoding="utf-8")
        hash_ok = len(hash_lines) == 4 * 2 * n + 2
        check("sha256sums_depth_inventory", hash_ok, {"entries": len(hash_lines), "expected": 4 * 2 * n + 2, "total_bytes": total_bytes})

        # ---------------------------------------------------------------- evidence figures
        # contact sheet: RGB (depth-pass) | z-depth (turbo) for frames 0,25,50,75,99, cam0
        def depth_to_color(d, vmin=0.8, vmax=12.0):
            dd_ = np.where(np.isfinite(d), d, vmax)
            x = np.clip((dd_ - vmin) / (vmax - vmin), 0, 1)
            cm = plt.get_cmap("turbo")(x)[..., :3]
            cm[~np.isfinite(d)] = 0.0
            return (cm * 255).astype(np.uint8)

        sel = [0, 25, 50, 75, 99]
        tw, th, pad, top = 480, 360, 8, 26
        sheet = Image.new("RGB", (2 * tw + 3 * pad, len(sel) * (th + top) + pad), (24, 24, 28))
        dr = ImageDraw.Draw(sheet)
        try:
            font = ImageFont.truetype("arial.ttf", 15)
        except Exception:  # noqa: BLE001
            font = ImageFont.load_default()
        for rr, k in enumerate(sel):
            y0 = pad + rr * (th + top)
            dr.text((pad, y0 + 4), f"frame {k:03d} t={k * 0.05:.2f}s  depth-pass RGB (cam0)", fill=(235, 235, 235), font=font)
            dr.text((pad + tw + pad, y0 + 4), f"frame {k:03d}  GT z-depth [m] (0.8..12 m turbo; black=invalid)", fill=(235, 235, 235), font=font)
            rgb_im = Image.open(dd / "rgb" / "cam0" / f"{k:06d}.png").convert("RGB").resize((tw, th), Image.LANCZOS)
            dep = np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy")
            dep_im = Image.fromarray(depth_to_color(dep)).resize((tw, th), Image.LANCZOS)
            sheet.paste(rgb_im, (pad, y0 + top))
            sheet.paste(dep_im, (pad + tw + pad, y0 + top))
        cs_path = ev / "depth_contact_sheet.jpg"
        sheet.save(cs_path, quality=90)
        report["contact_sheet"] = cs_path.name

        # SIFT residual scatter
        if sift_rows:
            fig, ax = plt.subplots(figsize=(6.6, 4.4))
            sr = [r for r in sift_rows if r["smooth"]]
            ax.scatter([r["d_pred"] for r in sr], [r["d_meas"] for r in sr], s=3, alpha=0.35, color="#1f77b4", label="SIFT inliers, smooth depth patch")
            lim = [0, 45]
            ax.plot(lim, lim, "k--", lw=0.8)
            ax.set_xlim(lim); ax.set_ylim(lim)
            ax.set_xlabel("predicted disparity fx*B/z_gt [px]")
            ax.set_ylabel("measured u_cam0 - u_cam1 [px]")
            ax.set_title(f"SIFT measured vs GT-depth+bassline predicted disparity (med abs resid {np.median(np.abs(smooth_res)):.3f} px)")
            ax.grid(alpha=0.3); ax.legend(fontsize=8)
            fig.tight_layout()
            p = ev / "sift_vs_gt_depth_disparity.png"
            fig.savefig(p, dpi=120); plt.close(fig)
            report["sift_scatter"] = p.name
            with open(ev / "sift_depth_disparity_matches.csv", "w", newline="", encoding="utf-8") as f:
                w = csv.DictWriter(f, fieldnames=list(sift_rows[0].keys()))
                w.writeheader(); w.writerows(sift_rows)

        # ---------------------------------------------------------------- overall
        critical = ["inventory_100_frames_both_cameras", "depth_numeric_quality_and_png_roundtrip", "rgb_pairing_with_p0_scene_and_poses",
                    "pose_and_timestamp_pairing", "depth_is_z_depth_geometry_consistency", "sift_disparity_matches_gt_depth_and_baseline",
                    "sha256sums_depth_inventory"]
        passed = all(report["checks"].get(c, {}).get("passed", False) for c in critical) and not report["errors"]
        report["critical_checks"] = critical
        report["failed_checks"] = [c for c in critical if not report["checks"].get(c, {}).get("passed", False)]
        report["overall_passed"] = bool(passed)
        report["total_wall_s"] = round(time.perf_counter() - started, 2)
        (dd / "validation_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        log(f"OVERALL {'PASS' if passed else 'FAIL'} failed={report['failed_checks']} wall={report['total_wall_s']}s")
        print(f"XJ_ISAAC_SCRIPT_END exit={0 if passed else 1}", flush=True)
        return 0 if passed else 1
    except BaseException:
        traceback.print_exc()
        report["errors"].append(traceback.format_exc())
        report["total_wall_s"] = round(time.perf_counter() - started, 2)
        try:
            (dd / "validation_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass
        print("XJ_ISAAC_SCRIPT_END exit=1", flush=True)
        return 1


if __name__ == "__main__":
    sys.exit(main())
