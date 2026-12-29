"""Prepare dense_recon (existing C++ TSDF + Marching Cubes engine) inputs from Isaac GT depth.

Sets (all use cam0, 640x480 pinhole K from calib.json, poses from P0 camera_poses.csv):
  gt_all              : all 100 frames, GT z-depth (metres, invalid -> 0 so dense_recon ignores)
  gt_train0_49        : frames 0..49 only (held-out generalisation mesh; evaluated on 50..99 GT)
  midas_invd_oracle_all : all 100 frames, MiDaS z_rel + ORACLE per-frame affine in INVERSE DEPTH
                        1/z = a*disp + b (a,b GT-fitted; reconstruction upper-bound demo, NOT deployable).
                        (An affine fit in z is numerically degenerate for MiDaS z_rel -> near-constant ~4.2 m
                        depth -> empty TSDF mesh; see dense_eval_isaac/REPORT.md. Standard disparity-space
                        affine is the meaningful alignment.)
  gt_cam1_all         : all 100 frames from cam1 GT depth (optional cross-camera mesh)

Shared ROI (metres, world Z-up): x [0.0, 5.2], y [-2.45, 2.45], z [0.0, 2.88].
Voxel = 5.2 / (max_dim-1); with --max-dim 180 -> 2.905 cm. trunc = 4 voxels (~11.6 cm),
min_weight=2, depth_max=20 m.

Outputs under out/recon_inputs/<set>/: images/*.png, depth/*.bin (float32 LE [H][W]),
scene.txt (dense_recon plain-text manifest), input_manifest.json.

Run (from dense_eval_isaac/):
  python scripts/prepare_recon.py               (system Python 3.13: numpy + PIL only)
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
from pathlib import Path

import numpy as np

W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
ROI_MIN = (0.0, -2.45, 0.0)
ROI_MAX = (5.2, 2.45, 2.88)
TRUNC_VOXELS = 4.0
DEPTH_MAX = 20.0
MIN_WEIGHT = 2.0
MAX_DIM = 180


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=None)
    ap.add_argument("--out-dir", type=Path, default=None)
    ap.add_argument("--max-dim", type=int, default=MAX_DIM)
    args = ap.parse_args()
    here = Path(__file__).resolve()
    de = (args.out_dir or here.parents[1]).resolve()
    root = (args.root or de.parent).resolve()
    p0 = root / "isaac_sim" / "out" / "warehouse_smoke_01"
    dd = root / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
    inp_root = de / "out" / "recon_inputs"
    inp_root.mkdir(parents=True, exist_ok=True)

    with open(p0 / "camera_poses.csv", newline="", encoding="utf-8") as f:
        cp = {int(r["frame_index"]): r for r in csv.DictReader(f)}

    def Rwc_twc(k, side="cam0"):
        r = cp[k]
        q = [float(r[f"{side}_qw"]), float(r[f"{side}_qx"]), float(r[f"{side}_qy"]), float(r[f"{side}_qz"])]
        t = [float(r[f"{side}_tx"]), float(r[f"{side}_ty"]), float(r[f"{side}_tz"])]
        return quat_wxyz_to_R(q), np.array(t)

    sets = {}

    def write_scene(name, frames, depth_provider, image_provider, meta):
        sdir = inp_root / name
        (sdir / "images").mkdir(parents=True, exist_ok=True)
        (sdir / "depth").mkdir(parents=True, exist_ok=True)
        lines = [
            f"width {W}", f"height {H}", f"fx {FX}", f"fy {FY}", f"cx {CX}", f"cy {CY}",
            f"trunc_voxels {TRUNC_VOXELS}", f"depth_max {DEPTH_MAX}", f"min_weight {MIN_WEIGHT}",
            f"roi_min {ROI_MIN[0]} {ROI_MIN[1]} {ROI_MIN[2]}",
            f"roi_max {ROI_MAX[0]} {ROI_MAX[1]} {ROI_MAX[2]}",
            f"frames {len(frames)}",
        ]
        for k in frames:
            img_src = image_provider(k)
            shutil.copyfile(img_src, sdir / "images" / f"{k:06d}.png")
            d = depth_provider(k).astype(np.float32)
            d = np.where(np.isfinite(d) & (d > 0), d, 0.0).astype(np.float32)
            d.tofile(sdir / "depth" / f"{k:06d}.bin")
            R, t = Rwc_twc(k, meta.get("side", "cam0"))
            lines.append("frame %d images/%06d.png depth/%06d.bin %s %s" % (
                k, k, k,
                " ".join(f"{v:.9f}" for v in R.reshape(-1)),
                " ".join(f"{v:.9f}" for v in t)))
        (sdir / "scene.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
        im = {"set": name, "frames": frames, "n_frames": len(frames), "side": meta.get("side", "cam0"),
              "roi_min": list(ROI_MIN), "roi_max": list(ROI_MAX), "trunc_voxels": TRUNC_VOXELS,
              "depth_max": DEPTH_MAX, "min_weight": MIN_WEIGHT, "max_dim": args.max_dim,
              "planned_voxel_m": (max(ROI_MAX[i] - ROI_MIN[i] for i in range(3))) / (args.max_dim - 1),
              "width": W, "height": H, "fx": FX, "fy": FY, "cx": CX, "cy": CY,
              "depth_semantics": "float32 [H][W] z-depth along camera optical +Z (metres); 0 = invalid (dense_recon ignores <=0); images are undistorted pinhole (D=0)",
              "poses": "Rwc/twc = camera optical RDF -> world from P0 camera_poses.csv (cam0/cam1)",
              **meta}
        (sdir / "input_manifest.json").write_text(json.dumps(im, ensure_ascii=False, indent=1), encoding="utf-8")
        sets[name] = im
        print(f"[prepare_recon] {name}: {len(frames)} frames, voxel={im['planned_voxel_m']*100:.2f}cm, manifest={sdir/'scene.txt'}")

    # 1) GT all 100 frames
    write_scene("gt_all", list(range(100)),
                lambda k: np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy"),
                lambda k: dd / "rgb" / "cam0" / f"{k:06d}.png",
                {"depth_kind": "isaac_gt_distance_to_image_plane", "description": "GT z-depth all 100 frames (cam0), metric metres"})

    # 2) GT train frames 0..49 only (held-out evaluation on 50..99)
    write_scene("gt_train0_49", list(range(50)),
                lambda k: np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy"),
                lambda k: dd / "rgb" / "cam0" / f"{k:06d}.png",
                {"depth_kind": "isaac_gt_distance_to_image_plane", "description": "GT z-depth frames 0..49 only (cam0); held-out test frames 50..99 not used for mesh"})

    # 3) MiDaS + ORACLE per-frame affine-in-inverse-depth (GT-fitted a,b) all 100 frames
    with open(de / "results" / "per_frame_metrics.csv", newline="", encoding="utf-8") as f:
        pfm = {int(r["frame"]): r for r in csv.DictReader(f)}
    mid_dir = de / "out" / "midas_depthpass_cam0_256" / "depth_rel"

    def midas_invd_oracle(k):
        zrel = np.load(mid_dir / f"{k:06d}.npy").astype(np.float64)
        r = pfm[k]
        disp = 1.0 / np.maximum(zrel, 1e-12)
        denom = float(r["oracle_invd_a"]) * disp + float(r["oracle_invd_b"])
        return np.clip(1.0 / np.maximum(denom, 1e-6), 0.05, DEPTH_MAX)

    write_scene("midas_invd_oracle_all", list(range(100)), midas_invd_oracle,
                lambda k: dd / "rgb" / "cam0" / f"{k:06d}.png",
                {"depth_kind": "midas_v21_small_256_plus_ORACLE_per_frame_affine_inverse_depth",
                 "description": "MiDaS z_rel aligned with ORACLE per-frame affine in inverse depth 1/z=a*disp+b (a,b fitted on that frame's GT; GT used for calibration only). NOT a deployable depth; reconstruction upper-bound demo."})

    # 4) cam1 GT all frames (optional cross-camera mesh; images cam1)
    write_scene("gt_cam1_all", list(range(100)),
                lambda k: np.load(dd / "depth_gt" / "cam1" / f"{k:06d}.npy"),
                lambda k: dd / "rgb" / "cam1" / f"{k:06d}.png",
                {"depth_kind": "isaac_gt_distance_to_image_plane", "side": "cam1",
                 "description": "GT z-depth cam1 all 100 frames"})

    (inp_root / "sets.json").write_text(json.dumps(sets, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
