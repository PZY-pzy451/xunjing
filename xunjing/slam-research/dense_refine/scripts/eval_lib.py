"""Evaluate dense_recon TSDF+MC reconstructions against Isaac GT depth point clouds (task-32).

Meshes (out/recon_*/dense_mesh.ply, from existing dense_recon C++17 TSDF + Marching Cubes):
  recon_gt_all              : GT depth + GT poses, cam0, all 100 frames  (primary)
  recon_gt_train0_49        : GT depth + GT poses, cam0, frames 0-49 only (held-out test on 50-99)
  recon_midas_invd_oracle_all: MiDaS + GT poses + ORACLE per-frame inverse-depth affine (not deployable)
  recon_gt_cam1_all         : cam1 GT depth + GT poses (cross-camera mesh, evaluated vs cam0 GT)

Reference: back-projected GT depth pixels (cam0, stride 4; ~19.2k pts/frame) inside the ROI
x[0,5.2], y[-2.45,2.45], z[0,2.88] m. All units metres.
Metrics:
  GT->mesh  : nearest distance from GT surface points to mesh surface samples (1.2M area-weighted
              samples + vertices, KD-tree; ~2.5mm sampling floor) -> completeness / coverage / surface error
  mesh->GT  : nearest distance from mesh surface samples to GT point cloud -> accuracy / floaters
  Chamfer   : mean(GT->mesh) + mean(mesh->GT); F-score@2cm/5cm
  topology  : vertices, triangles, area, boundary edges/length, nonmanifold edges, components, Euler
  per-frame : coverage@2cm/5cm over time (task-32 "完整度/覆盖率/Chamfer/孔洞")
Note: recon_gt_all is an IN-SAMPLE reconstruction (mesh built from the same GT depth); its
Chamfer mostly measures TSDF/MC/voxel fidelity. Held-out: train mesh (0-49) evaluated on frames 50-99.

Run (from dense_eval_isaac/):
  D:\\isaacsim\\6.2.0\\python.bat scripts\\evaluate_recon.py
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

N = 100
W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
ROI_MIN = np.array([0.0, -2.45, 0.0])
ROI_MAX = np.array([5.2, 2.45, 2.88])
STRIDE = 4
N_SURF = 1_200_000
N_MESH_TO_GT = 400_000
TAUS = [0.005, 0.01, 0.02, 0.03, 0.05, 0.10]


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def load_camera_poses(p0: Path):
    with open(p0 / "camera_poses.csv", newline="", encoding="utf-8") as f:
        rows = {int(r["frame_index"]): r for r in csv.DictReader(f)}
    poses = {}
    for side in ("cam0", "cam1"):
        T = {}
        for k in range(N):
            r = rows[k]
            q = [float(r[f"{side}_qw"]), float(r[f"{side}_qx"]), float(r[f"{side}_qy"]), float(r[f"{side}_qz"])]
            T[k] = (quat_wxyz_to_R(q), np.array([float(r[f"{side}_tx"]), float(r[f"{side}_ty"]), float(r[f"{side}_tz"])]))
        poses[side] = T
    return poses


def gt_points_for(depth_dir: Path, poses, side: str, frames, stride=STRIDE, apply_roi=True):
    """Back-project GT depth pixels (grid stride) for frames; returns pts(N,3), frame_ids(N,), n_valid_sampled."""
    pts, fids = [], []
    n_valid = 0
    for k in frames:
        d = np.load(depth_dir / "depth_gt" / side / f"{k:06d}.npy")
        R, t = poses[side][k]
        uu, vv = np.meshgrid(np.arange(0, W, stride, dtype=np.float64), np.arange(0, H, stride, dtype=np.float64))
        ds = d[::stride, ::stride].astype(np.float64)
        valid = np.isfinite(ds) & (ds > 0)
        n_valid += int(valid.sum())
        z = ds[valid]; u = uu[valid]; v = vv[valid]
        xc = (u - CX) / FX * z
        yc = (v - CY) / FY * z
        pc = np.stack([xc, yc, z], axis=1)
        pw = pc @ R.T + t[None, :]
        if apply_roi:
            inroi = np.all((pw >= ROI_MIN - 1e-9) & (pw <= ROI_MAX + 1e-9), axis=1)
            pw = pw[inroi]
        pts.append(pw.astype(np.float32))
        fids.append(np.full(pw.shape[0], k, dtype=np.int16))
    return np.vstack(pts), np.concatenate(fids), n_valid


def dist_stats(d):
    d = np.asarray(d, dtype=np.float64)
    out = {"n": int(d.size), "mean_m": float(d.mean()), "median_m": float(np.median(d)), "rmse_m": float(math.sqrt(np.mean(d ** 2))),
           "p75_m": float(np.percentile(d, 75)), "p90_m": float(np.percentile(d, 90)), "p95_m": float(np.percentile(d, 95)), "max_m": float(d.max())}
    for tau in TAUS:
        out[f"cov_{int(tau * 1000)}mm"] = float((d <= tau).mean())
    out["cov_lt_2mm"] = float((d <= 0.002).mean())
    return out


def mesh_topology(mesh):
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    edges = np.sort(np.asarray(mesh.edges), axis=1)
    uniq, counts = np.unique(edges, axis=0, return_counts=True)
    boundary = uniq[counts == 1]
    nonmanifold = uniq[counts > 2]
    elen = np.linalg.norm(mesh.vertices[boundary[:, 0]] - mesh.vertices[boundary[:, 1]], axis=1) if boundary.size else np.zeros(0)
    all_uniq, all_counts = uniq, counts
    total_len = float(np.linalg.norm(mesh.vertices[edges[:, 0]] - mesh.vertices[edges[:, 1]], axis=1).sum())
    # connected components via union-find (scipy csgraph); trimesh.split() requires networkx which is absent
    nv = len(mesh.vertices)
    if edges.size:
        rows = np.concatenate([edges[:, 0], edges[:, 1], np.arange(nv)])
        cols = np.concatenate([edges[:, 1], edges[:, 0], np.arange(nv)])
        graph = coo_matrix((np.ones(rows.size, dtype=np.int8), (rows, cols)), shape=(nv, nv))
        ncomp, labels = connected_components(graph, directed=False)
        comp_sizes = sorted(np.bincount(labels).tolist(), reverse=True)
    else:
        ncomp, comp_sizes = nv, [1] * nv
    return {
        "vertices": int(len(mesh.vertices)), "triangles": int(len(mesh.faces)), "area_m2": float(mesh.area),
        "euler_number": int(mesh.euler_number), "is_watertight": bool(mesh.is_watertight),
        "n_connected_components": int(ncomp), "largest_component_vertex_frac": float(comp_sizes[0] / nv) if comp_sizes else 0.0,
        "component_vertex_counts_top5": [int(x) for x in comp_sizes[:5]],
        "boundary_edges": int(boundary.shape[0]), "boundary_edge_length_m": float(elen.sum()) if elen.size else 0.0,
        "boundary_length_over_total_edge_length": float(elen.sum() / total_len) if total_len > 0 else 0.0,
        "nonmanifold_edges": int(nonmanifold.shape[0]),
        "bounds_min": [float(x) for x in mesh.bounds[0]], "bounds_max": [float(x) for x in mesh.bounds[1]],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", type=Path, default=None)
    ap.add_argument("--out-dir", type=Path, default=None)
    args = ap.parse_args()
    here = Path(__file__).resolve()
    de = (args.out_dir or here.parents[1]).resolve()
    root = (args.root or de.parent).resolve()
    p0 = root / "isaac_sim" / "out" / "warehouse_smoke_01"
    dd = root / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
    res_dir = de / "results"
    fig_dir = de / "figures"
    res_dir.mkdir(parents=True, exist_ok=True)
    fig_dir.mkdir(parents=True, exist_ok=True)
    t_start = time.perf_counter()

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import trimesh
    from PIL import Image, ImageDraw, ImageFont
    from scipy.spatial import cKDTree

    log = lambda s: print(f"[RECON-EVAL {time.strftime('%H:%M:%S')}] {s}", flush=True)
    poses = load_camera_poses(p0)

    # ---------------- reference GT point clouds (cam0 stride 4)
    log("building GT reference point clouds ...")
    refs = {}
    for name, frames, side in (
        ("cam0_all_0_99", list(range(0, 100)), "cam0"),
        ("cam0_train_0_49", list(range(0, 50)), "cam0"),
        ("cam0_heldout_50_99", list(range(50, 100)), "cam0"),
        ("cam1_all_0_99", list(range(0, 100)), "cam1"),
    ):
        pts, fids, nvalid = gt_points_for(dd, poses, side, frames, STRIDE)
        refs[name] = {"pts": pts, "fids": fids, "frames": frames, "side": side, "n_valid_sampled": nvalid}
        log(f"  {name}: {pts.shape[0]} pts in ROI (ROI capture {pts.shape[0] / max(1, nvalid) * 100:.1f}% of valid sampled px)")
    # GT tree cache for mesh->GT
    gt_trees = {k: cKDTree(v["pts"]) for k, v in refs.items()}

    # ---------------- cases
    cases = {
        "gt_all": {"dir": "recon_gt_all", "mesh_refs": ["cam0_all_0_99", "cam1_all_0_99"],
                   "title": "GT depth (cam0, 100 frames) -> TSDF+MC", "kind": "gt_insample"},
        "gt_train0_49": {"dir": "recon_gt_train0_49", "mesh_refs": ["cam0_train_0_49", "cam0_heldout_50_99"],
                         "title": "GT depth (cam0, frames 0-49 only) -> TSDF+MC (held-out test 50-99)", "kind": "gt_heldout"},
        "midas_invd_oracle_all": {"dir": "recon_midas_invd_oracle_all", "mesh_refs": ["cam0_all_0_99"],
                                  "title": "MiDaS + ORACLE per-frame inverse-depth affine -> TSDF+MC", "kind": "midas_oracle"},
        "gt_cam1_all": {"dir": "recon_gt_cam1_all", "mesh_refs": ["cam0_all_0_99", "cam1_all_0_99"],
                        "title": "GT depth (cam1, 100 frames) -> TSDF+MC (cross-camera eval vs cam0 GT)", "kind": "gt_crosscam"},
    }
    results = {"task": "task-32 dense TSDF/MC reconstruction evaluation vs Isaac GT depth", "generated_utc": datetime.now(timezone.utc).isoformat(),
               "roi_min": ROI_MIN.tolist(), "roi_max": ROI_MAX.tolist(), "metric_units": "metres",
               "method": {"reconstruction": "existing dense_recon C++17 (task-26): TSDF fusion (SDF=depth-z, trunc 4 voxels, running weighted avg, weight cap 64) + table-free Marching Cubes; --max-dim 180; min_weight 2; depth_max 20 m; voxel 0.02905 m; 3,042,000 voxels",
                          "gt_to_mesh": f"nearest distance from back-projected GT depth pixels (cam0/cam1, stride {STRIDE}, inside ROI) to mesh surface samples ({N_SURF} area-weighted + vertices, cKDTree; sampling floor ~2mm)",
                          "mesh_to_gt": f"nearest distance from {N_MESH_TO_GT} mesh surface samples to GT point cloud",
                          "chamfer": "mean(GT->mesh) + mean(mesh->GT)", "fscore": "2*precision*recall/(precision+recall), precision=mesh->GT<=tau, recall=GT->mesh<=tau",
                          "gt_frame_alignment": "GT points from frame k use P0 camera_poses.csv row k; depth from GT depth dataset same pose"},
               "cases": {}, "definitions": {"GT->mesh": "completeness / coverage / surface error (how much of GT surface is explained by mesh; lower=better)",
                                             "mesh->GT": "accuracy / floaters (how close mesh surface is to GT; lower=better)",
                                             "boundary_edges": "edges with exactly 1 adjacent face = mesh boundary / hole rim",
                                             "held_out": "mesh built ONLY from train frames 0-49; evaluated on GT pixels from unseen frames 50-99 (same trajectory continuation)"},
               "limitations": [
                   "recon_gt_all / gt_cam1_all / midas_invd_oracle_all are IN-SAMPLE (mesh built from the same frames used as reference); their distances measure TSDF+MC/voxel fidelity (+depth error for MiDaS), not novel-view generalisation.",
                   "held-out test is recon_gt_train0_49 evaluated on later frames 50-99 of the same 1.26 m trajectory/static scene; not a new scene.",
                   "ROI is cropped to x[0,5.2] m (near 3 bays of the aisle, ~bounded by sensor visibility); GT points outside ROI & invalid +inf pixels are excluded; coverage numbers are ROI-conditional.",
                   "MiDaS mesh uses ORACLE per-frame inverse-depth affine parameters fitted on GT depth; GT poses are used; not a deployable reconstruction.",
                   "dense_recon dense_meta.json carries generic EuRoC-template strings ('relative_unit', 'not metres', grayscale note); they are stale for this Isaac run — inputs/outputs here are METRES and RGB; see metric_semantics.json in each recon dir.",
                   "boundary count includes ROI clipping rims + single-view/occlusion holes; not all boundary edges are algorithmic surface holes.",
               ]}

    all_cov_curves = {}
    per_frame_out = {}
    for cname, c in cases.items():
        mdir = de / "out" / c["dir"]
        meta = json.loads((mdir / "dense_meta.json").read_text(encoding="utf-8"))
        mesh = trimesh.load(str(mdir / "dense_mesh.ply"), process=False)
        topo = mesh_topology(mesh)
        # consistency with dense_meta
        topo["dense_meta_vertices"] = int(meta["counts"]["vertices"]); topo["dense_meta_triangles"] = int(meta["counts"]["triangles"])
        topo["matches_dense_meta_counts"] = bool(topo["vertices"] == topo["dense_meta_vertices"] and topo["triangles"] == topo["dense_meta_triangles"])
        # surface samples for GT->mesh
        if len(mesh.faces) > 200_000:
            # sample efficiently; mesh area small; sample_surface is fast
            pass
        surf_pts, _ = trimesh.sample.sample_surface(mesh, N_SURF)
        surf_pts = np.vstack([surf_pts, mesh.vertices]).astype(np.float32)
        mtree = cKDTree(surf_pts)
        rng = np.random.default_rng(1234)
        m2g_idx = rng.choice(len(surf_pts), size=min(N_MESH_TO_GT, len(surf_pts)), replace=False)
        mesh_to_gt_pts = surf_pts[m2g_idx]
        case_res = {"title": c["title"], "mesh_dir": f"out/{c['dir']}", "kind": c["kind"],
                    "dense_meta": {"voxel_size_units": meta["voxel_size_units"], "truncation_units": meta["truncation_units"],
                                   "frames": meta["keyframes_used"], "observed_voxels": meta["tsdf_stats"]["observed_voxels"],
                                   "observed_fraction": meta["tsdf_stats"]["observed_fraction"], "sign_change_cells": meta["counts"]["sign_change_cells"],
                                   "engine_boundary_edges": meta["manifold"]["boundary_edges"], "engine_nonmanifold_edges": meta["manifold"]["nonmanifold_edges"],
                                   "timings_ms": meta["timings_ms"]},
                    "topology": topo, "evaluations": {}}
        # metric semantics override file (engine meta template is stale for Isaac)
        (mdir / "metric_semantics.json").write_text(json.dumps({
            "metric": True, "units": "metres", "gravity_aligned": True, "world": "right-handed Z-up, world +X along aisle",
            "note": "This overrides the generic EuRoC-template fields in dense_meta.json ('relative_unit', 'not metres', grayscale note, no-GT limitation text). This Isaac run uses metric GT depth (distance_to_image_plane) and GT poses; vertex colours are RGB from depth-pass RGB.",
            "input_manifest": f"out/recon_inputs/... /input_manifest.json",
        }, ensure_ascii=False, indent=1), encoding="utf-8")

        for rname in c["mesh_refs"]:
            ref = refs[rname]
            gtpts = ref["pts"]
            # GT -> mesh (chunked queries to bound memory)
            d_gt = np.empty(len(gtpts), dtype=np.float32)
            CH = 500_000
            for st in range(0, len(gtpts), CH):
                d_gt[st:st + CH] = mtree.query(gtpts[st:st + CH], k=1, workers=-1)[0]
            # mesh -> GT
            d_mesh = gt_trees[rname].query(mesh_to_gt_pts, k=1, workers=-1)[0]
            s_gt = dist_stats(d_gt)
            s_m = dist_stats(d_mesh)
            fscore = {}
            for tau in (0.01, 0.02, 0.05):
                rec = s_gt[f"cov_{int(tau * 1000)}mm"]; prec = s_m[f"cov_{int(tau * 1000)}mm"]
                fscore[f"fscore_{int(tau * 1000)}mm"] = float(2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
            ev = {"reference": rname, "reference_frames": [ref["frames"][0], ref["frames"][-1]], "reference_points_in_roi": int(len(gtpts)),
                  "gt_to_mesh": s_gt, "mesh_to_gt": s_m,
                  "chamfer_mean_m": float(s_gt["mean_m"] + s_m["mean_m"]),
                  "chamfer_median_m": float(s_gt["median_m"] + s_m["median_m"]),
                  "fscore": fscore,
                  "roi_capture_fraction_of_valid_sampled_px": float(len(gtpts) / max(1, ref["n_valid_sampled"]))}
            # per-frame coverage (only for the primary refs)
            if (cname in ("gt_all", "gt_train0_49", "midas_invd_oracle_all") and rname == "cam0_all_0_99") or \
               (cname == "gt_all" and rname == "cam1_all_0_99") or (cname == "gt_train0_49" and rname == "cam0_heldout_50_99"):
                pf = []
                for k in sorted(set(ref["fids"].tolist())):
                    m = ref["fids"] == k
                    dd_ = d_gt[m]
                    pf.append({"frame": int(k), "n_points_in_roi": int(m.sum()), "mean_dist_m": float(dd_.mean()), "median_dist_m": float(np.median(dd_)),
                               "cov_10mm": float((dd_ <= 0.01).mean()), "cov_20mm": float((dd_ <= 0.02).mean()), "cov_50mm": float((dd_ <= 0.05).mean())})
                ev["per_frame"] = pf
                per_frame_out[f"{cname}__vs_{rname}"] = pf
            case_res["evaluations"][rname] = ev
            log(f"{cname} vs {rname}: GT->mesh mean {s_gt['mean_m']*1000:.2f}mm median {s_gt['median_m']*1000:.2f}mm cov2cm {s_gt['cov_20mm']*100:.1f}% cov5cm {s_gt['cov_50mm']*100:.1f}% | mesh->GT mean {s_m['mean_m']*1000:.2f}mm cov2cm {s_m['cov_20mm']*100:.1f}% | Chamfer {ev['chamfer_mean_m']*1000:.2f}mm")
        results["cases"][cname] = case_res
        all_cov_curves[cname] = case_res["evaluations"]

    # per-frame coverage CSV (gt_all in-sample, train held-out, midas)
    with open(res_dir / "recon_coverage_per_frame.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["series", "frame", "n_points_in_roi", "mean_dist_m", "median_dist_m", "cov_10mm", "cov_20mm", "cov_50mm"])
        for series, rows in per_frame_out.items():
            for r in rows:
                w.writerow([series, r["frame"], r["n_points_in_roi"], f"{r['mean_dist_m']:.6f}", f"{r['median_dist_m']:.6f}", f"{r['cov_10mm']:.6f}", f"{r['cov_20mm']:.6f}", f"{r['cov_50mm']:.6f}"])

    # per-frame summary
    pfs = {}
    for series, rows in per_frame_out.items():
        pfs[series] = {
            "frames": len(rows),
            "cov_20mm_mean_min_max": [float(np.mean([r["cov_20mm"] for r in rows])), float(np.min([r["cov_20mm"] for r in rows])), float(np.max([r["cov_20mm"] for r in rows]))],
            "cov_50mm_mean_min_max": [float(np.mean([r["cov_50mm"] for r in rows])), float(np.min([r["cov_50mm"] for r in rows])), float(np.max([r["cov_50mm"] for r in rows]))],
            "mean_dist_m_mean": float(np.mean([r["mean_dist_m"] for r in rows])),
        }
    results["per_frame_coverage_summary"] = pfs
    results["runtime_s"] = round(time.perf_counter() - t_start, 2)
    (res_dir / "recon_metrics.json").write_text(json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    log("recon_metrics.json written; building figures ...")

    # ===================================================================== figures
    plt.rcParams.update({"font.size": 8.5, "axes.grid": True, "grid.alpha": 0.3, "figure.dpi": 110})

    # ---- coverage curves (GT->mesh coverage vs tolerance)
    fig, ax = plt.subplots(figsize=(7.8, 4.8))
    plot_items = [
        ("gt_all", "cam0_all_0_99", "GT mesh all (in-sample) vs cam0 GT", "#1f77b4", "-", "o"),
        ("gt_all", "cam1_all_0_99", "GT mesh all (cam0-built) vs cam1 GT (cross-cam)", "#17becf", "--", "s"),
        ("gt_train0_49", "cam0_heldout_50_99", "Train-only mesh (0-49) vs held-out 50-99 GT", "#d62728", "-", "^"),
        ("gt_train0_49", "cam0_train_0_49", "Train-only mesh vs in-sample 0-49 GT", "#ff7f0e", ":", "v"),
        ("midas_invd_oracle_all", "cam0_all_0_99", "MiDaS+oracle inv-depth mesh vs GT", "#9467bd", "-", "D"),
        ("gt_cam1_all", "cam0_all_0_99", "cam1 GT mesh vs cam0 GT (cross-cam)", "#2ca02c", "-.", "P"),
    ]
    for cn, rn, label, col, ls, mk in plot_items:
        s = all_cov_curves[cn][rn]["gt_to_mesh"]
        taus = [0.002, 0.005, 0.01, 0.02, 0.03, 0.05, 0.10]
        ys = [s["cov_lt_2mm"]] + [s[f"cov_{int(t * 1000)}mm"] for t in taus[1:]]
        ax.plot(np.array(taus) * 1000, np.array(ys) * 100, ls=ls, marker=mk, ms=4, color=col, lw=1.2, label=label)
    ax.set_xscale("log"); ax.set_xlabel("tolerance tau [mm]  (GT point -> nearest mesh surface)"); ax.set_ylabel("GT points covered by mesh [%]")
    ax.set_title("TSDF+MC reconstruction completeness: GT surface coverage vs tolerance (ROI x[0,5.2]m, GT depth points)")
    ax.legend(fontsize=7, loc="lower right"); ax.set_ylim(0, 102)
    fig.tight_layout(); fig.savefig(fig_dir / "recon_coverage_curves.png", dpi=125); plt.close(fig)
    log("figure recon_coverage_curves.png")

    # ---- Chamfer / F-score bars
    bars = [
        ("GT all in-sample", all_cov_curves["gt_all"]["cam0_all_0_99"]),
        ("GT all vs cam1 GT", all_cov_curves["gt_all"]["cam1_all_0_99"]),
        ("train mesh held-out 50-99", all_cov_curves["gt_train0_49"]["cam0_heldout_50_99"]),
        ("MiDaS+oracle mesh", all_cov_curves["midas_invd_oracle_all"]["cam0_all_0_99"]),
        ("cam1 mesh vs cam0 GT", all_cov_curves["gt_cam1_all"]["cam0_all_0_99"]),
    ]
    x = np.arange(len(bars)); wd = 0.2
    fig, axes = plt.subplots(1, 2, figsize=(13.8, 4.2))
    axes[0].bar(x - wd, [b[1]["gt_to_mesh"]["mean_m"] * 1000 for b in bars], wd, label="GT->mesh mean [mm]", color="#1f77b4")
    axes[0].bar(x, [b[1]["mesh_to_gt"]["mean_m"] * 1000 for b in bars], wd, label="mesh->GT mean [mm]", color="#ff7f0e")
    axes[0].bar(x + wd, [b[1]["chamfer_mean_m"] * 1000 for b in bars], wd, label="Chamfer mean sum [mm]", color="#2ca02c")
    axes[0].set_xticks(x); axes[0].set_xticklabels([b[0] for b in bars], rotation=18, ha="right", fontsize=7)
    axes[0].set_ylabel("mm"); axes[0].set_title("Reconstruction distance to GT depth point cloud"); axes[0].legend(fontsize=7)
    axes[1].bar(x - wd, [b[1]["fscore"]["fscore_20mm"] for b in bars], wd, label="F-score @2cm", color="#9467bd")
    axes[1].bar(x, [b[1]["fscore"]["fscore_50mm"] for b in bars], wd, label="F-score @5cm", color="#8c564b")
    axes[1].set_xticks(x); axes[1].set_xticklabels([b[0] for b in bars], rotation=18, ha="right", fontsize=7)
    axes[1].set_ylim(0, 1.02); axes[1].set_title("F-score (precision=mesh->GT, recall=GT->mesh)"); axes[1].legend(fontsize=7)
    fig.suptitle("Isaac P0 GT-depth TSDF+MC reconstruction vs GT depth points (in-sample unless labelled held-out/cross-camera)", fontsize=10)
    fig.tight_layout(rect=[0, 0, 1, 0.94]); fig.savefig(fig_dir / "recon_chamfer_fscore.png", dpi=125); plt.close(fig)
    log("figure recon_chamfer_fscore.png")

    # ---- per-frame coverage over time
    fig, ax = plt.subplots(figsize=(8.0, 4.0))
    for series, label, col in (
        ("gt_all__vs_cam0_all_0_99", "GT mesh all — in-sample cam0", "#1f77b4"),
        ("gt_train0_49__vs_cam0_heldout_50_99", "train-only mesh — held-out 50-99", "#d62728"),
        ("midas_invd_oracle_all__vs_cam0_all_0_99", "MiDaS+oracle mesh — cam0", "#9467bd"),
        ("gt_all__vs_cam1_all_0_99", "GT mesh all — cross-camera cam1", "#17becf"),
    ):
        rows = per_frame_out.get(series)
        if not rows:
            continue
        fr = [r["frame"] for r in rows]
        ax.plot(fr, [r["cov_20mm"] * 100 for r in rows], "-", color=col, lw=1.2, label=label + " (2 cm)")
        ax.plot(fr, [r["cov_50mm"] * 100 for r in rows], "--", color=col, lw=0.8, alpha=0.6)
    ax.set_xlabel("camera frame (20 Hz, 0..4.95 s)"); ax.set_ylabel("GT points covered [%]  (solid=2cm, dashed=5cm)")
    ax.set_title("Per-frame GT surface coverage of TSDF+MC meshes (ROI); held-out 50-99 has no train observations")
    ax.legend(fontsize=7); ax.set_ylim(0, 102)
    fig.tight_layout(); fig.savefig(fig_dir / "recon_coverage_over_time.png", dpi=125); plt.close(fig)
    log("figure recon_coverage_over_time.png")

    # ---- topology / holes bar
    names = list(results["cases"].keys())
    lab = ["GT all", "GT train 0-49", "MiDaS oracle", "GT cam1"]
    fig, axes = plt.subplots(1, 3, figsize=(13.8, 3.9))
    axes[0].bar(np.arange(len(names)), [results["cases"][n]["topology"]["mod_vertices"] if "mod_vertices" in results["cases"][n]["topology"] else results["cases"][n]["topology"]["vertices"] for n in names], color="#1f77b4")
    axes[0].set_xticks(np.arange(len(names))); axes[0].set_xticklabels(lab, fontsize=8); axes[0].set_title("Vertices")
    for i, n in enumerate(names):
        axes[0].text(i, results["cases"][n]["topology"]["vertices"], str(results["cases"][n]["topology"]["vertices"]), ha="center", va="bottom", fontsize=7)
    axes[1].bar(np.arange(len(names)) - 0.18, [results["cases"][n]["topology"]["boundary_edges"] for n in names], 0.36, label="boundary edges", color="#ff7f0e")
    axes[1].bar(np.arange(len(names)) + 0.18, [results["cases"][n]["topology"]["nonmanifold_edges"] for n in names], 0.36, label="nonmanifold edges", color="#d62728")
    axes[1].set_xticks(np.arange(len(names))); axes[1].set_xticklabels(lab, fontsize=8); axes[1].set_title("Mesh boundary / non-manifold edges (holes & open rims)"); axes[1].legend(fontsize=7)
    axes[2].bar(np.arange(len(names)) - 0.18, [results["cases"][n]["topology"]["n_connected_components"] for n in names], 0.36, label="connected components", color="#2ca02c")
    axes[2].bar(np.arange(len(names)) + 0.18, [results["cases"][n]["topology"]["boundary_edge_length_m"] for n in names], 0.36, label="boundary edge length [m]", color="#9467bd")
    axes[2].set_xticks(np.arange(len(names))); axes[2].set_xticklabels(lab, fontsize=8); axes[2].set_title("Components / boundary length"); axes[2].legend(fontsize=7)
    fig.suptitle("TSDF+MC mesh topology & hole indicators (ROI, max-dim 180, voxel 29.05 mm; boundary includes ROI clipping rims)", fontsize=10)
    fig.tight_layout(rect=[0, 0, 1, 0.93]); fig.savefig(fig_dir / "recon_topology_holes.png", dpi=125); plt.close(fig)
    log("figure recon_topology_holes.png")

    # ---- dense_recon preview contact sheets (engine previews are rolled because the engine's generic up vector is -Y; rotate 90 deg for Z-up display)
    for cname, c in cases.items():
        pv = de / "out" / c["dir"] / "preview"
        files = [pv / f"view_{i}.png" for i in range(4)]
        if not all(f.is_file() for f in files):
            continue
        try:
            font = ImageFont.truetype("arial.ttf", 14)
        except Exception:  # noqa: BLE001
            font = ImageFont.load_default()
        sheet = Image.new("RGB", (2 * 480 + 24, 2 * (360 + 24) + 8), (18, 18, 22))
        dr = ImageDraw.Draw(sheet)
        for i, f in enumerate(files):
            im = Image.open(f).convert("RGB").rotate(-90, expand=True).resize((480, 360), Image.LANCZOS)
            xx = 8 + (i % 2) * 488; yy = 8 + (i // 2) * 384
            sheet.paste(im, (xx, yy + 20))
            dr.text((xx + 4, yy + 2), f"{cname} — preview view {i} (rotated -90° for Z-up display)", fill=(230, 230, 230), font=font)
        sheet.save(fig_dir / f"recon_preview_{cname}.jpg", quality=88)
        log(f"figure recon_preview_{cname}.jpg")

    # ---- top-down XY of GT mesh vs GT points + MiDaS mesh extent
    fig, ax = plt.subplots(figsize=(8.4, 5.0))
    mesh_gt = trimesh.load(str(de / "out" / "recon_gt_all" / "dense_mesh.ply"), process=False)
    v = np.asarray(mesh_gt.vertices)
    gtp = refs["cam0_all_0_99"]["pts"]
    sub = gtp[::8]
    ax.scatter(sub[:, 0], sub[:, 1], s=0.4, c=sub[:, 2], cmap="viridis", alpha=0.25, label="GT depth points (cam0, subsampled)")
    ax.scatter(v[:, 0], v[:, 1], s=1.0, c="#d62728", alpha=0.35, label="GT-depth TSDF mesh vertices")
    if (de / "out" / "recon_midas_invd_oracle_all" / "dense_mesh.ply").is_file():
        vm = np.asarray(trimesh.load(str(de / "out" / "recon_midas_invd_oracle_all" / "dense_mesh.ply"), process=False).vertices)
        ax.scatter(vm[:, 0], vm[:, 1], s=0.6, c="#9467bd", alpha=0.18, label="MiDaS+oracle mesh vertices")
    ax.set_xlim(ROI_MIN[0] - 0.2, ROI_MAX[0] + 0.2); ax.set_ylim(ROI_MIN[1] - 0.2, ROI_MAX[1] + 0.2)
    ax.set_aspect("equal"); ax.set_xlabel("world X [m]"); ax.set_ylabel("world Y [m]")
    ax.set_title("Top-down (XY): GT depth points & TSDF meshes (colour=world Z), ROI crop x[0,5.2] m")
    ax.legend(fontsize=7, markerscale=8, loc="upper right")
    fig.tight_layout(); fig.savefig(fig_dir / "recon_topdown_xy.png", dpi=125); plt.close(fig)
    log("figure recon_topdown_xy.png")

    # ---- projection overlay: project GT-mesh vertices into cam0 frame 0 & 50 where they agree with GT depth
    fig, axes = plt.subplots(2, 2, figsize=(12.8, 7.0))
    for ri, cname in enumerate(("gt_all", "midas_invd_oracle_all")):
        mesh = trimesh.load(str(de / "out" / cases[cname]["dir"] / "dense_mesh.ply"), process=False)
        vv = np.asarray(mesh.vertices)
        for ci, k in enumerate((0, 50)):
            ax = axes[ri, ci]
            img = np.asarray(Image.open(dd / "rgb" / "cam0" / f"{k:06d}.png").convert("RGB"))
            R, t = poses["cam0"][k]
            pc = (vv - t[None, :]) @ R  # world -> camera (Rwc^T)
            z = pc[:, 2]
            uv = np.stack([FX * pc[:, 0] / np.maximum(z, 1e-6) + CX, FY * pc[:, 1] / np.maximum(z, 1e-6) + CY], axis=1)
            ui, vi = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
            inimg = (z > 0.2) & (ui >= 0) & (ui < W) & (vi >= 0) & (vi < H)
            gt = np.load(dd / "depth_gt" / "cam0" / f"{k:06d}.npy")
            idx = np.where(inimg)[0]
            zgt = gt[vi[idx], ui[idx]]
            zsel = z[idx]
            agree = np.isfinite(zgt) & (np.abs(zsel - zgt) < 0.08)
            idx = idx[agree]
            ax.imshow(img, alpha=0.55)
            sc = ax.scatter(uv[idx, 0], uv[idx, 1], s=1.2, c=z[idx], cmap="turbo", vmin=1, vmax=11.5, alpha=0.9)
            ax.set_xlim(0, W); ax.set_ylim(H, 0); ax.axis("off")
            ax.set_title(f"{cname} mesh projected to cam0 frame {k} ({len(idx)} vertices within 8cm of GT depth)", fontsize=8)
            if ci == 1:
                cb = fig.colorbar(sc, ax=ax, fraction=0.04, pad=0.02); cb.set_label("mesh z [m]", fontsize=7)
    fig.suptitle("Mesh-to-image alignment check: GT-depth mesh (top) vs MiDaS+oracle mesh (bottom) over depth-pass RGB", fontsize=10)
    fig.tight_layout(rect=[0, 0, 1, 0.95]); fig.savefig(fig_dir / "recon_projection_overlay.png", dpi=120); plt.close(fig)
    log("figure recon_projection_overlay.png")

    log("DONE")
    # headline print
    for cn, cr in results["cases"].items():
        for rn, ev in cr["evaluations"].items():
            print(f"{cn:24s} vs {rn:20s} GT->mesh mean {ev['gt_to_mesh']['mean_m']*1000:6.2f}mm median {ev['gt_to_mesh']['median_m']*1000:5.2f}mm cov2cm {ev['gt_to_mesh']['cov_20mm']*100:5.1f}% cov5cm {ev['gt_to_mesh']['cov_50mm']*100:5.1f}% | mesh->GT mean {ev['mesh_to_gt']['mean_m']*1000:6.2f}mm cov2cm {ev['mesh_to_gt']['cov_20mm']*100:5.1f}% | F@2cm {ev['fscore']['fscore_20mm']:.3f}")


if __name__ == "__main__":
    main()
