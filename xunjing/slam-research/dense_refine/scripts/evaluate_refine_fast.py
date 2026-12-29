#!/usr/bin/env python3
"""Fast re-evaluation of dense_refine variants vs Isaac GT depth (same definitions
as evaluate_refine.py / task-32 evaluate_recon.py, but sampling is implemented
with numpy instead of trimesh.sample.sample_surface -> ~10-20x faster).

Definitions: GT cam0 stride 4 in ROI; 1.2M area-weighted mesh samples + all mesh
vertices; 400k mesh->GT samples; seed 1234; cKDTree nearest distances; same
TAUS [5,10,20,30,50,100] mm.  Sanity: baseline/gt should reproduce task-32.
"""
import gc
import json
import os
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve()
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent))
import eval_lib as EL

RESEARCH = ROOT.parent
p0 = RESEARCH / "isaac_sim" / "out" / "warehouse_smoke_01"
dd = RESEARCH / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
res_dir = ROOT / "results"
res_dir.mkdir(exist_ok=True)
N_SURF = 1_200_000
N_M2G = 400_000

CASES = [
    ("gt_all", "recon_gt_all", "GT depth TSDF+MC (upper bound, in-sample)"),
    ("midas_invd_oracle_all", "recon_midas_invd_oracle_all", "BASELINE MiDaS+oracle per-frame inv-depth affine TSDF (task-32)"),
    ("bilateral", "recon_bilateral", "MiDaS+oracle + RGB/depth edge-aware bilateral filter"),
    ("mv", "recon_mv", "MiDaS+oracle + multi-view consistency mask only (no GT)"),
    ("mv_bilat", "recon_mv_bilat", "MiDaS+oracle + MV consistency + bilateral"),
    ("mv_bilat_plane", "recon_mv_bilat_plane", "MiDaS+oracle + MV + bilateral + normal-aware RANSAC plane snap"),
    ("mv_bilat_plane_pruned", "recon_mv_bilat_plane_pruned", "MV+bilateral+plane snap + connected-component floater pruning (>=50 faces)"),
    ("oracle_err08", "recon_oracle_err08", "ORACLE upper bound: keep pixels |d_midas-d_gt|<=0.08 m (GT used; not deployable)"),
    ("oracle_err15", "recon_oracle_err15", "ORACLE upper bound: keep pixels |d_midas-d_gt|<=0.15 m (GT used; not deployable)"),
]


def sample_surface_fast(mesh, n, rng):
    V = np.asarray(mesh.vertices, dtype=np.float64)
    F = np.asarray(mesh.faces, dtype=np.int64)
    tri = V[F]
    e1 = tri[:, 1] - tri[:, 0]
    e2 = tri[:, 2] - tri[:, 0]
    cr = np.cross(e1, e2)
    area = 0.5 * np.linalg.norm(cr, axis=1)
    cdf = np.cumsum(area)
    cdf /= cdf[-1]
    idx = np.searchsorted(cdf, rng.random(n))
    idx = np.clip(idx, 0, len(F) - 1)
    r1 = np.sqrt(rng.random(n)); r2 = rng.random(n)
    A = tri[idx, 0]; B = tri[idx, 1]; C = tri[idx, 2]
    pts = (1 - r1)[:, None] * A + (r1 * (1 - r2))[:, None] * B + (r1 * r2)[:, None] * C
    return pts.astype(np.float32)


def main():
    t0 = time.time()
    poses = EL.load_camera_poses(p0)
    pts, fids, nvalid = EL.gt_points_for(dd, poses, "cam0", list(range(100)), EL.STRIDE)
    gtree = cKDTree(pts)
    print(f"[fast] GT points {len(pts)} ({time.time()-t0:.1f}s)", flush=True)
    out = {"task": "task-40 B3 dense_refine evaluation (fast numpy surface sampling; same definitions as task-32)",
           "generated_utc": datetime.now(timezone.utc).isoformat(),
           "metric_units": "metres", "definitions": {
               "gt_to_mesh": "nearest GT point -> mesh surface samples (1.2M area-weighted + vertices; completeness/coverage; lower better)",
               "mesh_to_gt": "nearest mesh surface sample -> GT point cloud (400k samples; accuracy/floaters; lower better)",
               "chamfer": "mean(GT->mesh)+mean(mesh->GT)",
               "sampling": "GT cam0 stride 4 in ROI; mesh 1.2M area-weighted samples + vertices; mesh->GT 400k; seed 1234; same as task-32/recon_metrics (surface sampling implementation numpy, statistically equivalent)"},
           "baseline_task32_reference": {"midas_invd_oracle_all": {"gt_to_mesh_mean_mm": 348.7, "cov_20mm": 0.079, "chamfer_mm": 463.6, "components": 235},
                                          "gt_all": {"gt_to_mesh_mean_mm": 5.19, "cov_20mm": 0.978, "chamfer_mm": 16.04, "components": 66}},
           "cases": {}, "summary_rows": []}
    for cname, dirname, title in CASES:
        mdir = ROOT / "out" / dirname
        if not (mdir / "dense_mesh.ply").is_file():
            print("[fast] SKIP missing", cname, flush=True); continue
        meta = json.load(open(mdir / "dense_meta.json", encoding="utf-8"))
        mesh = trimesh.load(str(mdir / "dense_mesh.ply"), process=False)
        topo = EL.mesh_topology(mesh)
        rng = np.random.default_rng(1234)
        surf = sample_surface_fast(mesh, N_SURF, rng)
        surf = np.vstack([surf, np.asarray(mesh.vertices, dtype=np.float32)])
        mtree = cKDTree(surf)
        m2g = surf[rng.choice(len(surf), size=min(N_M2G, len(surf)), replace=False)]
        d_gt = np.empty(len(pts), dtype=np.float32)
        CH = 500_000
        for st in range(0, len(pts), CH):
            d_gt[st:st + CH] = mtree.query(pts[st:st + CH], k=1, workers=-1)[0]
        d_m = gtree.query(m2g, k=1, workers=-1)[0]
        sgt = EL.dist_stats(d_gt); sm = EL.dist_stats(d_m)
        fs = {}
        for tau in (0.01, 0.02, 0.05):
            rec = sgt[f"cov_{int(tau*1000)}mm"]; prec = sm[f"cov_{int(tau*1000)}mm"]
            fs[f"fscore_{int(tau*1000)}mm"] = float(2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        per_frame = []
        for k in range(100):
            m = fids == k
            if m.any():
                dd_ = d_gt[m]
                per_frame.append({"frame": k, "n": int(m.sum()), "mean_mm": float(dd_.mean() * 1000), "cov_20mm": float((dd_ <= 0.02).mean())})
        ev = {"title": title, "dir": f"out/{dirname}", "vertices": int(len(mesh.vertices)), "triangles": int(len(mesh.faces)),
              "topology": topo, "gt_to_mesh": sgt, "mesh_to_gt": sm,
              "chamfer_mean_m": float(sgt["mean_m"] + sm["mean_m"]), "chamfer_mm": float((sgt["mean_m"] + sm["mean_m"]) * 1000),
              "fscore": fs, "per_frame_cov20_mean": float(np.mean([p["cov_20mm"] for p in per_frame])) if per_frame else None,
              "per_frame": per_frame}
        out["cases"][cname] = ev
        row = {"case": cname, "vertices": ev["vertices"], "triangles": ev["triangles"],
               "gt_to_mesh_mean_mm": round(sgt["mean_m"] * 1000, 2), "gt_to_mesh_median_mm": round(sgt["median_m"] * 1000, 2),
               "gt_to_mesh_p90_mm": round(sgt["p90_m"] * 1000, 2),
               "cov_1cm": round(sgt["cov_10mm"], 4), "cov_2cm": round(sgt["cov_20mm"], 4), "cov_5cm": round(sgt["cov_50mm"], 4),
               "mesh_to_gt_mean_mm": round(sm["mean_m"] * 1000, 2), "mesh_to_gt_med_mm": round(sm["median_m"] * 1000, 2),
               "chamfer_mm": round(ev["chamfer_mm"], 2), "f2cm": round(fs["fscore_20mm"], 4),
               "components": topo["n_connected_components"], "largest_comp_frac": round(topo["largest_component_vertex_frac"], 4),
               "boundary_edges": topo["boundary_edges"], "nonmanifold_edges": topo["nonmanifold_edges"], "area_m2": round(topo["area_m2"], 3)}
        out["summary_rows"].append(row)
        print(f"[fast] {cname}: V={ev['vertices']} T={ev['triangles']} GT->mesh mean={sgt['mean_m']*1000:.1f}mm med={sgt['median_m']*1000:.1f}mm @1cm={sgt['cov_10mm']*100:.1f}% @2cm={sgt['cov_20mm']*100:.1f}% @5cm={sgt['cov_50mm']*100:.1f}% mesh->GT={sm['mean_m']*1000:.1f}mm Chamfer={ev['chamfer_mm']:.1f}mm comps={topo['n_connected_components']} ({time.time()-t0:.1f}s)", flush=True)
        json.dump(out, open(res_dir / "refine_recon_metrics.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        json.dump(out["summary_rows"], open(res_dir / "refine_summary.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        del mesh, surf, mtree, m2g, d_gt, d_m
        gc.collect()
    with open(res_dir / "refine_summary.md", "w", encoding="utf-8") as f:
        f.write("| case | V | T | GT->mesh mean mm | median mm | p90 mm | @1cm | @2cm | @5cm | mesh->GT mm | Chamfer mm | F@2cm | comps | boundary | nonmanifold |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n")
        for r in out["summary_rows"]:
            f.write("| %s | %d | %d | %.2f | %.2f | %.2f | %.1f%% | %.1f%% | %.1f%% | %.2f | %.2f | %.3f | %d | %d | %d |\n" % (
                r["case"], r["vertices"], r["triangles"], r["gt_to_mesh_mean_mm"], r["gt_to_mesh_median_mm"], r["gt_to_mesh_p90_mm"],
                r["cov_1cm"] * 100, r["cov_2cm"] * 100, r["cov_5cm"] * 100, r["mesh_to_gt_mean_mm"], r["chamfer_mm"], r["f2cm"],
                r["components"], r["boundary_edges"], r["nonmanifold_edges"]))
    print("[fast] done %.1fs; wrote %s" % (time.time() - t0, res_dir / "refine_recon_metrics.json"), flush=True)


if __name__ == "__main__":
    main()
