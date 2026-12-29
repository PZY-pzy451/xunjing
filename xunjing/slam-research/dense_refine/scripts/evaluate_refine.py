#!/usr/bin/env python3
"""task-40 B3 evaluation: refined MiDaS TSDF meshes vs Isaac P0 GT depth.

Run with Isaac Python (numpy 2.3 + scipy 1.17 + trimesh 4.11 + cv2 4.14):
  D:\\isaacsim\\6.2.0\\python.bat scripts\\evaluate_refine.py

Definitions follow dense_eval_isaac/scripts/evaluate_recon.py exactly
(same GT reference: cam0 stride 4, ROI x[0,5.2] y[-2.45,2.45] z[0,2.88],
1.2M area-weighted mesh samples + vertices, 400k mesh->GT samples, seed 1234)
so numbers are directly comparable to task-32:
  baseline MiDaS+oracle: GT->mesh mean 348.7 mm, @2cm 7.9%, Chamfer 463.6 mm
  GT-depth upper bound  : GT->mesh mean 5.19 mm, @2cm 97.8%, Chamfer 16.04 mm
"""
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
import eval_lib as EL  # noqa: E402

RESEARCH = ROOT.parent
p0 = RESEARCH / "isaac_sim" / "out" / "warehouse_smoke_01"
dd = RESEARCH / "isaac_sim" / "out" / "warehouse_smoke_01_depth"
res_dir = ROOT / "results"
res_dir.mkdir(exist_ok=True)

N_SURF = 1_200_000
N_M2G = 400_000

CASES = [
    ("gt_all", "recon_gt_all", "GT depth TSDF+MC (task-32 upper bound, in-sample)"),
    ("midas_invd_oracle_all", "recon_midas_invd_oracle_all", "BASELINE MiDaS+oracle per-frame inv-depth affine TSDF (task-32)"),
    ("bilateral", "recon_bilateral", "MiDaS+oracle + RGB/depth edge-aware bilateral filter"),
    ("mv", "recon_mv", "MiDaS+oracle + multi-view consistency mask only (no GT)"),
    ("mv_bilat", "recon_mv_bilat", "MiDaS+oracle + MV consistency + bilateral"),
    ("mv_bilat_plane", "recon_mv_bilat_plane", "MiDaS+oracle + MV + bilateral + normal-aware RANSAC plane snap"),
    ("mv_bilat_plane_pruned", "recon_mv_bilat_plane_pruned", "MV+bilateral+plane snap + connected-component floater pruning (>=50 faces)"),
    ("oracle_err08", "recon_oracle_err08", "ORACLE upper bound: keep pixels |d_midas-d_gt|<=0.08 m (GT used; not deployable)"),
    ("oracle_err15", "recon_oracle_err15", "ORACLE upper bound: keep pixels |d_midas-d_gt|<=0.15 m (GT used; not deployable)"),
]


def main():
    t0 = time.time()
    poses = EL.load_camera_poses(p0)
    print("[eval] building GT cam0 reference ...", flush=True)
    pts, fids, nvalid = EL.gt_points_for(dd, poses, "cam0", list(range(100)), EL.STRIDE)
    gtree = cKDTree(pts)
    print(f"[eval] GT points in ROI: {len(pts)}", flush=True)

    out = {"task": "task-40 B3 dense_refine evaluation", "generated_utc": datetime.now(timezone.utc).isoformat(),
           "root": str(ROOT), "metric_units": "metres",
           "definitions": {"gt_to_mesh": "nearest GT point -> mesh surface samples (completeness/coverage; lower better)",
                           "mesh_to_gt": "nearest mesh surface sample -> GT points (accuracy/floaters; lower better)",
                           "chamfer": "mean(GT->mesh) + mean(mesh->GT)",
                           "sampling": f"GT stride {EL.STRIDE}; mesh {N_SURF} area-weighted samples + vertices; mesh->GT {N_M2G} samples; seed 1234; same as task-32"},
           "baseline_task32_reference": {"midas_invd_oracle_all": {"gt_to_mesh_mean_mm": 348.7, "cov_20mm": 0.079, "chamfer_mm": 463.6, "components": 235},
                                          "gt_all": {"gt_to_mesh_mean_mm": 5.19, "cov_20mm": 0.978, "chamfer_mm": 16.04, "components": 66}},
           "cases": {}}
    rows = []
    for cname, dirname, title in CASES:
        mdir = ROOT / "out" / dirname
        if not (mdir / "dense_mesh.ply").is_file():
            print("[eval] SKIP missing", cname, mdir, flush=True)
            continue
        meta = json.load(open(mdir / "dense_meta.json", encoding="utf-8"))
        mesh = trimesh.load(str(mdir / "dense_mesh.ply"), process=False)
        topo = EL.mesh_topology(mesh)
        surf, _ = trimesh.sample.sample_surface(mesh, N_SURF)
        surf = np.vstack([surf, mesh.vertices]).astype(np.float32)
        mtree = cKDTree(surf)
        rng = np.random.default_rng(1234)
        m2g = surf[rng.choice(len(surf), size=min(N_M2G, len(surf)), replace=False)]
        d_gt = np.empty(len(pts), dtype=np.float32)
        CH = 500_000
        for st in range(0, len(pts), CH):
            d_gt[st:st + CH] = mtree.query(pts[st:st + CH], k=1, workers=-1)[0]
        d_m = gtree.query(m2g, k=1, workers=-1)[0]
        sgt = EL.dist_stats(d_gt)
        sm = EL.dist_stats(d_m)
        fs = {}
        for tau in (0.01, 0.02, 0.05):
            rec = sgt[f"cov_{int(tau*1000)}mm"]; prec = sm[f"cov_{int(tau*1000)}mm"]
            fs[f"fscore_{int(tau*1000)}mm"] = float(2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        per_frame = []
        for k in range(100):
            m = fids == k
            if not m.any():
                continue
            dd_ = d_gt[m]
            per_frame.append({"frame": k, "n": int(m.sum()), "mean_mm": float(dd_.mean() * 1000),
                              "cov_20mm": float((dd_ <= 0.02).mean())})
        ev = {"title": title, "dir": f"out/{dirname}", "vertices": int(len(mesh.vertices)), "triangles": int(len(mesh.faces)),
              "topology": topo, "gt_to_mesh": sgt, "mesh_to_gt": sm,
              "chamfer_mean_m": float(sgt["mean_m"] + sm["mean_m"]),
              "chamfer_mm": float((sgt["mean_m"] + sm["mean_m"]) * 1000),
              "fscore": fs,
              "per_frame_cov20_mean": float(np.mean([p["cov_20mm"] for p in per_frame])) if per_frame else None,
              "per_frame": per_frame}
        out["cases"][cname] = ev
        rows.append({"case": cname, "vertices": ev["vertices"], "triangles": ev["triangles"],
                     "gt_to_mesh_mean_mm": round(sgt["mean_m"] * 1000, 2), "gt_to_mesh_median_mm": round(sgt["median_m"] * 1000, 2),
                     "gt_to_mesh_p90_mm": round(sgt["p90_m"] * 1000, 2),
                     "cov_1cm": round(sgt["cov_10mm"], 4), "cov_2cm": round(sgt["cov_20mm"], 4), "cov_5cm": round(sgt["cov_50mm"], 4),
                     "mesh_to_gt_mean_mm": round(sm["mean_m"] * 1000, 2), "mesh_to_gt_med_mm": round(sm["median_m"] * 1000, 2),
                     "chamfer_mm": round(ev["chamfer_mm"], 2), "f2cm": round(fs["fscore_20mm"], 4),
                     "components": topo["n_connected_components"], "largest_comp_frac": round(topo["largest_component_vertex_frac"], 4),
                     "boundary_edges": topo["boundary_edges"], "nonmanifold_edges": topo["nonmanifold_edges"],
                     "area_m2": round(topo["area_m2"], 3)})
        print(f"[eval] {cname}: V={ev['vertices']} T={ev['triangles']} GT->mesh mean={sgt['mean_m']*1000:.1f}mm med={sgt['median_m']*1000:.1f}mm @2cm={sgt['cov_20mm']*100:.1f}% @5cm={sgt['cov_50mm']*100:.1f}% mesh->GT={sm['mean_m']*1000:.1f}mm Chamfer={ev['chamfer_mm']:.1f}mm comps={topo['n_connected_components']} ({time.time()-t0:.1f}s)", flush=True)
    out["summary_rows"] = rows
    json.dump(out, open(res_dir / "refine_recon_metrics.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    json.dump(rows, open(res_dir / "refine_summary.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    # compact markdown table
    with open(res_dir / "refine_summary.md", "w", encoding="utf-8") as f:
        f.write("| case | V | T | GT->mesh mean mm | median mm | p90 mm | @1cm | @2cm | @5cm | mesh->GT mm | Chamfer mm | F@2cm | comps | boundary |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n")
        for r in rows:
            f.write("| %s | %d | %d | %.2f | %.2f | %.2f | %.1f%% | %.1f%% | %.1f%% | %.2f | %.2f | %.3f | %d | %d |\n" % (
                r["case"], r["vertices"], r["triangles"], r["gt_to_mesh_mean_mm"], r["gt_to_mesh_median_mm"], r["gt_to_mesh_p90_mm"],
                r["cov_1cm"] * 100, r["cov_2cm"] * 100, r["cov_5cm"] * 100, r["mesh_to_gt_mean_mm"], r["chamfer_mm"], r["f2cm"],
                r["components"], r["boundary_edges"]))
    print("[eval] wrote", res_dir / "refine_recon_metrics.json", "elapsed %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
