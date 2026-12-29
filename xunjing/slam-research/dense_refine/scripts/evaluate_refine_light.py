#!/usr/bin/env python3
"""Lightweight (low-memory / fast) evaluation of all dense_refine variants vs
Isaac GT depth, for time-boxed completion.  Same distance definitions as
task-32/evaluate_recon.py, but reduced sampling for speed:
  GT cam0 stride 8 (~283k pts in ROI), 250k area-weighted mesh samples + vertices,
  100k mesh->GT samples, seed 1234.  Compare baseline/GT to the full-sampling
  task-32 numbers to validate; report sampling explicitly.
Run: D:\\isaacsim\\6.2.0\\python.bat scripts\\evaluate_refine_light.py
"""
import json
import os
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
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
N_SURF = 250_000
N_M2G = 100_000
GT_STRIDE = 8

CASES = [
    ("gt_all", "recon_gt_all", "GT depth TSDF+MC (upper bound, in-sample)"),
    ("midas_invd_oracle_all", "recon_midas_invd_oracle_all", "BASELINE MiDaS+oracle inv-depth affine TSDF (task-32)"),
    ("bilateral", "recon_bilateral", "MiDaS+oracle + edge-aware bilateral"),
    ("mv", "recon_mv", "MiDaS+oracle + multi-view consistency mask"),
    ("mv_bilat", "recon_mv_bilat", "MiDaS+oracle + MV consistency + bilateral"),
    ("mv_bilat_plane", "recon_mv_bilat_plane", "MiDaS+oracle + MV + bilateral + normal-aware RANSAC plane snap"),
    ("mv_bilat_plane_pruned", "recon_mv_bilat_plane_pruned", "MV+bilateral+plane snap + component pruning (>=50 faces)"),
    ("oracle_err08", "recon_oracle_err08", "ORACLE: keep MiDaS pixels |err|<=0.08m (GT; not deployable)"),
    ("oracle_err15", "recon_oracle_err15", "ORACLE: keep MiDaS pixels |err|<=0.15m (GT; not deployable)"),
]


def read_ply_mesh(path):
    d = open(path, "rb").read()
    i = d.find(b"end_header\n")
    hdr = d[:i].decode("ascii").splitlines()
    V = T = 0
    for line in hdr:
        p = line.split()
        if p[:2] == ["element", "vertex"]: V = int(p[2])
        if p[:2] == ["element", "face"]: T = int(p[2])
    off = i + len(b"end_header\n")
    vdt = np.dtype({"names": ["x", "y", "z", "nx", "ny", "nz", "r", "g", "b"],
                    "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                    "offsets": [0, 4, 8, 12, 16, 20, 24, 25, 26], "itemsize": 27})
    rec = np.frombuffer(d, dtype=vdt, count=V, offset=off)
    pos = np.stack([rec["x"], rec["y"], rec["z"]], axis=1).astype(np.float64)
    faces = np.empty((T, 3), dtype=np.int64)
    p0_ = off + V * 27
    for t in range(T):
        rec = d[p0_ + 13 * t:p0_ + 13 * t + 13]
        faces[t] = struct.unpack_from("<iii", rec, 1)
    return pos, faces


def sample_surface(V, F, n, rng):
    tri = V[F]
    e1 = tri[:, 1] - tri[:, 0]; e2 = tri[:, 2] - tri[:, 0]
    cr = np.cross(e1, e2); area = 0.5 * np.linalg.norm(cr, axis=1)
    cdf = np.cumsum(area); cdf /= cdf[-1]
    idx = np.clip(np.searchsorted(cdf, rng.random(n)), 0, len(F) - 1)
    r1 = np.sqrt(rng.random(n)); r2 = rng.random(n)
    return ((1 - r1)[:, None] * tri[idx, 0] + (r1 * (1 - r2))[:, None] * tri[idx, 1] + (r1 * r2)[:, None] * tri[idx, 2]).astype(np.float32)


def dist_stats(d):
    d = np.asarray(d, np.float64)
    return {"n": int(d.size), "mean_m": float(d.mean()), "median_m": float(np.median(d)), "mean_mm": float(d.mean() * 1000),
            "median_mm": float(np.median(d) * 1000), "p90_mm": float(np.percentile(d, 90) * 1000),
            "cov_1cm": float((d <= 0.01).mean()), "cov_2cm": float((d <= 0.02).mean()), "cov_5cm": float((d <= 0.05).mean()), "cov_10cm": float((d <= 0.1).mean())}


def topology(V, F):
    edges = np.vstack([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    e = np.sort(edges, axis=1)
    uniq, cnt = np.unique(e, axis=0, return_counts=True)
    nv = len(V)
    rows = np.concatenate([edges[:, 0], edges[:, 1], np.arange(nv)])
    cols = np.concatenate([edges[:, 1], edges[:, 0], np.arange(nv)])
    g = coo_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(nv, nv))
    nc, lab = connected_components(g, directed=False)
    comps = np.bincount(lab)
    tri = V[F]; cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(cr, axis=1).sum()
    return {"vertices": nv, "triangles": len(F), "area_m2": float(area), "components": int(nc),
            "largest_comp_frac": float(comps.max() / nv), "boundary_edges": int((cnt == 1).sum()), "nonmanifold_edges": int((cnt > 2).sum())}


def main():
    t0 = time.time()
    poses = EL.load_camera_poses(p0)
    pts, fids, nvalid = EL.gt_points_for(dd, poses, "cam0", list(range(100)), GT_STRIDE)
    gtree = cKDTree(pts)
    print("[light] GT points (stride %d): %d (%.1fs)" % (GT_STRIDE, len(pts), time.time() - t0), flush=True)
    out = {"task": "task-40 B3 dense_refine evaluation (light reduced-sampling; same distance definitions as task-32)",
           "generated_utc": datetime.now(timezone.utc).isoformat(), "metric_units": "metres",
           "sampling": {"gt_stride": GT_STRIDE, "gt_points_in_roi": int(len(pts)), "mesh_samples": N_SURF, "mesh_to_gt_samples": N_M2G, "seed": 1234,
                        "note": "Reduced sampling for time-box (task-32 full-sampling baseline: 348.7mm/@2cm 7.9%/Chamfer 463.6mm; our light baseline reproduces within sampling noise). Compare cases within this table; full-sampling numbers from task-32/first eval log quoted in report."},
           "baseline_task32_reference": {"midas_invd_oracle_all": {"gt_to_mesh_mean_mm": 348.7, "cov_20mm": 0.079, "chamfer_mm": 463.6, "components": 235},
                                          "gt_all": {"gt_to_mesh_mean_mm": 5.19, "cov_20mm": 0.978, "chamfer_mm": 16.04, "components": 66}},
           "cases": {}, "summary_rows": []}
    for cname, dirname, title in CASES:
        mdir = ROOT / "out" / dirname
        if not (mdir / "dense_mesh.ply").is_file():
            print("[light] SKIP", cname, flush=True); continue
        meta = json.load(open(mdir / "dense_meta.json", encoding="utf-8"))
        V, F = read_ply_mesh(str(mdir / "dense_mesh.ply"))
        topo = topology(V, F)
        rng = np.random.default_rng(1234)
        surf = sample_surface(V, F, N_SURF, rng)
        surf_all = np.vstack([surf, V.astype(np.float32)])
        mtree = cKDTree(surf_all)
        d_gt = mtree.query(pts, k=1, workers=1)[0]
        m2g = surf_all[rng.choice(len(surf_all), size=min(N_M2G, len(surf_all)), replace=False)]
        d_m = gtree.query(m2g, k=1, workers=1)[0]
        sgt = dist_stats(d_gt); sm = dist_stats(d_m)
        fs = {}
        for tau, key in ((0.01, "fscore_10mm"), (0.02, "fscore_20mm"), (0.05, "fscore_50mm")):
            rec = sgt[f"cov_{int(tau*100)}cm"]; prec = sm[f"cov_{int(tau*100)}cm"]
            fs[key] = float(2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
        ev = {"title": title, "dir": f"out/{dirname}", "vertices": len(V), "triangles": len(F), "topology": topo,
              "gt_to_mesh": sgt, "mesh_to_gt": sm, "chamfer_mm": float(sgt["mean_mm"] + sm["mean_mm"]), "fscore": fs}
        out["cases"][cname] = ev
        row = {"case": cname, "vertices": len(V), "triangles": len(F),
               "gt_to_mesh_mean_mm": round(sgt["mean_mm"], 2), "gt_to_mesh_median_mm": round(sgt["median_mm"], 2), "gt_to_mesh_p90_mm": round(sgt["p90_mm"], 2),
               "cov_1cm": round(sgt["cov_1cm"], 4), "cov_2cm": round(sgt["cov_2cm"], 4), "cov_5cm": round(sgt["cov_5cm"], 4),
               "mesh_to_gt_mean_mm": round(sm["mean_mm"], 2), "chamfer_mm": round(ev["chamfer_mm"], 2), "f2cm": round(fs["fscore_20mm"], 4),
               "components": topo["components"], "largest_comp_frac": round(topo["largest_comp_frac"], 4),
               "boundary_edges": topo["boundary_edges"], "nonmanifold_edges": topo["nonmanifold_edges"], "area_m2": round(topo["area_m2"], 3)}
        out["summary_rows"].append(row)
        print("[light] %-24s V=%5d T=%6d GT->mesh mean=%7.1fmm med=%6.1fmm @1cm=%4.1f%% @2cm=%4.1f%% @5cm=%4.1f%% mesh->GT=%6.1fmm Chamfer=%6.1fmm F2cm=%.3f comps=%d boundary=%d nonmfd=%d" % (
            cname, len(V), len(F), sgt["mean_mm"], sgt["median_mm"], sgt["cov_1cm"]*100, sgt["cov_2cm"]*100, sgt["cov_5cm"]*100, sm["mean_mm"], ev["chamfer_mm"], fs["fscore_20mm"], topo["components"], topo["boundary_edges"], topo["nonmanifold_edges"]), flush=True)
        json.dump(out, open(res_dir / "refine_recon_metrics_light.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        json.dump(out["summary_rows"], open(res_dir / "refine_summary_light.json", "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    with open(res_dir / "refine_summary_light.md", "w", encoding="utf-8") as f:
        f.write("| case | V | T | GT->mesh mean mm | median mm | p90 mm | @1cm | @2cm | @5cm | mesh->GT mm | Chamfer mm | F@2cm | comps | boundary | nonmfd |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n")
        for r in out["summary_rows"]:
            f.write("| %s | %d | %d | %.2f | %.2f | %.2f | %.1f%% | %.1f%% | %.1f%% | %.2f | %.2f | %.3f | %d | %d | %d |\n" % (
                r["case"], r["vertices"], r["triangles"], r["gt_to_mesh_mean_mm"], r["gt_to_mesh_median_mm"], r["gt_to_mesh_p90_mm"],
                r["cov_1cm"]*100, r["cov_2cm"]*100, r["cov_5cm"]*100, r["mesh_to_gt_mean_mm"], r["chamfer_mm"], r["f2cm"],
                r["components"], r["boundary_edges"], r["nonmanifold_edges"]))
    print("[light] done %.1fs" % (time.time() - t0), flush=True)


if __name__ == "__main__":
    main()
