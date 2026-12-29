#!/usr/bin/env python3
"""Collect measured dense_recon numbers into benchmark.json."""
import json
import os
import platform
import re
import subprocess
import sys
from datetime import datetime, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def run(cmd):
    try:
        return subprocess.check_output(cmd, stderr=subprocess.STDOUT, timeout=10).decode("utf-8", "ignore").strip()
    except Exception as e:
        return "unavailable: %s" % e


def main():
    meta = json.load(open(os.path.join(ROOT, "out", "dense_meta.json"), encoding="utf-8"))
    al = json.load(open(os.path.join(ROOT, "out", "depth_alignment.json"), encoding="utf-8"))
    selftest = {}
    rep = os.path.join(ROOT, "out_selftest", "selftest_report.txt")
    if os.path.exists(rep):
        txt = open(rep, encoding="utf-8").read()
        for k, v in re.findall(r"(\w+)=([-+0-9.eE]+)", txt):
            try:
                selftest[k] = float(v) if ("." in v or "e" in v.lower()) else int(v)
            except ValueError:
                selftest[k] = v
    log = os.path.join(ROOT, "build", "dense_selftest.log")
    if os.path.exists(log):
        m = re.search(r"PASS=(\d+)\s+FAIL=(\d+)", open(log, encoding="utf-8", errors="ignore").read())
        if m:
            selftest["checks_pass"] = int(m.group(1)); selftest["checks_fail"] = int(m.group(2))
    sparse = 780
    bench = {
        "schema": "xunjing.dense_recon.benchmark.v1",
        "created_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "host": {
            "platform": platform.platform(),
            "python": platform.python_version(),
            "opencv_python": run(["python3", "-c", "import cv2;print(cv2.__version__)"]),
            "gxx": run(["g++", "--version"]).splitlines()[0] if run(["g++", "--version"]) else "unknown",
            "note": "single host WSL2, 2 vCPU; timings are host-only and NOT Android performance",
        },
        "real_run": {
            "asset_id": meta.get("asset_id"),
            "source_map": al.get("source_map"),
            "map_poses": 113,
            "map_points_sparse": sparse,
            "frames_in_map": "7..119",
            "keyframes_used": meta["keyframes_used"],
            "frame_ids_first_last": [meta["frame_ids"][0], meta["frame_ids"][-1]],
            "depth_dir": al.get("depth_dir"),
            "depth_kind": al.get("depth_kind"),
            "global_alignment_model": al.get("global_model"),
            "alignment_summary": al.get("alignment_summary"),
            "roi": al.get("roi", {}),
            "voxel_size_units": meta["voxel_size_units"],
            "truncation_units": meta["truncation_units"],
            "grid_dims": [meta["grid"]["nx"], meta["grid"]["ny"], meta["grid"]["nz"]],
            "total_voxels": meta["tsdf_stats"]["total_voxels"],
            "observed_voxels": meta["tsdf_stats"]["observed_voxels"],
            "observed_fraction": meta["tsdf_stats"]["observed_fraction"],
            "sign_change_cells": meta["counts"]["sign_change_cells"],
            "vertices": meta["counts"]["vertices"],
            "triangles": meta["counts"]["triangles"],
            "point_cloud_points": meta["counts"]["point_cloud_points"],
            "sparse_to_dense_vertex_ratio": meta["counts"]["vertices"] / float(sparse),
            "sparse_to_dense_triangle_ratio": meta["counts"]["triangles"] / float(sparse),
            "bounds_min": meta["bounds_min"],
            "bounds_max": meta["bounds_max"],
            "boundary_edges_one_sided": meta["manifold"]["boundary_edges"],
            "nonmanifold_edges": meta["manifold"]["nonmanifold_edges"],
            "depth_pixels_valid_fraction": meta["tsdf_stats"]["depth_pixels_valid_fraction"],
            "timings_ms": meta["timings_ms"],
            "memory_estimate_mb": meta["memory_estimate_mb"],
            "file_sizes_bytes": {k: v["bytes"] for k, v in meta.get("files_detail", {}).items() if k in
                                 ["dense_mesh.ply", "dense_points.ply", "dense_mesh.obj", "dense.xmesh"]},
            "verification": {k: v.get("ok") for k, v in meta.get("verification", {}).items()},
        },
        "synthetic_selftest": selftest,
        "limits": [
            "real timings single host WSL2; not measured on Android",
            "depth is monocular relative depth aligned per-frame to sparse VO map points; no GT depth, no metric scale",
            "real mesh quality not metrically evaluated; holes/noise/floaters expected",
            "boundary edges are expected for a one-sided surface capture; nonmanifold_edges=0 is the topology check",
        ],
    }
    # Also include depth-model provenance text from dense_depth meta if available (read-only)
    dd = os.path.join(os.path.dirname(ROOT), "dense_depth")
    provenance = []
    for pat in ["out/euroc120/*/meta.json", "out/euroc120/meta.json", "out/*/meta.json"]:
        import glob
        for f in glob.glob(os.path.join(dd, pat)):
            try:
                j = json.load(open(f, encoding="utf-8"))
                provenance.append({"file": os.path.relpath(f, ROOT), "meta_excerpt": {k: j.get(k) for k in
                                   ["model", "model_name", "model_sha256", "license", "output_semantics", "preprocess",
                                    "input_size", "frames", "timing"] if k in j}})
            except Exception:
                pass
    if provenance:
        bench["depth_provenance_read_from_dense_depth"] = provenance
    out = os.path.join(ROOT, "benchmark.json")
    json.dump(bench, open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print("[benchmark] wrote", out)


if __name__ == "__main__":
    main()
