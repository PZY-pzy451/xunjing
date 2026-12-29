#!/usr/bin/env python3
"""Assemble compact labels, benchmark.json, verification, android_ready/ copy + SHA256SUMS."""
import hashlib
import json
import os
import shutil
import struct
from collections import Counter
from datetime import datetime, timezone

import numpy as np

DS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(DS)
OUT = os.path.join(DS, "out")
AR = os.path.join(DS, "android_ready")
SRC_MESH = os.path.join(RESEARCH, "dense_recon", "out", "dense.xmesh")


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def info(rel, base=DS):
    p = os.path.join(base, rel)
    return {"path": rel.replace(os.sep, "/"), "bytes": os.path.getsize(p), "sha256": sha(p)}


def read_xmesh_parts(p):
    b = open(p, "rb").read()
    magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0)
    po, no, co, io, flags = struct.unpack_from("<5I", b, 44)
    return {"V": V, "T": T, "bmin": struct.unpack_from("<3f", b, 20), "bmax": struct.unpack_from("<3f", b, 32),
            "pos": b[po:po + V * 12], "nrm": b[no:no + V * 3], "col": b[co:co + V * 4], "idx": b[io:io + T * 12], "bytes": len(b)}


def main():
    os.makedirs(AR, exist_ok=True)
    labels = json.load(open(os.path.join(OUT, "dense_semantic_labels.json"), encoding="utf-8"))
    metrics = json.load(open(os.path.join(OUT, "metrics.json"), encoding="utf-8"))
    hybrid = json.load(open(os.path.join(DS, "work", "detections", "hybrid_detections.json"), encoding="utf-8"))
    lab = np.array(labels["vertices_compact"]["class_id"], dtype=np.uint16)
    dyn = np.array(labels["vertices_compact"]["dynamic"], dtype=np.uint8)
    hist = {h["id"]: h for h in labels["histogram"]}
    label_tbl = {l["id"]: l for l in labels["labels"]}

    # compact labels (table + histogram + counts only; no per-vertex arrays)
    compact = {
        "schema": "xunjing.dense_semantic.labels_compact/1", "asset_id": labels["asset_id"], "vertices": labels["vertices"], "triangles": labels["triangles"],
        "label_id_scheme": labels["label_id_scheme"], "labels": labels["labels"], "histogram": labels["histogram"],
        "detection": {"providers": hybrid["providers"], "raw_counts": hybrid["raw_counts_by_provider_class"], "accepted_counts": hybrid["accepted_counts_by_canonical_class"],
                      "rejected_counts": hybrid["rejected_counts_by_provider_class"], "frames_total": hybrid["frames"], "mesh_label_policy": hybrid["mesh_label_policy"]},
        "coverage": metrics["coverage"], "dynamic": {k: metrics["dynamic"][k] for k in ["dynamic_vertices", "dynamic_pct", "dynamic_triangles", "dynamic_triangles_pct", "static_vertices", "static_triangles", "removed_triangles_any_dynamic", "removed_triangles_all_dynamic", "boundary_edge_delta"]},
        "structure_rule": metrics["structure_rule"], "caveats": metrics["limitations"],
    }
    json.dump(compact, open(os.path.join(OUT, "dense_semantic_labels_compact.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # verification: geometry identical for semantic / overlay vs original; dynamic removal consistent
    orig = read_xmesh_parts(SRC_MESH)
    sem = read_xmesh_parts(os.path.join(OUT, "dense_semantic.xmesh"))
    ovl = read_xmesh_parts(os.path.join(OUT, "dense_semantic_overlay.xmesh"))
    rem = read_xmesh_parts(os.path.join(OUT, "dense_dynamic_removed.xmesh"))
    ver = {
        "original_mesh": {"file": "dense_recon/out/dense.xmesh", **info("dense_recon/out/dense.xmesh", RESEARCH), "V": orig["V"], "T": orig["T"]},
        "semantic_xmesh": {"V": sem["V"], "T": sem["T"], "bytes": sem["bytes"], "positions_identical_to_original": sem["pos"] == orig["pos"], "normals_identical": sem["nrm"] == orig["nrm"], "indices_identical": sem["idx"] == orig["idx"], "bounds_identical": sem["bmin"] == orig["bmin"] and sem["bmax"] == orig["bmax"], "colors_changed": sem["col"] != orig["col"], "unique_colors": int(len(set(sem["col"][i:i + 4] for i in range(0, len(sem["col"]), 4))))},
        "overlay_xmesh": {"V": ovl["V"], "T": ovl["T"], "bytes": ovl["bytes"], "positions_identical_to_original": ovl["pos"] == orig["pos"], "normals_identical": ovl["nrm"] == orig["nrm"], "indices_identical": ovl["idx"] == orig["idx"], "colors_changed": ovl["col"] != orig["col"], "unique_colors": int(len(set(ovl["col"][i:i + 4] for i in range(0, len(ovl["col"]), 4))))},
        "dynamic_removed_xmesh": {"V": rem["V"], "T": rem["T"], "bytes": rem["bytes"], "matches_metrics": rem["V"] == metrics["dynamic"]["static_vertices"] and rem["T"] == metrics["dynamic"]["static_triangles"]},
        "xlabels": {"bytes": os.path.getsize(os.path.join(OUT, "dense_semantic.xlabels")), "expected_bytes": 32 + 4 * labels["vertices"], "dynamic_sum": int(dyn.sum()), "dynamic_matches_labels": int(dyn.sum()) == labels["dynamic"]["vertices"], "unique_labels": {str(k): int(v) for k, v in sorted(Counter(lab.tolist()).items())}, "histogram_matches": all(hist[int(k)]["vertices"] == int(v) for k, v in Counter(lab.tolist()).items())},
    }
    # verify xlabels binary equals json arrays
    b = open(os.path.join(OUT, "dense_semantic.xlabels"), "rb").read()
    magic, ver_, hb, V, lo, do, co, flags = struct.unpack_from("<4s7I", b, 0)
    lab_b = np.frombuffer(b, dtype="<u2", count=V, offset=lo); dyn_b = np.frombuffer(b, dtype=np.uint8, count=V, offset=do); conf_b = np.frombuffer(b, dtype=np.uint8, count=V, offset=co)
    ver["xlabels"].update({"magic": magic.decode(), "version": ver_, "header_bytes": hb, "V": V, "binary_labels_match_json": bool(np.array_equal(lab_b, lab)), "binary_dynamic_match_json": bool(np.array_equal(dyn_b, dyn)), "conf_positive_vertices": int((conf_b > 0).sum())})

    # benchmark
    files_for_hash = ["out/dense_semantic.xlabels", "out/dense_semantic.xmesh", "out/dense_semantic_overlay.xmesh", "out/dense_semantic_mesh.ply", "out/dense_semantic_points.ply",
                      "out/dense_dynamic_removed.xmesh", "out/dense_dynamic_removed.ply", "out/dense_dynamic_removed_points.ply", "out/dense_dynamic_only.ply",
                      "out/dense_semantic_labels.json", "out/dense_semantic_labels_compact.json", "out/dense_dynamic_removed_labels.json", "out/metrics.json",
                      "out/preview/semantic_views.png", "out/preview/original_vs_semantic.png", "out/preview/dynamic_removed_views.png", "out/preview/semantic_histogram.png", "out/preview/keyframes_projection.jpg",
                      "work/detections/hybrid_detections.json", "work/detections/coco320.json", "work/detections/oiv7320_new.json",
                      "scripts/run_dense_semantic.py", "scripts/render_previews.py", "scripts/assemble_outputs.py",
                      "README.md", "REPORT.md", "INTEGRATION.md", "out/preview/mesh_geometry_views.png"]
    bench = {
        "schema": "xunjing.dense_semantic.benchmark/1", "task": "task-33 C: dense mesh semantic labelling + structure heuristic + dynamic person removal",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "summary": {
            "headline": "Real hybrid detection + multi-view depth-consistent vertex voting on the v4 EuRoC dense mesh labels Person only (2,531 V = 6.02%, 53 frames); geometric structure heuristic adds floor/wall/ceiling (57.37%); 36.61% unlabeled. Dynamic Person removal drops 2,531 V / 5,070 T -> static mesh 39,476 V / 65,665 T (no inpainting; boundary net unchanged, components 1,012->991).",
            "object_semantic_vertices": 2531, "object_semantic_pct": 6.023, "structure_heuristic_vertices": 24108, "structure_heuristic_pct": 57.366,
            "unlabeled_vertices": 15386, "unlabeled_pct": 36.612, "dynamic_vertices": 2531, "dynamic_triangles": 5070, "static_vertices": 39476, "static_triangles": 65665,
            "accepted_person_boxes": 53, "rejected_giant_boxes": {"bench": 5, "boat": 1}, "oiv7_new_detections": 0,
            "key_frame": "COCO-320 conf .35 + OIV7-320 new_indoor conf .25 on 57 undistorted keyframes (EuRoC 7..119 step 2); hybrid accepted = Person only.",
            "recommended_android": "Drop-in dense_semantic_overlay.xmesh (same XMSH geometry, semantic colors where labeled, original grayscale where unlabeled) or add optional semantic toggle via dense_semantic.xlabels; dynamic-removed static mesh as separate demo. See INTEGRATION.md.",
        },
        "inputs": {"mesh": "dense_recon/out/dense.xmesh", "mesh_vertices": 42025, "mesh_triangles": 70735, "keyframes": 57, "keyframes_range": "7..119 step 2",
                   "images": "dense_recon/work/images/frame_*.png (undistorted, 752x480)", "poses": "v3.1 map_20261228_102517 trajectory Rwc/twc", "intrinsics": metrics["inputs"]["intrinsics"],
                   "depth_consistency_source": "dense_recon/work/depth/frame_*.bin (aligned depth used for TSDF)", "detections": "work/detections/coco320.json + oiv7320_new.json (+ sensitivity c025/c015/c020)",
                   "dataset_note": "EuRoC MH01 cam0 real grayscale frames; no semantic GT; no depth GT; VO relative units."},
        "detection": metrics["detection"], "voting": {k: metrics["voting"][k] for k in metrics["voting"] if k != "per_frame_stats"},
        "coverage": metrics["coverage"], "class_histogram": metrics["class_histogram"], "dynamic": metrics["dynamic"], "structure_rule": metrics["structure_rule"],
        "comparison_to_sparse_semantics": metrics["comparison_to_sparse_semantics"], "timing_ms": metrics["timing_ms"],
        "verification": ver, "limitations": metrics["limitations"],
        "android_ready": {"dir": "dense_semantic/android_ready/", "integration_doc": "INTEGRATION.md",
                          "recommended_files": ["dense_semantic_overlay.xmesh", "dense_semantic.xmesh", "dense_dynamic_removed.xmesh", "dense_semantic.xlabels", "dense_semantic_labels_compact.json", "INTEGRATION.md"]},
        "artifacts": {rel: info(rel) for rel in files_for_hash if os.path.exists(os.path.join(DS, rel))},
    }
    for p in [os.path.join(DS, "benchmark.json"), os.path.join(DS, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # android_ready copy
    copy_list = ["out/dense_semantic.xlabels", "out/dense_semantic.xmesh", "out/dense_semantic_overlay.xmesh", "out/dense_semantic_mesh.ply",
                 "out/dense_dynamic_removed.xmesh", "out/dense_dynamic_removed.ply", "out/dense_dynamic_removed_labels.json",
                 "out/dense_semantic_labels.json", "out/dense_semantic_labels_compact.json", "out/metrics.json", "out/dense_semantic_points.ply",
                 "out/dense_dynamic_removed_points.ply", "out/dense_dynamic_only.ply"]
    prev = ["semantic_views.png", "original_vs_semantic.png", "dynamic_removed_views.png", "semantic_histogram.png", "keyframes_projection.jpg", "mesh_geometry_views.png"]
    for rel in copy_list:
        src = os.path.join(DS, rel); dst = os.path.join(AR, os.path.basename(rel))
        shutil.copy2(src, dst)
    os.makedirs(os.path.join(AR, "preview"), exist_ok=True)
    for p in prev:
        shutil.copy2(os.path.join(OUT, "preview", p), os.path.join(AR, "preview", p))
    shutil.copy2(os.path.join(DS, "INTEGRATION.md"), os.path.join(AR, "INTEGRATION.md"))
    shutil.copy2(os.path.join(DS, "README.md"), os.path.join(AR, "README.md"))
    shutil.copy2(os.path.join(DS, "REPORT.md"), os.path.join(AR, "REPORT.md"))
    shutil.copy2(os.path.join(DS, "benchmark.json"), os.path.join(AR, "benchmark.json"))
    # SHA256SUMS in android_ready and out
    for root, names in [(AR, None), (OUT, None)]:
        pass
    def sums(root):
        lines = []
        for dirpath, _, files in os.walk(root):
            for f in sorted(files):
                if f == "SHA256SUMS.txt":
                    continue
                p = os.path.join(dirpath, f)
                lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(AR); sums(OUT)
    print("wrote compact labels, benchmark.json, android_ready/ and SHA256SUMS")
    print("verification:", json.dumps({k: (v if k != "xlabels" else {kk: v[kk] for kk in ["bytes", "expected_bytes", "dynamic_sum", "dynamic_matches_labels", "binary_labels_match_json", "binary_dynamic_match_json", "magic", "V", "conf_positive_vertices"]}) for k, v in ver.items() if k not in ["original_mesh"]}, ensure_ascii=False)[:1200])
    print("android_ready files:", sorted(os.listdir(AR)))


if __name__ == "__main__":
    main()
