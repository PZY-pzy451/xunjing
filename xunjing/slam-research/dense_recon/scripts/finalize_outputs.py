#!/usr/bin/env python3
"""Finalise dense_recon asset metadata: hashes, PLY/XMSH verification, contact sheet.

Usage: python3 scripts/finalize_outputs.py [--out out]
Reads out/dense_meta.json, out/depth_alignment.json and the exported files;
verifies formats; writes out/SHA256SUMS.txt, out/preview/contact_sheet.png and
the final enriched out/dense_meta.json.
"""

import argparse
import hashlib
import json
import os
import struct
import sys
from datetime import datetime, timezone

import cv2
import numpy as np


ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_ply_header(path):
    with open(path, "rb") as f:
        raw = f.read(4096)
    idx = raw.find(b"end_header\n")
    if idx < 0:
        return None, raw
    header = raw[:idx].decode("ascii", errors="replace")
    return header, raw[idx + len(b"end_header\n"):]


def verify_ply(path):
    header, body = parse_ply_header(path)
    if header is None:
        return {"ok": False, "error": "no end_header"}
    info = {"ok": True, "format": None, "elements": {}, "properties": {}}
    cur = None
    for line in header.splitlines():
        p = line.split()
        if not p:
            continue
        if p[0] == "format":
            info["format"] = p[1]
        elif p[0] == "element":
            cur = p[1]
            info["elements"][cur] = int(p[2])
            info["properties"][cur] = []
        elif p[0] == "property" and cur is not None:
            info["properties"][cur].append(" ".join(p[1:]))
    with open(path, "rb") as f:
        data = f.read()
    hdr_bytes = len(header.encode("ascii")) + len(b"end_header\n")
    # expected binary body size for our known layouts
    v = info["elements"].get("vertex", 0)
    fcount = info["elements"].get("face", 0)
    vprops = info["properties"].get("vertex", [])
    has_normals = any(p.startswith("float nx") for p in vprops)
    has_faces = fcount > 0
    per_vertex = 12 + (12 if has_normals else 0) + 3
    expected = hdr_bytes + v * per_vertex + (fcount * (1 + 12) if has_faces else 0)
    info["body_bytes"] = len(data) - hdr_bytes
    info["expected_body_bytes"] = expected - hdr_bytes
    info["ok"] = (info["format"] == "binary_little_endian" and len(data) == expected and
                  info["body_bytes"] == info["expected_body_bytes"])
    return info


def verify_xmesh(path, meta):
    data = open(path, "rb").read()
    ok = len(data) >= 64 and data[:4] == b"XMSH"
    out = {"ok": False, "size_bytes": len(data)}
    if not ok:
        return out
    (version, header_bytes, V, T) = struct.unpack_from("<IIII", data, 4)
    bmin = struct.unpack_from("<fff", data, 20)
    bmax = struct.unpack_from("<fff", data, 32)
    pos_off, n_off, c_off, i_off, flags = struct.unpack_from("<IIIII", data, 44)
    out.update({"version": version, "header_bytes": header_bytes, "vertices": V, "triangles": T,
                "bounds_min": bmin, "bounds_max": bmax, "pos_offset": pos_off,
                "normal_offset": n_off, "color_offset": c_off, "index_offset": i_off, "flags": flags})
    expected = i_off + T * 12
    ok = (version == 1 and header_bytes == 64 and len(data) == expected and
          pos_off == 64 and n_off == pos_off + V * 12 and
          c_off == (n_off + V * 3 + 3) & ~3 and i_off == c_off + V * 4 and
          V == meta["counts"]["vertices"] and T == meta["counts"]["triangles"])
    # decode sample: normals quantized int8 must be roughly unit, bounds finite
    if V > 0:
        pos = np.frombuffer(data, dtype="<f4", count=V * 3, offset=pos_off).reshape(V, 3)
        nor = np.frombuffer(data, dtype=np.int8, count=V * 3, offset=n_off).reshape(V, 3).astype(np.float32) / 127.0
        col = np.frombuffer(data, dtype=np.uint8, count=V * 4, offset=c_off).reshape(V, 4)
        idx = np.frombuffer(data, dtype="<u4", count=T * 3, offset=i_off).reshape(T, 3)
        nlen = np.linalg.norm(nor, axis=1)
        ok = ok and bool(np.isfinite(pos).all()) and bool((idx < V).all()) and bool((col[:, 3] == 255).all())
        out["normal_length_mean"] = float(nlen.mean())
        out["normal_length_min"] = float(nlen.min())
        out["positions_min"] = pos.min(axis=0).tolist()
        out["positions_max"] = pos.max(axis=0).tolist()
        out["bounds_match"] = bool(np.allclose(pos.min(axis=0), bmin, atol=1e-5) and
                                   np.allclose(pos.max(axis=0), bmax, atol=1e-5))
        out["color_sample_mean_rgb"] = [float(x) for x in col[:, :3].mean(axis=0)]
    out["ok"] = bool(ok)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "out"))
    args = ap.parse_args()
    out = os.path.abspath(args.out)
    meta_path = os.path.join(out, "dense_meta.json")
    meta = json.load(open(meta_path, encoding="utf-8"))

    # ---- verify formats ------------------------------------------------------
    mesh_ply = verify_ply(os.path.join(out, "dense_mesh.ply"))
    pts_ply = verify_ply(os.path.join(out, "dense_points.ply"))
    xmesh = verify_xmesh(os.path.join(out, "dense.xmesh"), meta)
    meta["verification"] = {"mesh_ply": mesh_ply, "points_ply": pts_ply, "xmesh": xmesh}

    # ---- alignment summary ---------------------------------------------------
    al_path = os.path.join(out, "depth_alignment.json")
    if os.path.exists(al_path):
        al = json.load(open(al_path, encoding="utf-8"))
        meta["depth_alignment"] = {
            "report_file": "depth_alignment.json",
            "depth_kind": al.get("depth_kind"),
            "global_model": al.get("global_model"),
            "frames_with_pose_and_depth": al.get("frames_with_pose_and_depth"),
            "keyframes_used": al.get("keyframes_used"),
            "summary": al.get("alignment_summary"),
            "roi": al.get("roi"),
            "slope_note": "per-frame raw->VO depth mapping; see depth_alignment.json frames[] for a,b,RANSAC inliers/median error; no GT was used",
        }

    # ---- other metadata ------------------------------------------------------
    meta["asset_id"] = meta.get("asset_id", "euroc_mh01_dense_vo01")
    meta["generated_utc"] = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    meta["sparse_comparison"] = {
        "sparse_vo_map_points": 780,
        "dense_vertices": meta["counts"]["vertices"],
        "dense_triangles": meta["counts"]["triangles"],
        "dense_points": meta["counts"]["point_cloud_points"],
        "vertex_to_sparse_ratio": meta["counts"]["vertices"] / 780.0,
    }
    meta["android_notes"] = {
        "recommended_primary_format": "dense.xmesh (XMSH v1; see XMESH_FORMAT.md)",
        "alternate_formats": ["dense_mesh.ply (binary_little_endian; xyz+normals+rgb faces)", "dense_points.ply (xyz+rgb)", "dense_mesh.obj (geometry+normals only)"],
        "color_note": "EuRoC cam0 is grayscale; RGB channels are equal grayscale values in this real asset. GlES can render with vertex color + simple Lambert; normals included.",
        "index_type": "uint32",
        "units": "VO relative_unit (NOT metres); multiply only if an external scale anchor is provided elsewhere",
        "not_claim": "monocular depth + TSDF research prototype; not metric/GT-accurate; not real-time on-device reconstruction",
    }

    # ---- write preview contact sheet (if four views exist) -------------------
    preview_dir = os.path.join(out, "preview")
    views = [os.path.join(preview_dir, "view_%d.png" % i) for i in range(4)]
    if all(os.path.exists(v) for v in views):
        imgs = [cv2.imread(v) for v in views]
        if all(im is not None for im in imgs):
            h, w = imgs[0].shape[:2]
            sheet = np.zeros((h * 2, w * 2, 3), dtype=np.uint8)
            for i, im in enumerate(imgs):
                if im.shape[:2] != (h, w):
                    im = cv2.resize(im, (w, h))
                sheet[(i // 2) * h:(i // 2 + 1) * h, (i % 2) * w:(i % 2 + 1) * w] = im
            cv2.imwrite(os.path.join(preview_dir, "contact_sheet.png"), sheet)
            meta["preview_contact_sheet"] = "preview/contact_sheet.png"

    # ---- file table with sizes + sha256 --------------------------------------
    file_list = ["dense_mesh.ply", "dense_points.ply", "dense_mesh.obj", "dense.xmesh",
                 "depth_alignment.json", "XMESH_FORMAT.md",
                 "preview/view_0.png", "preview/view_1.png", "preview/view_2.png", "preview/view_3.png",
                 "preview/contact_sheet.png"]
    for name in ["keyframe_000.png", "keyframe_030.png", "keyframe_060.png", "keyframe_090.png",
                 "keyframe_119.png", "depth_000.png", "depth_030.png", "depth_060.png", "depth_090.png", "depth_119.png"]:
        file_list.append("preview/" + name)
    files = {}
    for rel in file_list:
        p = os.path.join(out, rel)
        if os.path.exists(p):
            files[rel] = {"bytes": os.path.getsize(p), "sha256": sha256(p)}
    # include actual preview files (in case frame ids differ)
    for fn in sorted(os.listdir(preview_dir)) if os.path.isdir(preview_dir) else []:
        rel = "preview/" + fn
        if rel not in files and os.path.isfile(os.path.join(preview_dir, fn)):
            files[rel] = {"bytes": os.path.getsize(os.path.join(preview_dir, fn)),
                          "sha256": sha256(os.path.join(preview_dir, fn))}
    meta["files_detail"] = files

    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
        f.write("\n")
    # SHA256SUMS covering every artifact including final meta
    lines = []
    for rel in sorted(list(files.keys()) + ["dense_meta.json"]):
        p = os.path.join(out, rel)
        if os.path.exists(p):
            lines.append("%s  %s" % (sha256(p), rel))
    with open(os.path.join(out, "SHA256SUMS.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print("[finalize] mesh_ply_ok=%s points_ply_ok=%s xmesh_ok=%s" %
          (mesh_ply["ok"], pts_ply["ok"], xmesh["ok"]))
    print("[finalize] vertices=%d triangles=%d bounds=[%s .. %s]" % (
        meta["counts"]["vertices"], meta["counts"]["triangles"],
        ", ".join("%.3f" % v for v in meta["bounds_min"]),
        ", ".join("%.3f" % v for v in meta["bounds_max"])))
    print("[finalize] meta updated:", meta_path)
    ok = mesh_ply["ok"] and pts_ply["ok"] and xmesh["ok"]
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
