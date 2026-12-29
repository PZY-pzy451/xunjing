#!/usr/bin/env python3
"""Stage C dense semantic labelling for the v4 dense mesh (task-33).

Inputs (read-only):
  dense_recon/out/dense.xmesh          42,025 V / 70,735 T real EuRoC MH01 mesh (VO relative_unit)
  dense_recon/work/images/frame_*.png  the 57 undistorted keyframes actually fused (7..119 step 2)
  dense_recon/work/depth/frame_*.bin   per-frame aligned depth used by TSDF (float32 HxW, VO units, 0 invalid)
  dense_recon/out/dense_meta.json      counts, bounds, pinhole K (undistorted), frame_ids
  android/.../map_20261228_102517/map.json  trajectory Rwc/twc (camera->world)
  work/detections/coco320.json         COCO-320 conf .35, 57 frames
  work/detections/oiv7320_new.json     OIV7-320 new_indoor(29) conf .25, 57 frames
  semantic_mvp_v3/class_colors.json    canonical ids / fixed colors / COCO->OIV7 mapping

Outputs in dense_semantic/out/:
  dense_semantic_labels.json  per-vertex class_id/source/votes/confidence/dynamic + label table
  dense_semantic.xlabels      XLB1 binary: header(32) + uint16[V] ids + uint8[V] dynamic + uint8[V] conf
  dense_semantic.xmesh        XMSH v1 same geometry/normals/indices; vertex colors = semantic colors (unlabeled dark neutral)
  dense_semantic_overlay.xmesh XMSH v1: labeled vertices semantic color, unlabeled keep original grayscale
  dense_semantic_mesh.ply     binary PLY xyz+normals+semantic RGB+faces
  dense_dynamic_removed.xmesh / .ply / _points.ply   static-only mesh (triangles touching Person removed) + static point cloud
  dense_dynamic_only.ply      Person-labelled vertices only (for inspection)
  metrics.json                detection/vote/coverage/dynamic/topology/timing metrics
  preview/*                   semantic views / histogram / annotated keyframes (written by render_semantic_previews.py)
"""
import hashlib
import json
import os
import struct
import time
from collections import Counter, defaultdict

import numpy as np

DS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(DS)
XUNJING = os.path.dirname(RESEARCH)
ANDROID = os.path.join(XUNJING, "android")
MESH = os.path.join(RESEARCH, "dense_recon", "out", "dense.xmesh")
META_PATH = os.path.join(RESEARCH, "dense_recon", "out", "dense_meta.json")
WORK = os.path.join(RESEARCH, "dense_recon", "work")
MAP_JSON = os.path.join(ANDROID, "artifacts", "v3.1.0-hybrid-detector", "device-run", "mono_maps", "map_20261228_102517", "map.json")
DC = os.path.join(RESEARCH, "semantic_mvp_v3")
COL = json.load(open(os.path.join(DC, "class_colors.json"), encoding="utf-8"))
OUT = os.path.join(DS, "out")
WORKD = os.path.join(DS, "work")
os.makedirs(OUT, exist_ok=True)
os.makedirs(os.path.join(OUT, "preview"), exist_ok=True)

# ---- tunable policy (documented in REPORT/README) ----
DEPTH_TOL = 0.25          # relative depth consistency |z_vertex - depth| / depth <= 25%
BOX_INSET_FRAC = 0.02     # shrink detection boxes 2% each side (boundary noise)
MIN_VOTES = 2             # object labels need >=2 distinct keyframe votes
VOTE_SHARE_MIN = 0.5
GIANT_AREA_FRAC = 0.30    # reject whole-scene boxes (>30% image area)
GIANT_BORDER_COUNT = 3    # ... or touching >=3 image borders
FLOOR_H = -4.5            # height relative to nearest camera (VO units, camera up = -R[:,1])
CEIL_H = 9.5
WALL_ABS_NUP = 0.35
FLOOR_MIN_NUP = -0.15
CEIL_MAX_NUP = 0.35

# structure custom ids (outside OIV7 0..600)
ID_FLOOR = 65001
ID_WALL = 65002
ID_CEIL = 65003
ID_UNLABELED = 65535
STRUCT = {
    ID_FLOOR: {"en": "floor", "zh": "地面/地板", "color": "#C9B18A", "rgb": [201, 177, 138], "group": "structure", "group_zh": "结构/几何（启发式）", "source_kind": "structure_heuristic", "confidence_note": "height+normal heuristic; not a detector class"},
    ID_WALL: {"en": "wall_vertical", "zh": "墙面/竖直结构", "color": "#7FA3C4", "rgb": [127, 163, 196], "group": "structure", "group_zh": "结构/几何（启发式）", "source_kind": "structure_heuristic", "confidence_note": "vertical normal heuristic (wall / rack / pipes); not a detector class"},
    ID_CEIL: {"en": "ceiling_overhead", "zh": "顶棚/上部结构", "color": "#B2A1D6", "rgb": [178, 161, 214], "group": "structure", "group_zh": "结构/几何（启发式）", "source_kind": "structure_heuristic", "confidence_note": "high relative height heuristic; includes overhead pipes/structures; not a detector class"},
    ID_UNLABELED: {"en": "unlabeled", "zh": "未标注", "color": "#4B5560", "rgb": [75, 85, 96], "group": "none", "group_zh": "未标注", "source_kind": "none", "confidence_note": "no detector votes and no confident structure rule"},
}
OIV_CLASSES = {c["id"]: c for c in COL["classes"]}
COCO_CLASSES = {c["id"]: c for c in COL["coco80_fallback"]["classes"]}


def sha_file(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_xmesh(path):
    b = open(path, "rb").read()
    magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0)
    assert magic == b"XMSH" and ver == 1 and hb == 64, (magic, ver, hb)
    bmin = np.array(struct.unpack_from("<3f", b, 20), dtype=np.float32)
    bmax = np.array(struct.unpack_from("<3f", b, 32), dtype=np.float32)
    po, no, co, io, flags = struct.unpack_from("<5I", b, 44)
    pos = np.frombuffer(b, dtype="<f4", count=V * 3, offset=po).reshape(-1, 3).copy()
    nrm = (np.frombuffer(b, dtype=np.int8, count=V * 3, offset=no).reshape(-1, 3).astype(np.float32) / 127.0).copy()
    col = np.frombuffer(b, dtype=np.uint8, count=V * 4, offset=co).reshape(-1, 4).copy()
    idx = np.frombuffer(b, dtype="<u4", count=T * 3, offset=io).reshape(-1, 3).copy()
    return {"pos": pos, "nrm": nrm, "col": col, "idx": idx, "bmin": bmin, "bmax": bmax, "flags": flags, "size": len(b)}


def write_xmesh(path, pos, nrm, col, idx, bmin=None, bmax=None, flags=0xF):
    V = len(pos); T = len(idx)
    if bmin is None:
        bmin = pos.min(0).astype(np.float32); bmax = pos.max(0).astype(np.float32)
    assert pos.dtype == np.float32 and idx.dtype == np.uint32 and col.dtype == np.uint8 and col.shape == (V, 4)
    po = 64
    no = po + V * 12
    co = (no + V * 3 + 3) // 4 * 4
    io = co + V * 4
    total = io + T * 12
    hdr = bytearray(64)
    struct.pack_into("<4sIIII", hdr, 0, b"XMSH", 1, 64, V, T)
    struct.pack_into("<3f", hdr, 20, *[float(x) for x in bmin])
    struct.pack_into("<3f", hdr, 32, *[float(x) for x in bmax])
    struct.pack_into("<5I", hdr, 44, po, no, co, io, flags)
    # quantized int8 normals
    nq = np.clip(np.rint(nrm.astype(np.float64) * 127.0), -127, 127).astype(np.int8)
    with open(path, "wb") as f:
        f.write(hdr)
        f.write(pos.astype("<f4").tobytes())
        f.write(nq.tobytes())
        f.write(b"\x00" * (co - (no + V * 3)))
        f.write(col.astype(np.uint8).tobytes())
        f.write(idx.astype("<u4").tobytes())
    assert os.path.getsize(path) == total, (os.path.getsize(path), total)


def write_ply(path, pos, nrm, rgb, idx=None):
    """binary_little_endian PLY; same property order as dense_recon dense_mesh.ply."""
    V = len(pos); T = 0 if idx is None else len(idx)
    hdr = ["ply", "format binary_little_endian 1.0", f"element vertex {V}",
           "property float x", "property float y", "property float z",
           "property float nx", "property float ny", "property float nz",
           "property uchar red", "property uchar green", "property uchar blue"]
    if idx is not None:
        hdr += [f"element face {T}", "property list uchar int vertex_indices"]
    hdr += ["end_header"]
    with open(path, "wb") as f:
        f.write(("\n".join(hdr) + "\n").encode("ascii"))
        for i in range(V):
            f.write(struct.pack("<6f3B", float(pos[i, 0]), float(pos[i, 1]), float(pos[i, 2]),
                                float(nrm[i, 0]), float(nrm[i, 1]), float(nrm[i, 2]),
                                int(rgb[i, 0]), int(rgb[i, 1]), int(rgb[i, 2])))
        if idx is not None:
            for tri in idx:
                f.write(struct.pack("<B3i", 3, int(tri[0]), int(tri[1]), int(tri[2])))


def edge_stats(idx):
    e = np.concatenate([idx[:, [0, 1]], idx[:, [1, 2]], idx[:, [2, 0]]], axis=0)
    e = np.sort(e, axis=1)
    uniq, cnt = np.unique(e, axis=0, return_counts=True)
    return {"edges": int(len(uniq)), "boundary_edges": int((cnt == 1).sum()), "nonmanifold_edges": int((cnt > 2).sum()), "manifold_interior": int((cnt == 2).sum())}


def components(idx, V):
    parent = np.arange(V)

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in [(0, 1), (1, 2), (0, 2)]:
        for u, v in zip(idx[:, a].tolist(), idx[:, b].tolist()):
            ru, rv = find(u), find(v)
            if ru != rv:
                parent[ru] = rv
    used = np.unique(idx)
    roots = {find(int(x)) for x in used.tolist()}
    sizes = Counter(find(int(x)) for x in used.tolist())
    return {"triangle_components": len(roots), "used_vertices": int(len(used)), "largest_component_vertices": int(max(sizes.values())) if sizes else 0, "largest_component_frac": round(max(sizes.values()) / max(1, len(used)), 4) if sizes else 0}


def bilinear(img, u, v):
    x0 = np.floor(u).astype(np.int64); y0 = np.floor(v).astype(np.int64)
    x1 = np.clip(x0 + 1, 0, img.shape[1] - 1); y1 = np.clip(y0 + 1, 0, img.shape[0] - 1)
    x0 = np.clip(x0, 0, img.shape[1] - 1); y0 = np.clip(y0, 0, img.shape[0] - 1)
    wx = u - np.floor(u); wy = v - np.floor(v)
    return img[y0, x0] * (1 - wx) * (1 - wy) + img[y0, x1] * wx * (1 - wy) + img[y1, x0] * (1 - wx) * wy + img[y1, x1] * wx * wy


def main():
    t0 = time.time()
    timings = {}
    meta = json.load(open(META_PATH, encoding="utf-8"))
    mp = json.load(open(MAP_JSON, encoding="utf-8"))
    mesh = read_xmesh(MESH)
    pos, nrm, orig_col, idx = mesh["pos"], mesh["nrm"], mesh["col"], mesh["idx"]
    V, T = len(pos), len(idx)
    W, H = meta["intrinsics"]["width"], meta["intrinsics"]["height"]
    K = meta["intrinsics"]
    fx, fy, cx, cy = K["fx"], K["fy"], K["cx"], K["cy"]
    frame_ids = list(meta["frame_ids"])
    frames = {int(t["frame"]): t for t in mp["trajectory"]}
    print(f"[semantic] mesh V={V} T={T}; frames={len(frame_ids)} ({frame_ids[0]}..{frame_ids[-1]}); K fx={fx} fy={fy} cx={cx} cy={cy} (undistorted pinhole)")

    # ---------- 1) hybrid detections: clean + map to canonical OIV7 ids/colors ----------
    det_files = {"coco320": "coco320.json", "oiv7320_new": "oiv7320_new.json"}
    raw_det = {}
    for prov, fn in det_files.items():
        raw_det[prov] = json.load(open(os.path.join(WORKD, "detections", fn), encoding="utf-8"))

    def canonical_for(prov, cid):
        if prov == "coco320":
            cc = COCO_CLASSES[int(cid)]
            oid = int(cc["oiv7_class_id"]); canon = int(OIV_CLASSES[oid]["canonical_id"])
            return cc["en"], oid, canon
        cc = OIV_CLASSES[int(cid)]; return cc["en"], int(cid), int(cc["canonical_id"])

    frames_out = {}
    for prov, d in raw_det.items():
        for im in d["images"]:
            fn = os.path.basename(im["file"])
            fr = int(fn.split("_")[-1].split(".")[0])
            rec = frames_out.setdefault(fr, {"frame": fr, "image": os.path.join("dense_recon", "work", "images", fn), "raw": []})
            for det in im["detections"]:
                en, oiv_id, canon = canonical_for(prov, det["class_id"])
                x1, y1, x2, y2 = [float(det[k]) for k in ("x1", "y1", "x2", "y2")]
                area = (x2 - x1) * (y2 - y1) / (W * H)
                borders = int(x1 <= 2) + int(y1 <= 2) + int(x2 >= W - 2) + int(y2 >= H - 2)
                accepted = not (area > GIANT_AREA_FRAC or borders >= GIANT_BORDER_COUNT)
                reasons = []
                if area > GIANT_AREA_FRAC: reasons.append(f"area_frac>{GIANT_AREA_FRAC}")
                if borders >= GIANT_BORDER_COUNT: reasons.append(f"touches_{borders}_image_borders")
                cmeta = OIV_CLASSES[canon]
                rec["raw"].append({"provider": prov, "raw_class_id": int(det["class_id"]), "raw_label_en": en,
                                   "canonical_oiv7_id": canon, "class_en": cmeta["en"], "class_zh": cmeta["zh"],
                                   "score": round(float(det["score"]), 4), "xyxy": [round(x1, 2), round(y1, 2), round(x2, 2), round(y2, 2)],
                                   "area_frac": round(float(area), 4), "touches_borders": borders,
                                   "accepted_for_mesh": bool(accepted), "reject_reason": ";".join(reasons) if reasons else ""})
    det_by_frame = {}
    raw_counts = Counter(); acc_counts = Counter(); rej_counts = Counter()
    for fr, rec in sorted(frames_out.items()):
        rec["accepted"] = [d for d in rec["raw"] if d["accepted_for_mesh"]]
        for d in rec["raw"]:
            raw_counts[(d["provider"], d["raw_label_en"])] += 1
            if d["accepted_for_mesh"]: acc_counts[d["class_en"]] += 1
            else: rej_counts[(d["provider"], d["raw_label_en"])] += 1
        det_by_frame[fr] = rec["accepted"]
    hybrid = {
        "schema": "xunjing.dense_semantic.hybrid_detections/1", "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "frames": len(frames_out), "frame_ids": sorted(frames_out.keys()), "image_size": [W, H],
        "providers": {"coco320": {"model": "yolov8n-320.onnx", "conf": 0.35, "iou": 0.45, "max_det": 50, "filter": "all", "role": "primary"},
                      "oiv7320_new": {"model": "yolov8n-oiv7-320.onnx", "conf": 0.25, "iou": 0.45, "max_det": 30, "filter": "new(new_indoor 29)", "role": "auxiliary new indoor classes"}},
        "mesh_label_policy": {"giant_area_frac_reject": GIANT_AREA_FRAC, "giant_border_count_reject": GIANT_BORDER_COUNT,
                              "note": "Detections covering >30% of the image or touching >=3 borders are rejected as whole-scene/low-quality boxes for mesh labelling (raw detections kept below). No class-specific cherry-picking."},
        "raw_counts_by_provider_class": {f"{p}:{c}": n for (p, c), n in sorted(raw_counts.items())},
        "accepted_counts_by_canonical_class": dict(acc_counts), "rejected_counts_by_provider_class": {f"{p}:{c}": n for (p, c), n in sorted(rej_counts.items())},
        "frames_detail": [{"frame": fr, "image": rec["image"], "raw": rec["raw"], "accepted": rec["accepted"]} for fr, rec in sorted(frames_out.items())],
    }
    json.dump(hybrid, open(os.path.join(WORKD, "detections", "hybrid_detections.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("[semantic] raw detections:", dict(raw_counts), "| accepted:", dict(acc_counts), "| rejected:", {f"{p}:{c}": n for (p, c), n in rej_counts.items()})
    timings["detections_clean_ms"] = round((time.time() - t0) * 1000, 1)

    # ---------- 2) multi-view projection + depth-consistent voting ----------
    t1 = time.time()
    class_votes = defaultdict(lambda: np.zeros(V, dtype=np.int32))
    class_wsum = defaultdict(lambda: np.zeros(V, dtype=np.float32))
    class_votes_nodepth = defaultdict(lambda: np.zeros(V, dtype=np.int32))
    per_frame_stats = []
    invK = None
    for fi, fr in enumerate(frame_ids):
        if fr not in frames:
            per_frame_stats.append({"frame": fr, "error": "no pose"}); continue
        t = frames[fr]
        Rwc = np.array(t["Rwc"], dtype=np.float64).reshape(3, 3)
        twc = np.array(t["twc"], dtype=np.float64)
        pc = (pos.astype(np.float64) - twc[None, :]) @ Rwc  # = Rwc^T (pw - twc)
        z = pc[:, 2]
        valid = z > 0.05
        zz = np.where(valid, z, 1.0)
        u = fx * pc[:, 0] / zz + cx
        v = fy * pc[:, 1] / zz + cy
        inside = valid & (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
        # depth consistency against the same aligned depth used to build the TSDF
        b = open(os.path.join(WORK, "depth", f"frame_{fr:03d}.bin"), "rb").read()
        depth = np.frombuffer(b, dtype="<f4").reshape(H, W).astype(np.float32)
        uu = u[inside]; vv = v[inside]
        d_s = bilinear(depth, np.clip(uu, 0, W - 2), np.clip(vv, 0, H - 2))
        z_s = z[inside]
        rel = np.abs(z_s - d_s) / np.maximum(d_s, 1e-6)
        depth_ok = (d_s > 0) & (rel <= DEPTH_TOL)
        ok_idx = np.where(inside)[0][depth_ok]
        ok_any = np.where(inside)[0] if False else np.where(inside)[0]
        st = {"frame": fr, "vertices_in_image": int(inside.sum()), "depth_valid": int((d_s > 0).sum()),
              "depth_consistent": int(depth_ok.sum()), "box_hits_any": 0, "box_hits_depth": 0, "dets": 0}
        for det in det_by_frame.get(fr, []):
            x1, y1, x2, y2 = det["xyxy"]; w = x2 - x1; h = y2 - y1
            xa, xb = x1 + BOX_INSET_FRAC * w, x2 - BOX_INSET_FRAC * w
            ya, yb = y1 + BOX_INSET_FRAC * h, y2 - BOX_INSET_FRAC * h
            cid = det["canonical_oiv7_id"]; sc = det["score"]
            m_any = inside & (u >= xa) & (u <= xb) & (v >= ya) & (v <= yb)
            m_ok = m_any & np.isin(np.arange(V), ok_idx) if False else None
            # faster depth-ok membership: build boolean array
            depth_mask = np.zeros(V, dtype=bool); depth_mask[ok_idx] = True
            m_ok = m_any & depth_mask
            class_votes_nodepth[cid][m_any] += 1
            class_votes[cid][m_ok] += 1
            class_wsum[cid][m_ok] += sc
            st["box_hits_any"] += int(m_any.sum()); st["box_hits_depth"] += int(m_ok.sum()); st["dets"] += 1
        per_frame_stats.append(st)
        if (fi + 1) % 20 == 0 or fi + 1 == len(frame_ids):
            print(f"  projected {fi+1}/{len(frame_ids)} frames")
    timings["projection_voting_ms"] = round((time.time() - t1) * 1000, 1)

    # per-vertex vote aggregation
    all_classes = sorted(class_votes.keys())
    total_votes = np.zeros(V, dtype=np.int32); total_w = np.zeros(V, dtype=np.float32)
    total_votes_nodepth = np.zeros(V, dtype=np.int32)
    for c in all_classes:
        total_votes += class_votes[c]; total_w += class_wsum[c]; total_votes_nodepth += class_votes_nodepth[c]
    # choose top class among classes with >= MIN_VOTES
    labels = np.full(V, ID_UNLABELED, dtype=np.uint16)
    source = np.zeros(V, dtype=np.uint8)  # 0 unlabeled, 1 detector, 2 structure
    votes_arr = np.zeros(V, dtype=np.uint16)
    vote_share_arr = np.zeros(V, dtype=np.float32)
    conf_arr = np.zeros(V, dtype=np.float32)
    best_w = np.zeros(V, dtype=np.float32)
    cand = [c for c in all_classes if (class_votes[c] >= MIN_VOTES).any()]
    for i in range(V):
        if total_votes[i] < MIN_VOTES:
            continue
        c_best, w_best = None, -1.0
        for c in cand:
            if class_votes[c][i] >= MIN_VOTES and class_wsum[c][i] > w_best:
                c_best, w_best = c, float(class_wsum[c][i])
        if c_best is None:
            continue
        share = float(w_best / max(total_w[i], 1e-6))
        if share < VOTE_SHARE_MIN:
            continue
        labels[i] = c_best; source[i] = 1; votes_arr[i] = int(class_votes[c_best][i])
        vote_share_arr[i] = share
        conf_arr[i] = share * (1.0 - np.exp(-class_votes[c_best][i] / 2.0))
        best_w[i] = w_best
    det_mask = source == 1
    print(f"[semantic] detector labels: {int(det_mask.sum())} vertices ({det_mask.mean()*100:.2f}%); classes={dict(Counter(labels[det_mask].tolist()))}")
    print(f"[semantic] votes distribution: >=1 {int((total_votes>=1).sum())}, >=2 {int((total_votes>=2).sum())}, >=3 {int((total_votes>=3).sum())}; nodepth >=1 {int((total_votes_nodepth>=1).sum())}, >=2 {int((total_votes_nodepth>=2).sum())}")

    # ---------- 3) structure heuristic for vertices without detector label ----------
    t2 = time.time()
    Rs = np.array([frames[fr]["Rwc"] for fr in frame_ids], dtype=np.float64).reshape(-1, 3, 3)
    ts = np.array([frames[fr]["twc"] for fr in frame_ids], dtype=np.float64)
    ups = -Rs[:, :, 1]  # camera down is +y_cam -> world up = -R[:,1]
    # nearest camera (3D) per vertex
    d2 = ((pos[:, None, :].astype(np.float64) - ts[None, :, :]) ** 2).sum(-1)
    near = d2.argmin(1)
    upv = ups[near]
    hrel = ((pos.astype(np.float64) - ts[near]) * upv).sum(1)
    ndrel = (nrm * upv).sum(1)
    undet = ~det_mask
    floor_m = undet & (hrel <= FLOOR_H) & (ndrel > FLOOR_MIN_NUP)
    ceil_m = undet & (~floor_m) & (hrel >= CEIL_H) & (ndrel < CEIL_MAX_NUP)
    wall_m = undet & (~floor_m) & (~ceil_m) & (np.abs(ndrel) < WALL_ABS_NUP) & (hrel > FLOOR_H) & (hrel < CEIL_H)
    labels[floor_m] = ID_FLOOR; source[floor_m] = 2
    labels[ceil_m] = ID_CEIL; source[ceil_m] = 2
    labels[wall_m] = ID_WALL; source[wall_m] = 2
    # structure confidence (heuristic score, not probability) -> .xconf byte: floor/wall/ceil 128 (0.5 scale of heuristic)
    conf_arr[source == 2] = 0.50
    struct_m = source == 2
    unlab_m = source == 0
    timings["structure_ms"] = round((time.time() - t2) * 1000, 1)
    print(f"[semantic] structure: floor {int(floor_m.sum())} ({floor_m.mean()*100:.1f}%), wall {int(wall_m.sum())} ({wall_m.mean()*100:.1f}%), ceiling {int(ceil_m.sum())} ({ceil_m.mean()*100:.1f}%); unlabeled {int(unlab_m.sum())} ({unlab_m.mean()*100:.1f}%)")

    dynamic = det_mask & (labels == 381)  # Person canonical id
    # sensitivity: any Person vote (>=1) even if not labelled
    person_votes = class_votes.get(381, np.zeros(V, dtype=np.int32))
    person_votes_nodepth = class_votes_nodepth.get(381, np.zeros(V, dtype=np.int32))
    # build label table used
    label_ids_used = sorted(set(labels.tolist()))
    label_table = {}
    for lid in label_ids_used:
        lid = int(lid)
        if lid in STRUCT:
            e = dict(STRUCT[lid]); e["id"] = lid; label_table[str(lid)] = e
        elif lid == 381:
            c = OIV_CLASSES[381]
            label_table[str(lid)] = {"id": 381, "en": c["en"], "zh": c["zh"], "color": c["color"], "rgb": c["rgb"], "argb": c["argb"], "group": c["group"], "group_zh": c["group_zh"], "source_kind": "object_detector", "note": "COCO-320 person (and OIV7 Person/Man/Woman if any) canonicalised to OIV7 Person id 381"}
        elif lid != ID_UNLABELED:
            c = OIV_CLASSES[lid]
            label_table[str(lid)] = {"id": lid, "en": c["en"], "zh": c["zh"], "color": c["color"], "rgb": c["rgb"], "argb": c["argb"], "group": c["group"], "group_zh": c["group_zh"], "source_kind": "object_detector"}
    for lid in [ID_UNLABELED]:
        if str(lid) not in label_table:
            e = dict(STRUCT[lid]); e["id"] = lid; label_table[str(lid)] = e

    def colors_for(label_ids):
        out = np.zeros((len(label_ids), 3), dtype=np.uint8)
        for i, lid in enumerate(label_ids):
            out[i] = label_table[str(int(lid))]["rgb"]
        return out

    sem_rgb = colors_for(labels.tolist())
    # overlay: unlabeled -> original grayscale, labeled -> semantic
    overlay_rgb = sem_rgb.copy(); overlay_rgb[source == 0] = orig_col[source == 0, :3]

    # counts
    counts = Counter(int(x) for x in labels.tolist())
    class_hist = []
    for lid, n in counts.most_common():
        e = label_table[str(lid)]
        class_hist.append({"id": lid, "en": e["en"], "zh": e["zh"], "color": e["color"], "source_kind": e["source_kind"], "vertices": int(n), "pct": round(100.0 * n / V, 3)})
    obj_n = int(det_mask.sum()); struct_n = int(struct_m.sum()); unlab_n = int(unlab_m.sum()); dyn_n = int(dynamic.sum())

    # ---------- 4) dynamic removal & topology ----------
    t3 = time.time()
    tri_dyn = dynamic[idx].any(axis=1)
    keep_tri = ~tri_dyn
    dyn_only_tri = dynamic[idx].all(axis=1)
    static_vertices = ~dynamic
    kept_idx_old = np.unique(idx[keep_tri])
    remap = -np.ones(V, dtype=np.int64); remap[kept_idx_old] = np.arange(len(kept_idx_old))
    static_idx = remap[idx[keep_tri]].astype(np.uint32)
    static_pos = pos[kept_idx_old]; static_nrm = nrm[kept_idx_old]; static_sem = sem_rgb[kept_idx_old]; static_overlay = overlay_rgb[kept_idx_old]
    static_labels = labels[kept_idx_old]
    dyn_idx = np.unique(idx[tri_dyn]) if tri_dyn.any() else np.array([], dtype=np.uint32)
    topo_before = edge_stats(idx); topo_after = edge_stats(static_idx)
    comp_before = components(idx, V); comp_after = components(static_idx, len(kept_idx_old))
    timings["dynamic_removal_ms"] = round((time.time() - t3) * 1000, 1)
    print(f"[semantic] dynamic person vertices {dyn_n} ({dyn_n/V*100:.2f}%); triangles removed {int(tri_dyn.sum())} ({tri_dyn.mean()*100:.2f}%); static V={len(kept_idx_old)} T={len(static_idx)}; boundary {topo_before['boundary_edges']} -> {topo_after['boundary_edges']}; comps {comp_before['triangle_components']} -> {comp_after['triangle_components']}")

    # ---------- 5) write outputs ----------
    t4 = time.time()
    # xlabels binary: XLB1, header 32 bytes
    # 0 magic[4], 4 version u32, 8 header_bytes u32=32, 12 V u32, 16 label_offset u32=32, 20 dynamic_offset u32, 24 conf_offset u32, 28 flags u32
    dyn_off = 32 + 2 * V
    conf_off = dyn_off + V
    total = conf_off + V
    hdr = struct.pack("<4s7I", b"XLB1", 1, 32, V, 32, dyn_off, conf_off, 0x1)
    with open(os.path.join(OUT, "dense_semantic.xlabels"), "wb") as f:
        f.write(hdr)
        f.write(labels.astype("<u2").tobytes())
        f.write(dynamic.astype(np.uint8).tobytes())
        f.write(np.clip(np.rint(conf_arr * 255.0), 0, 255).astype(np.uint8).tobytes())
    assert os.path.getsize(os.path.join(OUT, "dense_semantic.xlabels")) == total

    # semantic xmesh (unlabeled -> neutral semantic gray) and overlay xmesh (unlabeled -> original grayscale)
    rgba = np.full((V, 4), 255, dtype=np.uint8); rgba[:, :3] = sem_rgb
    write_xmesh(os.path.join(OUT, "dense_semantic.xmesh"), pos, nrm, rgba, idx, mesh["bmin"], mesh["bmax"], mesh["flags"])
    rgba2 = np.full((V, 4), 255, dtype=np.uint8); rgba2[:, :3] = overlay_rgb
    write_xmesh(os.path.join(OUT, "dense_semantic_overlay.xmesh"), pos, nrm, rgba2, idx, mesh["bmin"], mesh["bmax"], mesh["flags"])
    write_ply(os.path.join(OUT, "dense_semantic_mesh.ply"), pos, nrm, sem_rgb, idx)
    write_ply(os.path.join(OUT, "dense_semantic_points.ply"), pos, nrm, sem_rgb, None)

    # static-only outputs
    srgb = np.full((len(static_pos), 4), 255, dtype=np.uint8); srgb[:, :3] = static_sem
    write_xmesh(os.path.join(OUT, "dense_dynamic_removed.xmesh"), static_pos, static_nrm, srgb, static_idx)
    write_ply(os.path.join(OUT, "dense_dynamic_removed.ply"), static_pos, static_nrm, static_sem, static_idx)
    write_ply(os.path.join(OUT, "dense_dynamic_removed_points.ply"), static_pos, static_nrm, static_sem, None)
    if len(dyn_idx):
        dpos = pos[dyn_idx]; dnrm = nrm[dyn_idx]; drgb = sem_rgb[dyn_idx]
        write_ply(os.path.join(OUT, "dense_dynamic_only.ply"), dpos, dnrm, drgb, None)

    # labels JSON (compact arrays)
    labels_json = {
        "schema": "xunjing.dense_semantic.labels/1", "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "asset_id": "euroc_mh01_dense_vo01",
        "source_mesh": "dense_recon/out/dense.xmesh", "source_mesh_sha256": sha_file(MESH),
        "vertices": V, "triangles": T,
        "label_id_scheme": {"oiv7_object_ids": "0..600 = OIV7-601 class ids (canonicalised; currently only Person 381 detected)", "structure_heuristic_ids": {"65001": "floor", "65002": "wall_vertical", "65003": "ceiling_overhead"}, "unlabeled": 65535},
        "labels": [label_table[str(k)] for k in sorted(label_table.keys(), key=lambda x: int(x))],
        "histogram": class_hist,
        "vertices_compact": {
            "class_id": labels.tolist(),
            "source": source.tolist(),  # 0 unlabeled, 1 object detector, 2 structure heuristic
            "votes": votes_arr.tolist(),  # detector frame votes (0 for structure/unlabeled)
            "vote_share": [round(float(x), 3) for x in vote_share_arr.tolist()],
            "confidence": [round(float(x), 3) for x in conf_arr.tolist()],  # detector: vote_share*(1-exp(-votes/2)); structure: fixed 0.5 heuristic score; NOT probability
            "dynamic": [int(x) for x in dynamic.astype(np.uint8).tolist()],
        },
        "dynamic": {"label": "Person", "oiv7_id": 381, "vertices": dyn_n, "fraction": round(dyn_n / V, 5), "definition": "source=detector & class_id=381 (person canonicalised from COCO-320 person detections; OIV7 new-class detections were 0 on these grayscale frames)"},
        "notes": ["Detector semantic coverage is Person-only on EuRoC (grayscale warehouse; COCO bench/boat boxes were whole-scene and rejected by policy). OIV7-320 new_indoor(29) conf .25 produced 0 detections on all 57 frames (also 0 at conf .15/.20 sensitivity).",
                  "Structure labels (floor/wall/ceiling) are coarse geometric heuristics (relative height to nearest camera + normal.up), NOT a learned segmentation and not object classes; no semantic GT exists.",
                  "No semantic accuracy vs GT is claimed; 2D-box back-projection + depth consistency only."],
    }
    json.dump(labels_json, open(os.path.join(OUT, "dense_semantic_labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # dynamic removed labels (kept order)
    dr_labels = {"schema": "xunjing.dense_semantic.labels/1", "kind": "dynamic_removed_static_mesh", "source_vertices": V, "kept_vertices": int(len(kept_idx_old)), "kept_triangles": int(len(static_idx)),
                 "kept_original_index": kept_idx_old.tolist(), "class_id": static_labels.tolist(), "labels": labels_json["labels"], "note": "vertex order = dense_dynamic_removed.xmesh order; original vertex index kept in kept_original_index"}
    json.dump(dr_labels, open(os.path.join(OUT, "dense_dynamic_removed_labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # metrics
    timing_total = round((time.time() - t0) * 1000, 1)
    metrics = {
        "schema": "xunjing.dense_semantic.metrics/1", "task": "task-33 C dense semantic", "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "inputs": {"mesh": "dense_recon/out/dense.xmesh", "mesh_vertices": V, "mesh_triangles": T, "frames_total": len(frame_ids), "frames_detected": len(frames_out), "detection_frame_ids": sorted(frames_out.keys()),
                   "keyframes": "EuRoC MH01 7..119 step 2 (57); undistorted pinhole images from dense_recon/work/images; poses v3.1 map; K fx/fy/cx/cy", "intrinsics": {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "width": W, "height": H, "distortion": "images already undistorted to pinhole (dense_recon prepare_inputs); no D applied"},
                   "depth_consistency_source": "dense_recon/work/depth/frame_XXX.bin (same aligned depth used to build TSDF)"},
        "detection": {"providers": hybrid["providers"], "raw_counts": hybrid["raw_counts_by_provider_class"], "accepted_counts": dict(acc_counts), "rejected_counts": hybrid["rejected_counts_by_provider_class"],
                      "mesh_label_policy": hybrid["mesh_label_policy"], "frames_with_person_detection": sum(1 for fr in frames_out if any(d["accepted_for_mesh"] for d in frames_out[fr]["raw"])),
                      "sensitivity": {"coco_c025_person_boxes": 59, "coco_c025_person_frames": 54, "oiv7_new_c020_dets": 0, "oiv7_new_c015_dets": 0, "note": "from work/detections/coco320_c025.json, oiv7320_new_c020.json, oiv7320_new_c015.json; primary is COCO .35 + OIV7 new .25 per task spec"}},
        "voting": {"min_votes": MIN_VOTES, "vote_share_min": VOTE_SHARE_MIN, "depth_tol_rel": DEPTH_TOL, "box_inset_frac": BOX_INSET_FRAC,
                   "vertices_with_any_person_vote_nodepth": int((total_votes_nodepth >= 1).sum()), "vertices_with_ge2_votes_nodepth": int((total_votes_nodepth >= 2).sum()),
                   "vertices_with_ge1_depth_consistent_vote": int((total_votes >= 1).sum()), "vertices_with_ge2_votes": int((total_votes >= 2).sum()), "vertices_with_ge3_votes": int((total_votes >= 3).sum()),
                   "object_labeled_vertices": obj_n, "object_labeled_pct": round(100.0 * obj_n / V, 3),
                   "weak_single_vote_vertices": int(((total_votes == 1)).sum()),
                   "mean_object_votes": round(float(votes_arr[det_mask].mean()), 2) if obj_n else 0, "max_object_votes": int(votes_arr.max()),
                   "mean_vote_share_object": round(float(vote_share_arr[det_mask].mean()), 3) if obj_n else 0, "mean_confidence_object": round(float(conf_arr[det_mask].mean()), 3) if obj_n else 0,
                   "per_frame_box_hits_any": int(sum(s.get("box_hits_any", 0) for s in per_frame_stats)), "per_frame_box_hits_depth_ok": int(sum(s.get("box_hits_depth", 0) for s in per_frame_stats)),
                   "per_frame_stats": per_frame_stats},
        "coverage": {"total_vertices": V,
                     "object_semantic_vertices": obj_n, "object_semantic_pct": round(100.0 * obj_n / V, 3),
                     "structure_heuristic_vertices": struct_n, "structure_heuristic_pct": round(100.0 * struct_n / V, 3),
                     "unlabeled_vertices": unlab_n, "unlabeled_pct": round(100.0 * unlab_n / V, 3),
                     "labeled_total_vertices": obj_n + struct_n, "labeled_total_pct": round(100.0 * (obj_n + struct_n) / V, 3),
                     "headline": f"Object-level detector semantics only cover Person ({100.0*obj_n/V:.1f}% of vertices); structure heuristic adds floor/wall/ceiling ({100.0*struct_n/V:.1f}%); rest unlabeled ({100.0*unlab_n/V:.1f}%). Not a full semantic segmentation."},
        "class_histogram": class_hist,
        "dynamic": {"dynamic_vertices": dyn_n, "dynamic_pct": round(100.0 * dyn_n / V, 3), "dynamic_triangles": int(tri_dyn.sum()), "dynamic_triangles_pct": round(100.0 * tri_dyn.mean(), 3),
                    "sensitivity": {"vertices_with_ge1_person_vote": int((person_votes >= 1).sum()), "vertices_with_ge1_person_vote_nodepth": int((person_votes_nodepth >= 1).sum()), "note": "not removed; primary dynamic = Person-labelled vertices (>=2 depth-consistent votes)"},
                    "static_vertices": int(len(kept_idx_old)), "static_vertices_pct": round(100.0 * len(kept_idx_old) / V, 3), "static_triangles": int(len(static_idx)), "static_triangles_pct": round(100.0 * len(static_idx) / T, 3),
                    "removed_triangles_any_dynamic": int(tri_dyn.sum()), "removed_triangles_all_dynamic": int(dyn_only_tri.sum()), "unused_static_vertices_dropped": int(static_vertices.sum() - len(kept_idx_old)),
                    "topology_before": topo_before, "topology_after": topo_after, "boundary_edge_delta": topo_after["boundary_edges"] - topo_before["boundary_edges"],
                    "components_before": comp_before, "components_after": comp_after,
                    "note": "Static-only mesh removes every triangle touching a Person-labelled vertex (no inpainting); hole/boundary increase is expected and reported."},
        "structure_rule": {"definition": "hrel = (vertex - nearest_camera_center) dot up_nearest (up = -Rwc[:,1]); ndrel = normal dot up_nearest; applied only to non-detector vertices",
                           "floor": f"hrel <= {FLOOR_H} and ndrel > {FLOOR_MIN_NUP}", "ceiling": f"hrel >= {CEIL_H} and ndrel < {CEIL_MAX_NUP}", "wall": f"|ndrel| < {WALL_ABS_NUP} and {FLOOR_H} < hrel < {CEIL_H}",
                           "counts_before_person_override": {"floor": int(((hrel <= FLOOR_H) & (ndrel > FLOOR_MIN_NUP)).sum()), "ceiling": int(((hrel >= CEIL_H) & (ndrel < CEIL_MAX_NUP)).sum()), "wall": int(((np.abs(ndrel) < WALL_ABS_NUP) & (hrel > FLOOR_H) & (hrel < CEIL_H)).sum())},
                           "caveat": "coarse heuristic; EuRoC VO has relative scale/drift, mesh is fragmented/uneven; floor=lowest 5.6% height band etc.; no ground-truth semantic labels; not a learned segmentation."},
        "comparison_to_sparse_semantics": {"v3.1_sparse": "1 object / 6 semantic points (Person) in v3.1 map", "dense_object_semantic_vertices": obj_n, "dense_total_vertices": V, "dense_structure_heuristic_vertices": struct_n,
                                           "note": "Dense object labels are still Person-only; gain is per-vertex labels & dynamic removal on the dense mesh, not new object classes; compare 6 sparse semantic points vs N dense Person vertices."},
        "timing_ms": {**timings, "outputs_write_ms": round((time.time() - t4) * 1000, 1), "total_ms": timing_total},
        "outputs": {"labels_json": "dense_semantic_labels.json", "xlabels": "dense_semantic.xlabels", "semantic_xmesh": "dense_semantic.xmesh", "overlay_xmesh": "dense_semantic_overlay.xmesh", "semantic_ply": "dense_semantic_mesh.ply", "semantic_points_ply": "dense_semantic_points.ply",
                    "dynamic_removed_xmesh": "dense_dynamic_removed.xmesh", "dynamic_removed_ply": "dense_dynamic_removed.ply", "dynamic_removed_points_ply": "dense_dynamic_removed_points.ply", "dynamic_only_ply": "dense_dynamic_only.ply", "dynamic_removed_labels": "dense_dynamic_removed_labels.json"},
        "limitations": ["No semantic GT; no accuracy/precision/recall claim. Detections are 2D zero-shot COCO/OIV7 boxes on grayscale EuRoC (severe domain shift), not a segmentation model.",
                        "Object-level labels: Person only (53 frames, 53 boxes); COCO bench (5) and boat (1) were whole-scene boxes (area 38-72%, touching borders) rejected by geometric policy; OIV7 new-class detections = 0 at conf .25/.20/.15.",
                        "Structure labels are geometric heuristics on relative height/normal (no gravity alignment; VO drift/tilt); no plane fitting; 'wall' includes vertical racks/pipes; 'ceiling' includes overhead pipes; coarse only.",
                        "2D box back-projection + 25% depth tolerance + 2% box inset reduces occlusion/background leakage but boundary noise remains; person region may include some background vertices or miss ghost/smeared geometry from monocular TSDF.",
                        "Dynamic removal deletes triangles touching Person vertices without inpainting; boundary edges increase; static mesh is not watertight.",
                        "No temporal tracking; same person assumed across frames; moving person in TSDF may be smeared; no velocity/dynamic object classification beyond Person."]}
    json.dump(metrics, open(os.path.join(OUT, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[semantic] wrote outputs to {OUT}; total {timing_total/1000:.2f}s")
    # quick write of small json for shell convenience
    json.dump({"object_vertices": obj_n, "structure_vertices": struct_n, "unlabeled": unlab_n, "dynamic_vertices": dyn_n, "static_vertices": int(len(kept_idx_old)), "static_triangles": int(len(static_idx))}, open(os.path.join(DS, "results", "quick_summary.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
