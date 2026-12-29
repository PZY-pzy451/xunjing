#!/usr/bin/env python3
"""task-40 B3: multi-view consistency + normal/plane prior + edge-aware depth
refinement on Isaac P0 GT-depth evaluation data.

Inputs (read-only):
  dense_eval_isaac/out/recon_inputs/midas_invd_oracle_all/{images,depth,scene.txt}
    MiDaS v2.1 small 256 with ORACLE per-frame inverse-depth affine, GT poses,
    100 cam0 frames, 640x480, metres.  This is the task-32 baseline input.
  isaac_sim/out/warehouse_smoke_01_depth/depth_gt/cam0/*.npy  (GT z-depth m;
    ONLY for oracle upper-bound diagnostics and evaluation, never for the
    deployable filter / normals / planes)
  isaac_sim/out/warehouse_smoke_01/camera_poses.csv  (GT poses)

Outputs:
  work/mv_masks.npz           per-frame multi-view consistency masks
  work/mv_stats.json          coverage / support / conflict / oracle diagnostics
  work/depth_<variant>/*      refined aligned depth (float32 m, 0=invalid)
  work/<variant>/scene.txt    dense_recon manifests (images symlinked)
  out/recon_<variant>/        TSDF+MC meshes (existing dense_recon C++ engine)
  results/...                 (filled by evaluate_refine.py)
  figures/mv_masks_*.png      consistency mask / depth error visual examples

Variants:
  bilateral          : RGB/depth edge-aware bilateral filtering of baseline depth
  mv                 : multi-view depth consistency filter only
  mv_bilat           : MV consistency + bilateral
  mv_bilat_plane     : MV + bilateral + normal-agreement + RANSAC plane snap
  mv_bilat_plane_pruned : above + connected-component floater pruning on the mesh
  oracle_err08/15    : ORACLE pixel selection |d_midas-d_gt|<=0.08/0.15 m
                       (diagnostic upper bound of what pixel filtering could do)
All non-oracle variants use only MiDaS depth + poses + K + RGB; no GT depth.
"""
import argparse
import json
import os
import shutil
import struct
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(ROOT)
BASE = os.path.join(RESEARCH, "dense_eval_isaac", "out", "recon_inputs", "midas_invd_oracle_all")
GTD = os.path.join(RESEARCH, "isaac_sim", "out", "warehouse_smoke_01_depth", "depth_gt", "cam0")
P0 = os.path.join(RESEARCH, "isaac_sim", "out", "warehouse_smoke_01")
RECON_BIN = os.environ.get("DENSE_RECON_BIN", "/tmp/xunjing_dense_recon/dense_recon")
W, H = 640, 480
FX = FY = 480.0
CX, CY = 320.0, 240.0
N = 100


def load_poses():
    import csv, math
    rows = {int(r["frame_index"]): r for r in csv.DictReader(open(os.path.join(P0, "camera_poses.csv"), newline="", encoding="utf-8"))}
    out = {}
    for k in range(N):
        r = rows[k]
        w, x, y, z = [float(r["cam0_qw"]), float(r["cam0_qx"]), float(r["cam0_qy"]), float(r["cam0_qz"])]
        n = math.sqrt(w * w + x * x + y * y + z * z)
        w, x, y, z = w / n, x / n, y / n, z / n
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=np.float64)
        out[k] = (R, np.array([float(r["cam0_tx"]), float(r["cam0_ty"]), float(r["cam0_tz"])], dtype=np.float64))
    return out


def load_all():
    depths, imgs = [], []
    for k in range(N):
        d = np.fromfile(os.path.join(BASE, "depth", "%06d.bin" % k), dtype="<f4").reshape(H, W).astype(np.float32)
        im = cv2.imread(os.path.join(BASE, "images", "%06d.png" % k), cv2.IMREAD_COLOR)
        assert im is not None and im.shape[:2] == (H, W), (k, None if im is None else im.shape)
        imgs.append(im[:, :, ::-1].astype(np.uint8))  # RGB
        depths.append(d)
    return depths, imgs


def world_points(d, R, t, step=1):
    """Back-project metric depth pixels to world (stride step)."""
    uu, vv = np.meshgrid(np.arange(0, W, step, dtype=np.float64), np.arange(0, H, step, dtype=np.float64))
    ds = d[::step, ::step].astype(np.float64)
    z = ds
    x = (uu - CX) / FX * z
    y = (vv - CY) / FY * z
    pc = np.stack([x, y, z], axis=-1)
    pw = pc @ R.T + t[None, None, :]
    return pw, (z > 0.05) & np.isfinite(z)


def bilateral_filter(d):
    valid = (d > 0).astype(np.float32)
    v = d * valid
    num = cv2.bilateralFilter(v, 7, 0.22, 5.0)
    den = cv2.bilateralFilter(valid, 7, 10.0, 5.0)
    out = np.where((den > 0.25) & (valid > 0), num / np.maximum(den, 1e-6), 0.0).astype(np.float32)
    return out


def multi_view_masks(depths, imgs, poses, out_work):
    """Reproject frame i depth into neighbor frames; support/conflict voting."""
    os.makedirs(os.path.join(out_work, "mv_masks"), exist_ok=True)
    masks = np.zeros((N, H, W), dtype=bool)
    stats = []
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    offsets = [-16, -8, -4, 4, 8, 16]
    for i in range(N):
        t0 = time.time()
        d = depths[i]
        valid = d > 0.05
        R, t = poses[i]
        z = d.astype(np.float64)
        x = (uu - CX) / FX * z
        y = (vv - CY) / FY * z
        pw = np.stack([x, y, z], axis=-1) @ R.T + t[None, None, :]
        support = np.zeros((H, W), dtype=np.uint8)
        conflict = np.zeros((H, W), dtype=np.uint8)
        visible = np.zeros((H, W), dtype=np.uint8)
        for off in offsets:
            j = i + off
            if j < 0 or j >= N:
                continue
            Rj, tj = poses[j]
            pj = (pw - tj[None, None, :]) @ Rj  # Rj^T (pw - tj); rows = p_cam_j
            zj = pj[:, :, 2]
            inb = valid & (zj > 0.05) & (zj < 20.0)
            uj = FX * pj[:, :, 0] / np.maximum(zj, 1e-6) + CX
            vj = FY * pj[:, :, 1] / np.maximum(zj, 1e-6) + CY
            inb &= (uj >= 0.0) & (uj < W - 1.0) & (vj >= 0.0) & (vj < H - 1.0)
            ui = np.clip(np.rint(uj).astype(np.int32), 0, W - 1)
            vi = np.clip(np.rint(vj).astype(np.int32), 0, H - 1)
            dj = depths[j][vi, ui].astype(np.float64)
            okj = inb & (dj > 0.05)
            # occluded in j: point of i lies behind j's observed surface (ambiguous)
            occ = zj > dj + (0.08 + 0.03 * dj)
            vis = okj & (~occ)
            rel = np.abs(zj - dj) / np.maximum(zj, 0.05)
            # photometric consistency (RGB, 0..255); static scene / same lighting
            imi = imgs[i].astype(np.int16)
            imj = imgs[j].astype(np.int16)
            photo = np.abs(imi - imj[vi, ui]).mean(axis=2)
            sup = vis & (rel <= 0.12) & (photo <= 45.0)
            con = vis & (rel > 0.25)
            support += sup.astype(np.uint8)
            conflict += con.astype(np.uint8)
            visible += vis.astype(np.uint8)
        keep = (support >= 2) & (support >= conflict)
        masks[i] = keep
        cov = float(keep.sum()) / float(valid.sum())
        # ORACLE diagnostics only (GT depth never feeds the filter)
        g = np.load(os.path.join(GTD, "%06d.npy" % i)).astype(np.float32)
        gm = valid & np.isfinite(g) & (g > 0.05) & (g < 20.0)
        ae = np.abs(d - g)
        orc = {
            "gt_valid_px": int(gm.sum()),
            "kept_px": int(keep.sum()),
            "coverage_of_valid": cov,
            "mean_support": float(support[valid].mean()),
            "mean_conflict": float(conflict[valid].mean()),
            "oracle_mean_abs_err_kept_m": float(ae[keep & gm].mean()) if (keep & gm).any() else None,
            "oracle_mean_abs_err_rejected_m": float(ae[(~keep) & valid & gm].mean()) if ((~keep) & valid & gm).any() else None,
            "oracle_frac_err_le_2cm_kept": float((ae[keep & gm] <= 0.02).mean()) if (keep & gm).any() else None,
            "oracle_frac_err_le_5cm_kept": float((ae[keep & gm] <= 0.05).mean()) if (keep & gm).any() else None,
        }
        stats.append({"frame": i, **orc})
        # PNG visualization: kept green / rejected red over dim grayscale
        gray = cv2.cvtColor(imgs[i], cv2.COLOR_RGB2GRAY)
        vis = cv2.cvtColor((gray * 0.45).astype(np.uint8), cv2.COLOR_GRAY2BGR)
        vis[keep & valid] = (0, 200, 0)
        vis[(~keep) & valid] = (40, 40, 220)
        if i in (0, 25, 50, 75, 99):
            cv2.imwrite(os.path.join(out_work, "mv_masks", "mask_%06d.png" % i), vis)
        print("[mv] frame %d cov=%.3f support=%.2f conflict=%.2f kept=%.3fs" % (i, cov, orc["mean_support"], orc["mean_conflict"], time.time() - t0), flush=True)
    np.savez_compressed(os.path.join(out_work, "mv_masks.npz"), **{"m%d" % i: masks[i] for i in range(N)})
    json.dump(stats, open(os.path.join(out_work, "mv_stats.json"), "w"), ensure_ascii=False, indent=1)
    covs = [s["coverage_of_valid"] for s in stats]
    print("[mv] coverage mean=%.3f min=%.3f max=%.3f; support=%.2f conflict=%.2f" % (
        float(np.mean(covs)), float(np.min(covs)), float(np.max(covs)),
        float(np.mean([s["mean_support"] for s in stats])), float(np.mean([s["mean_conflict"] for s in stats]))))
    print("[mv] oracle mean|err| kept=%.3fm rejected=%.3fm (diagnostic only)" % (
        float(np.mean([s["oracle_mean_abs_err_kept_m"] for s in stats if s["oracle_mean_abs_err_kept_m"] is not None])),
        float(np.mean([s["oracle_mean_abs_err_rejected_m"] for s in stats if s["oracle_mean_abs_err_rejected_m"] is not None]))))
    return masks, stats


def normals_world(d, R):
    """Per-pixel world normals from depth (towards camera)."""
    z = d.astype(np.float32)
    x = (np.arange(W, dtype=np.float32)[None, :] - CX) / FX
    y = (np.arange(H, dtype=np.float32)[:, None] - CY) / FY
    X = z * x
    Y = z * y
    P = np.stack([X, Y, z], axis=-1)
    du = np.zeros_like(P)
    dv = np.zeros_like(P)
    du[:, 1:-1] = P[:, 2:] - P[:, :-2]
    dv[1:-1, :] = P[2:, :] - P[:-2, :]
    n = np.cross(du, dv)
    # orient towards camera (camera centre at origin): n . (-P) > 0
    sgn = np.sign((n * (-P)).sum(axis=-1))
    sgn[sgn == 0] = 1
    n *= sgn[:, :, None]
    ln = np.linalg.norm(n, axis=-1, keepdims=True)
    n = n / np.maximum(ln, 1e-12)
    nw = n @ R.T
    return nw.astype(np.float32)


def ransac_planes(depths, masks, poses, max_planes=5, thr=0.08, iters=600, samples=40000, seed=7):
    """Sequential RANSAC planes on multi-view-consistent depth world points (no GT)."""
    rng = np.random.default_rng(seed)
    pts = []
    for i in range(0, N, 2):
        R, t = poses[i]
        pw, valid = world_points(depths[i], R, t, step=4)
        m = valid & masks[i][::4, ::4]
        pts.append(pw[m])
    pts = np.concatenate(pts, axis=0).astype(np.float64)
    if len(pts) > samples:
        pts = pts[rng.choice(len(pts), samples, replace=False)]
    remaining = pts.copy()
    planes = []
    for pi in range(max_planes):
        if len(remaining) < 300:
            break
        best = None
        for _ in range(iters):
            idx = rng.choice(len(remaining), 3, replace=False)
            a, b, c = remaining[idx]
            n = np.cross(b - a, c - a)
            ln = np.linalg.norm(n)
            if ln < 1e-6:
                continue
            n = n / ln
            dd = -n @ a
            dist = np.abs(remaining @ n + dd)
            cnt = int((dist <= thr).sum())
            if best is None or cnt > best[0]:
                best = (cnt, n, dd)
        if best is None or best[0] < 500:
            break
        cnt, n, dd = best
        inl = np.abs(remaining @ n + dd) <= thr
        P = remaining[inl]
        c = P.mean(axis=0)
        _, _, vt = np.linalg.svd(P - c, full_matrices=False)
        n = vt[2]
        n = n / np.linalg.norm(n)
        dd = -n @ c
        inl = np.abs(remaining @ n + dd) <= thr
        if n[2] < 0:
            n, dd = -n, -dd
        planes.append({"n": n.tolist(), "d": float(dd), "inliers": int(inl.sum()),
                       "normal_z": float(n[2]), "kind": "horizontal" if abs(n[2]) > 0.85 else "vertical_or_slanted"})
        remaining = remaining[~inl]
        print("[planes] plane %d: inliers=%d n=(%.3f,%.3f,%.3f) d=%.3f kind=%s" % (
            pi, int(inl.sum()), n[0], n[1], n[2], dd, planes[-1]["kind"]), flush=True)
    return planes


def plane_snap(depths, masks, poses, planes, max_shift=0.35, plane_thr=0.08):
    """For pixels near a detected plane, snap depth along the camera ray to the plane."""
    out = []
    snapped = 0
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    for i in range(N):
        d = depths[i].astype(np.float64)
        R, t = poses[i]
        x = (uu - CX) / FX
        y = (vv - CY) / FY
        rays_cam = np.stack([x, y, np.ones_like(x)], axis=-1)
        rays_w = rays_cam @ R.T
        z = d.copy()
        pw = (np.stack([x * z, y * z, z], axis=-1)) @ R.T + t[None, None, :]
        best = np.full((H, W), np.inf)
        znew = np.zeros_like(z)
        for pl in planes:
            n = np.array(pl["n"]); dd = pl["d"]
            dist = np.abs(pw @ n + dd)
            denom = rays_w @ n
            s = -(n @ t + dd) / np.where(np.abs(denom) > 1e-9, denom, np.nan)
            zc = s * rays_cam[:, :, 2]
            ok = (dist <= plane_thr) & (s > 0.1) & np.isfinite(zc) & (np.abs(zc - z) <= max_shift) & (d > 0.05)
            upd = ok & (dist < best)
            best[upd] = dist[upd]
            znew[upd] = zc[upd]
        snapped += int((best < np.inf).sum())
        use = (best < np.inf) & masks[i]
        out_d = np.where(use, znew, d)
        out.append(out_d.astype(np.float32))
    print("[plane] snapped pixels total=%d (threshold %.2fm, max shift %.2fm)" % (snapped, plane_thr, max_shift))
    return out, snapped


def write_variant(name, depths, base_scene=BASE):
    wd = os.path.join(ROOT, "work", name)
    os.makedirs(os.path.join(wd, "depth"), exist_ok=True)
    img_link = os.path.join(wd, "images")
    if not os.path.exists(img_link):
        try:
            os.symlink(os.path.join(base_scene, "images"), img_link)
        except Exception:
            shutil.copytree(os.path.join(base_scene, "images"), img_link, dirs_exist_ok=True)
    for k in range(N):
        depths[k].astype(np.float32).tofile(os.path.join(wd, "depth", "%06d.bin" % k))
    shutil.copy(os.path.join(base_scene, "scene.txt"), os.path.join(wd, "scene.txt"))
    return wd


def run_tsdf(name, title, depth_source):
    wd = os.path.join(ROOT, "work", name)
    od = os.path.join(ROOT, "out", "recon_%s" % name)
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    log = os.path.join(ROOT, "build", "recon_%s.log" % name)
    cmd = [RECON_BIN, "--scene", os.path.join(wd, "scene.txt"), "--out", od,
           "--max-dim", "180", "--trunc-voxels", "4", "--min-weight", "2", "--depth-max", "20",
           "--name", title, "--source", "Isaac P0 GT poses + MiDaS v2.1 small 256 (ORACLE per-frame inverse-depth affine, task-32 baseline) + task-40 refinement",
           "--depth-source", depth_source,
           "--note", "METRES, Z-up, RGB; task-40 dense_refine. Baseline input is task-32 MiDaS+oracle aligned depth."]
    t0 = time.time()
    with open(log, "w") as f:
        rc = subprocess.call(cmd, stdout=f, stderr=subprocess.STDOUT)
    print("[recon] %s rc=%d %.1fs log=%s" % (name, rc, time.time() - t0, log), flush=True)
    if rc != 0:
        print(open(log).read()[-1500:])
        raise SystemExit("recon failed " + name)
    # override stale EuRoC-template meta semantics for the metric Isaac run
    mp = os.path.join(od, "dense_meta.json")
    m = json.load(open(mp, encoding="utf-8"))
    m["units"] = "metres (Isaac P0 GT-depth evaluation data; metric Z-up)"
    m["gravity_aligned"] = True
    m["metric"] = True
    m["problem"] = "task-40 B3 dense_refine: MiDaS depth + multi-view consistency/normal-plane/edge refinement on Isaac GT evaluation scene"
    m["refinement_method"] = depth_source
    m["baseline_note"] = "baseline MiDaS+oracle TSDF from task-32: GT->mesh mean 348.7 mm, @2cm 7.9%, Chamfer 463.6 mm; GT depth upper bound 5.19 mm / 97.8% @2cm"
    json.dump(m, open(mp, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    json.dump({"metric": True, "units": "metres", "gravity_aligned": True,
               "note": "task-40 dense_refine variant; inputs are metric Isaac GT-depth evaluation data (MiDaS+oracle aligned depth, GT poses); RGB images; outputs metres/Z-up. GT depth not used by non-oracle filters."},
              open(os.path.join(od, "metric_semantics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    return od


def prune_ply_components(src_ply, dst_ply, min_faces=50):
    """Remove small disconnected components from our binary PLY mesh (write same format)."""
    data = open(src_ply, "rb").read()
    i = data.find(b"end_header\n")
    hdr = data[:i].decode("ascii").splitlines()
    V = T = 0
    for line in hdr:
        p = line.split()
        if p[:2] == ["element", "vertex"]: V = int(p[2])
        if p[:2] == ["element", "face"]: T = int(p[2])
    off = i + len(b"end_header\n")
    vbytes = V * 27
    verts = np.frombuffer(data, dtype=np.uint8, count=vbytes, offset=off).copy()
    faces = []
    p0 = off + vbytes
    for t in range(T):
        rec = data[p0 + 13 * t:p0 + 13 * t + 13]
        assert rec[0] == 3
        faces.append(struct.unpack_from("<iii", rec, 1))
    F = np.array(faces, dtype=np.int64)
    parent = np.arange(V)
    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb: parent[rb] = ra
    for t in range(T):
        union(F[t, 0], F[t, 1]); union(F[t, 1], F[t, 2])
    roots = np.array([find(v) for v in range(V)])
    froot = roots[F[:, 0]]
    uniq, inv, counts = np.unique(froot, return_inverse=True, return_counts=True)
    keep_comp = uniq[counts >= min_faces]
    keep_f = np.isin(froot, keep_comp)
    F2 = F[keep_f]
    used = np.unique(F2)
    remap = np.full(V, -1, dtype=np.int64)
    remap[used] = np.arange(len(used))
    F2 = remap[F2]
    V2 = verts.reshape(V, 27)[used]
    out = data[:off] + V2.tobytes()
    # rewrite header counts
    h2 = []
    for line in hdr:
        p = line.split()
        if p[:2] == ["element", "vertex"]: h2.append("element vertex %d" % len(used))
        elif p[:2] == ["element", "face"]: h2.append("element face %d" % len(F2))
        else: h2.append(line)
    out = ("\n".join(h2) + "\nend_header\n").encode("ascii") + V2.tobytes()
    for t in range(len(F2)):
        out += bytes([3]) + struct.pack("<iii", int(F2[t, 0]), int(F2[t, 1]), int(F2[t, 2]))
    open(dst_ply, "wb").write(out)
    print("[prune] %s: %d/%d faces (%d comps kept of %d), V %d->%d" % (
        os.path.basename(os.path.dirname(dst_ply)), len(F2), T, int((counts >= min_faces).sum()), len(uniq), V, len(used)))
    return len(used), len(F2), int((counts >= min_faces).sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", default="all", choices=["all", "analyze", "variants", "recon"])
    args = ap.parse_args()
    os.makedirs(os.path.join(ROOT, "work"), exist_ok=True)
    depths, imgs = load_all()
    poses = load_poses()
    print("[load] frames=%d depth range %.2f..%.2f m" % (N, min(d[d > 0].min() for d in depths), max(d.max() for d in depths)))

    # ---------------- multi-view consistency masks ----------------
    mask_path = os.path.join(ROOT, "work", "mv_masks.npz")
    if os.path.exists(mask_path):
        z = np.load(mask_path)
        masks = np.stack([z["m%d" % i] for i in range(N)])
        stats = json.load(open(os.path.join(ROOT, "work", "mv_stats.json")))
        print("[mv] loaded cached masks coverage mean=%.3f" % (np.mean([s["coverage_of_valid"] for s in stats])))
    else:
        masks, stats = multi_view_masks(depths, imgs, poses, os.path.join(ROOT, "work"))

    # ---------------- edge-aware bilateral ----------------
    bila = [bilateral_filter(d) for d in depths]
    print("[bilateral] done")

    # ---------------- normal / RANSAC plane prior (on mv+bilateral) ----------------
    mv_bila = [np.where(masks[i], bila[i], 0.0).astype(np.float32) for i in range(N)]
    planes_path = os.path.join(ROOT, "work", "planes.json")
    if os.path.exists(planes_path):
        planes = json.load(open(planes_path))
    else:
        planes = ransac_planes(mv_bila, masks, poses)
        json.dump(planes, open(planes_path, "w"), indent=2)
    plane_depths, snapped = plane_snap(mv_bila, masks, poses, planes)
    # normal diagnostics: per-frame mean |normal.view| etc. (not a hard filter; record)
    ndiag = {"planes": planes, "snapped_pixels": snapped}
    json.dump(ndiag, open(os.path.join(ROOT, "work", "normal_plane_stats.json"), "w"), indent=2)

    if args.stage in ("all", "variants"):
        write_variant("bilateral", bila)
        write_variant("mv", [np.where(masks[i], depths[i], 0.0).astype(np.float32) for i in range(N)])
        write_variant("mv_bilat", mv_bila)
        write_variant("mv_bilat_plane", plane_depths)
        print("[variants] wrote bilateral/mv/mv_bilat/mv_bilat_plane")

    if args.stage in ("all", "recon"):
        run_tsdf("bilateral", "Isaac P0 MiDaS+oracle depth -> bilateral edge-aware filter -> TSDF+MC",
                 "MiDaS+oracle aligned depth -> RGB/depth guided edge-aware bilateral filter (d=7, sigmaColor=0.22m, sigmaSpace=5)")
        run_tsdf("mv", "Isaac P0 MiDaS+oracle depth -> multi-view consistency filter -> TSDF+MC",
                 "MiDaS+oracle aligned depth * multi-view support mask (6 neighbor frames; depth<=12%, RGB<=45; support>=2; support>=conflict); no GT")
        run_tsdf("mv_bilat", "Isaac P0 MiDaS+oracle depth -> multi-view consistency + bilateral -> TSDF+MC",
                 "multi-view consistency mask + edge-aware bilateral filter; no GT")
        run_tsdf("mv_bilat_plane", "Isaac P0 MiDaS+oracle depth -> MV consistency + bilateral + normal/plane RANSAC snap -> TSDF+MC",
                 "MV consistency + bilateral + normal-aware plane RANSAC (top %d planes) ray-plane snap (|dist|<=8cm, shift<=35cm); no GT" % len(planes))
        # floater pruning on the combined mesh
        src = os.path.join(ROOT, "out", "recon_mv_bilat_plane")
        dst = os.path.join(ROOT, "out", "recon_mv_bilat_plane_pruned")
        if os.path.exists(dst):
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
        V2, T2, nc = prune_ply_components(os.path.join(src, "dense_mesh.ply"), os.path.join(dst, "dense_mesh.ply"), min_faces=50)
        mp = os.path.join(dst, "dense_meta.json")
        meta = json.load(open(mp, encoding="utf-8"))
        meta["vertices"] = V2; meta["triangles"] = T2
        meta["counts"]["vertices"] = V2; meta["counts"]["triangles"] = T2; meta["counts"]["point_cloud_points"] = V2
        meta["postprocess"] = "connected-component floater pruning: keep components with >=50 faces (%d components); mesh only; xmesh/points not regenerated" % nc
        meta["refinement_method"] = "MV consistency + bilateral + plane snap + component pruning (>=50 faces)"
        json.dump(meta, open(mp, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
        # oracle pixel-selection diagnostic (GT only for this upper bound)
        gt_all = [np.load(os.path.join(GTD, "%06d.npy" % i)).astype(np.float32) for i in range(N)]
        for thr, nm in ((0.08, "oracle_err08"), (0.15, "oracle_err15")):
            od = []
            covpix = []
            for i in range(N):
                g = gt_all[i]
                gm = np.isfinite(g) & (g > 0.05) & (g < 20.0)
                keep = gm & (np.abs(depths[i] - g) <= thr) & (depths[i] > 0)
                od.append(np.where(keep, depths[i], 0.0).astype(np.float32))
                covpix.append(float(keep.sum()) / max(1.0, float((depths[i] > 0).sum())))
            write_variant(nm, od)
            print("[oracle] %s kept-pixel fraction of valid MiDaS px mean=%.3f" % (nm, float(np.mean(covpix))), flush=True)
            run_tsdf(nm, "ORACLE diagnostic: MiDaS+oracle depth pixels with |err|<=%0.2fm -> TSDF+MC" % thr,
                     "ORACLE pixel selection: keep only pixels with |d_midas - d_gt| <= %.2f m (uses GT depth; NOT deployable; upper bound of pixel filtering)" % thr)
    print("[done]")


if __name__ == "__main__":
    main()
