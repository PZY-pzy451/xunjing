#!/usr/bin/env python3
"""EuRoC (no GT) qualitative check: multi-view consistency mask coverage on the
57-keyframe task-26/29-aligned MiDaS depth (undistorted pinhole, VO units),
plus TSDF mesh before/after mask (only topology/counts; no accuracy claim).
Writes work/euroc_mv_stats.json, figures/euroc_mv_masks.png, out/recon_euroc_mv.
"""
import json, os, shutil, subprocess, sys
import numpy as np
import cv2
import struct

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(ROOT)
WORK = os.path.join(RESEARCH, "dense_recon", "work")
OUT = os.path.join(ROOT, "out", "recon_euroc_mv")


def parse_scene(path):
    W = H = 0; fx = fy = cx = cy = 0.0; frames = []
    for line in open(path):
        p = line.split()
        if not p or p[0].startswith("#"): continue
        if p[0] == "width": W = int(p[1])
        elif p[0] == "height": H = int(p[1])
        elif p[0] == "fx": fx = float(p[1])
        elif p[0] == "fy": fy = float(p[1])
        elif p[0] == "cx": cx = float(p[1])
        elif p[0] == "cy": cy = float(p[1])
        elif p[0] == "frame":
            R = np.array([float(x) for x in p[4:13]]).reshape(3, 3)
            t = np.array([float(x) for x in p[13:16]])
            frames.append({"frame": int(p[1]), "image": p[2], "depth": p[3], "R": R, "t": t})
    return W, H, fx, fy, cx, cy, frames


def main():
    W, H, fx, fy, cx, cy, frames = parse_scene(os.path.join(WORK, "scene.txt"))
    N = len(frames)
    depths = [np.fromfile(os.path.join(WORK, f["depth"]), dtype="<f4").reshape(H, W) for f in frames]
    imgs = [cv2.imread(os.path.join(WORK, f["image"]), cv2.IMREAD_COLOR) for f in frames]
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    masks = np.zeros((N, H, W), np.uint8)
    stats = []
    for i in range(N):
        d = depths[i]; valid = d > 0.05
        R, t = frames[i]["R"], frames[i]["t"]
        z = d.astype(np.float64); x = (uu - cx) / fx * z; y = (vv - cy) / fy * z
        pw = np.stack([x, y, z], -1) @ R.T + t[None, None, :]
        sup = np.zeros((H, W), np.uint8); con = np.zeros((H, W), np.uint8); visc = np.zeros((H, W), np.uint8)
        for off in (-8, -4, -2, 2, 4, 8):
            j = i + off
            if j < 0 or j >= N: continue
            Rj, tj = frames[j]["R"], frames[j]["t"]
            pj = (pw - tj[None, None, :]) @ Rj
            zj = pj[:, :, 2]
            inb = valid & (zj > 0.05)
            uj = fx * pj[:, :, 0] / np.maximum(zj, 1e-6) + cx; vj = fy * pj[:, :, 1] / np.maximum(zj, 1e-6) + cy
            inb &= (uj >= 0) & (uj < W - 1) & (vj >= 0) & (vj < H - 1)
            ui = np.clip(np.rint(uj).astype(int), 0, W - 1); vi = np.clip(np.rint(vj).astype(int), 0, H - 1)
            dj = depths[j][vi, ui].astype(np.float64)
            ok = inb & (dj > 0.05)
            occ = zj > dj + (0.08 + 0.03 * dj)
            vis = ok & (~occ)
            rel = np.abs(zj - dj) / np.maximum(zj, 0.05)
            photo = np.abs(imgs[i].astype(np.int16) - imgs[j][vi, ui].astype(np.int16)).mean(axis=2)
            sup += (vis & (rel <= 0.12) & (photo <= 45)).astype(np.uint8)
            con += (vis & (rel > 0.25)).astype(np.uint8); visc += vis.astype(np.uint8)
        keep = (sup >= 2) & (sup >= con)
        masks[i] = keep.astype(np.uint8)
        stats.append({"frame": frames[i]["frame"], "coverage_of_valid": float(keep.sum()) / max(1, int(valid.sum())),
                      "mean_support": float(sup[valid].mean()), "mean_conflict": float(con[valid].mean())})
        if i in (0, N // 2, N - 1):
            gray = cv2.cvtColor(imgs[i], cv2.COLOR_BGR2GRAY)
            visimg = cv2.cvtColor((gray * 0.45).astype(np.uint8), cv2.COLOR_GRAY2BGR)
            visimg[keep & valid] = (0, 200, 0); visimg[(~keep) & valid] = (40, 40, 220)
            cv2.imwrite(os.path.join(ROOT, "figures", "euroc_mv_mask_%03d.png" % frames[i]["frame"]), visimg)
    cov = [s["coverage_of_valid"] for s in stats]
    print("[euroc] frames=%d MV coverage mean=%.3f min=%.3f max=%.3f support=%.2f conflict=%.2f" % (
        N, np.mean(cov), np.min(cov), np.max(cov), np.mean([s["mean_support"] for s in stats]), np.mean([s["mean_conflict"] for s in stats])))
    json.dump({"frames": N, "coverage_mean": float(np.mean(cov)), "coverage_min": float(np.min(cov)), "coverage_max": float(np.max(cov)),
               "mean_support": float(np.mean([s["mean_support"] for s in stats])), "mean_conflict": float(np.mean([s["mean_conflict"] for s in stats])),
               "note": "EuRoC has no GT; VO relative units; same thresholds as Isaac MV filter (depth<=12%, photo<=45, support>=2, support>=conflict); qualitative only",
               "per_frame": stats}, open(os.path.join(ROOT, "work", "euroc_mv_stats.json"), "w"), indent=1)
    # optionally TSDF masked EuRoC variant (no GT)
    wd = os.path.join(ROOT, "work", "euroc_mv")
    os.makedirs(os.path.join(wd, "depth"), exist_ok=True)
    if not os.path.exists(os.path.join(wd, "images")):
        os.symlink(os.path.join(WORK, "images"), os.path.join(wd, "images"))
    for i in range(N):
        d = depths[i]; m = masks[i].astype(bool)
        np.where(m, d, 0.0).astype(np.float32).tofile(os.path.join(wd, "depth", os.path.basename(frames[i]["depth"])))
    # NOTE: task-26 work/scene.txt has ABSOLUTE paths into dense_recon/work;
    # rewrite depth paths so the masked files in work/euroc_mv/depth are used.
    out_lines = []
    for line in open(os.path.join(WORK, "scene.txt"), encoding="utf-8"):
        p = line.split()
        if p and p[0] == "frame":
            p[2] = os.path.join(wd, "images", os.path.basename(p[2]))
            p[3] = os.path.join(wd, "depth", os.path.basename(p[3]))
            out_lines.append(" ".join(p) + "\n")
        else:
            out_lines.append(line)
    open(os.path.join(wd, "scene.txt"), "w", encoding="utf-8").writelines(out_lines)
    binp = os.environ.get("DENSE_RECON_BIN", "/tmp/xunjing_dense_recon/dense_recon")
    rc = subprocess.call([binp, "--scene", os.path.join(wd, "scene.txt"), "--out", OUT, "--max-dim", "160",
                          "--min-weight", "3", "--trunc-voxels", "4", "--depth-max", "40",
                          "--name", "EuRoC 57KF MiDaS + MV consistency (qualitative, no GT)",
                          "--source", "EuRoC MH01 v3.1 VO + MiDaS aligned depth (task-26/29)", "--depth-source", "MV consistency masked depth",
                          "--note", "EuRoC qualitative only; VO relative units; no GT"], stdout=open(os.path.join(ROOT, "build", "recon_euroc_mv.log"), "w"), stderr=subprocess.STDOUT)
    print("[euroc] masked TSDF rc=%d" % rc)
    if rc == 0:
        mj = json.load(open(os.path.join(OUT, "dense_meta.json")))
        print("[euroc] masked mesh V=%d T=%d manifold=%s" % (mj["counts"]["vertices"], mj["counts"]["triangles"], mj["manifold"]))


if __name__ == "__main__":
    main()
