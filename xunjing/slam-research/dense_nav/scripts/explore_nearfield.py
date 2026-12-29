#!/usr/bin/env python3
"""Exploration for task-41: gravity anchor + free-space ray carving from keyframe depth+poses."""
import numpy as np, struct, os, json, math, time
from collections import deque
R = r"D:\视觉仓储\xunjing\slam-research"
DN = os.path.join(R, "dense_nav")

# ---------- load scene ----------
frames = []; Rwc = []; twc = []
for ln in open(os.path.join(R, "dense_recon", "work", "scene.txt"), encoding="utf-8"):
    if ln.startswith("frame "):
        p = ln.split(); frames.append(int(p[1])); Rwc.append(np.array([float(x) for x in p[4:13]]).reshape(3, 3)); twc.append([float(p[-3]), float(p[-2]), float(p[-1])])
frames = np.array(frames); Rwc = np.array(Rwc); twc = np.array(twc)

# ---------- GT anchors (positions/orientations only for gravity+scale anchor) ----------
ts = [int(ln.split(",")[0]) for ln in open(os.path.join(R, "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "data.csv"), encoding="utf-8") if not ln.startswith("#")]
ts = np.array(ts)
gt = np.array([[float(x) for x in ln.split(",")[:8]] for ln in open(os.path.join(R, "datasets", "Euroc", "MH_01_easy", "mav0", "state_groundtruth_estimate0", "data.csv"), encoding="utf-8") if not ln.startswith("#")])
txt = open(os.path.join(R, "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml"), encoding="utf-8").read(); i = txt.find("data:"); j = txt.find("[", i); k = txt.find("]", j); Tbc = np.array([float(x) for x in txt[j + 1:k].replace("\n", " ").split(",")]).reshape(4, 4); Rbc = Tbc[:3, :3]; tbc = Tbc[:3, 3]
gt_t = gt[:, 0] / 1e9; sel = []; gR = []; gp = []
for fi in frames:
    t = ts[fi] / 1e9; kk = int(np.argmin(np.abs(gt_t - t)))
    if abs(gt_t[kk] - t) <= 0.01:
        qw, qx, qy, qz = gt[kk, 4:8]; p = gt[kk, 1:4]
        Rwb = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)], [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)], [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        sel.append(fi); gR.append(Rwb @ Rbc); gp.append(p + Rwb @ tbc)
sel = np.array(sel); gR = np.array(gR); gp = np.array(gp); idx = [int(np.where(frames == f)[0][0]) for f in sel]
Hm = sum(a @ b.T for a, b in zip(gR, Rwc[idx])); U, S, Vt = np.linalg.svd(Hm); D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt)); Ral = U @ D @ Vt
angs = [math.degrees(math.acos(np.clip((np.trace(gR[i].T @ Ral @ Rwc[idx[i]]) - 1) / 2, -1, 1))) for i in range(len(sel))]
up = Ral.T @ np.array([0, 0, 1.0]); up /= np.linalg.norm(up)
src = twc[idx]; mu_s = src.mean(0); mu_d = gp.mean(0); X = src - mu_s; Y = gp - mu_d; C = Y.T @ X / len(src); Uu, Dd, Vv = np.linalg.svd(C); Sd = np.eye(3)
if np.linalg.det(Uu) * np.linalg.det(Vv) < 0: Sd[2, 2] = -1
Rsim = Uu @ Sd @ Vv; s = float(np.trace(np.diag(Dd) @ Sd) / ((X ** 2).sum() / len(src))); t_ = mu_d - s * Rsim @ mu_s
err = np.linalg.norm(s * (Rsim @ src.T).T + t_ - gp, axis=1)
print("anchor frames", len(sel), "up(gravity in VO)", np.round(up, 4), "scale s(m/unit)", round(s, 5), "pos RMS m", round(float(np.sqrt((err ** 2).mean())), 4), "rot residual mean/max deg", round(float(np.mean(angs)), 2), round(float(np.max(angs)), 2))

# ---------- mesh ----------
Xp = os.path.join(R, "dense_recon", "out", "dense.xmesh"); b = open(Xp, "rb").read(); magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0); po, no, co, io, fl = struct.unpack_from("<IIIII", b, 44)
P = np.frombuffer(b, dtype="<f4", count=V * 3, offset=po).reshape(V, 3).astype(np.float64); I = np.frombuffer(b, dtype="<u4", count=T * 3, offset=io).reshape(T, 3).astype(np.int64); tri = P[I]; C = tri.mean(1)
cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); tw2 = np.linalg.norm(cr, axis=1); good = tw2 > 1e-9; nrm = cr / np.maximum(tw2[:, None], 1e-12); area = 0.5 * tw2
# gravity ground RANSAC
hf = C @ up; ny = nrm @ up; ch_all = twc @ up
above = ch_all.min() - 0.2; selm = (ny > 0.8) & good & (hf < above); cand = np.where(selm)[0]; rng = np.random.default_rng(7); best = None
for _ in range(4000):
    dd = float(hf[int(rng.choice(cand))]); inl = selm & (np.abs(hf - dd) < 0.35); sc = float(area[inl].sum())
    if best is None or sc > best[0]: best = (sc, dd)
inl = selm & (np.abs(hf - best[1]) < 0.35); d = float((hf[inl] * area[inl]).sum() / area[inl].sum()); inl = selm & (np.abs(hf - d) < 0.35)
hcam = twc @ up - d
print("gravity ground d", round(d, 4), "inlier faces", int(inl.sum()), "area units2", round(float(area[inl].sum()), 2), "cam height units", np.round([hcam.min(), hcam.mean(), hcam.max()], 2), "m", np.round(np.array([hcam.min(), hcam.mean(), hcam.max()]) * s, 2), "GT cam z m", np.round([gp[:, 2].min(), gp[:, 2].mean(), gp[:, 2].max()], 2))
print("floor inlier centroid", np.round(C[inl].mean(0), 3), "extent", np.round(C[inl].min(0), 2), np.round(C[inl].max(0), 2))

# ---------- grid ----------
cell = 0.5; margin = 1.0
u0 = np.array([1.0, 0, 0]); u0 = u0 - up * (u0 @ up); u0 /= np.linalg.norm(u0); v0 = np.cross(up, u0)
allp = np.vstack([P, twc]); sall = allp @ u0; tall = allp @ v0
smin, smax = sall.min() - margin, sall.max() + margin; tmin, tmax = tall.min() - margin, tall.max() + margin
origin = smin * u0 + tmin * v0 + d * up; cols = int(math.ceil((smax - smin) / cell)); rows = int(math.ceil((tmax - tmin) / cell))
print("grid", cols, "x", rows, "cell units", cell, "= m", round(cell * s, 4), "origin", np.round(origin, 3))

def arr(pts):
    q = pts - origin; ss = q @ u0; tt = q @ v0; hh = q @ up
    ii = np.floor(ss / cell).astype(np.int64); jj = np.floor(tt / cell).astype(np.int64); ok = (ii >= 0) & (ii < cols) & (jj >= 0) & (jj < rows)
    return ii, jj, hh, ok, ss, tt

# bands in metres -> units
H_LOW = 0.20 / s; H_HIGH = 2.00 / s; G_BAND = 0.15 / s; ROBOT_R = 0.30 / s   # units
print("bands units: ground +-", round(G_BAND, 2), "obstacle", round(H_LOW, 2), round(H_HIGH, 2), "robot r units", round(ROBOT_R, 2), "cells", round(ROBOT_R / cell, 2))
# mesh obstacle & ground support
Em = np.vstack([(tri[:, 0] + tri[:, 1]) * 0.5, (tri[:, 1] + tri[:, 2]) * 0.5, (tri[:, 2] + tri[:, 0]) * 0.5])
osamp = np.vstack([P, C, Em]); oi, oj, oh, ook, _, _ = arr(osamp); oband = (oh >= H_LOW) & (oh <= H_HIGH) & ook
mesh_occ = np.zeros((rows, cols), bool); mesh_occ[oj[oband], oi[oband]] = True
gsamp = np.vstack([P, C]); gi, gj, gh, gok, _, _ = arr(gsamp); gband = (np.abs(gh) <= G_BAND) & gok
gcount = np.zeros((rows, cols), np.int32); np.add.at(gcount, (gj[gband], gi[gband]), 1)
ground_sup = gcount >= 1
print("mesh_occ", int(mesh_occ.sum()), "ground_sup", int(ground_sup.sum()))

# ---------- ray carving ----------
fx, fy, cx, cy = 458.654, 457.296, 367.215, 248.375
stride = 6
us = np.arange(stride // 2, 752, stride); vs = np.arange(stride // 2, 480, stride); U, Vv2 = np.meshgrid(us, vs)
ray_free = np.zeros((rows, cols), bool); ray_occ_cnt = np.zeros((rows, cols), np.int32)
end_pts = []  # (s,t,h_class) for visualization (subsample)
t0 = time.time(); n_total = 0; n_floor = 0; n_band = 0; n_high = 0; n_low = 0
for i, fi in enumerate(frames):
    dep = np.fromfile(os.path.join(R, "dense_recon", "work", "depth", f"frame_{fi:03d}.bin"), dtype="<f4").reshape(480, 752)
    Z = dep[Vv2, U]; ok = (Z > 0.05) & np.isfinite(Z); uu = U[ok]; vv = Vv2[ok]; zz = Z[ok]
    if len(zz) == 0: continue
    # ---- depth normals for vertical-obstacle gating (avoid classifying mis-scaled floor as obstacle) ----
    validf = ok
    Pcg = np.stack([(U - cx) / fx * np.where(validf, Z, 0.0), (Vv2 - cy) / fy * np.where(validf, Z, 0.0), np.where(validf, Z, 0.0)], axis=-1)
    Wg = np.einsum("ij,hwj->hwi", Rwc[i], Pcg) + twc[i][None, None, :]
    du = np.zeros_like(Wg); dv = np.zeros_like(Wg); gu = np.zeros(validf.shape, bool); gv = np.zeros(validf.shape, bool)
    du[:, 1:-1] = Wg[:, 2:] - Wg[:, :-2]; gu[:, 1:-1] = validf[:, 2:] & validf[:, :-2]
    du[:, 0] = Wg[:, 1] - Wg[:, 0]; gu[:, 0] = validf[:, 1] & validf[:, 0]
    du[:, -1] = Wg[:, -1] - Wg[:, -2]; gu[:, -1] = validf[:, -1] & validf[:, -2]
    dv[1:-1, :] = Wg[2:, :] - Wg[:-2, :]; gv[1:-1, :] = validf[2:, :] & validf[:-2, :]
    dv[0, :] = Wg[1, :] - Wg[0, :]; gv[0, :] = validf[1, :] & validf[0, :]
    dv[-1, :] = Wg[-1, :] - Wg[-2, :]; gv[-1, :] = validf[-1, :] & validf[-2, :]
    Nn = np.cross(du, dv); nrm = np.linalg.norm(Nn, axis=-1)
    upcos = np.abs(Nn @ up) / np.maximum(nrm, 1e-12)
    upcos[(nrm < 1e-9) | (~gu) | (~gv)] = 1.0   # unreliable normal -> treat as horizontal / non-obstacle
    upcos_flat = upcos[validf]
    n_up = float((upcos_flat <= 0.7).mean())
    pc = np.stack([(uu - cx) / fx * zz, (vv - cy) / fy * zz, zz], axis=0)
    pw = (Rwc[i] @ pc) + twc[i][:, None]
    pwT = pw.T
    h_end = pwT @ up - d
    ec = np.array([twc[i] - (twc[i] @ up - d) * up])  # camera ground projection
    eg = pwT - h_end[:, None] * up                    # endpoint ground projection
    _, _, _, _, cs, ct = arr(ec); _, _, _, _, es, et = arr(eg)
    is_floor = h_end <= G_BAND
    is_band = (h_end >= H_LOW) & (h_end <= H_HIGH)
    is_vert = is_band & (upcos_flat <= 0.7)   # vertical-ish surfaces only -> obstacle candidate
    is_high = h_end > H_HIGH
    is_low = h_end < -G_BAND
    n_total += len(zz); n_floor += int(is_floor.sum()); n_band += int(is_band.sum()); n_high += int(is_high.sum()); n_low += int(is_low.sum())
    keep = is_floor | is_band | is_high
    if keep.sum():
        cs_ = float(arr(ec)[4][0]); ct_ = float(arr(ec)[5][0]); ess = es[keep]; ett = et[keep]; hk = h_end[keep]
        N = 64; tt = np.linspace(0.03, 1.0, N)[None, :]
        ss = cs_ + (ess - cs_)[:, None] * tt; st_ = ct_ + (ett - ct_)[:, None] * tt
        ii = np.floor(ss / cell).astype(np.int64); jj = np.floor(st_ / cell).astype(np.int64); m = (ii >= 0) & (ii < cols) & (jj >= 0) & (jj < rows)
        ray_free[jj[m], ii[m]] = True
        band_idx = np.where(is_band[keep] & is_vert[keep])[0]; ex = es[band_idx]; ey = et[band_idx]
        bi = np.floor(ex / cell).astype(np.int64); bj = np.floor(ey / cell).astype(np.int64); bm = (bi >= 0) & (bi < cols) & (bj >= 0) & (bj < rows); np.add.at(ray_occ_cnt, (bj[bm], bi[bm]), 1)
    # scatter for viz: every 30th ray
    sel2 = np.arange(0, len(zz), 30); ecs = arr(ec)[4][0]; ect = arr(ec)[5][0]
    end_pts.append(np.stack([es[sel2], et[sel2], np.where(is_floor[sel2], 0, np.where(is_band[sel2], 1, 2))], axis=1))
end_pts = np.vstack(end_pts)
print("rays", n_total, "floor", n_floor, "band", n_band, "high", n_high, "low", n_low, "carve time s", round(time.time() - t0, 2))
print("ray_free cells", int(ray_free.sum()), "ray_occ cells (cnt>0)", int((ray_occ_cnt > 0).sum()), "mesh_occ", int(mesh_occ.sum()))
vals = ray_occ_cnt[ray_occ_cnt > 0]
print("ray_occ hit counts quantiles", np.round(np.percentile(vals, [10, 25, 50, 75, 90, 95, 99, 100]), 1), "max", int(vals.max()))

import sys; sys.path.insert(0, os.path.join(DN, "scripts")); import run_dense_nav as rdn
def comps(mask):
    Hh, Ww = mask.shape; lab = np.full((Hh, Ww), -1, np.int32); out = []
    for j in range(Hh):
        for i in range(Ww):
            if mask[j, i] and lab[j, i] < 0:
                cid = len(out); cells = []; stk = [(j, i)]; lab[j, i] = cid
                while stk:
                    y, x = stk.pop(); cells.append((x, y))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0: continue
                            yy, xx = y + dy, x + dx
                            if 0 <= yy < Hh and 0 <= xx < Ww and mask[yy, xx] and lab[yy, xx] < 0:
                                lab[yy, xx] = cid; stk.append((yy, xx))
                out.append(cells)
    return out
cs0 = int(arr(np.array([twc[0]]))[0][0]); cj0 = int(arr(np.array([twc[0]]))[1][0])
camcells = set()
for i in range(len(frames)):
    cc = arr(np.array([twc[i]])); camcells.add((int(cc[0][0]), int(cc[1][0])))
for T in (1, 2, 4, 8, 12, 20, 30):
    occ = mesh_occ | (ray_occ_cnt >= T)
    free = (ray_free | ground_sup) & ~occ
    state = np.zeros((rows, cols), np.uint8); state[free] = 1; state[occ] = 2
    edt = rdn.edt_2d(occ)
    out = [f"T={T}: free={int((state==1).sum())} occ={int((state==2).sum())} unk={int((state==0).sum())}", f"start_state={int(state[cj0,cs0])} edt_cells={edt[cj0,cs0]:.1f} clr_m={edt[cj0,cs0]*cell*s:.2f}"]
    for rr_m in (0.15, 0.20, 0.25, 0.30, 0.40):
        rc = rr_m / (cell * s); passable = (state == 1) & (edt > rc); ccs = comps(passable); sizes = sorted([len(c) for c in ccs], reverse=True)[:4]
        in_start = bool(passable[cj0, cs0]); comps_start = [len(c) for c in ccs if (cs0, cj0) in set(c)]
        out.append(f"r={rr_m}:p={int(passable.sum())},top={sizes},s_in={in_start},s_comp={comps_start[0] if comps_start else 0}")
    cf = sum(1 for (ci, cj) in camcells if state[cj, ci] == 1)
    out.append(f"camfree={cf}/{len(camcells)}")
    print(" | ".join(out))
# Use T=8 as candidate for detailed component info, save
T = 8
occ = mesh_occ | (ray_occ_cnt >= T); free = (ray_free | ground_sup) & ~occ
state = np.zeros((rows, cols), np.uint8); state[free] = 1; state[occ] = 2
edt = rdn.edt_2d(occ)
np.save(os.path.join(DN, "logs", "explore_state.npy"), state); np.save(os.path.join(DN, "logs", "explore_edt.npy"), edt); np.save(os.path.join(DN, "logs", "explore_endpoints.npy"), end_pts); np.save(os.path.join(DN, "logs", "explore_raycnt.npy"), ray_occ_cnt)
json.dump({"origin": origin.tolist(), "u": u0.tolist(), "v": v0.tolist(), "up": up.tolist(), "d": d, "cell": cell, "cols": cols, "rows": rows, "s": s}, open(os.path.join(DN, "logs", "explore_frame.json"), "w"))
frees = comps(state == 1); frees.sort(key=len, reverse=True); print("T=8 free comps top", [len(c) for c in frees[:8]])
# start component and farthest points at r=0.30
rc = 0.30 / (cell * s); passable = (state == 1) & (edt > rc)
print("T=8 r=0.30 start passable:", bool(passable[cj0, cs0]), "edt_cells", round(float(edt[cj0, cs0]), 2), "clr_m", round(float(edt[cj0, cs0] * cell * s), 3))
