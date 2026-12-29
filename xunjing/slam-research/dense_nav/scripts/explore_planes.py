#!/usr/bin/env python3
"""Exploration: estimate camera-up / ground plane candidates from dense mesh faces.
World approx = initial camera frame (x right, y down, z forward); up ~ -R[:,1] ~ (0,-1,0)."""
import numpy as np, struct, os

X = r"D:\视觉仓储\xunjing\slam-research\dense_recon\out\dense.xmesh"
b = open(X, "rb").read()
magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0)
po, no, co, io, fl = struct.unpack_from("<IIIII", b, 44)
P = np.frombuffer(b, dtype="<f4", count=V * 3, offset=po).reshape(V, 3).astype(np.float64)
I = np.frombuffer(b, dtype="<u4", count=T * 3, offset=io).reshape(T, 3).astype(np.int64)
tri = P[I]
C = tri.mean(axis=1)
cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
twice = np.linalg.norm(cr, axis=1)
area = 0.5 * twice
good = twice > 1e-9
n = cr / np.maximum(twice[:, None], 1e-12)

pos = []
Rs = []
for ln in open(r"D:\视觉仓储\xunjing\slam-research\dense_recon\work\scene.txt", encoding="utf-8"):
    if ln.startswith("frame "):
        p = ln.split(); Rs.append(np.array([float(x) for x in p[4:13]]).reshape(3, 3))
        pos.append([float(p[-3]), float(p[-2]), float(p[-1])])
pos = np.array(pos); Rs = np.array(Rs)
ups = -Rs[:, :, 1]
up = ups.mean(0); up /= np.linalg.norm(up)
print("cameras:", pos.shape, "min", np.round(pos.min(0), 2), "max", np.round(pos.max(0), 2))
print("mean camera-up (-R[:,1]):", np.round(up, 4), "camera heights along up:", np.round(np.percentile(pos @ up, [0, 5, 50, 95, 100]), 2))

ny = n @ up
for lo, hi in [(0.9, 2), (0.7, 0.9), (0.3, 0.7), (-0.3, 0.3), (-0.7, -0.3), (-0.9, -0.7), (-2, -0.9)]:
    sel = (ny >= lo) & (ny < hi) & good
    print(f"face normal·up in [{lo},{hi}): area={area[sel].sum():.0f} m2 ({100*area[sel].sum()/area[good].sum():.1f}%)")

hf = C @ up
for lo, hi, name in [(0.7, 2, "up-aligned face normals"), (-2, -0.7, "down-aligned face normals")]:
    sel = (ny >= lo) & (ny < hi) & good
    hh = hf[sel]
    print(name, "nfaces", int(sel.sum()), "h quantiles", np.round(np.percentile(hh, [1, 5, 25, 50, 75, 95, 99]), 2))
    hist, edges = np.histogram(hh, bins=32)
    print("  h hist:", [(round(float(edges[i]), 1), int(hist[i])) for i in range(len(hist)) if hist[i] > 0][:32])

# RANSAC over face centers for up-aligned planes (normal fixed = up, fit offset)
sel = (ny > 0.8) & good
rng = np.random.default_rng(2)
cand = np.where(sel)[0]
best = []
for it in range(2000):
    i = int(rng.choice(cand)); d = float(hf[i])
    inl = np.zeros(T, dtype=bool); inl[cand] = np.abs(hf[cand] - d) < 0.35
    score = int(inl.sum())
    best.append((score, d, i))
best.sort(key=lambda t: -t[0])
score, d0, _ = best[0]
inl = np.zeros(T, dtype=bool); inl[cand] = np.abs(hf[cand] - d0) < 0.35
print("top up-plane h-band: faces", score, "area", round(float(area[inl].sum()), 1),
      "centroid", np.round(C[inl].mean(0), 2), "extent", np.round(C[inl].min(0), 1), np.round(C[inl].max(0), 1))
print("camera signed height above plane (up·p - d):", np.round(pos @ up - d0, 2))
print("  min/max camera height:", round(float((pos@up-d0).min()),2), round(float((pos@up-d0).max()),2))
# top 3 distinct h peaks
seen = []
for score, d, i in best:
    if all(abs(d - s) > 0.8 for s in seen):
        seen.append(d)
        inl = np.zeros(T, dtype=bool); inl[cand] = np.abs(hf[cand] - d) < 0.35
        print(" peak h=%.2f faces=%d area=%.1f ext=%s..%s camheight_mean=%.2f" % (
            d, int(inl.sum()), float(area[inl].sum()), np.round(C[inl].min(0), 1), np.round(C[inl].max(0), 1),
            float((pos @ up - d).mean())))
        if len(seen) >= 4:
            break

# Unrestricted RANSAC (normal from 3 random vertices), 1200 iters
best2 = None
for it in range(1200):
    idx = rng.choice(V, 3, replace=False); p0, p1, p2 = P[idx]; nn = np.cross(p1 - p0, p2 - p0); ln = np.linalg.norm(nn)
    if ln < 1e-6:
        continue
    nn /= ln; dd = np.abs(P @ nn - float(nn @ p0)); inl = dd < 0.35; sc = int(inl.sum())
    if best2 is None or sc > best2[0]:
        best2 = (sc, nn.copy(), float(nn @ p0))
sc, nn, dd = best2; inl = np.abs(P @ nn - dd) < 0.35
print("unrestricted RANSAC best: verts", sc, "normal", np.round(nn, 3), "d", round(dd, 2), "frac", round(sc / len(P), 3),
      "| normal·up", round(float(nn @ up), 3), "centroid", np.round(P[inl].mean(0), 1),
      "extent", np.round(P[inl].min(0), 1), np.round(P[inl].max(0), 1), "cam side mean", round(float((pos @ nn - dd).mean()), 2))

# nearest points to camera along forward / radial distances
print("camera to vertices distance quantiles:", np.round(np.percentile(np.linalg.norm(P - pos.mean(0), axis=1), [0, 5, 25, 50, 75, 95, 100]), 2))
print("vertex count within r<4,6,10 of cam centroid:", [(r, int((np.linalg.norm(P - pos.mean(0), axis=1) < r).sum())) for r in (2, 4, 6, 10, 15)])
# up-aligned floor candidates near / below cameras: y distribution of all faces
print("face centroid y quantiles:", np.round(np.percentile(C[:, 1], [1, 5, 25, 50, 75, 90, 95, 99]), 2))
