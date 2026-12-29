#!/usr/bin/env python3
"""task-34 (Stage C): dense-mesh driven 2D occupancy / ESDF / clearance-aware A* on
EuRoC MH01 v4 host dense reconstruction (VO relative units, NOT metres; no gravity).

Honest design:
  * Up direction is NOT measured (mono VO has no IMU): estimated as mean of -R[:,1]
    (camera -y axis) over the 57 camera poses used for reconstruction, then a ground
    plane offset is RANSAC-fitted on up-aligned mesh faces that lie below all cameras.
  * Obstacles: mesh vertices / face centroids / edge midpoints in a height band above
    the estimated ground; ground support -> free; no support -> unknown. Mesh holes are
    unknown, never guessed free.
  * ESDF: exact Euclidean distance transform (Felzenszwalb) to nearest occupied cell.
  * Clearance-aware A*: 8-neighbour, unknown/occupied/inflated blocked, cost penalises
    low clearance, min clearance > robot radius; vs v3-style occupancy A* (unknown
    allowed at 1.5x cost, no clearance term; same settings as v3 real map run).
  * Real dense mesh turns out to be a distant patchy shell (nearest vertex ~9.8 VO units
    from the camera, no near-field ground); therefore real camera->clicked-goal strict
    ESDF planning is honestly UNREACHABLE. We additionally test: (a) map + robot-traversed
    trajectory corridor prior (explicit, labelled), (b) known-free floor-patch pairs,
    (c) a synthetic gap/detour control map to validate clearance-aware A* mechanics
    (explicitly synthetic, not a real-map reachability claim), (d) parameter sweep.

Outputs: out/ JSON+PNG, out/android/ (SpatialGridView-compatible grid/path JSON + ESDF
arrays + binary + README_ANDROID.md), ../metrics.json, ../metrics.csv.
"""
import csv
import datetime
import hashlib
import heapq
import json
import math
import os
import struct
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RESEARCH = os.path.dirname(ROOT)
XRECON = os.path.join(RESEARCH, "dense_recon", "out")
XMESH = os.path.join(XRECON, "dense.xmesh")
META = os.path.join(XRECON, "dense_meta.json")
SCENE = os.path.join(RESEARCH, "dense_recon", "work", "scene.txt")
OUT = os.path.join(ROOT, "out")
OUT_ANDROID = os.path.join(OUT, "android")
os.makedirs(OUT_ANDROID, exist_ok=True)

# ---- primary configuration ----
CELL = 0.5                 # plan cell size in VO relative units
MARGIN = 1.0               # plan bounds margin around mesh+cameras (units)
ROBOT_RADIUS_UNITS = 1.0   # arbitrary VO units (NOT metres); 2 cells at CELL=0.5
OBSTACLE_BAND = (0.35, 2.5)   # height band above estimated ground (VO units)
GROUND_BAND = 0.35
MIN_GROUND_SUPPORT = 1
TRAJ_CORRIDOR = 0.6
CLEARANCE_WEIGHT = 2.0
CLEARANCE_PREF_EXTRA = 3.0    # preferred clearance = robot_radius + 3 cells

FONT = None
try:
    FONT = r"C:\Windows\Fonts\arial.ttf"
except Exception:
    pass


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


# ----------------------------------------------------------------------------- data
def load_xmesh(path=XMESH):
    b = open(path, "rb").read()
    magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0)
    assert magic == b"XMSH" and ver == 1 and hb == 64
    bmin = np.array(struct.unpack_from("<3f", b, 20)); bmax = np.array(struct.unpack_from("<3f", b, 32))
    po, no, co, io, fl = struct.unpack_from("<IIIII", b, 44)
    P = np.frombuffer(b, dtype="<f4", count=V * 3, offset=po).reshape(V, 3).astype(np.float64)
    I = np.frombuffer(b, dtype="<u4", count=T * 3, offset=io).reshape(T, 3).astype(np.int64)
    return P, I, bmin, bmax, hashlib.sha256(b).hexdigest()


def load_cameras(path=SCENE):
    pos, Rs = [], []
    for ln in open(path, encoding="utf-8"):
        if ln.startswith("frame "):
            p = ln.split()
            Rs.append(np.array([float(x) for x in p[4:13]]).reshape(3, 3))
            pos.append([float(p[-3]), float(p[-2]), float(p[-1])])
    return np.array(pos), np.array(Rs)


# -------------------------------------------------------------------------- geometry
class PlanFrame:
    def __init__(self, P, cameras, up, d, cell=CELL, margin=MARGIN):
        self.up = up / np.linalg.norm(up)
        self.d = float(d)
        u = np.array([1.0, 0.0, 0.0]); u = u - self.up * (u @ self.up); u /= np.linalg.norm(u)
        self.u = u
        self.v = np.cross(self.up, u)
        self.cell = float(cell)
        allp = np.vstack([P, cameras])
        s_all = allp @ self.u; t_all = allp @ self.v
        self.smin = float(s_all.min() - margin); self.tmin = float(t_all.min() - margin)
        self.smax = float(s_all.max() + margin); self.tmax = float(t_all.max() + margin)
        self.origin = self.smin * self.u + self.tmin * self.v + self.d * self.up
        self.cols = int(math.ceil((self.smax - self.smin) / self.cell))
        self.rows = int(math.ceil((self.tmax - self.tmin) / self.cell))

    def height(self, p):
        return p @ self.up - self.d

    def plan_coords(self, p):
        q = p - self.origin
        return q @ self.u, q @ self.v, q @ self.up

    def cell_of_point(self, p):
        s, t, h = self.plan_coords(p)
        i = int(math.floor(s / self.cell)); j = int(math.floor(t / self.cell))
        return i, j

    def project_ground(self, p):
        """orthogonal projection of p onto the estimate ground plane."""
        return p - (p @ self.up - self.d) * self.up

    def cell_center_world(self, i, j):
        return self.origin + (i + 0.5) * self.cell * self.u + (j + 0.5) * self.cell * self.v

    def arrays(self, pts):
        q = pts - self.origin
        s = q @ self.u; t = q @ self.v; h = q @ self.up
        i = np.floor(s / self.cell).astype(np.int64); j = np.floor(t / self.cell).astype(np.int64)
        ok = (i >= 0) & (i < self.cols) & (j >= 0) & (j < self.rows)
        return i, j, h, ok


def estimate_ground(P, I, cameras, Rs, up_prior):
    """RANSAC offset for a plane with fixed normal = camera-up estimate, using up-aligned
    faces below all cameras (h < min camera height - 0.2)."""
    tri = P[I]; C = tri.mean(axis=1)
    cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    tw = np.linalg.norm(cr, axis=1); good = tw > 1e-9
    n = cr / np.maximum(tw[:, None], 1e-12); area = 0.5 * tw
    hf = C @ up_prior
    camh = cameras @ up_prior
    above = min(camh) - 0.2
    sel = (n @ up_prior > 0.8) & good & (hf < above)
    cand = np.where(sel)[0]
    rng = np.random.default_rng(7)
    best = None
    if len(cand):
        for _ in range(3000):
            d = float(hf[int(rng.choice(cand))])
            inl = np.abs(hf - d) < 0.35
            score = float(area[inl & sel].sum())
            if best is None or score > best[0]:
                best = (score, d)
        # refine d as area-weighted mean of inliers within +-0.35
        d0 = best[1]
        inl = sel & (np.abs(hf - d0) < 0.35)
        d = float((hf[inl] * area[inl]).sum() / area[inl].sum())
        inl2 = sel & (np.abs(hf - d) < 0.35)
        inlier_faces = int(inl2.sum()); inlier_area = float(area[inl2].sum())
        ext_min = C[inl2].min(axis=0); ext_max = C[inl2].max(axis=0)
        alt = []
        # alternative ground peaks for sensitivity discussion
        res = []
        for _ in range(2000):
            dd = float(hf[int(rng.choice(cand))]); ii = sel & (np.abs(hf - dd) < 0.35)
            res.append((float(area[ii].sum()), dd))
        res.sort(key=lambda x: -x[0])
        seen = []
        for sc, dd in res:
            if all(abs(dd - s) > 0.8 for s in seen):
                seen.append(dd); alt.append({"offset_d": round(dd, 3), "area_units2": round(sc, 2)})
            if len(alt) >= 4:
                break
    else:
        d = float(camh.min() - 1.0); inlier_faces = 0; inlier_area = 0.0; ext_min = ext_max = None; alt = []
    ch = camh - d
    return {"normal": [float(x) for x in up_prior], "offset_d": float(d),
            "height_definition": "height(p) = normal . p - offset_d  (units: VO relative_unit)",
            "up_prior": "mean of camera -y axis over 57 mono-VO poses: -R[:,1] (NO IMU/gravity in this mono asset)",
            "method": "RANSAC offset on up-aligned faces (normal.up>0.8, area-weighted), restricted to faces below all cameras; inlier band +-0.35 units",
            "inlier_faces": inlier_faces, "inlier_area_units2": round(inlier_area, 2),
            "inlier_extent_min": [float(x) for x in ext_min] if ext_min is not None else None,
            "inlier_extent_max": [float(x) for x in ext_max] if ext_max is not None else None,
            "camera_height_units": {"min": round(float(ch.min()), 2), "mean": round(float(ch.mean()), 2),
                                    "median": round(float(np.median(ch)), 2), "max": round(float(ch.max()), 2)},
            "alternative_offsets": alt,
            "note": "offset plane is a heuristic navigation ground estimate, NOT measured gravity/floor truth; mono VO has arbitrary scale."}


# ------------------------------------------------------------------------------ EDT
def edt_1d(f):
    n = len(f)
    v = np.zeros(n, dtype=np.int64); z = np.empty(n + 1, dtype=np.float64)
    k = 0; v[0] = 0; z[0] = -np.inf; z[1] = np.inf
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        k += 1; v[k] = q; z[k] = s; z[k + 1] = np.inf
    out = np.empty(n)
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        out[q] = (q - v[k]) ** 2 + f[v[k]]
    return out


def edt_2d(occ):
    """exact squared Euclidean distance (cells) to nearest occupied cell (0 at occupied)."""
    INF = 1e9
    f = np.where(occ, 0.0, INF).astype(np.float64)
    H, W = f.shape
    g = np.empty_like(f)
    for r in range(H):
        g[r] = edt_1d(f[r])
    d = np.empty_like(f)
    for c in range(W):
        d[:, c] = edt_1d(g[:, c])
    return np.sqrt(d)


def edt_selftest():
    rng = np.random.default_rng(11)
    occ = rng.random((17, 23)) < 0.18
    occ[5, 5] = True
    d = edt_2d(occ)
    # brute force
    ys, xs = np.where(occ)
    pts = np.stack([ys, xs], axis=1).astype(np.float64)
    brute = np.empty(occ.shape)
    for j in range(occ.shape[0]):
        for i in range(occ.shape[1]):
            brute[j, i] = np.sqrt(((pts - np.array([j, i])) ** 2).sum(axis=1).min())
    err = float(np.abs(d - brute).max())
    return {"max_abs_error_cells": err, "ok": bool(err < 1e-6), "shape": list(occ.shape)}


# ------------------------------------------------------------------- components / A*
def label_components(mask):
    H, W = mask.shape
    lab = np.full((H, W), -1, dtype=np.int32)
    comps = []
    for j in range(H):
        for i in range(W):
            if mask[j, i] and lab[j, i] < 0:
                cid = len(comps); cells = []; stack = [(j, i)]; lab[j, i] = cid
                while stack:
                    y, x = stack.pop(); cells.append((x, y))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0:
                                continue
                            yy, xx = y + dy, x + dx
                            if 0 <= yy < H and 0 <= xx < W and mask[yy, xx] and lab[yy, xx] < 0:
                                lab[yy, xx] = cid; stack.append((yy, xx))
                comps.append(cells)
    return comps


def farthest_pair_in_component(mask, cells):
    allowed = np.zeros(mask.shape, dtype=bool)
    for (x, y) in cells:
        allowed[y, x] = True
    def bfs(seed):
        dist = -np.ones(mask.shape, dtype=np.int32); dist[seed[1], seed[0]] = 0; q = [seed]; hd = 0
        while hd < len(q):
            x, y = q[hd]; hd += 1
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    xx, yy = x + dx, y + dy
                    if 0 <= yy < mask.shape[0] and 0 <= xx < mask.shape[1] and allowed[yy, xx] and dist[yy, xx] < 0:
                        dist[yy, xx] = dist[y, x] + 1; q.append((xx, yy))
        far = q[-1]
        return far, int(dist[far[1], far[0]])
    a, _ = bfs(cells[0])
    b, d = bfs(a)
    return a, b, d


DIRS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]


def astar(allowed, start, goal, penalty=None, unknown=None, unknown_mult=1.0,
          allow_diagonal=True, allow_corner_cutting=False, max_expansions=300000):
    """8-neighbour A*. allowed: bool grid; penalty: per-cell cost multiplier (>=1);
    unknown: bool grid whose cells cost extra unknown_mult (v3 heuristic)."""
    t0 = time.perf_counter()
    H, W = allowed.shape
    si, sj = int(start[0]), int(start[1]); gi, gj = int(goal[0]), int(goal[1])
    base = {"reached": False, "status": "unreachable", "cells": [], "path_cost": 0.0,
            "expanded": 0, "time_ms": 0.0}
    if not (0 <= si < W and 0 <= sj < H and 0 <= gi < W and 0 <= gj < H):
        base.update(status="out_of_bounds", time_ms=round((time.perf_counter() - t0) * 1e3, 3)); return base
    if not allowed[sj, si]:
        base.update(status="start_not_passable", time_ms=round((time.perf_counter() - t0) * 1e3, 3)); return base
    if not allowed[gj, gi]:
        base.update(status="goal_not_passable", time_ms=round((time.perf_counter() - t0) * 1e3, 3)); return base
    if (si, sj) == (gi, gj):
        base.update(reached=True, status="ok", cells=[[si, sj]], expanded=0, time_ms=round((time.perf_counter() - t0) * 1e3, 3)); return base

    def heur(x, y):
        dx = abs(x - gi); dy = abs(y - gj)
        return (dx + dy) + (math.sqrt(2) - 2.0) * min(dx, dy)

    gscore = np.full((H, W), np.inf); gscore[sj, si] = 0.0
    parent = np.full((H, W, 2), -1, dtype=np.int32)
    closed = np.zeros((H, W), dtype=bool)
    cnt = 0
    heap = [(heur(si, sj), 0.0, 0, si, sj)]
    expanded = 0
    while heap:
        f, gc, _, x, y = heapq.heappop(heap)
        if closed[y, x]:
            continue
        closed[y, x] = True; expanded += 1
        if x == gi and y == gj:
            cells = []; cx, cy = x, y
            while True:
                cells.append([int(cx), int(cy)])
                if cx == si and cy == sj:
                    break
                px, py = parent[cy, cx]; cx, cy = int(px), int(py)
            cells.reverse()
            base.update(reached=True, status="ok", cells=cells, path_cost=float(gc), expanded=expanded,
                        time_ms=round((time.perf_counter() - t0) * 1e3, 3))
            return base
        for di, dj, step in DIRS:
            if di and dj and not allow_diagonal:
                continue
            nx, ny = x + di, y + dj
            if not (0 <= nx < W and 0 <= ny < H) or closed[ny, nx] or not allowed[ny, nx]:
                continue
            if di and dj and not allow_corner_cutting and not (allowed[y, x + di] and allowed[y + dj, x]):
                continue
            cost = step
            if penalty is not None:
                cost *= float(penalty[ny, nx])
            if unknown is not None and unknown[ny, nx]:
                cost *= unknown_mult
            ng = gc + cost
            if ng < gscore[ny, nx] - 1e-12:
                gscore[ny, nx] = ng; parent[ny, nx] = (x, y); cnt += 1
                heapq.heappush(heap, (ng + heur(nx, ny), ng, cnt, nx, ny))
        if expanded >= max_expansions:
            base.update(status="max_expansions", expanded=expanded, time_ms=round((time.perf_counter() - t0) * 1e3, 3))
            return base
    base.update(expanded=expanded, time_ms=round((time.perf_counter() - t0) * 1e3, 3))
    return base


def line_cells(a, b):
    """supercover-ish cell list from a to b (inclusive)."""
    x0, y0 = a; x1, y1 = b
    n = int(max(abs(x1 - x0), abs(y1 - y0)) * 2) + 1
    out = []
    for k in range(n + 1):
        t = k / n
        x = int(round(x0 + (x1 - x0) * t)); y = int(round(y0 + (y1 - y0) * t))
        if not out or out[-1] != (x, y):
            out.append((x, y))
    return out


def smooth_cells(cells, allowed):
    if len(cells) <= 2:
        return [list(c) for c in cells]
    pts = [tuple(c) for c in cells]
    out = [pts[0]]; i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            seg = line_cells(pts[i], pts[j])
            if all(allowed[y, x] for (x, y) in seg):
                break
            j -= 1
        out.append(pts[j]); i = j
    return [list(c) for c in out]


# ------------------------------------------------------------------ grid construction
def build_grid(frame, P, tri, C, E, state_extra_traj=None, min_ground_support=MIN_GROUND_SUPPORT,
               obstacle_band=OBSTACLE_BAND, ground_band=GROUND_BAND):
    V, T = len(P), len(tri)
    # obstacle samples: vertices + centroids + edge midpoints
    Em = np.vstack([(tri[:, 0] + tri[:, 1]) * 0.5, (tri[:, 1] + tri[:, 2]) * 0.5, (tri[:, 2] + tri[:, 0]) * 0.5])
    obs_samples = np.vstack([P, C, Em])
    i_o, j_o, h_o, ok_o = frame.arrays(obs_samples)
    band = (h_o >= obstacle_band[0]) & (h_o <= obstacle_band[1]) & ok_o
    occ = np.zeros((frame.rows, frame.cols), dtype=bool)
    occ[j_o[band], i_o[band]] = True
    # ground support samples: vertices + face centroids
    g_samples = np.vstack([P, C])
    i_g, j_g, h_g, ok_g = frame.arrays(g_samples)
    gband = (np.abs(h_g) <= ground_band) & ok_g
    gcount = np.zeros((frame.rows, frame.cols), dtype=np.int32)
    np.add.at(gcount, (j_g[gband], i_g[gband]), 1)
    ground_supported = gcount >= int(min_ground_support)
    free = ground_supported & ~occ
    state = np.zeros((frame.rows, frame.cols), dtype=np.uint8)
    state[free] = 1
    state[occ] = 2
    state_traj = None
    if state_extra_traj is not None:
        state_traj = state.copy()
        state_traj[(state == 0) & state_extra_traj] = 1
    return {"state": state, "state_aug": state_traj, "occ": occ, "ground_supported": ground_supported,
            "gcount": gcount, "obs_samples": int(band.sum()), "ground_samples": int(gband.sum())}


def mark_trajectory_corridor(frame, cameras, corridor=TRAJ_CORRIDOR):
    """free prior: cells within corridor units of the plan-view camera trajectory polyline."""
    gp = np.array([frame.project_ground(p) for p in cameras])
    s, t, _ = frame.plan_coords(gp)
    mask = np.zeros((frame.rows, frame.cols), dtype=bool)
    pts = []
    for k in range(len(s) - 1):
        seg = math.hypot(s[k + 1] - s[k], t[k + 1] - t[k]); n = max(2, int(seg / 0.05) + 1)
        for q in range(n + 1):
            a = q / n
            pts.append((s[k] + (s[k + 1] - s[k]) * a, t[k] + (t[k + 1] - t[k]) * a))
    rr = int(math.ceil(corridor / frame.cell)) + 1
    for (ps, pt) in pts:
        ci = int(ps / frame.cell); cj = int(pt / frame.cell)
        for dj in range(-rr, rr + 1):
            for di in range(-rr, rr + 1):
                i, j = ci + di, cj + dj
                if not (0 <= i < frame.cols and 0 <= j < frame.rows):
                    continue
                cs = (i + 0.5) * frame.cell; ct = (j + 0.5) * frame.cell
                if (cs - ps) ** 2 + (ct - pt) ** 2 <= corridor ** 2:
                    mask[j, i] = True
    return mask


# ------------------------------------------------------------------- path metrics
def path_report(res, frame, state, edt_cells, robot_radius_units, allowed_for_smooth=None):
    out = {"reached": bool(res["reached"]), "status": res["status"], "expanded": int(res["expanded"]),
           "time_ms": float(res["time_ms"]), "path_cost": float(res.get("path_cost", 0.0))}
    if not res["reached"] or not res["cells"]:
        out.update({"n_cells": 0, "path_length_units": None, "smoothed_length_units": None,
                    "min_clearance_units": None, "min_clearance_cells": None,
                    "unknown_cells_on_path": None, "unknown_fraction": None,
                    "start_cell": [int(res.get("start", [0, 0])[0])] if False else None})
        return out
    cells = res["cells"]
    wp = np.array([frame.cell_center_world(i, j) for i, j in cells])
    steps = np.linalg.norm(np.diff(wp, axis=0), axis=1)
    length = float(steps.sum())
    ed = np.array([edt_cells[j, i] for i, j in cells]) * frame.cell
    unk = np.array([state[j, i] == 0 for i, j in cells])
    allowed = allowed_for_smooth
    if allowed is None:
        allowed = (state != 2)
    sm_cells = smooth_cells(cells, allowed)
    sm_wp = np.array([frame.cell_center_world(i, j) for i, j in sm_cells])
    sm_len = float(np.linalg.norm(np.diff(sm_wp, axis=0), axis=1).sum()) if len(sm_wp) > 1 else 0.0
    # smoothed-path stats along all line cells (not just waypoints)
    seg = []
    for a, b in zip(sm_cells[:-1], sm_cells[1:]):
        seg += line_cells(tuple(a), tuple(b))[:-1]
    seg.append(tuple(sm_cells[-1]))
    sed = np.array([edt_cells[j, i] for i, j in seg]) * frame.cell
    sunk = np.array([state[j, i] == 0 for i, j in seg])
    out.update({
        "n_cells": len(cells),
        "path_length_units": round(length, 4),
        "smoothed_length_units": round(sm_len, 4),
        "smoothed_min_clearance_units": round(float(sed.min()), 4),
        "smoothed_unknown_fraction": round(float(sunk.mean()), 4),
        "min_clearance_units": round(float(ed.min()), 4),
        "min_clearance_cells": round(float(ed.min() / frame.cell), 3),
        "min_clearance_excl_endpoints_units": round(float(ed[1:-1].min()), 4) if len(ed) > 2 else round(float(ed.min()), 4),
        "unknown_cells_on_path": int(unk.sum()),
        "unknown_fraction": round(float(unk.mean()), 4),
        "max_clearance_units": round(float(ed.max()), 4),
        "robot_radius_units": robot_radius_units,
        "cells": [[int(i), int(j)] for i, j in cells],
        "world_points": [[round(float(x), 5) for x in row] for row in wp],
        "smoothed_cells": [[int(i), int(j)] for i, j in sm_cells],
        "smoothed_world_points": [[round(float(x), 5) for x in row] for row in sm_wp],
        "turn_points_smoothed": max(0, len(sm_cells) - 2),
        "start_cell": [int(cells[0][0]), int(cells[0][1])],
        "goal_cell": [int(cells[-1][0]), int(cells[-1][1])],
    })
    return out


# ------------------------------------------------------------------- visualization
UNKNOWN = (26, 28, 34); FREE = (196, 226, 204); OCC = (206, 56, 46); INFL = (243, 166, 58)


def pal_occ(state, inflated):
    img = np.zeros((state.shape[0], state.shape[1], 3), dtype=np.uint8)
    img[:] = UNKNOWN
    img[state == 1] = FREE
    img[state == 2] = OCC
    img[(state == 1) & inflated] = INFL
    return img


def pal_esdf(edt_cells, state, cell, cap_units=6.0):
    stops = [(0.0, (120, 20, 24)), (0.15, (190, 46, 36)), (0.3, (232, 103, 40)), (0.45, (244, 176, 52)),
             (0.6, (224, 224, 82)), (0.78, (104, 204, 104)), (1.0, (40, 150, 210))]
    img = np.zeros((state.shape[0], state.shape[1], 3), dtype=np.uint8)
    img[:] = UNKNOWN
    img[state == 2] = (8, 8, 8)
    vals = np.clip(edt_cells * cell / cap_units, 0.0, 1.0)
    for k in range(len(stops) - 1):
        a, ca = stops[k]; b, cb = stops[k + 1]
        m = (vals >= a) & (vals <= b) & (state == 1)
        f = np.zeros_like(vals); f[m] = (vals[m] - a) / max(1e-9, b - a)
        for c in range(3):
            img[..., c][m] = (ca[c] + (cb[c] - ca[c]) * f[m]).astype(np.uint8)
    return img


def render_panel(base_rgb, scale, title, subtitle, paths=None, markers=None, legend=None, pad_top=64, pad_bottom=56, pad_left=16, pad_right=16):
    """returns PIL Image of one panel (grid + top titles + bottom legend)."""
    paths = paths or []; markers = markers or []; legend = legend or []
    H, W = base_rgb.shape[:2]
    gw, gh = W * scale, H * scale
    im = Image.new("RGB", (gw + pad_left + pad_right, gh + pad_top + pad_bottom), (18, 20, 24))
    grid = Image.fromarray(base_rgb).resize((gw, gh), Image.NEAREST)
    im.paste(grid, (pad_left, pad_top))
    d = ImageDraw.Draw(im)
    f_title = font(17); f_sub = font(12); f_leg = font(12)
    d.text((pad_left, 8), title, fill=(242, 244, 248), font=f_title)
    d.text((pad_left, 31), subtitle, fill=(176, 184, 196), font=f_sub)

    def xy(i, j):
        return (pad_left + (i + 0.5) * scale, pad_top + (j + 0.5) * scale)

    # markers: list of (cell, color, label)
    for (cell, color, label) in markers:
        x, y = xy(cell[0], cell[1])
        r = 6
        d.ellipse([x - r, y - r, x + r, y + r], fill=color, outline=(255, 255, 255), width=2)
        if label:
            tw = d.textlength(label, font=f_leg)
            tx = x + 9
            if tx + tw > pad_left + gw - 2:
                tx = x - 9 - tw
            d.text((tx, y - 7), label, fill=color, font=f_leg)
    for p in paths:
        cells = p["cells"]
        if len(cells) < 2:
            continue
        pts = [xy(i, j) for i, j in cells]
        d.line(pts, fill=tuple(p["color"]), width=p.get("width", 3), joint="curve")
    # legend lines in bottom area
    lx = pad_left; ly = pad_top + gh + 6
    for item in legend:
        kind = item[0]
        if kind == "swatch":
            _, color, label = item
            d.rectangle([lx, ly + 2, lx + 13, ly + 15], fill=color, outline=(255, 255, 255))
            d.text((lx + 19, ly + 1), label, fill=(224, 228, 234), font=f_leg)
            lx += 19 + int(d.textlength(label, font=f_leg)) + 16
        elif kind == "line":
            _, color, label = item
            d.line([(lx, ly + 8), (lx + 22, ly + 8)], fill=color, width=3)
            d.text((lx + 28, ly + 1), label, fill=(224, 228, 234), font=f_leg)
            lx += 28 + int(d.textlength(label, font=f_leg)) + 16
        if lx > im.width - 120:
            lx = pad_left; ly += 18
    return im


def compose(panels, gap=10):
    W = sum(p.width for p in panels) + gap * (len(panels) - 1)
    H = max(p.height for p in panels)
    im = Image.new("RGB", (W, H), (12, 13, 16))
    x = 0
    for p in panels:
        im.paste(p, (x, 0)); x += p.width + gap
    return im


# ------------------------------------------------------------------- synthetic map
def make_synthetic():
    """synthetic gap/detour control grid (NOT real data): 64x40 cells, 0.25 units/cell.
    Vertical wall at cols 30-31 with a narrow gap (rows 18-20, 3 cells) and a wide gap
    (rows 5-12, 8 cells). v3-style A* takes the short narrow gap; clearance-aware A*
    (robot radius 2 cells) must use the wide gap."""
    H, W = 40, 64; cell = 0.25
    occ = np.zeros((H, W), dtype=bool)
    occ[0:2, :] = True; occ[H - 2:H, :] = True; occ[:, 0:2] = True; occ[:, W - 2:W] = True
    for j in range(2, H - 2):
        if 18 <= j <= 20 or 5 <= j <= 12:
            continue
        occ[j, 30:32] = True
    free = ~occ
    state = np.where(free, 1, 2).astype(np.uint8)
    start = (5, 19); goal = (58, 19)
    return {"H": H, "W": W, "cell": cell, "occ": occ, "state": state, "start": start, "goal": goal,
            "name": "synthetic_gap_detour_control"}


# ------------------------------------------------------------------------- main
def main():
    t_start = time.time()
    print("[load] dense mesh ...", flush=True)
    P, I, bmin, bmax, xsha = load_xmesh()
    meta = json.load(open(META, encoding="utf-8"))
    cameras, Rs = load_cameras()
    tri = P[I]; C = tri.mean(axis=1)
    print(f"  V={len(P)} T={len(I)} cameras={len(cameras)}", flush=True)

    # ---------- camera-up prior & ground ----------
    ups = -Rs[:, :, 1]
    up = ups.mean(axis=0); up /= np.linalg.norm(up)
    ground = estimate_ground(P, I, cameras, Rs, up)
    d = ground["offset_d"]
    frame = PlanFrame(P, cameras, up, d, CELL, MARGIN)
    print(f"[plan] up={np.round(up,4)} ground offset d={d:.3f} cell={CELL} grid={frame.cols}x{frame.rows}", flush=True)

    # cameras on ground plane / plan coords
    cam_ground = np.array([frame.project_ground(p) for p in cameras])
    cam_s, cam_t, _ = frame.plan_coords(cam_ground)
    cam_height = np.array([frame.height(p) for p in cameras])
    cam_cells = [tuple(int(v) for v in x) for x in zip(np.floor(cam_s / CELL).astype(int), np.floor(cam_t / CELL).astype(int))]
    # trajectory 2D length (ground projection)
    cam_plan_xy = np.stack([cam_s, cam_t], axis=1)
    cam_path2d_len = float(np.linalg.norm(np.diff(cam_plan_xy, axis=0), axis=1).sum())
    cam_plan_span = [float(cam_s.min()), float(cam_s.max()), float(cam_t.min()), float(cam_t.max())]

    # ---------- mesh navigability diagnostics ----------
    cc = cameras.mean(axis=0)
    dist_v = np.linalg.norm(P - cc, axis=1)
    diag = {
        "camera_centroid": [round(float(x), 3) for x in cc],
        "nearest_vertex_distance_to_camera_centroid_units": round(float(dist_v.min()), 2),
        "vertices_within_radius": {str(r): int((dist_v < r).sum()) for r in (2, 4, 6, 10, 15, 20)},
        "camera_z_range_units": [round(float(cameras[:, 2].min()), 2), round(float(cameras[:, 2].max()), 2)],
        "mesh_z_range_units": [round(float(P[:, 2].min()), 2), round(float(P[:, 2].max()), 2)],
        "gap_camera_max_z_to_mesh_min_z_units": round(float(P[:, 2].min() - cameras[:, 2].max()), 2),
        "camera_up_estimate": [round(float(x), 4) for x in up],
        "camera_up_spread_std": [round(float(x), 4) for x in ups.std(axis=0)],
        "camera_ground_projected_span_units": {"s": [round(cam_plan_span[0], 2), round(cam_plan_span[1], 2)],
                                               "t": [round(cam_plan_span[2], 2), round(cam_plan_span[3], 2)]},
        "camera_ground_path_length_units": round(cam_path2d_len, 3),
        "mesh_boundary_edges_from_meta": meta.get("manifold", {}).get("boundary_edges"),
        "mesh_nonmanifold_edges_from_meta": meta.get("manifold", {}).get("nonmanifold_edges"),
        "mesh_vertices": int(len(P)), "mesh_triangles": int(len(I)),
        "note": "v4 dense mesh is a distant patchy shell: camera at z~0, mesh z>=6.76; no near-field geometry/ground. mesh holes have no support -> unknown (never guessed free).",
    }

    # ---------- primary grid (mesh only) ----------
    print("[grid] building occupancy / boxes ...", flush=True)
    Em = np.vstack([(tri[:, 0] + tri[:, 1]) * 0.5, (tri[:, 1] + tri[:, 2]) * 0.5, (tri[:, 2] + tri[:, 0]) * 0.5])
    traj_mask = mark_trajectory_corridor(frame, cameras)
    g0 = build_grid(frame, P, tri, C, Em)
    g_aug = build_grid(frame, P, tri, C, Em, state_extra_traj=traj_mask)
    state = g0["state"]; state_aug = g_aug["state_aug"] if g_aug["state_aug"] is not None else state
    occ = g0["occ"]
    edt_cells = edt_2d(occ)
    edt_selftest_res = edt_selftest()
    infl_cells = edt_cells <= (1.0 / CELL)   # default robot radius 1.0 units = 2 cells

    def passable_for(state_arr, robot_units):
        rc = robot_units / CELL
        return (state_arr == 1) & (~occ) & (edt_cells > rc)

    passable = passable_for(state_aug, ROBOT_RADIUS_UNITS)
    inflated = (state_aug == 1) & (~occ) & (edt_cells <= ROBOT_RADIUS_UNITS / CELL)
    comps_free = label_components(state == 1)
    comps_pass = label_components(passable)
    print(f"  state: free={int((state==1).sum())} occ={int((state==2).sum())} unknown={int((state==0).sum())}; "
          f"aug free={int((state_aug==1).sum())}; passable={int(passable.sum())}; "
          f"free comps={len(comps_free)} largest={max([len(c) for c in comps_free], default=0)}; "
          f"passable comps={len(comps_pass)} largest={max([len(c) for c in comps_pass], default=0)}", flush=True)

    grid_stats = {
        "cols": frame.cols, "rows": frame.rows, "cell_units": CELL,
        "origin": [round(float(x), 6) for x in frame.origin],
        "u_axis": [round(float(x), 6) for x in frame.u],
        "v_axis": [round(float(x), 6) for x in frame.v],
        "up_axis": [round(float(x), 6) for x in frame.up],
        "plan_bounds_units": {"s": [round(frame.smin, 3), round(frame.smax, 3)], "t": [round(frame.tmin, 3), round(frame.tmax, 3)]},
        "world_bounds_approx": {"min": [round(float(x), 3) for x in np.minimum(P.min(axis=0), cameras.min(axis=0))],
                                "max": [round(float(x), 3) for x in np.maximum(P.max(axis=0), cameras.max(axis=0))]},
        "mesh_only": {"free": int((state == 1).sum()), "occupied": int((state == 2).sum()),
                      "unknown": int((state == 0).sum()), "total": int(state.size)},
        "with_trajectory_prior": {"free": int((state_aug == 1).sum()), "occupied": int((state_aug == 2).sum()),
                                  "unknown": int((state_aug == 0).sum()), "trajectory_cells": int(traj_mask.sum()),
                                  "trajectory_cells_added_free": int(((state == 0) & (state_aug == 1)).sum())},
        "ground_support_cells_mesh_only": int(g0["ground_supported"].sum()),
        "ground_counts_quantiles": [int(x) for x in np.percentile(g0["gcount"][g0["gcount"] > 0], [50, 90, 99, 100])] if (g0["gcount"] > 0).any() else [],
        "robot_radius_units": ROBOT_RADIUS_UNITS, "robot_radius_cells": ROBOT_RADIUS_UNITS / CELL,
        "clearance_definition": "edt_cells = exact Euclidean distance (cells) from cell centre to nearest OCCUPIED cell centre; clearance_units = edt_cells * cell_units; passable = state==free AND edt_cells > robot_radius_cells; obstacle cells are blocked; unknown blocked in ESDF planner.",
        "height_band_units": list(OBSTACLE_BAND), "ground_band_units": GROUND_BAND,
        "min_ground_support": MIN_GROUND_SUPPORT,
        "camera_start_cell_state_mesh_only": int(state[cam_cells[0][1], cam_cells[0][0]]) if 0 <= cam_cells[0][1] < frame.rows and 0 <= cam_cells[0][0] < frame.cols else -1,
        "camera_cells_free_mesh_only": int(sum(1 for (ci, cj) in cam_cells if 0 <= ci < frame.cols and 0 <= cj < frame.rows and state[cj, ci] == 1)),
        "camera_cells_free_with_traj_prior": int(sum(1 for (ci, cj) in cam_cells if 0 <= ci < frame.cols and 0 <= cj < frame.rows and state_aug[cj, ci] == 1)),
        "esdf_max_cells": round(float(edt_cells.max()), 2), "esdf_max_units": round(float(edt_cells.max() * CELL), 2),
        "passable_cells": int(passable.sum()), "inflated_cells": int(inflated.sum()),
        "largest_free_component_cells": int(max([len(c) for c in comps_free], default=0)),
        "largest_passable_component_cells": int(max([len(c) for c in comps_pass], default=0)),
    }
    # connectivity: camera-traversed corridor (state_aug) vs mesh ground patch
    aug_comps = label_components(state_aug == 1)
    start_key = (int(cam_cells[0][0]), int(cam_cells[0][1]))
    cam_comp = next((c for c in aug_comps if start_key in set(c)), [])
    other = sorted([len(c) for c in aug_comps if c is not cam_comp], reverse=True)[:5]
    grid_stats["free_components_with_traj_prior_top5"] = sorted([len(c) for c in aug_comps], reverse=True)[:5]
    grid_stats["camera_start_component_cells_with_traj_prior"] = int(len(cam_comp))
    grid_stats["largest_other_free_component_with_traj_prior_cells"] = int(other[0]) if other else 0
    grid_stats["camera_corridor_connected_to_mesh_floor_patch"] = bool(len(cam_comp) > int(traj_mask.sum()) + 2)

    # ---------- planners ----------
    def v3_options():
        return {"allow_diagonal": True, "allow_unknown": True, "unknown_cost_multiplier": 1.5,
                "allow_corner_cutting": False, "heuristic_weight": 1.0, "max_expansions": 300000,
                "smooth_path": True, "inflation_radius_cells": 0}

    def run_esdf(state_arr, start_cell, goal_cell, robot_units=ROBOT_RADIUS_UNITS, weight=CLEARANCE_WEIGHT, pref_extra=CLEARANCE_PREF_EXTRA):
        rc = robot_units / CELL
        allowed = passable_for(state_arr, robot_units)
        pref = rc + pref_extra
        pen = 1.0 + weight * np.clip((pref - edt_cells) / pref, 0.0, 1.0) ** 2
        res = astar(allowed, start_cell, goal_cell, penalty=pen, unknown=None, unknown_mult=1.0,
                    allow_diagonal=True, allow_corner_cutting=False, max_expansions=300000)
        # clearance-preserving smoothing: only shortcut through cells with clearance >= raw path min
        allowed_smooth = allowed
        if res["reached"] and res["cells"]:
            min_raw = min(edt_cells[j, i] for i, j in res["cells"])
            allowed_smooth = allowed & (edt_cells >= min_raw - 1e-9)
        out = path_report(res, frame, state_arr, edt_cells, robot_units, allowed_for_smooth=allowed_smooth)
        out["planner"] = "esdf_clearance_astar"
        out["options"] = {"robot_radius_units": robot_units, "robot_radius_cells": rc,
                          "clearance_weight": weight, "preferred_clearance_cells": pref,
                          "unknown_allowed": False, "allow_diagonal": True, "allow_corner_cutting": False}
        return out

    def run_v3(state_arr, start_cell, goal_cell):
        allowed = (~(state_arr == 2))
        unknown = (state_arr == 0)
        res = astar(allowed, start_cell, goal_cell, penalty=None, unknown=unknown, unknown_mult=1.5,
                    allow_diagonal=True, allow_corner_cutting=False, max_expansions=300000)
        out = path_report(res, frame, state_arr, edt_cells, ROBOT_RADIUS_UNITS, allowed_for_smooth=allowed)
        out["planner"] = "v3_style_occupancy_astar"
        out["options"] = v3_options()
        return out

    def cell_world(cell):
        return [round(float(x), 5) for x in frame.cell_center_world(cell[0], cell[1])]

    def cell_of_world(p):
        return list(frame.cell_of_point(p))

    # starts and candidate goals
    start_cell = list(cam_cells[0])
    # farthest camera ground-projected pose from start (in plan)
    dist_plan = np.hypot(cam_s - cam_s[0], cam_t - cam_t[0])
    far_idx = int(np.argmax(dist_plan))
    goal_cam_far = list(cam_cells[far_idx])
    # click candidates (projected onto ground plane)
    # floor-patch centroid = area-weighted centroid of ground estimate inlier faces
    floor_click_ground = frame.project_ground(np.array(ground.get("inlier_extent_min")) * 0.5 + np.array(ground.get("inlier_extent_max")) * 0.5) if ground.get("inlier_extent_min") else frame.project_ground(np.array([4.6, 0.0, 21.2]))
    wall_click_ground = frame.project_ground(np.array([-1.6, 3.6, 17.6]))  # centroid of largest wall RANSAC plane (exploration)
    goals = {
        "goal_cam_far": {"name": "trajectory far camera pose (ground-projected)", "cell": goal_cam_far, "world": cell_world(goal_cam_far), "origin_world": [round(float(x), 4) for x in frame.project_ground(cameras[far_idx])]},
        "goal_click_floor": {"name": "clicked floor-patch centroid (ground-projected)", "cell": cell_of_world(floor_click_ground), "world": cell_world(cell_of_world(floor_click_ground)), "origin_world": [round(float(x), 4) for x in floor_click_ground]},
        "goal_click_wall": {"name": "clicked wall centroid (ground-projected)", "cell": cell_of_world(wall_click_ground), "world": cell_world(cell_of_world(wall_click_ground)), "origin_world": [round(float(x), 4) for x in wall_click_ground]},
    }
    start_info = {"name": "first camera pose (ground-projected)", "cell": start_cell, "world": cell_world(start_cell),
                  "origin_world": [round(float(x), 4) for x in cam_ground[0]],
                  "state_mesh_only": int(state[start_cell[1], start_cell[0]]) if 0 <= start_cell[0] < frame.cols and 0 <= start_cell[1] < frame.rows else -1,
                  "state_with_traj_prior": int(state_aug[start_cell[1], start_cell[0]]) if 0 <= start_cell[0] < frame.cols and 0 <= start_cell[1] < frame.rows else -1}

    scenarios = []

    def add_scenario(sid, desc, map_variant, state_arr, goal_key, planners=("esdf", "v3")):
        gl = goals[goal_key]
        entry = {"id": sid, "description": desc, "map_variant": map_variant,
                 "start": {"cell": start_cell, "world": cell_world(start_cell), "state": int(state_arr[start_cell[1], start_cell[0]]) if 0 <= start_cell[0] < frame.cols and 0 <= start_cell[1] < frame.rows else -1},
                 "goal": {"key": goal_key, "name": gl["name"], "cell": gl["cell"], "world": gl["world"], "state": int(state_arr[gl["cell"][1], gl["cell"][0]]) if 0 <= gl["cell"][0] < frame.cols and 0 <= gl["cell"][1] < frame.rows else -1},
                 "planners": {}}
        for p in planners:
            if p == "esdf":
                r = run_esdf(state_arr, start_cell, gl["cell"])
            else:
                r = run_v3(state_arr, start_cell, gl["cell"])
            entry["planners"][p] = r
        scenarios.append(entry)
        print(f"  scenario {sid}: esdf={entry['planners'].get('esdf',{}).get('status')} v3={entry['planners'].get('v3',{}).get('status')}", flush=True)
        return entry

    print("[plan] real scenarios ...", flush=True)
    add_scenario("R1_cam_start_to_cam_far_traj_prior", "camera start -> far camera pose; map = mesh + robot-traversed trajectory corridor prior (explicit); tests real clearance-aware path along traversed free corridor vs v3 unknown-allowed shortcut", "mesh_plus_trajectory_prior", state_aug, "goal_cam_far")
    add_scenario("R2_cam_start_to_click_floor_patch", "camera start -> clicked floor-patch centroid; map = mesh + trajectory prior; gap between camera prior and distant floor patch is unknown", "mesh_plus_trajectory_prior", state_aug, "goal_click_floor")
    add_scenario("R3_cam_start_to_click_wall", "camera start -> clicked wall-centroid ground projection; map = mesh + trajectory prior", "mesh_plus_trajectory_prior", state_aug, "goal_click_wall")

    # R4: mesh-only known-free passable floor pair (NO trajectory prior). Use the largest
    # connected component of the strict-passable floor patch (free & clearance > robot radius).
    r4 = None
    if comps_pass:
        bigp = max(comps_pass, key=len)
        if len(bigp) >= 2:
            a, b, dsteps = farthest_pair_in_component(passable, bigp)
            r4 = {"id": "R4_mesh_only_known_free_passable_floor_pair", "description": "mesh-only map (NO trajectory prior): farthest pair inside largest connected STRICT-PASSABLE ground patch (free ground-band cells with clearance > robot radius); tests whether the observed floor patch alone supports a clearance-aware plan (not from camera start)",
                  "map_variant": "mesh_only", "component_cells": len(bigp), "component_span_bfs_steps": int(dsteps),
                  "largest_free_component_cells": int(max([len(c) for c in comps_free], default=0)),
                  "start": {"cell": list(a), "world": cell_world(a), "state": int(state[a[1], a[0]]), "clearance_units": round(float(edt_cells[a[1], a[0]] * CELL), 3)},
                  "goal": {"cell": list(b), "world": cell_world(b), "state": int(state[b[1], b[0]]), "clearance_units": round(float(edt_cells[b[1], b[0]] * CELL), 3)},
                  "planners": {}}
            for p, fn in (("esdf", run_esdf), ("v3", run_v3)):
                r = fn(state, a, b)
                r4["planners"][p] = r
            scenarios.append(r4)
            print(f"  scenario R4: passable_comp={len(bigp)} esdf={r4['planners']['esdf']['status']} v3={r4['planners']['v3']['status']}", flush=True)
        else:
            r4 = {"id": "R4_mesh_only_known_free_passable_floor_pair", "skipped": True, "reason": "largest strict-passable component has <2 cells", "component_cells": len(bigp), "largest_free_component_cells": int(max([len(c) for c in comps_free], default=0))}
    else:
        r4 = {"id": "R4_mesh_only_known_free_passable_floor_pair", "skipped": True, "reason": "no strict-passable (free & clearance>robot radius) cells at all", "largest_free_component_cells": int(max([len(c) for c in comps_free], default=0))}

    # ---------- parameter sweep ----------
    print("[sweep] cell size / support / robot radius ...", flush=True)
    sweep = []
    for cell, msup in ((0.5, 1), (0.5, 2), (0.5, 4), (0.25, 1), (0.25, 2), (0.25, 4)):
        fr = PlanFrame(P, cameras, up, d, cell, MARGIN)
        gg = build_grid(fr, P, tri, C, Em, state_extra_traj=None, min_ground_support=msup)
        st = gg["state"]; oc = gg["occ"]; ed = edt_2d(oc)
        cam_g = np.array([fr.project_ground(p) for p in cameras]); cs, ct, _ = fr.plan_coords(cam_g)
        ccells = list(zip(np.floor(cs / cell).astype(int), np.floor(ct / cell).astype(int)))
        row = {"cell_units": cell, "min_ground_support": msup, "cols": fr.cols, "rows": fr.rows,
               "free": int((st == 1).sum()), "occupied": int((st == 2).sum()), "unknown": int((st == 0).sum()),
               "ground_supported_cells": int(gg["ground_supported"].sum()),
               "camera_cells_free": int(sum(1 for (ci, cj) in ccells if 0 <= ci < fr.cols and 0 <= cj < fr.rows and st[cj, ci] == 1)),
               "passable_by_radius": {}}
        for r_units in (0.25, 0.5, 1.0, 1.5):
            p = (st == 1) & (~oc) & (ed > r_units / cell)
            pcs = label_components(p)
            row["passable_by_radius"][str(r_units)] = {"passable_cells": int(p.sum()), "largest_component_cells": int(max([len(c) for c in pcs], default=0))}
        sweep.append(row)
        print(f"  sweep cell={cell} msup={msup}: free={row['free']} occ={row['occupied']} unknown={row['unknown']} passable@{ROBOT_RADIUS_UNITS}={row['passable_by_radius'][str(ROBOT_RADIUS_UNITS)]}", flush=True)

    # ---------- synthetic validation ----------
    print("[synthetic] gap vs detour control ...", flush=True)
    syn = make_synthetic()
    H, W, scell = syn["H"], syn["W"], syn["cell"]
    sy_state = syn["state"]; sy_occ = syn["occ"]
    sy_edt = edt_2d(sy_occ)
    def syn_run(planner, robot_units, weight, start=None, goal=None, with_esdf=True, occ_override=None, state_override=None):
        occu = sy_occ if occ_override is None else occ_override
        stt = sy_state if state_override is None else state_override
        ed = edt_2d(occu) if with_esdf else None
        aa = syn["start"] if start is None else start
        bb = syn["goal"] if goal is None else goal
        if planner == "esdf":
            if ed is None:
                return {"reached": False, "status": "esdf_unavailable_fallback_required", "expanded": 0, "time_ms": 0.0}
            rc = robot_units / scell
            allowed = (stt == 1) & (~occu) & (ed > rc)
            pref = rc + 3.0
            pen = 1.0 + weight * np.clip((pref - ed) / pref, 0.0, 1.0) ** 2
            res = astar(allowed, aa, bb, penalty=pen, allow_diagonal=True, allow_corner_cutting=False)
        else:
            allowed = (stt != 2)
            unknown = (stt == 0)
            res = astar(allowed, aa, bb, unknown=unknown, unknown_mult=1.5, allow_diagonal=True, allow_corner_cutting=False)
        cells = res["cells"]
        out = {"reached": bool(res["reached"]), "status": res["status"], "expanded": int(res["expanded"]),
               "time_ms": round(float(res["time_ms"]), 3), "path_cost": round(float(res.get("path_cost", 0.0)), 4)}
        if res["reached"] and cells:
            ed_use = ed if ed is not None else edt_2d(occu)
            cl = np.array([ed_use[j, i] for i, j in cells]) * scell
            wp = np.array([[(i + 0.5) * scell, (j + 0.5) * scell] for i, j in cells])
            L = float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum())
            allowed_smooth = allowed
            if planner == "esdf":
                # preserve raw-path minimum clearance while smoothing
                allowed_smooth = allowed & (ed_use >= cl.min() / scell - 1e-9)
            smc = smooth_cells(cells, allowed_smooth)
            smw = np.array([[(i + 0.5) * scell, (j + 0.5) * scell] for i, j in smc])
            sl = float(np.linalg.norm(np.diff(smw, axis=0), axis=1).sum()) if len(smw) > 1 else 0.0
            seg = []
            for a, b in zip(smc[:-1], smc[1:]):
                seg += line_cells(tuple(a), tuple(b))[:-1]
            seg.append(tuple(smc[-1]))
            scl = float(np.array([ed_use[j, i] for i, j in seg]).min() * scell)
            out.update({"n_cells": len(cells), "path_length_units": round(L, 4), "smoothed_length_units": round(sl, 4),
                        "min_clearance_units": round(float(cl.min()), 4), "min_clearance_cells": round(float(cl.min() / scell), 3),
                        "smoothed_min_clearance_units": round(scl, 4),
                        "cells": [[int(i), int(j)] for i, j in cells],
                        "smoothed_cells": [[int(i), int(j)] for i, j in smc],
                        "world_points": [[round(float(x), 4) for x in a] for a in wp],
                        "smoothed_world_points": [[round(float(x), 4) for x in a] for a in smw]})
        else:
            out.update({"n_cells": 0, "path_length_units": None, "smoothed_length_units": None, "min_clearance_units": None, "min_clearance_cells": None, "cells": []})
        return out

    syn_scen = []
    # S1: robot radius = 0.5 units (=2 cells) -> narrow gap (3 cells wide, center clearance 2.0 cells) NOT passable; ESDF must take wide gap
    s1 = {"id": "S1_gap_vs_detour_robot_radius_0.5", "robot_radius_units": 0.5, "robot_radius_cells": 2.0,
          "description": "synthetic 64x40 (0.25 units/cell) wall with narrow 3-cell gap (rows 18-20) and wide 8-cell gap (rows 5-12); robot radius 2 cells -> narrow gap NOT passable for ESDF; v3 ignores clearance and takes narrow gap",
          "planners": {"esdf": syn_run("esdf", 0.5, CLEARANCE_WEIGHT), "v3": syn_run("v3", 0.5, 0.0)}}
    syn_scen.append(s1)
    # S2: robot radius = 0.25 (1 cell) -> narrow gap passable; clearance cost should prefer wide gap
    s2 = {"id": "S2_gap_vs_detour_clearance_cost_r0.25", "robot_radius_units": 0.25, "robot_radius_cells": 1.0,
          "description": "same synthetic map; robot radius 1 cell (narrow gap passable) but ESDF clearance cost (weight 2, preferred = r+3 cells) should prefer wider clearance / detour vs v3 shortest path",
          "planners": {"esdf": syn_run("esdf", 0.25, CLEARANCE_WEIGHT), "v3": syn_run("v3", 0.25, 0.0)}}
    syn_scen.append(s2)
    # S3: stronger clearance cost with radius 1 cell -> cost-driven detour to wide gap
    s3 = {"id": "S3_gap_vs_detour_clearance_cost_w10_r0.25", "robot_radius_units": 0.25, "robot_radius_cells": 1.0,
          "description": "same synthetic map; robot radius 1 cell (narrow gap passable), stronger clearance cost weight=10, preferred=r+3 cells -> cost-driven detour via wide gap",
          "planners": {"esdf": syn_run("esdf", 0.25, 10.0), "v3": syn_run("v3", 0.25, 0.0)}}
    syn_scen.append(s3)
    # edge tests
    edge = {}
    # start on obstacle
    st_obs = (0, 10)
    edge["start_on_obstacle_esdf"] = syn_run("esdf", 0.5, CLEARANCE_WEIGHT, start=st_obs)
    edge["start_on_obstacle_v3"] = syn_run("v3", 0.5, 0.0, start=st_obs)
    # goal on obstacle
    edge["goal_on_obstacle_esdf"] = syn_run("esdf", 0.5, CLEARANCE_WEIGHT, goal=(30, 25))
    edge["goal_on_obstacle_v3"] = syn_run("v3", 0.5, 0.0, goal=(30, 25))
    # fully blocked wall: fill both gaps
    occ_block = sy_occ.copy(); occ_block[18:21, 30:32] = True; occ_block[5:13, 30:32] = True
    st_block = np.where(occ_block, 2, 1).astype(np.uint8)
    edge["fully_blocked_wall_esdf"] = syn_run("esdf", 0.5, CLEARANCE_WEIGHT, occ_override=occ_block, state_override=st_block)
    edge["fully_blocked_wall_v3"] = syn_run("v3", 0.5, 0.0, occ_override=occ_block, state_override=st_block)
    # no ESDF fallback
    edge["no_esdf_fallback_required"] = syn_run("esdf", 0.5, CLEARANCE_WEIGHT, with_esdf=False)
    # out of bounds
    edge["out_of_bounds"] = syn_run("v3", 0.5, 0.0, start=(-1, 5))
    print("  syn S1:", {k: (v["status"], v.get("path_length_units"), v.get("min_clearance_units"), v.get("expanded")) for k, v in s1["planners"].items()}, flush=True)
    print("  syn S2:", {k: (v["status"], v.get("path_length_units"), v.get("min_clearance_units"), v.get("expanded")) for k, v in s2["planners"].items()}, flush=True)
    print("  syn S3:", {k: (v["status"], v.get("path_length_units"), v.get("min_clearance_units"), v.get("expanded")) for k, v in s3["planners"].items()}, flush=True)

    # ---------- historical v3 real map reference ----------
    hist = {}
    try:
        v3g = json.load(open(os.path.join(RESEARCH, "spatial_map", "out", "real_map_grid.json"), encoding="utf-8"))
        v3p = json.load(open(os.path.join(RESEARCH, "spatial_map", "out", "real_map_path.json"), encoding="utf-8"))
        hist = {"source": "spatial_map/out/real_map_path.json (v3 sparse point-cloud map, NOT the same grid as dense mesh)",
                "grid": {"cols": v3g["cols"], "rows": v3g["rows"], "cell_units": v3g["cell_units"], "anchor_mode": v3g["anchor_mode"],
                         "stats": v3g["stats"], "options": v3g["options"]},
                "path": {k: v3p.get(k) for k in ("reached", "status", "message", "start_cell", "goal_cell", "path_length_cells", "path_length_units", "path_cost", "expanded", "smoothed_length_units", "options")},
                "note": "v3 real map = 600 sparse points from v2.1 Android mono map, arbitrary fallback projection up=(0,0,1), allow_unknown=true @1.5x, inflation 0; path start/goal are trajectory waypoints twc[8]->twc[99]; 10 cells/16 expanded/3.078 units. Historical reference only; not the same map/frame as dense mesh."}
    except Exception as e:
        hist = {"error": repr(e)}

    # ---------- output JSONs / images / metrics ----------
    def write_json(path, obj):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(obj, f, indent=2, ensure_ascii=False)

    stamp = datetime.datetime.now().isoformat(timespec="seconds")
    grid_doc = {
        "schema": "xunjing.dense_nav.grid.v1", "schema_version": "1.0", "generated_at": stamp, "task": "task-34",
        "asset": {"source_xmesh": XMESH, "sha256": xsha, "vertices": int(len(P)), "triangles": int(len(I)),
                  "units": "VO relative_unit (monocular arbitrary scale; NOT metres)", "gravity_aligned": False, "metric": False,
                  "reconstruction_note": meta.get("note")},
        "ground_estimate": ground,
        "grid": {"cols": frame.cols, "rows": frame.rows, "cell_units": CELL, "origin": [round(float(x), 6) for x in frame.origin],
                 "u_axis": [round(float(x), 6) for x in frame.u], "v_axis": [round(float(x), 6) for x in frame.v],
                 "up_axis": [round(float(x), 6) for x in frame.up], "cell_center_formula": "world = origin + (i+0.5)*cell*u + (j+0.5)*cell*v (on ground plane); height = (p-origin).up",
                 "cell_contains_formula": "i=floor(((p-origin).u)/cell), j=floor(((p-origin).v)/cell)",
                 "height_band_units": list(OBSTACLE_BAND), "ground_band_units": GROUND_BAND, "min_ground_support": MIN_GROUND_SUPPORT,
                 "robot_radius_units": ROBOT_RADIUS_UNITS, "robot_radius_cells": ROBOT_RADIUS_UNITS / CELL,
                 "anchor_mode": "camera_up_prior_plus_ransac_ground_offset", "metric": False, "gravity_aligned": False, "scale_m_per_unit": 0, "cell_m": 0},
        "states": {"unknown": 0, "free": 1, "occupied": 2},
        "occupancy": state.reshape(-1).astype(int).tolist(),
        "occupancy_with_trajectory_prior": state_aug.reshape(-1).astype(int).tolist(),
        "esdf_cells": [round(float(x), 3) for x in edt_cells.reshape(-1)],
        "esdf_units": [round(float(x * CELL), 3) for x in edt_cells.reshape(-1)],
        "inflated": inflated.reshape(-1).astype(int).tolist(),
        "passable": passable.reshape(-1).astype(int).tolist(),
        "trajectory_cells": [[int(i), int(j)] for i, j in cam_cells],
        "trajectory_prior_free_mask": [int(x) for x in traj_mask.reshape(-1)],
        "start": start_info, "goals": goals,
        "stats": grid_stats,
        "diagnostics": diag,
        "paths": {"real_scenarios": scenarios, "r4_floor_pair": r4, "synthetic": {"grid": {"H": H, "W": W, "cell_units": scell}, "scenarios": syn_scen, "edge_tests": edge}, "note": "see out/paths_real.json and out/paths_synthetic.json"},
        "limitations": [
            "VO relative units, arbitrary monocular scale, no gravity/IMU: up is estimated from camera orientation prior; ground offset from RANSAC; NOT metric/gravity truth.",
            "Real dense mesh is a distant patchy shell (nearest vertex ~9.8 units from camera; camera z 0 vs mesh z>=6.76): camera cells are unknown in mesh-only map; strict ESDF navigation from camera to distant clicked goals is unreachable. Do not interpret the v3 unknown-allowed path as safe/reachable.",
            "Trajectory-corridor prior marks robot-traversed cells as free (explicit prior, not from dense mesh); only R1 uses it.",
            "Obstacles are a 2D height-band projection of a noisy, non-watertight mesh; holes/floaters cause unknown/obstacle misclassification. Not a 3D ESDF, no dynamics, no robot control.",
        ],
    }
    write_json(os.path.join(OUT, "dense_nav_grid.json"), grid_doc)
    write_json(os.path.join(OUT, "paths_real.json"), {"schema": "xunjing.dense_nav.paths.v1", "generated_at": stamp, "start": start_info, "goals": goals, "scenarios": scenarios, "r4_floor_pair": r4})
    write_json(os.path.join(OUT, "paths_synthetic.json"), {"schema": "xunjing.dense_nav.synthetic.v1", "note": "SYNTHETIC control grid for algorithm validation only; not real-map reachability", "grid": {"H": H, "W": W, "cell_units": scell, "start": list(syn["start"]), "goal": list(syn["goal"]), "wall": "cols 30-31: narrow gap rows 18-20, wide gap rows 5-12"}, "scenarios": syn_scen, "edge_tests": edge})

    # Android outputs: SpatialGridView-compatible grid + path; ESDF arrays; PNG + binary.
    print("[out] android artifacts & figures ...", flush=True)
    v3_compat_grid = {
        "schema": "xunjing.spatial.occupancy_grid.v1", "schema_version": 1.0,
        "dataset": "euroc_mh01_v4_dense_esdf_nav",
        "note": "task-34: 2D occupancy from v4 dense mesh ground-band + up/ground RANSAC. VO relative units, NOT metric/gravity. Compatible with SpatialGridView.setData(spatial,map). primary occupancy = mesh-only; occupancy_with_trajectory_prior in dense_nav_esdf.json.",
        "status": "ok", "cols": frame.cols, "rows": frame.rows, "cell_units": CELL, "cell_m": 0, "scale_m_per_unit": 0,
        "metric": False, "gravity_aligned": False, "anchor_mode": "camera_up_prior_plus_ransac_ground_offset",
        "origin": [round(float(x), 6) for x in frame.origin],
        "u_axis": [round(float(x), 6) for x in frame.u], "v_axis": [round(float(x), 6) for x in frame.v], "up_axis": [round(float(x), 6) for x in frame.up],
        "states": {"unknown": 0, "free": 1, "occupied": 2},
        "occupancy": state.reshape(-1).astype(int).tolist(),
        "cells": [[int(i), int(j), int(state[j, i])] for j in range(frame.rows) for i in range(frame.cols)],
        "ascii_legend": {"unknown": "?", "free": ".", "occupied": "#"}, "ascii": ["".join("?" if v == 0 else ("." if v == 1 else "#") for v in state[j]) for j in range(frame.rows)],
        "trajectory_cells": [[int(i), int(j)] for i, j in cam_cells],
        "stats": {**grid_stats["mesh_only"], "input_points": int(len(P)), "ground_points_used": int(g0["ground_samples"]), "obstacle_points_used": int(g0["obs_samples"]), "trajectory_cells": int(traj_mask.sum()), "dilated_cells": int(inflated.sum())},
        "options": {"obstacle_height_filter": True, "obstacle_min_height_units": OBSTACLE_BAND[0], "obstacle_max_height_units": OBSTACLE_BAND[1],
                    "ground_free_band_units": GROUND_BAND, "mark_ground_points_free": True, "mark_trajectory_free": False, "trajectory_corridor_units": TRAJ_CORRIDOR,
                    "force_trajectory_free": False, "inflation_radius_units": ROBOT_RADIUS_UNITS},
    }
    write_json(os.path.join(OUT_ANDROID, "dense_nav_spatial_grid.json"), v3_compat_grid)

    # pick representative path for SpatialGridView / overlay:
    # prefer R4 = real mesh-only known-free passable floor pair (ESDF, reached, 0 unknown);
    # else R1 ESDF camera-corridor; else any reached.
    r1 = next((s for s in scenarios if s["id"].startswith("R1")), None)
    r2 = next((s for s in scenarios if s["id"].startswith("R2")), None)
    pick = None; pick_scen = None; pick_planner = None
    if r4 and not r4.get("skipped") and r4["planners"].get("esdf", {}).get("reached"):
        pick_scen = r4; pick_planner = "esdf"
    elif r1 and r1["planners"].get("esdf", {}).get("reached"):
        pick_scen = r1; pick_planner = "esdf"
    elif r1 and r1["planners"].get("v3", {}).get("reached"):
        pick_scen = r1; pick_planner = "v3"
    if pick_scen:
        pick = pick_scen["planners"][pick_planner]
        pick_meta = {"scenario": pick_scen["id"], "planner": pick_planner,
                     "note": "representative path = real mesh-only known-free passable floor patch (R4 ESDF) if reached; otherwise camera-corridor R1. Camera->clicked far goals are refused by strict ESDF on the real map (see paths_real.json)."}

    def make_scene(state_arr, scen, planner_key, path, note):
        return {
            "schema": "xunjing.dense_nav.spatial_scene.v1",
            "note": note,
            "navigation": {
                "grid": {"cols": frame.cols, "rows": frame.rows,
                         "occupancy": state_arr.reshape(-1).astype(int).tolist(),
                         "origin_world": [round(float(x), 6) for x in frame.origin],
                         "u": [round(float(x), 6) for x in frame.u], "v": [round(float(x), 6) for x in frame.v],
                         "cell_units": CELL, "relative_fallback": True, "metric": False,
                         "states": {"unknown": 0, "free": 1, "occupied": 2},
                         "height_band_units": list(OBSTACLE_BAND), "note": "0=unknown,1=free,2=occupied; VO relative units; NOT metric/gravity"},
                "start_cell": [int(scen["start"]["cell"][0]), int(scen["start"]["cell"][1])],
                "current_path": {"reached": True, "goal_cell": [int(scen["goal"]["cell"][0]), int(scen["goal"]["cell"][1])],
                                 "path_cells": path["cells"], "planner": planner_key, "scenario": scen["id"],
                                 "path_length_units": path.get("path_length_units"), "min_clearance_units": path.get("min_clearance_units"),
                                 "unknown_fraction": path.get("unknown_fraction")},
            },
            "trajectory": [{"twc": [round(float(x), 5) for x in p]} for p in cameras],
            "objects": [],
        }

    if pick and pick_scen and pick.get("cells"):
        v3_compat_path = {
            "schema": "xunjing.spatial.path.v1", "schema_version": 1.0, "dataset": "euroc_mh01_v4_dense_esdf_nav",
            "note": "task-34 representative path (see dense_nav_esdf.json meta for planner/map variant). Compatible with SpatialGridView.setPath(path) after renaming cells->path_cells if needed.",
            "reached": True, "status": pick["status"], "message": f"{pick_meta['scenario']} / {pick_meta['planner']}: {pick.get('n_cells')} cells, {pick.get('expanded')} expanded, {pick.get('path_length_units')} units",
            "start_world": pick_scen["start"]["world"], "goal_world": pick_scen["goal"]["world"],
            "start_cell": pick["start_cell"], "goal_cell": pick["goal_cell"],
            "cells": pick["cells"], "world_points": pick["world_points"],
            "path_length_cells": round(float(pick["path_length_units"]) / CELL, 4), "path_length_units": pick["path_length_units"], "path_length_m": 0,
            "path_cost": pick.get("path_cost", pick["path_length_units"]), "expanded": pick["expanded"], "metric": False,
            "smoothed_world_points": pick.get("smoothed_world_points", []),
            "smoothed_length_units": pick.get("smoothed_length_units"), "smoothed_length_m": 0,
            "options": pick.get("options", {}), "planner": pick_meta["planner"], "scenario": pick_meta["scenario"],
        }
        write_json(os.path.join(OUT_ANDROID, "dense_nav_spatial_path.json"), v3_compat_path)
        # SpatialGridView-compatible combined scene: spatial.navigation.grid + current_path, top-level trajectory
        write_json(os.path.join(OUT_ANDROID, "dense_nav_spatial_scene.json"),
                   make_scene(state, pick_scen, pick_meta["planner"], pick,
                              "task-34 primary demo: mesh-only occupancy; R4 real known-free passable floor patch; ESDF clearance-aware path. start/=camera pose (not camera start)."))
        # camera-corridor R1 scene (mesh + explicit trajectory prior)
        if r1 and r1["planners"].get("esdf", {}).get("reached"):
            write_json(os.path.join(OUT_ANDROID, "dense_nav_spatial_scene_r1_trajprior.json"),
                       make_scene(state_aug, r1, "esdf", r1["planners"]["esdf"],
                                  "R1: occupancy_with_trajectory_prior (robot-traversed corridor marked free, explicit prior); camera start -> far camera pose; ESDF path 1.2 units, 0 unknown, clearance 15.9 units."))
        # R2 v3 unknown-allowed scene (NOT recommended; for comparison only)
        if r2 and r2["planners"].get("v3", {}).get("reached"):
            write_json(os.path.join(OUT_ANDROID, "dense_nav_spatial_scene_r2_v3_unknown_unsafe.json"),
                       make_scene(state_aug, r2, "v3", r2["planners"]["v3"],
                                  "UNSAFE comparison only: v3-style unknown-allowed path to clicked floor patch; 93.1% of path cells are unknown; strict ESDF refuses this goal (goal_not_passable). Do NOT use as a safe path."))

    # Android compact ESDF/nav map JSON + binaries
    android_esdf = {
        "schema": "xunjing.dense_nav.esdf.v1", "version": 1, "generated_at": stamp,
        "note": "task-34 dense mesh 2D ESDF nav. VO relative units (NOT metres); no gravity. up = camera-orientation prior; ground offset RANSAC. ESDF distance = cells to nearest occupied cell centre; units = esdf_cells * cell_units. Strict planner requires state==1 && edt_cells > robot_radius_cells.",
        "grid": {"cols": frame.cols, "rows": frame.rows, "cell_units": CELL,
                 "origin": [round(float(x), 6) for x in frame.origin], "u_axis": [round(float(x), 6) for x in frame.u],
                 "v_axis": [round(float(x), 6) for x in frame.v], "up_axis": [round(float(x), 6) for x in frame.up],
                 "world_to_cell": "s=(p-origin).u; t=(p-origin).v; i=floor(s/cell); j=floor(t/cell); height=(p-origin).up",
                 "cell_to_world": "world = origin + (i+0.5)*cell*u + (j+0.5)*cell*v (on estimated ground plane)",
                 "metric": False, "gravity_aligned": False, "scale_m_per_unit": 0, "cell_m": 0,
                 "height_band_units": list(OBSTACLE_BAND), "ground_band_units": GROUND_BAND,
                 "robot_radius_units": ROBOT_RADIUS_UNITS, "robot_radius_cells": ROBOT_RADIUS_UNITS / CELL},
        "encoding": {"occupancy": "uint8 row-major length cols*rows: 0=unknown,1=free,2=occupied (mesh-only, ground-band heuristic)",
                     "occupancy_with_trajectory_prior": "uint8 same layout; adds robot-traversed corridor cells as free (explicit prior; see trajectory_cells)",
                     "esdf_cells": "float array row-major: exact Euclidean distance in cells to nearest occupied cell centre (0 at occupied)",
                     "esdf_units": "float array = esdf_cells * cell_units",
                     "inflated": "uint8: 1 if free cell within robot_radius_cells of an obstacle (clearance<=r)",
                     "passable": "uint8: 1 if state_with_trajectory_prior==free && edt_cells > robot_radius_cells (strict ESDF planner passability)",
                     "paths": "out/paths_real.json; SpatialGridView path = dense_nav_spatial_path.json"},
        "levels": {"unknown": 0, "free": 1, "occupied": 2},
        "occupancy": state.reshape(-1).astype(int).tolist(),
        "occupancy_with_trajectory_prior": state_aug.reshape(-1).astype(int).tolist(),
        "esdf_cells": [round(float(x), 3) for x in edt_cells.reshape(-1)],
        "esdf_units": [round(float(x * CELL), 3) for x in edt_cells.reshape(-1)],
        "inflated": inflated.reshape(-1).astype(int).tolist(),
        "passable": passable.reshape(-1).astype(int).tolist(),
        "trajectory_cells": [[int(i), int(j)] for i, j in cam_cells],
        "start": start_info, "goals": goals,
        "paths_summary": [{"id": s["id"], "description": s["description"], "map_variant": s["map_variant"],
                           "start_cell": s["start"]["cell"], "goal_cell": s["goal"]["cell"],
                           "planners": {k: {kk: v.get(kk) for kk in ("reached", "status", "expanded", "time_ms", "path_length_units", "smoothed_length_units", "min_clearance_units", "min_clearance_cells", "unknown_cells_on_path", "unknown_fraction", "n_cells")} for k, v in s["planners"].items()}} for s in scenarios],
        "ground_estimate": ground, "diagnostics": diag,
    }
    write_json(os.path.join(OUT_ANDROID, "dense_nav_esdf.json"), android_esdf)
    # binaries: uint8 occupancy (mesh-only), uint8 occupancy_with_traj, float32 esdf cells, float32 esdf units, uint8 passable
    open(os.path.join(OUT_ANDROID, "dense_nav_occupancy_u8.bin"), "wb").write(state.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "dense_nav_occupancy_traj_u8.bin"), "wb").write(state_aug.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "dense_nav_esdf_cells_f32.bin"), "wb").write(edt_cells.astype("<f4").tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "dense_nav_esdf_units_f32.bin"), "wb").write((edt_cells * CELL).astype("<f4").tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "dense_nav_passable_u8.bin"), "wb").write(passable.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "dense_nav_inflated_u8.bin"), "wb").write(inflated.astype(np.uint8).tobytes(order="C"))

    # ---- figures ----
    S = 7
    # Fig 1: real occupancy + ESDF (mesh-only occupancy; ESDF with paths from real scenarios)
    path_overlays = []
    for s in scenarios:
        for pk, col in (("esdf", (0, 200, 255)), ("v3", (255, 140, 40))):
            p = s["planners"].get(pk, {})
            if p.get("reached") and p.get("cells"):
                path_overlays.append({"cells": p["cells"], "color": col, "width": 3 if pk == "esdf" else 2})
        for pk, col in (("esdf", (0, 160, 220)), ("v3", (230, 110, 20))):
            p = s["planners"].get(pk, {})
            if p.get("reached") and p.get("smoothed_cells"):
                path_overlays.append({"cells": p["smoothed_cells"], "color": col, "width": 2})
    markers = [(start_cell, (40, 130, 255), "START")]
    for gk in ("goal_cam_far", "goal_click_floor", "goal_click_wall"):
        markers.append((goals[gk]["cell"], (235, 60, 220), gk.replace("goal_", "")))
    if r4 and not r4.get("skipped"):
        markers.append((list(r4["start"]["cell"]), (80, 255, 160), "R4 s"))
        markers.append((list(r4["goal"]["cell"]), (80, 255, 160), "R4 g"))
    p_occ = render_panel(pal_occ(state, inflated), S,
                         "v4 dense mesh -> 2D occupancy (VO relative units; NOT metric)",
                         f"grid {frame.cols}x{frame.rows}, cell {CELL} units | unknown / free / occupied / inflated(robot r={ROBOT_RADIUS_UNITS} u) | trajectory prior cells: blue dots",
                         paths=path_overlays, markers=markers,
                         legend=[("swatch", UNKNOWN, "unknown"), ("swatch", FREE, "free (ground band)"), ("swatch", OCC, "occupied (mesh height band)"), ("swatch", INFL, "inflated (clearance<=r)"),
                                 ("line", (0, 200, 255), "ESDF path"), ("line", (255, 140, 40), "v3-style unknown-allowed path")])
    p_esdf = render_panel(pal_esdf(edt_cells, state_aug, CELL, 6.0), S,
                          "ESDF heat 0..6 units (red->yellow->blue); dark=unknown, black=occupied",
                          f"unknown dark, occupied black; passable = free & edt_cells > {ROBOT_RADIUS_UNITS/CELL:.1f} cells; robot r={ROBOT_RADIUS_UNITS} units",
                          paths=path_overlays, markers=markers,
                          legend=[("swatch", UNKNOWN, "unknown"), ("swatch", (8, 8, 8), "occupied"), ("swatch", (120, 20, 24), "ESDF ~0"), ("swatch", (224, 224, 82), "~3"), ("swatch", (40, 150, 210), ">=6"),
                                  ("line", (0, 200, 255), "ESDF path"), ("line", (255, 140, 40), "v3 unknown-allowed path")])
    fig1 = compose([p_occ, p_esdf]); fig1.save(os.path.join(OUT, "occupancy_esdf.png"))
    print("  saved", os.path.join(OUT, "occupancy_esdf.png"), fig1.size, flush=True)

    # Fig 2: navigation real (paths on ESDF + occupancy) bigger
    fig2 = compose([p_esdf, p_occ]); fig2.save(os.path.join(OUT, "navigation_real.png"))

    # Fig 3: synthetic validation
    sy_base = np.zeros((H, W, 3), dtype=np.uint8); sy_base[:] = UNKNOWN; sy_base[sy_state == 1] = FREE; sy_base[sy_state == 2] = OCC
    sy_infl = (sy_state == 1) & (sy_edt <= 0.5 / scell)
    sy_base[sy_infl] = INFL
    sy_paths = []
    for sc, col in ((syn_scen[0]["planners"]["esdf"], (0, 200, 255)), (syn_scen[0]["planners"]["v3"], (255, 140, 40)),
                    (syn_scen[1]["planners"]["esdf"], (80, 255, 160)), (syn_scen[1]["planners"]["v3"], (255, 80, 180)),
                    (syn_scen[2]["planners"]["esdf"], (255, 255, 255))):
        if sc.get("reached"):
            sy_paths.append({"cells": sc["cells"], "color": col, "width": 3})
    sy_markers = [((syn["start"][0], syn["start"][1]), (40, 130, 255), "START"), ((syn["goal"][0], syn["goal"][1]), (235, 60, 220), "GOAL"),
                  ((30, 19), (255, 255, 0), "narrow gap"), ((30, 8), (255, 255, 0), "wide gap")]
    sy_occ_img = render_panel(sy_base, 10, "SYNTHETIC control (NOT real data): wall with narrow vs wide gap",
                              "64x40, 0.25 u/cell; r=0.5u: narrow gap blocked for ESDF; r=0.25u: clearance cost",
                              paths=sy_paths, markers=sy_markers,
                              legend=[("swatch", FREE, "free"), ("swatch", OCC, "occupied"), ("swatch", INFL, "inflated(r=2 cells)"),
                                      ("line", (0, 200, 255), "ESDF r=0.5u"), ("line", (255, 140, 40), "v3 r=0.5u"), ("line", (80, 255, 160), "ESDF r=0.25u"), ("line", (255, 80, 180), "v3 r=0.25u"), ("line", (255, 255, 255), "ESDF r=0.25u w=10")])
    sy_esdf_img = render_panel(pal_esdf(sy_edt, sy_state, scell, 3.0), 10, "SYNTHETIC ESDF (exact EDT to nearest occupied cell) + paths",
                               "heat 0..3 units; narrow gap centre=2 cells (0.5u); wide gap ~4-5 cells",
                               paths=sy_paths, markers=sy_markers,
                               legend=[("swatch", (120, 20, 24), "ESDF ~0"), ("swatch", (224, 224, 82), "~1.5"), ("swatch", (40, 150, 210), ">=3"), ("line", (0, 200, 255), "ESDF r=0.5u"), ("line", (255, 140, 40), "v3 r=0.5u"), ("line", (80, 255, 160), "ESDF r=0.25u")])
    fig3 = compose([sy_occ_img, sy_esdf_img]); fig3.save(os.path.join(OUT, "synthetic_validation.png"))
    print("  saved", os.path.join(OUT, "synthetic_validation.png"), fig3.size, flush=True)

    # Android PNG previews (no labels): occupancy palette, esdf heat
    occ_rgb = pal_occ(state_aug, inflated)
    Image.fromarray(occ_rgb).resize((frame.cols * 8, frame.rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "dense_nav_occupancy.png"))
    esdf_rgb = pal_esdf(edt_cells, state_aug, CELL, 6.0)
    Image.fromarray(esdf_rgb).resize((frame.cols * 8, frame.rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "dense_nav_esdf.png"))
    # overlay PNG: ESDF + selected path
    ov = pal_esdf(edt_cells, state_aug, CELL, 6.0).copy()
    if pick and pick.get("cells"):
        for (i, j) in pick["cells"]:
            if 0 <= i < frame.cols and 0 <= j < frame.rows:
                ov[j, i] = (0, 230, 255) if pick_meta["planner"] == "esdf" else (255, 140, 40)
        ci, cj = pick["cells"][0]; gi, gj = pick["cells"][-1]
        for (ii, jj, col) in ((ci, cj, (40, 130, 255)), (gi, gj, (235, 60, 220))):
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    if 0 <= ii + di < frame.cols and 0 <= jj + dj < frame.rows:
                        ov[jj + dj, ii + di] = col
    Image.fromarray(ov).resize((frame.cols * 8, frame.rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "dense_nav_overlay.png"))

    # ---------- metrics ----------
    print("[metrics] assemble ...", flush=True)
    def flatten_rows(scen):
        rows = []
        for s in scen:
            for pk, p in s["planners"].items():
                rows.append({"scenario": s["id"], "map_variant": s.get("map_variant", "synthetic"), "planner": pk,
                             "reached": p.get("reached"), "status": p.get("status"),
                             "path_length_units": p.get("path_length_units"),
                             "smoothed_length_units": p.get("smoothed_length_units"),
                             "smoothed_min_clearance_units": p.get("smoothed_min_clearance_units"),
                             "expanded": p.get("expanded"), "time_ms": p.get("time_ms"),
                             "min_clearance_units": p.get("min_clearance_units"),
                             "min_clearance_cells": p.get("min_clearance_cells"),
                             "unknown_cells_on_path": p.get("unknown_cells_on_path"),
                             "unknown_fraction": p.get("unknown_fraction"),
                             "n_cells": p.get("n_cells")})
        return rows

    csv_rows = []
    for r in flatten_rows(scenarios):
        csv_rows.append({"group": "real_mesh", **r})
    for r in flatten_rows(syn_scen):
        csv_rows.append({"group": "synthetic_control", **r})
    for k, p in edge.items():
        csv_rows.append({"group": "synthetic_edge_test", "scenario": f"edge_{k}", "map_variant": "synthetic", "planner": "esdf" if "esdf" in k or k == "no_esdf_fallback_required" else "v3",
                         "reached": p.get("reached"), "status": p.get("status"), "expanded": p.get("expanded"), "time_ms": p.get("time_ms"),
                         "path_length_units": p.get("path_length_units"), "smoothed_length_units": p.get("smoothed_length_units"),
                         "min_clearance_units": p.get("min_clearance_units"), "min_clearance_cells": p.get("min_clearance_cells"),
                         "unknown_cells_on_path": None, "unknown_fraction": None, "n_cells": p.get("n_cells")})
    # historical v3 reference row (distinct map)
    if hist.get("path"):
        hp = hist["path"]
        csv_rows.append({"group": "v3_sparse_reference", "scenario": "v3_spatial_map_real_map_twc8_to_twc99", "map_variant": "v3 sparse 600-pt map, fallback up=(0,0,1)",
                         "planner": "v3_style_occupancy_astar", "reached": hp.get("reached"), "status": hp.get("status"),
                         "path_length_units": hp.get("path_length_units"), "smoothed_length_units": hp.get("smoothed_length_units"),
                         "expanded": hp.get("expanded"), "time_ms": None, "min_clearance_units": None, "min_clearance_cells": None,
                         "unknown_cells_on_path": None, "unknown_fraction": None, "n_cells": None})
    csv_fields = []
    for r in csv_rows:
        for k in r:
            if k not in csv_fields:
                csv_fields.append(k)
    with open(os.path.join(ROOT, "metrics.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=csv_fields); w.writeheader(); w.writerows(csv_rows)

    metrics = {
        "schema": "xunjing.dense_nav.metrics.v1", "generated_at": stamp, "task": "task-34 (Stage C)",
        "host": {"python": "bundled 3.12 + numpy/Pillow", "wsl_used": False, "wall_seconds": round(time.time() - t_start, 2)},
        "source_asset": {"xmesh": XMESH, "xmesh_sha256": xsha, "vertices": int(len(P)), "triangles": int(len(I)),
                         "bounds_min": [round(float(x), 4) for x in bmin], "bounds_max": [round(float(x), 4) for x in bmax],
                         "units": "VO relative_unit (arbitrary monocular scale; NOT metres)", "gravity_aligned": False, "metric": False,
                         "recon_method": meta.get("method"), "note": meta.get("note"),
                         "boundary_edges": meta.get("manifold", {}).get("boundary_edges"), "nonmanifold_edges": meta.get("manifold", {}).get("nonmanifold_edges")},
        "scope": "Host 2D occupancy/ESDF + clearance-aware A* over v4 real dense mesh; compared with v3-style occupancy A* (unknown allowed 1.5x, no clearance) and v3 historical real-map run. Static 2D height-band heuristic, NOT 3D ESDF/dynamics/control; relative non-metric units.",
        "camera_prior": {"n_poses": int(len(cameras)), "up_estimate": [round(float(x), 4) for x in up],
                         "up_method": "mean of -R[:,1] over 57 mono-VO poses (no IMU/gravity); not measured gravity",
                         "ground_projected_span_units": {"s": [round(cam_plan_span[0], 2), round(cam_plan_span[1], 2)], "t": [round(cam_plan_span[2], 2), round(cam_plan_span[3], 2)]},
                         "ground_projected_path_length_units": round(cam_path2d_len, 3)},
        "ground_estimate": ground,
        "mesh_navigability_diagnostics": diag,
        "grid_primary": grid_stats,
        "real_scenarios": scenarios, "r4_floor_pair": r4,
        "parameter_sweep": sweep,
        "synthetic_validation": {"note": "SYNTHETIC control only, NOT real data; validates ESDF/clearance-aware A* mechanics and edge handling", "grid": {"H": H, "W": W, "cell_units": scell, "start": list(syn["start"]), "goal": list(syn["goal"]), "wall": "cols 30-31: narrow gap rows 18-20 (3 cells), wide gap rows 5-12 (8 cells)"}, "scenarios": syn_scen, "edge_tests": edge},
        "historical_v3_reference": hist,
        "self_tests": {"edt_selftest": edt_selftest_res, "all_ok": bool(edt_selftest_res["ok"])},
        "comparison_summary": {
            "real_mesh_strict_esdf_from_camera": "unreachable (start cell unknown / unknown gap) - see R1/R2/R3 statuses and diagnostics",
            "real_mesh_with_trajectory_prior_R1": {k: {kk: v.get(kk) for kk in ("reached", "status", "path_length_units", "smoothed_length_units", "expanded", "min_clearance_units", "unknown_fraction", "time_ms")} for k, v in (r1["planners"] if r1 else {}).items()},
            "synthetic_gap_vs_detour": {s["id"]: {k: {kk: v.get(kk) for kk in ("reached", "status", "path_length_units", "smoothed_length_units", "expanded", "min_clearance_units", "min_clearance_cells", "time_ms")} for k, v in s["planners"].items()} for s in syn_scen},
            "v3_historical_real": {k: hist.get("path", {}).get(k) for k in ("reached", "path_length_units", "path_length_cells", "expanded", "message")} if hist.get("path") else None,
        },
        "conclusions": [
            "Real v4 dense mesh cannot support honest 2D navigation from the camera position: mesh is a distant patchy shell (nearest vertex ~9.8 VO units; camera z~0 vs mesh z>=6.76; camera cells never free/ground-supported); strict ESDF planner correctly refuses (start_not_passable) on mesh-only map; v3-style unknown-allowed A* can only 'reach' by traversing unknown cells (unknown_fraction high) - not evidence of navigability.",
            "On a mesh+trajectory-corridor prior map (robot-traversed cells explicitly marked free), clearance-aware A* follows the known traversed corridor with 0 unknown cells; v3-style unknown-allowed A* takes shortcuts across unknown cells (see R1 metrics).",
            "Synthetic gap/detour control validates clearance-aware A*: with robot radius 2 cells the narrow gap is blocked and ESDF detours via the wide gap while v3 squeezes through narrow; with radius 1 cell + clearance cost ESDF prefers the wider-clearance route. Edge cases (start/goal on obstacle, fully blocked, no ESDF, out of bounds) return explicit statuses.",
            "v3 historical sparse-map run (different map/frame) reached a 3.078-unit path with 16 expansions; dense-mesh ESDF result should not be compared numerically as same input.",
            "Android: output contract + ESDF arrays + SpatialGridView-compatible spatial grid/path JSON + PNG/binaries are provided; see out/android/README_ANDROID.md and report integration suggestions.",
        ],
        "limitations": [
            "All lengths in VO relative units (arbitrary monocular scale; no metric anchor) and NOT gravity-aligned; up = camera orientation prior; ground offset = RANSAC heuristic. Cannot be used for metric navigation safety.",
            "Dense mesh is noisy/non-watertight (11,563 boundary edges, 40 non-manifold), with holes/floaters; height-band projection misclassifies holes as unknown and noisy surfaces as obstacles; 2D projection ignores overhangs/stairs (not 3D ESDF).",
            "Real mesh-only strict planning from camera is UNREACHABLE; R1 uses explicit robot-traversed corridor prior (not derived from mesh); R2/R3 are unreachable in strict mode. No synthetic result is a real-map reachability claim.",
            "Single static map, no dynamics, no robot footprint shape beyond circular radius in cells, no path-time-optimality/control; A* 8-neighbour + post-hoc line-of-sight smoothing only.",
            "v3 comparison on the same dense grid reimplements v3 planner settings (8-neighbour, allow unknown 1.5x, no clearance, no inflation); historical v3 output comes from a different sparse map/fallback frame.",
            "Not tested on Android device; host only; Android integration is a format + suggestion (see README_ANDROID.md).",
        ],
    }
    write_json(os.path.join(ROOT, "metrics.json"), metrics)
    print(f"[done] wall={time.time()-t_start:.1f}s -> metrics.json / metrics.csv / out/*", flush=True)


if __name__ == "__main__":
    main()
