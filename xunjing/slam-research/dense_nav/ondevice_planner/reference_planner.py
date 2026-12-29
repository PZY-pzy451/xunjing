#!/usr/bin/env python3
"""task-70 (Round11 C8): portable on-device ESDF/A* reference planner.

PURE STDLIB (json/math/heapq/pathlib/hashlib/argparse/time/random) -> mirrors what
Kotlin/Java needs; no numpy, no scipy.  Reads ONLY the Android assets
`dense_nav_nearfield/nearfield_scene_*.json` (navigation.grid occupancy + metadata),
reconstructs the exact Euclidean distance transform (Felzenszwalb 1D row/col) from the
94x89 occupancy, filters with robot radius r=0.30 m, runs A* (8-connected, no corner
cutting, clearance cost) and v3-style allow_unknown A*.  It NEVER reads host ESDF or
current_path as planning input; asset current_path and host ESDF are used only AFTER
planning for audit/comparison (see reconstruction.json).

Usage:
  python reference_planner.py                      # all 3 scenes + write reconstruction.json
  python reference_planner.py --scene safe         # one scene
  python reference_planner.py --assets-dir <dir> --out <reconstruction.json>
  python reference_planner.py --no-smooth
Exit code 0 always unless --strict and a reproduction mismatch is found.
"""
import argparse
import datetime
import hashlib
import heapq
import json
import math
import os
import random
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_ASSETS = HERE.parents[2] / "android" / "app" / "src" / "main" / "assets" / "dense_nav_nearfield"
FALLBACK_ASSETS = HERE.parent / "out_nearfield" / "android"
HOST_TRUTH_ESDF = HERE.parent / "out_nearfield" / "android" / "nearfield_esdf.json"
HOST_OCC_BIN = HERE.parent / "out_nearfield" / "android" / "nearfield_occupancy_u8.bin"

# ---- algorithm constants (must match host / task-70) ----
ROBOT_RADIUS_M = 0.30
CLEARANCE_WEIGHT = 2.0
PREF_EXTRA_CELLS = 3.0
MAX_EXPANSIONS = 300000
SQ2 = math.sqrt(2.0)
# host run_dense_nav.DIRS order: orth (-1,0),(+1,0),(0,-1),(0,+1) then diag (-1,-1),(-1,+1),(+1,-1),(+1,+1)
NEIGHBORS = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2)]
SCENES = ["nearfield_scene_safe_subarea.json", "nearfield_scene_camera_start_refused.json", "nearfield_scene_camera_v3_unsafe.json"]


# ------------------------------------------------------------------ EDT (Felzenszwalb)
def edt_1d(f):
    """1D squared Euclidean distance transform. f[i]=0 at seeds, large INF elsewhere."""
    n = len(f)
    v = [0] * n
    z = [0.0] * (n + 1)
    k = 0
    v[0] = 0
    z[0] = float("-inf")
    z[1] = float("inf")
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = float("inf")
    d = [0.0] * n
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) ** 2 + f[v[k]]
    return d


def build_esdf(occ):
    """Exact Euclidean distance (cells) from each cell centre to nearest occupied cell
    centre (occupied=0). 2-pass separable Felzenszwalb: rows then columns.
    occ[r][c] is True for occupied. Returns edt[r][c] (float cells)."""
    h = len(occ)
    w = len(occ[0])
    inf = 1e9
    row_d = []
    for r in range(h):
        f = [0.0 if occ[r][c] else inf for c in range(w)]
        row_d.append(edt_1d(f))
    edt = [[0.0] * w for _ in range(h)]
    for c in range(w):
        f = [row_d[r][c] for r in range(h)]
        d = edt_1d(f)
        for r in range(h):
            edt[r][c] = math.sqrt(d[r])
    return edt


def edt_selftest(seed=11):
    """Brute-force validation of build_esdf on deterministic random small grids."""
    rng = random.Random(seed)
    h, w = 13, 17
    occ = [[rng.random() < 0.18 for _ in range(w)] for _ in range(h)]
    occ[5][5] = True
    edt = build_esdf(occ)
    pts = [(r, c) for r in range(h) for c in range(w) if occ[r][c]]
    max_err = 0.0
    for r in range(h):
        for c in range(w):
            brute = min(math.hypot(r - pr, c - pc) for pr, pc in pts)
            max_err = max(max_err, abs(edt[r][c] - brute))
    return {"shape": [h, w], "seed": seed, "max_abs_error_cells": max_err, "ok": max_err < 1e-9,
            "note": "brute force over all occupied cells; occupied=0; exact Euclidean cell-centre distance"}


# ------------------------------------------------------------------------- A*
def _heur(x, y, gi, gj):
    dx = abs(x - gi)
    dy = abs(y - gj)
    return (dx + dy) + (SQ2 - 2.0) * min(dx, dy)


def astar(allowed, start, goal, penalty=None, unknown=None, unknown_mult=1.0, max_expansions=MAX_EXPANSIONS):
    """8-neighbour A*, no corner cutting, octile heuristic.
    allowed[r][c] bool; penalty[r][c] >=1 cost multiplier; unknown[r][c] bool -> *unknown_mult.
    Tie-break heap key = (f, g, seq, x, y); seq increments on every relax. Matches host.
    Returns dict with reached/status/cells/path_cost/expanded/time_ms."""
    t0 = time.perf_counter()
    h = len(allowed)
    w = len(allowed[0])
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    out = {"reached": False, "status": "unreachable", "cells": [], "path_cost": 0.0,
           "expanded": 0, "time_ms": 0.0, "start": [si, sj], "goal": [gi, gj]}

    def done(status, reached=False, cells=None, cost=0.0, expanded=0):
        out.update(status=status, reached=reached, cells=cells or [], path_cost=float(cost),
                   expanded=expanded, time_ms=round((time.perf_counter() - t0) * 1000.0, 3))
        return out

    if not (0 <= si < w and 0 <= sj < h and 0 <= gi < w and 0 <= gj < h):
        return done("out_of_bounds")
    if not allowed[sj][si]:
        return done("start_not_passable")
    if not allowed[gj][gi]:
        return done("goal_not_passable")
    if (si, sj) == (gi, gj):
        return done("ok", True, [[si, sj]], 0.0, 0)

    inf = float("inf")
    gscore = [[inf] * w for _ in range(h)]
    gscore[sj][si] = 0.0
    parent = [[None] * w for _ in range(h)]
    closed = [[False] * w for _ in range(h)]
    heap = [(_heur(si, sj, gi, gj), 0.0, 0, si, sj)]
    seq = 0
    expanded = 0
    while heap:
        f, gc, _, x, y = heapq.heappop(heap)
        if closed[y][x]:
            continue
        closed[y][x] = True
        expanded += 1
        if x == gi and y == gj:
            cells = []
            cx, cy = x, y
            while True:
                cells.append([cx, cy])
                if cx == si and cy == sj:
                    break
                px, py = parent[cy][cx]
                cx, cy = px, py
            cells.reverse()
            return done("ok", True, cells, gc, expanded)
        for di, dj, step in NEIGHBORS:
            nx, ny = x + di, y + dj
            if not (0 <= nx < w and 0 <= ny < h) or closed[ny][nx] or not allowed[ny][nx]:
                continue
            if di and dj and not (allowed[y][x + di] and allowed[y + dj][x]):
                continue  # no corner cutting: both orthogonal neighbours must be allowed
            cost = step
            if penalty is not None:
                cost *= penalty[ny][nx]
            if unknown is not None and unknown[ny][nx]:
                cost *= unknown_mult
            ng = gc + cost
            if ng < gscore[ny][nx] - 1e-12:
                gscore[ny][nx] = ng
                parent[ny][nx] = (x, y)
                seq += 1
                heapq.heappush(heap, (ng + _heur(nx, ny, gi, gj), ng, seq, nx, ny))
        if expanded >= max_expansions:
            return done("max_expansions", expanded=expanded)
    out.update(status="unreachable", expanded=expanded, time_ms=round((time.perf_counter() - t0) * 1000.0, 3))
    return out


# ------------------------------------------------------------- planning wrappers
def make_penalty(edt, r_cells, weight=CLEARANCE_WEIGHT, pref_extra=PREF_EXTRA_CELLS):
    pref = r_cells + pref_extra
    pen = []
    for row in edt:
        prow = []
        for e in row:
            t = (pref - e) / pref
            if t < 0.0:
                t = 0.0
            elif t > 1.0:
                t = 1.0
            prow.append(1.0 + weight * t * t)
        pen.append(prow)
    return pen, pref


def plan_esdf(state, edt, start, goal, r_cells, weight=CLEARANCE_WEIGHT, pref_extra=PREF_EXTRA_CELLS, max_expansions=MAX_EXPANSIONS):
    h = len(state); w = len(state[0])
    allowed = [[state[r][c] == 1 and edt[r][c] > r_cells for c in range(w)] for r in range(h)]
    pen, pref = make_penalty(edt, r_cells, weight, pref_extra)
    res = astar(allowed, start, goal, penalty=pen, max_expansions=max_expansions)
    res["allowed"] = allowed
    res["pref"] = pref
    return res


def plan_v3(state, edt, start, goal, max_expansions=MAX_EXPANSIONS, unknown_mult=1.5):
    h = len(state); w = len(state[0])
    allowed = [[state[r][c] != 2 for c in range(w)] for r in range(h)]
    unknown = [[state[r][c] == 0 for c in range(w)] for r in range(h)]
    res = astar(allowed, start, goal, unknown=unknown, unknown_mult=unknown_mult, max_expansions=max_expansions)
    res["allowed"] = allowed
    return res


# ----------------------------------------------------------- path audit / metrics
def path_metrics(cells, state, edt, grid):
    """Mirror host path_report: geometric length, min clearance along cells, unknown."""
    cu = grid["cell_units"]; s = grid["scale_m_per_unit"]
    h = len(state); w = len(state[0])
    out = {"n_cells": len(cells), "cells": [[int(i), int(j)] for i, j in cells]}
    if not cells:
        out.update({"path_length_cells": 0.0, "path_length_m": 0.0, "min_clearance_cells": None,
                    "min_clearance_m": None, "unknown_cells_on_path": 0, "unknown_fraction": None,
                    "all_cells_free": False, "all_cells_passable": False})
        return out
    step_sum = 0.0
    for k in range(len(cells) - 1):
        di = cells[k + 1][0] - cells[k][0]
        dj = cells[k + 1][1] - cells[k][1]
        step_sum += math.hypot(di, dj)
    ed = [edt[j][i] for i, j in cells]
    unknown = sum(1 for i, j in cells if state[j][i] == 0)
    r_cells = grid["robot_radius_cells"]
    r = grid["robot_radius_m"]
    out.update({
        "path_length_cells": round(step_sum, 4),
        "path_length_m": round(step_sum * cu * s, 4),
        "min_clearance_cells": round(min(ed), 3),
        "min_clearance_m": round(min(ed) * cu * s, 4),
        "min_clearance_cells_exact": min(ed),
        "unknown_cells_on_path": int(unknown),
        "unknown_fraction": round(unknown / len(cells), 4),
        "all_cells_free": all(state[j][i] == 1 for i, j in cells),
        "all_cells_passable": all(state[j][i] == 1 and edt[j][i] > r_cells for i, j in cells),
        "all_cells_not_occupied": all(state[j][i] != 2 for i, j in cells),
        "min_state_on_path": min(int(state[j][i]) for i, j in cells),
    })
    return out


def path_world_points(cells, grid):
    o = grid["origin_world"]; u = grid["u"]; v = grid["v"]; cu = grid["cell_units"]
    pts = []
    for i, j in cells:
        pts.append([round(o[k] + (i + 0.5) * cu * u[k] + (j + 0.5) * cu * v[k], 4) for k in range(3)])
    return pts


def line_cells(a, b):
    """Supercover-ish line (same as host smooth_cells/line_cells)."""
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
    """Greedy line-of-sight shortcut (host base.smooth_cells semantics)."""
    if len(cells) <= 2:
        return [list(c) for c in cells]
    pts = [tuple(c) for c in cells]
    out = [pts[0]]; i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            seg = line_cells(pts[i], pts[j])
            if all(allowed[y][x] for x, y in seg):
                break
            j -= 1
        out.append(pts[j]); i = j
    return [list(c) for c in out]


def smooth_esdf(cells, state, edt, r_cells):
    """Clearance-preserving smoothing: only shortcut through passable cells with
    edt >= raw-path minimum clearance (host semantics)."""
    if len(cells) <= 2:
        return [list(c) for c in cells]
    h = len(state); w = len(state[0])
    min_raw = min(edt[j][i] for i, j in cells)
    allowed = [[state[r][c] == 1 and edt[r][c] > r_cells and edt[r][c] >= min_raw - 1e-9 for c in range(w)] for r in range(h)]
    return smooth_cells(cells, allowed)


def smooth_v3(cells, state):
    h = len(state); w = len(state[0])
    allowed = [[state[r][c] != 2 for c in range(w)] for r in range(h)]
    return smooth_cells(cells, allowed)


def smoothed_audit(sm_cells, state, edt, grid):
    """Audit the smoothed polyline over ALL line cells (host semantics): min clearance,
    unknown fraction.  (path_metrics only covers waypoint cells.)"""
    cu = grid["cell_units"]; s = grid["scale_m_per_unit"]
    if len(sm_cells) < 2:
        return {"smoothed_min_clearance_m": None, "smoothed_min_clearance_cells": None, "smoothed_unknown_fraction": None, "n_line_cells": 0}
    seg = []
    for a, b in zip(sm_cells[:-1], sm_cells[1:]):
        seg += line_cells(tuple(a), tuple(b))[:-1]
    seg.append(tuple(sm_cells[-1]))
    e = [edt[j][i] for i, j in seg]
    unk = sum(1 for i, j in seg if state[j][i] == 0)
    return {"smoothed_min_clearance_m": round(min(e) * cu * s, 4), "smoothed_min_clearance_cells": round(min(e), 3),
            "smoothed_unknown_fraction": round(unk / len(seg), 4), "n_line_cells": len(seg)}


def components(mask):
    """8-connected components; returns list of cell lists."""
    h = len(mask); w = len(mask[0]); lab = [[-1] * w for _ in range(h)]; out = []
    for j in range(h):
        for i in range(w):
            if mask[j][i] and lab[j][i] < 0:
                cid = len(out); cells = []; stk = [(j, i)]; lab[j][i] = cid
                while stk:
                    y, x = stk.pop(); cells.append((x, y))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0:
                                continue
                            yy, xx = y + dy, x + dx
                            if 0 <= yy < h and 0 <= xx < w and mask[yy][xx] and lab[yy][xx] < 0:
                                lab[yy][xx] = cid; stk.append((yy, xx))
                out.append(cells)
    return out


# ---------------------------------------------------------------- scene loading
def load_scene(path):
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    nav = d["navigation"]; g = nav["grid"]; cp = nav.get("current_path", {})
    cols = int(g["cols"]); rows = int(g["rows"])
    occ_flat = [int(v) for v in g["occupancy"]]
    if len(occ_flat) != cols * rows:
        raise ValueError(f"{path}: occupancy len {len(occ_flat)} != {cols}*{rows}")
    state = [occ_flat[r * cols:(r + 1) * cols] for r in range(rows)]
    grid = {
        "cols": cols, "rows": rows, "cell_units": float(g["cell_units"]),
        "cell_m": float(g.get("cell_m", g["cell_units"] * g["scale_m_per_unit"])),
        "scale_m_per_unit": float(g["scale_m_per_unit"]),
        "origin_world": [float(x) for x in g["origin_world"]], "u": [float(x) for x in g["u"]], "v": [float(x) for x in g["v"]],
        "up": [float(x) for x in g.get("up", [0, 0, 1])], "metric_anchored": bool(g.get("metric_anchored", False)),
        "relative_fallback": bool(g.get("relative_fallback", True)), "gravity_aligned": bool(g.get("gravity_aligned", False)),
        "height_band_m": g.get("height_band_m"), "ground_band_m": g.get("ground_band_m"),
    }
    grid["robot_radius_m"] = ROBOT_RADIUS_M
    grid["robot_radius_cells"] = (ROBOT_RADIUS_M / grid["scale_m_per_unit"]) / grid["cell_units"]
    grid["pref_cells"] = grid["robot_radius_cells"] + PREF_EXTRA_CELLS
    grid["cell_m_exact"] = grid["cell_units"] * grid["scale_m_per_unit"]
    return {"path": str(path), "sha256": hashlib.sha256(Path(path).read_bytes()).hexdigest(), "bytes": Path(path).stat().st_size,
            "schema": d.get("schema"), "note": d.get("note"), "grid": grid, "state": state,
            "start_cell": [int(nav["start_cell"][0]), int(nav["start_cell"][1])],
            "goal_cell": None if cp.get("goal_cell") is None else [int(cp["goal_cell"][0]), int(cp["goal_cell"][1])],
            "asset_current_path": {k: cp.get(k) for k in ("reached", "goal_cell", "planner", "note", "path_cells", "path_length_m", "min_clearance_m", "unknown_fraction")},
            "trajectory_n": len(d.get("trajectory", []))}


# ---------------------------------------------------------------- reconstruction
def clearance_at(scene, edt, cell):
    i, j = cell
    g = scene["grid"]
    e = edt[j][i]
    return {"cell": [int(i), int(j)], "state": int(scene["state"][j][i]), "edt_cells": round(e, 4),
            "clearance_m": round(e * g["cell_m_exact"], 4), "clearance_m_3dp": round(e * g["cell_m_exact"], 3),
            "clearance_m_from_json_cell_m": round(e * g["cell_m"], 4)}


def build_reconstruction(assets_dir):
    t_all = time.perf_counter()
    assets = Path(assets_dir)
    if not assets.exists():
        raise SystemExit(f"assets dir not found: {assets}")
    scenes = {}
    occ_flat = None; occ_same = True
    for fn in SCENES:
        sc = load_scene(assets / fn)
        scenes[fn] = sc
        flat = [v for row in sc["state"] for v in row]
        if occ_flat is None:
            occ_flat = flat
        elif flat != occ_flat:
            occ_same = False
    base = scenes[SCENES[0]]
    grid = base["grid"]
    state = base["state"]
    occ = [[state[r][c] == 2 for c in range(grid["cols"])] for r in range(grid["rows"])]

    # ---- reconstruct ESDF from occupancy only ----
    t0 = time.perf_counter()
    edt = build_esdf(occ)
    edt_ms = (time.perf_counter() - t0) * 1000.0
    selftest = edt_selftest()
    r_cells = grid["robot_radius_cells"]
    passable = [[state[r][c] == 1 and edt[r][c] > r_cells for c in range(grid["cols"])] for r in range(grid["rows"])]
    inflated = [[state[r][c] == 1 and edt[r][c] <= r_cells for c in range(grid["cols"])] for r in range(grid["rows"])]
    free_n = sum(1 for r in range(grid["rows"]) for c in range(grid["cols"]) if state[r][c] == 1)
    occ_n = sum(1 for r in range(grid["rows"]) for c in range(grid["cols"]) if state[r][c] == 2)
    unk_n = sum(1 for r in range(grid["rows"]) for c in range(grid["cols"]) if state[r][c] == 0)
    pass_n = sum(1 for r in range(grid["rows"]) for c in range(grid["cols"]) if passable[r][c])
    infl_n = sum(1 for r in range(grid["rows"]) for c in range(grid["cols"]) if inflated[r][c])
    comps = sorted(components(passable), key=len, reverse=True)
    comp_sizes = [len(c) for c in comps]
    cam_cell = [32, 2]  # from camera_start_refused asset start_cell; verify below
    cam_scene = scenes[SCENES[1]]
    assert cam_scene["start_cell"] == [32, 2], f"unexpected camera start cell {cam_scene['start_cell']}"
    camera = clearance_at(base, edt, cam_cell)
    camera["state"] = int(state[cam_cell[1]][cam_cell[0]])
    camera["strict_passable"] = bool(passable[cam_cell[1]][cam_cell[0]])
    # nearest strict-passable cell to camera (Euclidean cell-centre distance)
    best = None
    for r in range(grid["rows"]):
        for c in range(grid["cols"]):
            if passable[r][c]:
                d = math.hypot(c - cam_cell[0], r - cam_cell[1])
                if best is None or d < best[0] - 1e-12:
                    best = (d, c, r)
    near = {"cell": [best[1], best[2]], "dist_cells": round(best[0], 4), "dist_m": round(best[0] * grid["cell_m_exact"], 4),
            "clearance_m": round(edt[best[2]][best[1]] * grid["cell_m_exact"], 4),
            "component_cells": next(len(c) for c in comps if (best[1], best[2]) in set(c))}

    # ---- host truth (used ONLY for verification, never as planner input) ----
    host_truth = {"path": str(HOST_TRUTH_ESDF), "exists": HOST_TRUTH_ESDF.exists(), "used_only_for": "audit / comparison after independent reconstruction"}
    if HOST_TRUTH_ESDF.exists():
        ht = json.loads(HOST_TRUTH_ESDF.read_text(encoding="utf-8"))
        host_edt_flat = ht["esdf_cells"]
        max_diff = 0.0
        for r in range(grid["rows"]):
            for c in range(grid["cols"]):
                max_diff = max(max_diff, abs(host_edt_flat[r * grid["cols"] + c] - edt[r][c]))
        host_pass = [bool(v) for v in ht["passable"]]
        our_pass_flat = [1 if passable[r][c] else 0 for r in range(grid["rows"]) for c in range(grid["cols"])]
        host_truth.update({
            "host_esdf_sha256": hashlib.sha256(HOST_TRUTH_ESDF.read_bytes()).hexdigest(),
            "max_abs_diff_edt_cells_vs_host_rounded3": round(max_diff, 6),
            "passable_mask_identical": host_pass == our_pass_flat,
            "host_passable_cells": sum(1 for v in host_pass if v),
            "host_esdf_max_m": max(ht["esdf_m"]),
            "host_camera_start": ht["camera_start"],
            "host_safe_subarea_sizes": [s["size_cells"] for s in ht.get("safe_subareas", [])],
            "host_nearest_passable": ht.get("nearest_passable_cell_to_camera"),
            "host_esdf_identical_within_0.001_cells": max_diff <= 0.001 + 1e-9,
        })
    if HOST_OCC_BIN.exists():
        hb = list(Path(HOST_OCC_BIN).read_bytes())
        host_truth["occupancy_bin_matches_asset"] = hb == occ_flat

    # ---- per-scene plans & audits ----
    def full_metrics(res, cells, state_arr=state, edt_arr=edt, sc_grid=grid):
        m = path_metrics(cells, state_arr, edt_arr, sc_grid)
        m.update({"reached": bool(res["reached"]), "status": res["status"], "expanded": int(res["expanded"]),
                  "time_ms": round(float(res["time_ms"]), 3), "path_cost": round(float(res.get("path_cost", 0.0)), 4)})
        if cells:
            m["world_points"] = path_world_points(cells, sc_grid)
        return m

    t_plan = time.perf_counter()
    # N2: ESDF S0 -> G0 (safe scene)
    safe = scenes[SCENES[0]]
    esdf_s0 = plan_esdf(safe["state"], edt, safe["start_cell"], safe["goal_cell"], r_cells)
    esdf_s0_m = full_metrics(esdf_s0, esdf_s0["cells"], state, edt)
    if esdf_s0["reached"]:
        sm = smooth_esdf(esdf_s0["cells"], state, edt, r_cells)
        sm_m = path_metrics(sm, state, edt, grid)
        sa = smoothed_audit(sm, state, edt, grid)
        esdf_s0_m["smoothed_cells"] = [[int(a), int(b)] for a, b in sm]
        esdf_s0_m["smoothed_length_m"] = round(sm_m["path_length_m"], 4)
        esdf_s0_m["smoothed_min_clearance_m"] = sa["smoothed_min_clearance_m"]
        esdf_s0_m["smoothed_min_clearance_cells"] = sa["smoothed_min_clearance_cells"]
        esdf_s0_m["smoothed_unknown_fraction"] = sa["smoothed_unknown_fraction"]
        esdf_s0_m["turn_points_smoothed"] = max(0, len(sm) - 2)
    # N1: ESDF camera -> S0 (must refuse: start_not_passable)
    refused = scenes[SCENES[1]]
    cam_esdf = plan_esdf(refused["state"], edt, refused["start_cell"], refused["goal_cell"], r_cells)
    cam_esdf_m = full_metrics(cam_esdf, cam_esdf["cells"], state, edt)
    # N1 v3: camera -> S0
    cam_v3 = plan_v3(refused["state"], edt, refused["start_cell"], refused["goal_cell"])
    cam_v3_m = full_metrics(cam_v3, cam_v3["cells"], state, edt)
    if cam_v3["reached"]:
        sv = smooth_v3(cam_v3["cells"], state)
        sv_m = path_metrics(sv, state, edt, grid)
        sva = smoothed_audit(sv, state, edt, grid)
        cam_v3_m["smoothed_cells"] = [[int(a), int(b)] for a, b in sv]
        cam_v3_m["smoothed_length_m"] = round(sv_m["path_length_m"], 4)
        cam_v3_m["smoothed_min_clearance_m"] = sva["smoothed_min_clearance_m"]
        cam_v3_m["smoothed_unknown_fraction"] = sva["smoothed_unknown_fraction"]
    # v3 asset scene: camera -> S0 v3; ESDF from camera -> S0 refused
    v3_scene = scenes[SCENES[2]]
    v3_asset_run = plan_v3(v3_scene["state"], edt, v3_scene["start_cell"], v3_scene["goal_cell"])
    v3_asset_m = full_metrics(v3_asset_run, v3_asset_run["cells"], state, edt)
    if v3_asset_run["reached"]:
        sv2 = smooth_v3(v3_asset_run["cells"], state)
        sv2_m = path_metrics(sv2, state, edt, grid)
        sv2a = smoothed_audit(sv2, state, edt, grid)
        v3_asset_m["smoothed_cells"] = [[int(a), int(b)] for a, b in sv2]
        v3_asset_m["smoothed_length_m"] = round(sv2_m["path_length_m"], 4)
        v3_asset_m["smoothed_min_clearance_m"] = sv2a["smoothed_min_clearance_m"]
        v3_asset_m["smoothed_unknown_fraction"] = sv2a["smoothed_unknown_fraction"]
    v3_esdf_refuse = plan_esdf(v3_scene["state"], edt, v3_scene["start_cell"], v3_scene["goal_cell"], r_cells)
    v3_esdf_refuse_m = full_metrics(v3_esdf_refuse, v3_esdf_refuse["cells"], state, edt)
    plan_ms = (time.perf_counter() - t_plan) * 1000.0

    # ---- asset path audit (host current_path -> clearance using reconstructed ESDF) ----
    def audit_asset(sc, edt_arr=edt, state_arr=state):
        cp = sc["asset_current_path"]
        cells = cp.get("path_cells") or []
        if not cp.get("reached") or not cells:
            return {"asset_reached": False, "cells": 0, "note": "asset current_path.reached=false: nothing to audit; our ESDF refusal status checked in reconstructed.esdf"}
        m = path_metrics(cells, state_arr, edt_arr, grid)
        return {"asset_reached": True, "asset_metrics": {"n_cells": len(cells), "path_length_m": cp.get("path_length_m"), "min_clearance_m": cp.get("min_clearance_m"), "unknown_fraction": cp.get("unknown_fraction")},
                "audit_from_reconstructed_esdf": m, "world_points": path_world_points(cells, grid)}

    safe_audit = audit_asset(safe)
    v3_audit = audit_asset(scenes[SCENES[2]])
    refused_audit = audit_asset(refused)

    def cmp_cells(a, b):
        return {"identical": [[int(i), int(j)] for i, j in a] == [[int(i), int(j)] for i, j in b],
                "n_computed": len(a), "n_asset": len(b),
                "first_diff": next((k for k in range(min(len(a), len(b))) if list(a[k]) != list(b[k])), None)}

    # ---- expected / reproduction checks ----
    EXPECT = {
        "esdf_s0_g0": {"n_cells": 64, "path_length_m": 6.2547, "min_clearance_m": 0.3388, "min_clearance_cells": 4.243, "unknown_cells_on_path": 0, "expanded": 324,
                       "smoothed_length_m": 5.9923, "smoothed_min_clearance_m": 0.3388, "smoothed_unknown_fraction": 0.0},
        "v3_camera_s0": {"n_cells": 32, "path_length_m": 2.9386, "min_clearance_m": 0.0799, "min_clearance_cells": 1.0, "unknown_cells_on_path": 1, "unknown_fraction": 0.0312, "expanded": 237,
                         "smoothed_length_m": 2.7347, "smoothed_min_clearance_m": 0.0799, "smoothed_unknown_fraction": 0.0571},
        "camera_start": {"edt_cells": 1.414, "clearance_m": 0.113, "state": 1, "passable": False, "nearest_cell": [18, 13], "nearest_dist_m": 1.422, "passable_cells": 717,
                         "components_top": [414, 211, 83, 9], "free": 1945, "occupied": 3278, "unknown": 3143, "inflated": 1228},
        "n3_comp1_esdf": {"n_cells": 23, "path_length_m": 2.0214, "min_clearance_m": 0.3194, "unknown_cells_on_path": 0, "expanded": 125},
        "n5_nearest_snap_v3": {"n_cells": 16, "path_length_m": 1.5286, "min_clearance_m": 0.0799, "unknown_cells_on_path": 1, "expanded": 22},
    }

    def close(a, b, tol=5e-4):
        return a is not None and b is not None and abs(float(a) - float(b)) <= tol

    checks = {}
    checks["esdf_s0_g0_n_cells"] = esdf_s0_m["n_cells"] == EXPECT["esdf_s0_g0"]["n_cells"]
    checks["esdf_s0_g0_path_length_m"] = close(esdf_s0_m["path_length_m"], EXPECT["esdf_s0_g0"]["path_length_m"])
    checks["esdf_s0_g0_min_clearance_m"] = close(esdf_s0_m["min_clearance_m"], EXPECT["esdf_s0_g0"]["min_clearance_m"])
    checks["esdf_s0_g0_unknown_0"] = esdf_s0_m["unknown_cells_on_path"] == 0
    checks["esdf_s0_g0_expanded"] = esdf_s0_m["expanded"] == 324
    checks["esdf_s0_g0_cells_equal_asset"] = bool(esdf_s0["reached"] and cmp_cells(esdf_s0["cells"], safe["asset_current_path"]["path_cells"])["identical"])
    checks["esdf_s0_g0_smoothed_length_m"] = close(esdf_s0_m.get("smoothed_length_m"), EXPECT["esdf_s0_g0"]["smoothed_length_m"])
    checks["esdf_s0_g0_smoothed_min_clearance_m"] = close(esdf_s0_m.get("smoothed_min_clearance_m"), 0.3388)
    checks["esdf_s0_g0_smoothed_unknown_fraction_0"] = esdf_s0_m.get("smoothed_unknown_fraction") == 0.0
    checks["v3_n_cells"] = cam_v3_m["n_cells"] == EXPECT["v3_camera_s0"]["n_cells"]
    checks["v3_path_length_m"] = close(cam_v3_m["path_length_m"], EXPECT["v3_camera_s0"]["path_length_m"])
    checks["v3_min_clearance_m"] = close(cam_v3_m["min_clearance_m"], EXPECT["v3_camera_s0"]["min_clearance_m"])
    checks["v3_unknown_cells"] = cam_v3_m["unknown_cells_on_path"] == 1
    checks["v3_expanded"] = cam_v3_m["expanded"] == 237
    checks["v3_cells_equal_asset"] = bool(cam_v3["reached"] and cmp_cells(cam_v3["cells"], v3_scene["asset_current_path"]["path_cells"])["identical"])
    checks["v3_smoothed_length_m"] = close(cam_v3_m.get("smoothed_length_m"), EXPECT["v3_camera_s0"]["smoothed_length_m"])
    checks["v3_smoothed_min_clearance_m"] = close(cam_v3_m.get("smoothed_min_clearance_m"), EXPECT["v3_camera_s0"]["smoothed_min_clearance_m"])
    checks["v3_smoothed_unknown_fraction"] = close(cam_v3_m.get("smoothed_unknown_fraction"), EXPECT["v3_camera_s0"]["smoothed_unknown_fraction"])
    checks["camera_esdf_status_start_not_passable"] = cam_esdf["status"] == "start_not_passable" and cam_esdf["expanded"] == 0
    checks["camera_clearance_cells"] = close(camera["edt_cells"], EXPECT["camera_start"]["edt_cells"], 0.001)
    checks["camera_clearance_m"] = close(camera.get("clearance_m_3dp"), EXPECT["camera_start"]["clearance_m"], 1e-9)
    checks["camera_state_free"] = camera["state"] == 1
    checks["camera_not_passable"] = camera["strict_passable"] is False
    checks["camera_asset_refused"] = refused["asset_current_path"]["reached"] is False
    checks["camera_v3_asset_scene_esdf_refused"] = v3_esdf_refuse["status"] == "start_not_passable"
    checks["nearest_passable_cell"] = near["cell"] == EXPECT["camera_start"]["nearest_cell"]
    checks["nearest_passable_dist_m"] = close(near["dist_m"], EXPECT["camera_start"]["nearest_dist_m"], 0.001)
    checks["passable_cells"] = pass_n == EXPECT["camera_start"]["passable_cells"]
    checks["components_top"] = comp_sizes[:4] == EXPECT["camera_start"]["components_top"]
    checks["counts_free_occ_unknown"] = (free_n, occ_n, unk_n) == (EXPECT["camera_start"]["free"], EXPECT["camera_start"]["occupied"], EXPECT["camera_start"]["unknown"])
    checks["inflated_cells"] = infl_n == EXPECT["camera_start"]["inflated"]
    checks["host_esdf_match_0.001c"] = bool(host_truth.get("host_esdf_identical_within_0.001_cells", False))
    checks["host_passable_mask_identical"] = bool(host_truth.get("passable_mask_identical", False))
    checks["host_camera_start_match"] = bool(host_truth.get("host_camera_start", {}).get("cell") == cam_cell and close(host_truth.get("host_camera_start", {}).get("clearance_m"), 0.113, 0.0005))
    checks["host_nearest_match"] = bool(host_truth.get("host_nearest_passable", {}).get("cell") == near["cell"])

    # extras: N3 comp1 ESDF/a3, N5 nearest snap v3
    n3_esdf = plan_esdf(state, edt, [20, 57], [0, 67], r_cells)
    n3_esdf_m = full_metrics(n3_esdf, n3_esdf["cells"], state, edt)
    n3_v3 = plan_v3(state, edt, [20, 57], [0, 67])
    n3_v3_m = full_metrics(n3_v3, n3_v3["cells"], state, edt)
    n5_v3 = plan_v3(state, edt, cam_cell, near["cell"])
    n5_v3_m = full_metrics(n5_v3, n5_v3["cells"], state, edt)
    checks["n3_comp1_esdf_n_cells"] = n3_esdf_m["n_cells"] == EXPECT["n3_comp1_esdf"]["n_cells"]
    checks["n3_comp1_esdf_len"] = close(n3_esdf_m["path_length_m"], EXPECT["n3_comp1_esdf"]["path_length_m"])
    checks["n3_comp1_esdf_clr"] = close(n3_esdf_m["min_clearance_m"], EXPECT["n3_comp1_esdf"]["min_clearance_m"])
    checks["n3_comp1_esdf_unknown0"] = n3_esdf_m["unknown_cells_on_path"] == 0
    checks["n3_comp1_esdf_expanded"] = n3_esdf_m["expanded"] == EXPECT["n3_comp1_esdf"]["expanded"]
    checks["n5_nearest_snap_v3_n_cells"] = n5_v3_m["n_cells"] == EXPECT["n5_nearest_snap_v3"]["n_cells"]
    checks["n5_nearest_snap_v3_len"] = close(n5_v3_m["path_length_m"], EXPECT["n5_nearest_snap_v3"]["path_length_m"])
    checks["n5_nearest_snap_v3_unknown"] = n5_v3_m["unknown_cells_on_path"] == 1

    # esdf samples (for android-build unit tests)
    sample_cells = [[32, 2], [35, 22], [93, 64], [18, 13], [20, 57], [0, 67], [41, 45], [0, 0], [47, 44], [93, 0], [0, 88]]
    samples = []
    for c in sample_cells:
        i, j = c
        samples.append({"cell": c, "state": int(state[j][i]), "edt_cells": round(edt[j][i], 4), "edt_m": round(edt[j][i] * grid["cell_m_exact"], 4),
                        "passable": bool(passable[j][i])})

    esdf_flat = [round(edt[r][c], 4) for r in range(grid["rows"]) for c in range(grid["cols"])]
    esdf_sha = hashlib.sha256(json.dumps(esdf_flat).encode()).hexdigest()[:16]

    # assemble scenes
    def scene_block(sc, esdf_res, esdf_m, v3_res, v3_m, audit, extra=None):
        blk = {
            "file": os.path.basename(sc["path"]), "sha256": sc["sha256"], "bytes": sc["bytes"],
            "start_cell": sc["start_cell"], "goal_cell": sc["goal_cell"], "asset_planner": sc["asset_current_path"].get("planner"),
            "asset_reached": sc["asset_current_path"].get("reached"),
            "asset_current_path_meta": {k: sc["asset_current_path"].get(k) for k in ("reached", "goal_cell", "planner", "note", "path_length_m", "min_clearance_m", "unknown_fraction")},
            "clearance_samples": [clearance_at(sc, edt, sc["start_cell"]), clearance_at(sc, edt, sc["goal_cell"]), clearance_at(sc, edt, cam_cell)],
            "reconstructed": {k: v for k, v in (("esdf", esdf_m), ("v3", v3_m)) if v is not None},
            "asset_path_audit": audit,
            "path_cells_comparison": {},
            "match_expected": {},
        }
        if extra:
            blk.update(extra)
        return blk

    safe_blk = scene_block(safe, esdf_s0, esdf_s0_m, None, None, safe_audit,
                           extra={"path_cells_comparison": {"esdf_vs_asset": cmp_cells(esdf_s0["cells"], safe["asset_current_path"]["path_cells"])},
                                  "match_expected": {"esdf": {k: checks.get(k) for k in ("esdf_s0_g0_n_cells", "esdf_s0_g0_path_length_m", "esdf_s0_g0_min_clearance_m", "esdf_s0_g0_unknown_0", "esdf_s0_g0_expanded", "esdf_s0_g0_cells_equal_asset", "esdf_s0_g0_smoothed_length_m")}}})
    refused_blk = scene_block(refused, cam_esdf_m, cam_esdf_m, cam_v3_m, cam_v3_m, refused_audit,
                              extra={"path_cells_comparison": {"esdf_camera_to_s0": {"status": cam_esdf["status"], "reached": cam_esdf["reached"], "expanded": cam_esdf["expanded"]},
                                                               "v3_camera_to_s0_vs_host_reference": {"v3_ref_only": "host N1 v3 reference 32 cells/2.9386m/0.0799m/1 unknown/237 expanded", "identical_cells": None},
                                                               "v3_vs_v3_asset_scene": cmp_cells(cam_v3["cells"], v3_scene["asset_current_path"]["path_cells"])},
                                    "match_expected": {"camera_esdf_refused": checks.get("camera_esdf_status_start_not_passable"), "v3_metrics": {k: checks.get(k) for k in ("v3_n_cells", "v3_path_length_m", "v3_min_clearance_m", "v3_unknown_cells", "v3_expanded", "v3_cells_equal_asset")}}})
    v3_blk = scene_block(v3_scene, v3_esdf_refuse_m, v3_esdf_refuse_m, v3_asset_m, v3_asset_m, v3_audit,
                         extra={"reconstructed": {"esdf_from_camera": v3_esdf_refuse_m, "v3": v3_asset_m},
                                "path_cells_comparison": {"v3_vs_asset": cmp_cells(v3_asset_run["cells"], v3_scene["asset_current_path"]["path_cells"]),
                                                          "esdf_camera_to_s0": {"status": v3_esdf_refuse["status"], "reached": v3_esdf_refuse["reached"], "expanded": v3_esdf_refuse["expanded"]}},
                                "match_expected": {"v3": {k: checks.get(k) for k in ("v3_n_cells", "v3_path_length_m", "v3_min_clearance_m", "v3_unknown_cells", "v3_expanded", "v3_cells_equal_asset", "v3_smoothed_length_m")}, "camera_esdf_refused": checks.get("camera_v3_asset_scene_esdf_refused")}})
    # fix refused block: esdf used v3 scene's v3 path? no; keep fields coherent:
    refused_blk["reconstructed"] = {"esdf": cam_esdf_m, "v3_reference": cam_v3_m}
    v3_blk["v3_ref_scene_note"] = "camera_v3_unsafe asset: v3 path camera->S0 (32 cells); ESDF from camera also start_not_passable"

    # aggregate mapping from docs -> source scene names for README/spec convenience
    scenes_out = {
        "nearfield_scene_safe_subarea": safe_blk,
        "nearfield_scene_camera_start_refused": refused_blk,
        "nearfield_scene_camera_v3_unsafe": v3_blk,
    }

    wall = time.perf_counter() - t_all
    recon = {
        "schema": "xunjing.dense_nav.ondevice_reconstruction.v1", "version": "1.0", "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "task": "task-70 (Round11 C8): on-device ESDF/A* reference & reconstruction from Android near-field occupancy assets",
        "input": {
            "assets_dir": str(assets),
            "files": [{"name": os.path.basename(sc["path"]), "sha256": sc["sha256"], "bytes": sc["bytes"]} for sc in scenes.values()],
            "scene_occupancy_identical": occ_same, "occupancy_sha256": hashlib.sha256(bytes(occ_flat)).hexdigest(),
            "note": "reference_planner reads ONLY navigation.grid (occupancy + metadata) and start/goal cells; current_path and host ESDF are NEVER used as planning input",
        },
        "host_verification_only": host_truth,
        "grid": {k: grid[k] for k in ("cols", "rows", "cell_units", "cell_m", "cell_m_exact", "scale_m_per_unit", "origin_world", "u", "v", "up", "metric_anchored", "relative_fallback", "gravity_aligned", "height_band_m", "ground_band_m")}
                 | {"robot_radius_m": ROBOT_RADIUS_M, "robot_radius_cells": round(r_cells, 6), "preferred_clearance_cells": round(grid["pref_cells"], 6),
                    "states": {"unknown": 0, "free": 1, "occupied": 2}, "scale_note": "cell_m_exact = cell_units*scale_m_per_unit = 0.079855; asset cell_m=0.07985 rounded"},
        "algorithm": {
            "edt": "exact Euclidean distance transform (Felzenszwalb 1D row then column) to nearest occupied cell CENTRE; units=cells; occupied=0; orth neighbour=1; diag=sqrt(2); INF=1e9; sqrt at end",
            "clearance": "clearance_m = edt_cells * cell_units * scale_m_per_unit (0.079855); clearance_cells = edt_cells",
            "robot_radius": {"r_m": ROBOT_RADIUS_M, "r_units": round(ROBOT_RADIUS_M / grid["scale_m_per_unit"], 6), "r_cells": round(r_cells, 6),
                             "passable": "state==1 (free) AND edt_cells > r_cells (STRICT >; 3.7568 cells). unknown/occupied/other all blocked"},
            "astar": {"connectivity": 8, "step_cost": "1.0 orth / sqrt(2) diag", "corner_cutting": "forbidden: diagonal requires both orthogonal neighbours allowed",
                      "clearance_cost": "penalty(to) = 1 + 2.0*clip((pref-edt)/pref,0,1)^2 ; pref = r_cells + 3 = 6.7568; cost=step*penalty(to); unknown disallowed",
                      "heuristic": "octile: (dx+dy)+(sqrt(2)-2)*min(dx,dy)", "heap_key": "(f, g, seq, x, y); seq increments on each successful relax; closed-on-pop; relax only if ng < g - 1e-12; stop when goal popped",
                      "neighbours_order": [[-1, 0], [1, 0], [0, -1], [0, 1], [-1, -1], [-1, 1], [1, -1], [1, 1]], "max_expansions": MAX_EXPANSIONS,
                      "start_goal_checks": ["out_of_bounds", "start_not_passable (expanded=0)", "goal_not_passable (expanded=0)"]},
            "v3_style": {"allowed": "state != 2 (unknown allowed)", "unknown_cost_multiplier": 1.5, "clearance_cost": None, "no_inflation": True, "same_neighbours_tiebreak_octile": True},
            "smoothing": {"esdf": "optional, clearance-preserving: greedy line-of-sight only through passable cells with edt >= raw-path min edt (host smoothed_length_m 5.9923; raw is authoritative)",
                          "v3": "line-of-sight through state != 2 (host smoothed 2.7347)"},
            "metrics": {"path_length": "sum sqrt(di^2+dj^2) over cells * cell_units * scale (m)", "min_clearance": "min edt_cells over path cells * cell_units * scale", "unknown": "count state==0 on path", "expanded": "closed-on-pop count"},
        },
        "reconstruction": {
            "edt_selftest": selftest,
            "edt_ms": round(edt_ms, 3), "planning_ms_all": round(plan_ms, 3), "wall_ms": round(wall * 1000.0, 1),
            "free": free_n, "occupied": occ_n, "unknown": unk_n, "total": grid["cols"] * grid["rows"],
            "passable_cells": pass_n, "inflated_cells": infl_n,
            "passable_components_top": comp_sizes[:8], "largest_passable_component_cells": comp_sizes[0] if comp_sizes else 0,
            "max_clearance_cells": round(max(max(row) for row in edt), 4), "max_clearance_m": round(max(max(row) for row in edt) * grid["cell_m_exact"], 4),
            "camera_start": camera, "nearest_strict_passable": near,
            "esdf_samples": samples,
            "esdf_cells_full_rounded4": esdf_flat, "esdf_cells_full_sha256_16": esdf_sha,
            "esdf_m_full_rounded4": [round(v * grid["cell_m_exact"], 4) for v in esdf_flat],
            "note": "full EDT reconstructed from occupancy only; compare to host esdf via host_verification_only.max_abs_diff_edt_cells_vs_host_rounded3",
        },
        "scenes": scenes_out,
        "extras": {
            "N3_safe_subarea_comp1_route": {"start": [20, 57], "goal": [0, 67], "esdf": n3_esdf_m, "v3": n3_v3_m,
                                             "match": {k: checks.get(k) for k in ("n3_comp1_esdf_n_cells", "n3_comp1_esdf_len", "n3_comp1_esdf_clr", "n3_comp1_esdf_unknown0", "n3_comp1_esdf_expanded")}},
            "N5_nearest_snap_v3": {"start": cam_cell, "goal": near["cell"], "v3": n5_v3_m,
                                   "match": {k: checks.get(k) for k in ("n5_nearest_snap_v3_n_cells", "n5_nearest_snap_v3_len", "n5_nearest_snap_v3_unknown")}},
        },
        "reproduction_checks": checks,
        "reproduction_all_match": all(bool(v) for v in checks.values()),
        "failed_checks": [k for k, v in checks.items() if not v],
        "expected_host_values": EXPECT,
        "expected_paths": {"esdf_s0_g0_cells": esdf_s0["cells"] if esdf_s0["reached"] else [],
                           "v3_camera_s0_cells": cam_v3["cells"] if cam_v3["reached"] else [],
                           "n5_v3_cells": n5_v3["cells"] if n5_v3["reached"] else [],
                           "expected_hashes_sha256_16": {
                               "esdf_s0_g0_cells": hashlib.sha256(json.dumps(esdf_s0["cells"] if esdf_s0["reached"] else []).encode()).hexdigest()[:16],
                               "v3_camera_s0_cells": hashlib.sha256(json.dumps(cam_v3["cells"] if cam_v3["reached"] else []).encode()).hexdigest()[:16],
                               "n5_v3_cells": hashlib.sha256(json.dumps(n5_v3["cells"] if n5_v3["reached"] else []).encode()).hexdigest()[:16],
                               "esdf_s0_g0_smoothed_cells": hashlib.sha256(json.dumps(esdf_s0_m.get("smoothed_cells", [])).encode()).hexdigest()[:16],
                               "v3_camera_s0_smoothed_cells": hashlib.sha256(json.dumps(cam_v3_m.get("smoothed_cells", [])).encode()).hexdigest()[:16],
                               "note": "sha256 of compact JSON cell list (Python json.dumps default separators=', '), 16 hex chars; compare with android-build test vectors",
                           }},
        "timing_note": "timings single-run Python (stdlib) on host; Android/Kotlin expected < few ms (see ONDEVICE_PLANNER_SPEC.md)",
        "conclusion": "Independent reconstruction from occupancy-only reproduces host: ESDF S0->G0 64 cells / 6.2547 m / min clearance 0.3388 m / unknown 0 / expanded 324 (path cells identical to safe asset current_path); camera start clearance 0.113 m < 0.30 m -> start_not_passable (nearest strict-passable [18,13], 1.422 m); v3 camera->S0 32 cells / 2.9386 m / 0.0799 m / 1 unknown (3.12%) / expanded 237 (path identical to v3 asset current_path).",
    }
    return recon, scenes, edt, passable


# ============================================================================
# task-74 (Round13 C10): multi-goal interactive selection vectors + smoothing
# ============================================================================
GOAL_VECTORS_PATH = HERE / "goal_vectors.json"
DEFAULT_S0 = [35, 22]
CAM_CELL = [32, 2]
HASH_EMPTY = "4f53cda18c2baa0c"  # sha256("[]")[:16]


def close(a, b, tol=5e-4):
    """Numeric tolerance helper for expected-value checks."""
    return a is not None and b is not None and abs(float(a) - float(b)) <= tol


def _console(s):
    """ASCII-safe console rendering (Windows GBK console cannot print ✓/✕/·); JSON keeps Unicode."""
    return (str(s).replace("✓", "[OK]").replace("✕", "[X]").replace("·", "|").replace("≥", ">=")
            .replace("∈", "in").replace("—", "-").replace("⚠", "[!]"))


def parse_cell(text):
    """'i,j' (col,row) -> [i, j]."""
    p = str(text).replace(" ", "").split(",")
    if len(p) != 2:
        raise argparse.ArgumentTypeError(f"cell must be 'i,j' (col,row): {text}")
    return [int(p[0]), int(p[1])]


def sha16(cells):
    """sha256 of compact JSON cell list [[i,j],...] (Python json.dumps default separators), 16 hex chars."""
    return hashlib.sha256(json.dumps(cells).encode()).hexdigest()[:16]


def cell_to_world(cell, grid):
    """grid cell [i,j] -> VO world centre of the cell on the ground plane (matches SpatialGridView.onTarget)."""
    o = grid["origin_world"]; u = grid["u"]; v = grid["v"]; cu = grid["cell_units"]
    i, j = cell
    return [o[k] + (i + 0.5) * cu * u[k] + (j + 0.5) * cu * v[k] for k in range(3)]


def world_to_cell(world, grid):
    """VO world point -> cell [i,j] via origin/u/v/cell_units (nearest/containment; same result at
    SpatialGridView.onTarget centre).  Points outside [0,cols*cell_units) x [0,rows*cell_units)
    map to out_of_bounds (do not clamp into a valid cell)."""
    q = [world[k] - grid["origin_world"][k] for k in range(3)]
    s = sum(q[k] * grid["u"][k] for k in range(3))
    t = sum(q[k] * grid["v"][k] for k in range(3))
    cu = grid["cell_units"]; cols = grid["cols"]; rows = grid["rows"]
    if s < 0.0 or s >= cols * cu or t < 0.0 or t >= rows * cu:
        return {"cell": None, "out_of_bounds": True, "s_units": round(s, 5), "t_units": round(t, 5)}
    i = int(math.floor(s / cu)); j = int(math.floor(t / cu))
    return {"cell": [i, j], "out_of_bounds": False, "s_units": round(s, 5), "t_units": round(t, 5),
            "center_error_cells": round(math.hypot(s / cu - (i + 0.5), t / cu - (j + 0.5)), 4)}


def cinfo(cell, state, edt, grid, comp_of, comps):
    """Classify a cell: passable / inflated / unknown / occupied / out_of_bounds (+ clearance, component)."""
    r_cells = grid["robot_radius_cells"]; cell_m = grid["cell_m_exact"]
    i, j = int(cell[0]), int(cell[1])
    if not (0 <= i < grid["cols"] and 0 <= j < grid["rows"]):
        return {"cell": [i, j], "out_of_bounds": True, "state": None, "edt_cells": None, "clearance_m": None,
                "clearance_m_3dp": None, "passable": False, "class": "out_of_bounds", "component": None}
    s = int(state[j][i]); e = float(edt[j][i])
    if s == 0:
        cl = "unknown"
    elif s == 2:
        cl = "occupied"
    elif e <= r_cells:
        cl = "inflated"
    else:
        cl = "passable"
    comp = None
    if (i, j) in comp_of:
        k = comp_of[(i, j)]
        comp = {"index": k, "size_cells": len(comps[k])}
    return {"cell": [i, j], "out_of_bounds": False, "state": s, "edt_cells": round(e, 4),
            "clearance_m": round(e * cell_m, 4), "clearance_m_3dp": round(e * cell_m, 3),
            "passable": cl == "passable", "class": cl, "component": comp}


def plan_to_dict(res, state, edt, grid):
    """Convert A* result to serialisable expected dict (host metric definitions; null when not reached)."""
    cells = res["cells"] if res["reached"] else []
    out = {"reached": bool(res["reached"]), "status": res["status"], "n_cells": len(cells) if res["reached"] else 0,
           "cells": cells if res["reached"] else [], "expanded": int(res["expanded"]),
           "path_sha16": sha16(cells if res["reached"] else [])}
    if res["reached"]:
        m = path_metrics(cells, state, edt, grid)
        out.update({"path_length_m": m["path_length_m"], "min_clearance_m": m["min_clearance_m"],
                    "min_clearance_cells": m["min_clearance_cells"], "unknown_cells_on_path": m["unknown_cells_on_path"],
                    "unknown_fraction": m["unknown_fraction"]})
    else:
        out.update({"path_length_m": None, "min_clearance_m": None, "min_clearance_cells": None,
                    "unknown_cells_on_path": None, "unknown_fraction": None})
    return out


def make_smoothed(cells, state, edt, grid):
    """Optional clearance-preserving smoothing reference (raw path stays authoritative)."""
    r_cells = grid["robot_radius_cells"]
    raw = path_metrics(cells, state, edt, grid)
    smc = smooth_esdf(cells, state, edt, r_cells)
    smm = path_metrics(smc, state, edt, grid)
    sa = smoothed_audit(smc, state, edt, grid)
    return {"cells": smc, "n_waypoints": len(smc), "n_line_cells": sa["n_line_cells"],
            "path_length_m": smm["path_length_m"], "min_clearance_m": sa["smoothed_min_clearance_m"],
            "min_clearance_cells": sa["smoothed_min_clearance_cells"], "unknown_fraction": sa["smoothed_unknown_fraction"],
            "path_sha16": sha16(smc), "raw_path_length_m": raw["path_length_m"], "raw_min_clearance_m": raw["min_clearance_m"],
            "length_change_m": round(smm["path_length_m"] - raw["path_length_m"], 4),
            "preserves_min_clearance": bool(sa["smoothed_min_clearance_m"] is not None and sa["smoothed_min_clearance_m"] >= raw["min_clearance_m"] - 1e-9),
            "unknown_zero": bool(sa["smoothed_unknown_fraction"] == 0.0),
            "note": "optional; clearance-preserving greedy LOS; raw path authoritative"}


def ui_for(status, si, gi, exp):
    """UI reason code + suggested Chinese copy (rendered actual numbers)."""
    if status == "ok":
        if si["cell"] == gi["cell"]:
            return {"reason_code": "ok_same_cell", "severity": "ok", "message_zh": "✓ 已在目标格（无需移动）。"}
        return {"reason_code": "ok_safe", "severity": "ok",
                "message_zh": f"✓ 安全路径：{exp['n_cells']} 格 · {exp['path_length_m']:.2f} m · 最小间距 {exp['min_clearance_m']:.2f} m · 未观测 0"}
    if status == "out_of_bounds":
        return {"reason_code": "out_of_bounds", "severity": "error",
                "message_zh": f"✕ 目标/起点超出地图范围（合法 i∈[0,{93}], j∈[0,{88}]）；未规划。"}
    if status == "start_not_passable":
        cls = si.get("class")
        if cls == "unknown":
            return {"reason_code": "start_unknown", "severity": "error", "message_zh": "✕ 起点未观测（unknown），无法安全规划。"}
        if cls == "occupied":
            return {"reason_code": "start_occupied", "severity": "error", "message_zh": "✕ 起点位于障碍/占据格（occupied），无法安全规划。"}
        if cls == "inflated":
            return {"reason_code": "start_insufficient_clearance", "severity": "error",
                    "message_zh": f"✕ 无法从当前位置安全规划：距障碍仅 {si['clearance_m_3dp']:.3f} m < 机器人半径 0.30 m（相机位于托盘/格栅上方）。请移至安全子区（S0 距相机 1.615 m）或调整视角。"}
        return {"reason_code": "start_not_passable", "severity": "error", "message_zh": "✕ 起点不可通行（clearance < r 或非 free），无法安全规划。"}
    if status == "goal_not_passable":
        cls = gi.get("class")
        if cls == "unknown":
            return {"reason_code": "goal_unknown", "severity": "error",
                    "message_zh": "✕ 目标不可达：该格未观测（unknown）；安全规划不穿越未知区域。"}
        if cls == "occupied":
            return {"reason_code": "goal_occupied", "severity": "error",
                    "message_zh": "✕ 目标不可达：该格为障碍/占据（occupied）。"}
        if cls == "inflated":
            return {"reason_code": "goal_inflated", "severity": "error",
                    "message_zh": f"✕ 目标不可安全到达：离障碍仅 {gi['clearance_m_3dp']:.3f} m < 机器人半径 0.30 m（free 但已膨胀）。"}
        return {"reason_code": "goal_not_passable", "severity": "error", "message_zh": "✕ 目标不可通行（clearance < r 或非 free）。"}
    if status == "unreachable":
        if gi.get("passable") and si.get("passable") and gi.get("component") and si.get("component") and gi["component"]["index"] != si["component"]["index"]:
            return {"reason_code": "unreachable_other_component", "severity": "error",
                    "message_zh": f"✕ 不可达：目标位于另一块已观测可通行区域（comp{gi['component']['index']}/{gi['component']['size_cells']} cells，与起点 comp{si['component']['index']}/{si['component']['size_cells']} 不连通）；未生成路径。需要更多视角/连通区域。"}
        return {"reason_code": "unreachable", "severity": "error", "message_zh": "✕ 不可达：在当前可通行栅格中找不到安全路径。"}
    return {"reason_code": status, "severity": "error", "message_zh": "✕ 规划失败：" + status}


# hard-coded regression expectations for the reachable goals (computed by this script, checked by --strict)
R_EXPECT = {
    (93, 64): {"n_cells": 64, "path_length_m": 6.2547, "min_clearance_m": 0.3388, "expanded": 324, "sha": "8e25429adb8e834a",
               "smoothed_length_m": 5.9923, "smoothed_min_clearance_m": 0.3388, "smoothed_unknown": 0.0, "smoothed_sha": "78912936ef7aa2ac"},
    (60, 30): {"n_cells": 26, "path_length_m": 2.2610, "min_clearance_m": 0.3388, "expanded": 82, "sha": "7058d70628fbd2fa",
               "smoothed_length_m": 2.1392, "smoothed_min_clearance_m": 0.3388, "smoothed_unknown": 0.0, "smoothed_sha": "de7085ee6694a6ed"},
    (80, 50): {"n_cells": 50, "path_length_m": 4.7067, "min_clearance_m": 0.3293, "expanded": 260, "sha": "da29671c5268e5d6",
               "smoothed_length_m": 4.4387, "smoothed_min_clearance_m": 0.3293, "smoothed_unknown": 0.0, "smoothed_sha": "cac06871f13f5280"},
    (40, 30): {"n_cells": 9, "path_length_m": 0.8042, "min_clearance_m": 0.3388, "expanded": 19, "sha": "4a4168e150197eb6",
               "smoothed_length_m": 0.7534, "smoothed_min_clearance_m": 0.3388, "smoothed_unknown": 0.0, "smoothed_sha": "57538238211eed54"},
    (55, 30): {"n_cells": 21, "path_length_m": 1.8617, "min_clearance_m": 0.3388, "expanded": 61, "sha": "c559fec672979532",
               "smoothed_length_m": 1.7399, "smoothed_min_clearance_m": 0.3388, "smoothed_unknown": 0.0, "smoothed_sha": "3034904eacb7a86f"},
}
V3_CAM_S0_EXPECT = {"n_cells": 32, "path_length_m": 2.9386, "min_clearance_m": 0.0799, "unknown": 1, "expanded": 237, "sha": "9f4378d64836a1d5"}


def build_goal_suite(assets=None):
    """Independent multi-goal vectors from occupancy+states (same v16 params; real computation)."""
    assets = Path(assets) if assets else (DEFAULT_ASSETS if DEFAULT_ASSETS.exists() else FALLBACK_ASSETS)
    recon, scenes, edt, passable = build_reconstruction(assets)
    base = scenes[SCENES[0]]; state = base["state"]; grid = base["grid"]; r_cells = grid["robot_radius_cells"]
    comps = sorted(components(passable), key=len, reverse=True)
    comp_of = {}
    for k, cc in enumerate(comps):
        for c in cc:
            comp_of[c] = k
    comp_sizes = [len(c) for c in comps]

    def ci(cell):
        return cinfo(cell, state, edt, grid, comp_of, comps)

    # (id, group, start, goal, start_label, goal_label, note)
    R = [("R1_G0", "reachable_same_comp", DEFAULT_S0, [93, 64], "S0", "G0 (原固定目标)", "默认 S0→G0；应与 task-70/v16 完全一致"),
         ("R2_60_30", "reachable_same_comp", DEFAULT_S0, [60, 30], "S0", "mid 60,30", "同 comp0 中段；建议预设可达目标"),
         ("R3_80_50", "reachable_same_comp", DEFAULT_S0, [80, 50], "S0", "80,50", "同 comp0 远段；建议预设可达目标"),
         ("R4_40_30", "reachable_same_comp", DEFAULT_S0, [40, 30], "S0", "near 40,30", "同 comp0 近端；短路径"),
         ("R5_55_30", "reachable_same_comp", DEFAULT_S0, [55, 30], "S0", "55,30", "同 comp0 中段")]
    U = [("U1_comp211_20_57", "unreachable_other_comp", DEFAULT_S0, [20, 57], "S0", "comp1 211", "comp1（最近 cell 距相机 4.495m）；ESDF reachable? no → unreachable"),
         ("U2_comp211_0_67", "unreachable_other_comp", DEFAULT_S0, [0, 67], "S0", "comp1 G1", "comp1 远端；ESDF unreachable"),
         ("U3_comp83_18_13", "unreachable_other_comp", DEFAULT_S0, [18, 13], "S0", "comp2 83 (最近 strict-passable)", "comp2；v3 可经 unknown 到（20 cells），ESDF 仍 unreachable"),
         ("U4_comp9_50_88", "unreachable_other_comp", DEFAULT_S0, [50, 88], "S0", "comp3 9", "comp3 小岛；ESDF unreachable")]
    C = [("C1_inflated_34_22", "goal_not_passable", DEFAULT_S0, [34, 22], "S0", "free但inflated 34,22", "free, edt 3.606<3.757 → goal_inflated（贴近 S0 的可点示例）"),
         ("C2_inflated_93_65", "goal_not_passable", DEFAULT_S0, [93, 65], "S0", "free但inflated 93,65", "G0 邻格；free, edt 3.606 → goal_inflated"),
         ("C3_inflated_33_2", "goal_not_passable", DEFAULT_S0, [33, 2], "S0", "free但inflated 33,2 (CAM 邻格)", "相机邻格；free, edt 2.0 → goal_inflated"),
         ("C4_inflated_32_2_CAM", "goal_not_passable", DEFAULT_S0, [32, 2], "S0", "相机 cell 32,2", "相机 cell 当 goal（S0 出发）→ goal_inflated；从相机出发则 start_not_passable"),
         ("C5_unknown_64_29", "goal_not_passable", DEFAULT_S0, [64, 29], "S0", "unknown 64,29", "路径旁 unknown；goal_unknown"),
         ("C6_unknown_43_9", "goal_not_passable", DEFAULT_S0, [43, 9], "S0", "unknown 43,9", "S0 附近 unknown；goal_unknown"),
         ("C7_occupied_50_40", "goal_not_passable", DEFAULT_S0, [50, 40], "S0", "occupied 50,40", "任务建议候选，实测 occupied → goal_occupied"),
         ("C8_occupied_35_40", "goal_not_passable", DEFAULT_S0, [35, 40], "S0", "occupied 35,40", "任务建议候选，实测 occupied → goal_occupied"),
         ("C9_occupied_41_45", "goal_not_passable", DEFAULT_S0, [41, 45], "S0", "occupied 41,45", "重力地面 inlier 质心投影；occupied → goal_occupied"),
         ("C10_occupied_47_44", "goal_not_passable", DEFAULT_S0, [47, 44], "S0", "occupied 47,44", "occupied → goal_occupied")]
    D = [("D0_cam_to_S0", "camera_start_priority", CAM_CELL, [35, 22], "CAM", "S0", "相机起点拒绝（task-70 已测）；v3 ref 32cells/2.9386/0.0799/1unk/237"),
         ("D1_cam_to_G0", "camera_start_priority", CAM_CELL, [93, 64], "CAM", "G0", "相机起点拒绝优先于可达目标"),
         ("D2_cam_to_unknown", "camera_start_priority", CAM_CELL, [64, 29], "CAM", "unknown 64,29", "相机起点拒绝优先于 goal unknown"),
         ("D3_cam_to_occupied", "camera_start_priority", CAM_CELL, [41, 45], "CAM", "occupied 41,45", "相机起点拒绝优先于 goal occupied（ESDF start_not_passable；v3 为 goal_not_passable）"),
         ("D4_cam_to_inflated", "camera_start_priority", CAM_CELL, [34, 22], "CAM", "inflated 34,22", "相机起点拒绝优先于 goal inflated"),
         ("D5_cam_to_CAM", "camera_start_priority", CAM_CELL, [32, 2], "CAM", "CAM 自身", "start==goal 但 start 非 passable → start_not_passable（先于同格）"),
         ("D6_cam_to_comp1", "camera_start_priority", CAM_CELL, [20, 57], "CAM", "comp1 20,57", "相机起点拒绝优先于异comp unreachable"),
         ("D7_cam_to_OOB", "camera_start_priority", CAM_CELL, [94, 30], "CAM", "OOB 94,30", "越界检查先于 start_not_passable → out_of_bounds")]
    E = [("E1_S0_to_S0", "boundary", DEFAULT_S0, DEFAULT_S0, "S0", "S0 自身", "start==goal 且 passable → ok 1 cell, 0 m, expanded 0"),
         ("E2_S0_to_OOB", "boundary", DEFAULT_S0, [94, 30], "S0", "OOB 94,30", "goal 越界 → out_of_bounds"),
         ("E3_OOBstart_to_G0", "boundary", [-1, 22], [93, 64], "OOB start -1,22", "G0", "start 越界 → out_of_bounds"),
         ("E4_unknown_start_to_G0", "boundary", [64, 29], [93, 64], "unknown start 64,29", "G0", "unknown start → start_not_passable"),
         ("E5_occupied_start_to_G0", "boundary", [50, 40], [93, 64], "occupied start 50,40", "G0", "occupied start → start_not_passable")]
    DEFS = R + U + C + D + E
    vectors = []; checks = {}; group_ids = {}
    for (vid, group, start, goal, slabel, glabel, note) in DEFS:
        si = ci(start); gi = ci(goal)
        es = plan_esdf(state, edt, start, goal, r_cells)
        exp = plan_to_dict(es, state, edt, grid)
        v3 = plan_v3(state, edt, start, goal)
        v3d = plan_to_dict(v3, state, edt, grid)
        v3d["note"] = "v3 allow_unknown 1.5x, no clearance/no r filter; UNSAFE comparison only; never default"
        sm = make_smoothed(es["cells"], state, edt, grid) if (es["reached"] and len(es["cells"]) >= 2) else None
        ui = ui_for(exp["status"], si, gi, exp)
        vec = {"id": vid, "group": group, "scene": "nearfield_scene_safe_subarea" if group != "camera_start_priority" else "nearfield_scene_camera_start_refused",
               "start": list(start), "goal": list(goal), "start_label": slabel, "goal_label": glabel,
               "start_info": si, "goal_info": gi, "note": note,
               "expected_esdf": exp, "smoothed": sm, "v3_unsafe_reference": v3d, "ui": ui}
        vectors.append(vec)
        group_ids.setdefault(group, []).append(vid)
        checks[f"{vid}_status"] = exp["status"] == ("ok" if (group == "reachable_same_comp" or (group == "boundary" and vid == "E1_S0_to_S0")) else
                                                   "unreachable" if group == "unreachable_other_comp" else
                                                   "goal_not_passable" if group == "goal_not_passable" else
                                                   "start_not_passable" if group == "camera_start_priority" and vid != "D7_cam_to_OOB" else
                                                   "out_of_bounds" if vid in ("D7_cam_to_OOB", "E2_S0_to_OOB", "E3_OOBstart_to_G0") else
                                                   "start_not_passable")
        if group == "reachable_same_comp":
            ex = R_EXPECT[tuple(goal)]
            checks[f"{vid}_n_cells"] = exp["n_cells"] == ex["n_cells"]
            checks[f"{vid}_len"] = close(exp["path_length_m"], ex["path_length_m"])
            checks[f"{vid}_clr"] = close(exp["min_clearance_m"], ex["min_clearance_m"])
            checks[f"{vid}_unknown0"] = exp["unknown_cells_on_path"] == 0
            checks[f"{vid}_expanded"] = exp["expanded"] == ex["expanded"]
            checks[f"{vid}_sha"] = exp["path_sha16"] == ex["sha"]
            checks[f"{vid}_minclr_ge_r"] = exp["min_clearance_m"] is not None and exp["min_clearance_m"] >= grid["robot_radius_m"] - 1e-9
            checks[f"{vid}_smoothed_len"] = bool(sm) and close(sm["path_length_m"], ex["smoothed_length_m"])
            checks[f"{vid}_smoothed_clr"] = bool(sm) and close(sm["min_clearance_m"], ex["smoothed_min_clearance_m"])
            checks[f"{vid}_smoothed_unknown0"] = bool(sm) and sm["unknown_fraction"] == 0.0
            checks[f"{vid}_smoothed_sha"] = bool(sm) and sm["path_sha16"] == ex["smoothed_sha"]
            checks[f"{vid}_smoothed_preserves"] = bool(sm) and sm["preserves_min_clearance"] and sm["unknown_zero"] and sm["path_length_m"] <= exp["path_length_m"] + 1e-9
        elif group == "unreachable_other_comp":
            checks[f"{vid}_goal_passable"] = bool(gi["passable"])
            checks[f"{vid}_expanded"] = exp["expanded"] == 414
            checks[f"{vid}_path_empty"] = exp["n_cells"] == 0 and exp["cells"] == [] and exp["path_sha16"] == HASH_EMPTY
        elif group == "goal_not_passable":
            checks[f"{vid}_goal_not_passable"] = not gi["passable"] and gi["class"] in ("inflated", "unknown", "occupied")
            checks[f"{vid}_expanded0"] = exp["expanded"] == 0 and exp["n_cells"] == 0 and exp["path_sha16"] == HASH_EMPTY
        elif group == "camera_start_priority":
            checks[f"{vid}_expanded0"] = exp["expanded"] == 0
            if vid == "D7_cam_to_OOB":
                checks[f"{vid}_oob"] = exp["status"] == "out_of_bounds"
            else:
                checks[f"{vid}_start_first"] = exp["status"] == "start_not_passable" and not si["passable"]
        elif group == "boundary":
            if vid == "E1_S0_to_S0":
                checks[f"{vid}_samecell"] = exp["status"] == "ok" and exp["n_cells"] == 1 and exp["path_length_m"] == 0.0 and exp["expanded"] == 0 and close(exp["min_clearance_m"], 0.3388) and exp["unknown_cells_on_path"] == 0 and exp["path_sha16"] == "2f5e5ceb3200d519"
            elif vid in ("E2_S0_to_OOB", "E3_OOBstart_to_G0"):
                checks[f"{vid}_oob"] = exp["status"] == "out_of_bounds" and exp["expanded"] == 0
            else:
                checks[f"{vid}_start_reason"] = exp["status"] == "start_not_passable" and exp["expanded"] == 0 and not si["passable"] and (si["class"] in ("unknown", "occupied"))
        # generic invariants
        if exp["reached"]:
            checks[f"{vid}_ends"] = exp["cells"][0] == list(start) and exp["cells"][-1] == list(goal)
            checks[f"{vid}_raw_unknown0"] = exp["unknown_cells_on_path"] == 0
            checks[f"{vid}_raw_clr_ge_r"] = exp["min_clearance_m"] >= grid["robot_radius_m"] - 1e-9
        if v3d["reached"]:
            checks[f"{vid}_v3_sha_consistent"] = v3d["path_sha16"] == sha16(v3d["cells"])
    # default G0 regression vs task-70/v16 (raw + smoothed)
    r1 = next(v for v in vectors if v["id"] == "R1_G0"); sm1 = r1["smoothed"]
    checks["default_s0_g0_64_6.2547_0.3388_0_324"] = (r1["expected_esdf"]["n_cells"] == 64 and close(r1["expected_esdf"]["path_length_m"], 6.2547) and close(r1["expected_esdf"]["min_clearance_m"], 0.3388) and r1["expected_esdf"]["unknown_cells_on_path"] == 0 and r1["expected_esdf"]["expanded"] == 324 and r1["expected_esdf"]["path_sha16"] == "8e25429adb8e834a")
    checks["default_s0_g0_smoothed_5.9923_0.3388_0"] = bool(sm1) and close(sm1["path_length_m"], 5.9923) and close(sm1["min_clearance_m"], 0.3388) and sm1["unknown_fraction"] == 0.0 and sm1["path_sha16"] == "78912936ef7aa2ac"
    # D0 v3 unsafe = task-70 v3 camera->S0
    d0 = next(v for v in vectors if v["id"] == "D0_cam_to_S0")["v3_unsafe_reference"]
    checks["v3_cam_s0_32_2.9386_0.0799_1_237"] = (d0["n_cells"] == 32 and close(d0["path_length_m"], 2.9386) and close(d0["min_clearance_m"], 0.0799) and d0["unknown_cells_on_path"] == 1 and d0["expanded"] == 237 and d0["path_sha16"] == "9f4378d64836a1d5")
    # confirmed suggested candidates [50,40]/[35,40] are occupied
    checks["suggest_50_40_occupied"] = any(v["goal"] == [50, 40] and v["goal_info"]["class"] == "occupied" for v in vectors)
    checks["suggest_35_40_occupied"] = any(v["goal"] == [35, 40] and v["goal_info"]["class"] == "occupied" for v in vectors)
    # touch mapping roundtrip (SpatialGridView.onTarget gives cell-centre world)
    tcells = [[35, 22], [93, 64], [60, 30], [80, 50], [40, 30], [55, 30], [32, 2], [0, 0], [93, 88], [0, 88], [18, 13], [50, 88]]
    tmap = []
    for c in tcells:
        w = cell_to_world(c, grid); back = world_to_cell(w, grid)
        tmap.append({"cell": c, "world": [round(x, 5) for x in w], "back": back["cell"], "ok": back["cell"] == c and not back["out_of_bounds"], "center_error_cells": back.get("center_error_cells")})
    w_out1 = [grid["origin_world"][k] - 0.01 * grid["u"][k] for k in range(3)]
    w_out2 = [grid["origin_world"][k] + (grid["cols"] + 0.01) * grid["cell_units"] * grid["u"][k] for k in range(3)]
    oob_tests = [{"world": [round(x, 5) for x in w_out1], "expected_out_of_bounds": True, "result": world_to_cell(w_out1, grid)},
                 {"world": [round(x, 5) for x in w_out2], "expected_out_of_bounds": True, "result": world_to_cell(w_out2, grid)}]
    checks["touch_roundtrip_all"] = all(t["ok"] for t in tmap)
    checks["touch_oob"] = all(r["result"]["out_of_bounds"] is True for r in oob_tests)
    all_ok = all(bool(v) for v in checks.values())
    suite = {
        "schema": "xunjing.dense_nav.ondevice_goal_vectors.v1", "version": "1.0",
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "task": "task-74 (Round13 C10): interactive multi-goal vectors + optional clearance-preserving smoothing reference",
        "input": {"assets_dir": str(assets), "scene_hashes": {fn: scenes[fn]["sha256"] for fn in SCENES}, "occupancy_sha256": recon["input"]["occupancy_sha256"],
                  "scene_occupancy_identical": recon["input"]["scene_occupancy_identical"], "grid_sha": {k: grid[k] for k in ("cols", "rows", "cell_units", "cell_m", "cell_m_exact", "scale_m_per_unit")},
                  "note": "Independent A* from occupancy/states only (same params as v16); asset current_path / host ESDF NOT used as input; old reconstruction.json/expected_vectors.json untouched."},
        "planner_params": recon["algorithm"],
        "decision_order": ["1 out_of_bounds: start OR goal outside 0<=i<94, 0<=j<89 (host A* bounds check first; applies to camera start too)",
                           "2 start_not_passable: start state!=free OR edt_cells <= r_cells (expanded=0) — priority over any goal issue, including goal unknown/occupied/inflated and start==goal (camera start!)",
                           "3 goal_not_passable: goal state!=free OR edt_cells <= r_cells (expanded=0); UI detail = goal_inflated / goal_unknown / goal_occupied",
                           "4 start==goal (both passable) -> ok, 1 cell, 0 m, expanded 0",
                           "5 A*: ok or unreachable (other passable component); expanded = closed-on-pop count (reference; tie-break dependent)"],
        "reason_codes": ["ok_safe", "ok_same_cell", "unreachable_other_component", "unreachable", "goal_inflated", "goal_unknown", "goal_occupied", "start_insufficient_clearance", "start_unknown", "start_occupied", "out_of_bounds"],
        "ui_copy_templates_zh": {
            "ok_safe": "✓ 安全路径：{n_cells} 格 · {path_length_m:.2f} m · 最小间距 {min_clearance_m:.2f} m · 未观测 0",
            "ok_same_cell": "✓ 已在目标格（无需移动）。",
            "start_insufficient_clearance": "✕ 无法从当前位置安全规划：距障碍仅 {clearance_m:.3f} m < 机器人半径 0.30 m（相机位于托盘/格栅上方）。请移至安全子区（S0 距相机 1.615 m）或调整视角。",
            "goal_inflated": "✕ 目标不可安全到达：离障碍仅 {clearance_m:.3f} m < 机器人半径 0.30 m（free 但已膨胀）。",
            "goal_unknown": "✕ 目标不可达：该格未观测（unknown）；安全规划不穿越未知区域。",
            "goal_occupied": "✕ 目标不可达：该格为障碍/占据（occupied）。",
            "unreachable_other_component": "✕ 不可达：目标位于另一块已观测可通行区域（comp{goal_comp}/{goal_comp_size} cells，与起点 comp{start_comp}/{start_comp_size} 不连通）；未生成路径。需要更多视角/连通区域。",
            "out_of_bounds": "✕ 目标/起点超出地图范围（合法 i∈[0,93], j∈[0,88]）；未规划。",
            "start_unknown": "✕ 起点未观测（unknown），无法安全规划。",
            "start_occupied": "✕ 起点位于障碍/占据格（occupied），无法安全规划。",
        },
        "touch_mapping": {"note": "SpatialGridView.onTarget(world) already gives cell-centre world: world = origin + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v (VO world units, ground plane). Back-map: s=(p-origin)·u; t=(p-origin)·v; if s<0 or s>=cols*cell_units or t<0 or t>=rows*cell_units -> out_of_bounds; i=floor(s/cell_units); j=floor(t/cell_units). Same formula as tap->cell; do not clamp out-of-grid taps into a valid cell.",
                          "world_to_cell": "i=floor(((p-origin)·u)/cell_units); j=floor(((p-origin)·v)/cell_units); out_of_bounds if p outside grid extents",
                          "cell_to_world": "p = origin + (i+0.5)*cell_units*u + (j+0.5)*cell_units*v",
                          "tests_roundtrip": tmap, "out_of_bounds_tests": oob_tests},
        "groups": group_ids, "vectors": vectors,
        "smoothed_reference": [{"id": v["id"], "goal": v["goal"], "raw": {k: v["expected_esdf"][k] for k in ("n_cells", "path_length_m", "min_clearance_m", "unknown_cells_on_path", "expanded", "path_sha16")},
                                "smoothed": {k: v["smoothed"][k] for k in ("n_waypoints", "n_line_cells", "path_length_m", "min_clearance_m", "unknown_fraction", "path_sha16", "preserves_min_clearance", "unknown_zero")}} for v in vectors if v["smoothed"] is not None],
        "smoothed_algorithm": {"type": "optional clearance-preserving greedy line-of-sight shortcut",
                               "allowed_smooth": "passable AND edt_cells >= raw_path_min_edt - 1e-9  (so min clearance preserved, unknown never entered)",
                               "line_cells": "n=int(max(|dx|,|dy|)*2)+1; for k=0..n: t=k/n; x=round(x0+(x1-x0)*t); y=round(y0+(y1-y0)*t); dedupe consecutive; (Python round = half-even; Java Math.round may differ on ties)",
                               "greedy": "out=[start]; i=0; while i<n-1: j=n-1; while j>i+1 and not all(allowed[y][x] for line_cells(i,j)): j--; out.append(j); i=j",
                               "audit": "min clearance & unknown are computed over ALL cells on the smoothed line (not only waypoints); v3 waypoint min 0.1129 vs line min 0.0799 (must use line)",
                               "authority": "raw path is authoritative for v16/v17 acceptance; smoothed optional; if Java smoothing differs slightly, do not fail raw"},
        "checks": checks, "all_match": all_ok, "failed_checks": [k for k, v in checks.items() if not v],
        "v3_warning": "v3_unsafe_reference (allow_unknown 1.5x, no clearance) is NOT safe and must never be the default; it is provided only for contrast (e.g., v3 reaches comp2/targets while ESDF refuses/unreachable).",
    }
    return suite


def print_goal_suite(suite):
    print("=" * 120)
    print("task-74 multi-goal goal_vectors  [independent A* from occupancy; same v16 params]")
    print("=" * 120)
    print(f"{'id':26} {'goal':10} {'ESDF':18} {'cells':>5} {'len_m':>7} {'clr_m':>7} {'unk':>4} {'exp':>5} {'sha16':16}  {'v3':16} {'sm_len':>7} {'sm_sha':16}")
    for v in suite["vectors"]:
        e = v["expected_esdf"]; sm = v["smoothed"]; v3 = v["v3_unsafe_reference"]
        print(f"{v['id']:26} {str(v['goal']):10} {e['status']:18} {str(e['n_cells']):>5} {str(e['path_length_m']):>7} {str(e['min_clearance_m']):>7} {str(e['unknown_cells_on_path']):>4} {e['expanded']:>5} {e['path_sha16']:16}  {v3['status']:16} {str(sm['path_length_m']) if sm else '-':>7} {sm['path_sha16'] if sm else '-':16}")
    print("-" * 120)
    print(f"checks: {len(suite['checks'])} all_match={suite['all_match']} failed={suite['failed_checks']}")
    print("=" * 120)


def print_goal_single(vec):
    e = vec["expected_esdf"]; sm = vec["smoothed"]; v3 = vec["v3_unsafe_reference"]
    print("=" * 100)
    print(f"start {vec['start']} ({vec['start_label']}) -> goal {vec['goal']} ({vec['goal_label']})  [{vec['id']}]")
    print(f"  start: state={vec['start_info']['state']} clearance={vec['start_info']['clearance_m']} m passable={vec['start_info']['passable']} class={vec['start_info']['class']}; goal: state={vec['goal_info']['state']} clearance={vec['goal_info']['clearance_m']} m passable={vec['goal_info']['passable']} class={vec['goal_info']['class']}")
    print(f"  ESDF: status={e['status']} reached={e['reached']} cells={e['n_cells']} len={e['path_length_m']} m min_clr={e['min_clearance_m']} m unknown={e['unknown_cells_on_path']} expanded={e['expanded']} sha16={e['path_sha16']}")
    if sm:
        print(f"  smoothed: {sm['n_waypoints']} waypoints, len={sm['path_length_m']} m, min_clr={sm['min_clearance_m']} m, unknown={sm['unknown_fraction']}, sha16={sm['path_sha16']}, preserves={sm['preserves_min_clearance']}")
    print(f"  v3 unsafe ref: status={v3['status']} cells={v3['n_cells']} len={v3['path_length_m']} min_clr={v3['min_clearance_m']} unknown={v3['unknown_cells_on_path']} expanded={v3['expanded']} sha16={v3['path_sha16']}")
    print(f"  UI: [{vec['ui']['severity']}] {vec['ui']['reason_code']}: {_console(vec['ui']['message_zh'])}")
    print("=" * 100)


# --------------------------------------------------------------------------- CLI
def print_summary(recon):
    r = recon["reconstruction"]
    print("=" * 92)
    print("task-70 on-device reference planner  [PURE STDLIB; computed from occupancy only]")
    print("=" * 92)
    print(f"assets: {recon['input']['assets_dir']}  scenes occupancy identical={recon['input']['scene_occupancy_identical']}")
    print(f"grid {recon['grid']['cols']}x{recon['grid']['rows']}  cell_units={recon['grid']['cell_units']}  cell_m={recon['grid']['cell_m_exact']}  r={recon['grid']['robot_radius_m']}m={recon['grid']['robot_radius_cells']:.4f} cells  pref={recon['grid']['preferred_clearance_cells']:.4f}")
    print(f"reconstructed EDT: free={r['free']} occ={r['occupied']} unknown={r['unknown']} passable={r['passable_cells']} inflated={r['inflated_cells']} comps={r['passable_components_top']} max={r['max_clearance_m']}m  ({r['edt_ms']} ms)")
    c = r["camera_start"]; n = r["nearest_strict_passable"]
    print(f"camera cell {c['cell']} state={c['state']} edt={c['edt_cells']} cells = {c['clearance_m']} m -> passable={c['strict_passable']} (r=0.30m)")
    print(f"nearest strict-passable: {n['cell']} dist={n['dist_m']} m clearance={n['clearance_m']} m comp={n['component_cells']} cells")
    for nm, b in recon["scenes"].items():
        print("-" * 92)
        print(f"{nm}: start={b['start_cell']} goal={b['goal_cell']} asset_planner={b['asset_planner']} asset_reached={b['asset_reached']}")
        rec = b["reconstructed"]
        for pk in rec:
            p = rec[pk]
            if isinstance(p, dict) and "status" in p:
                print(f"   {pk:3s}: status={p['status']:20s} reached={p['reached']} cells={p.get('n_cells')} len={p.get('path_length_m')} m  min_clr={p.get('min_clearance_m')} m  unknown={p.get('unknown_cells_on_path')}  expanded={p.get('expanded')}  smoothed={p.get('smoothed_length_m')}")
        aud = b["asset_path_audit"]
        if aud.get("asset_reached"):
            a = aud["audit_from_reconstructed_esdf"]
            print(f"   asset current_path audit: {a['n_cells']} cells len={a['path_length_m']} m min_clr={a['min_clearance_m']} m unknown={a['unknown_cells_on_path']} ({a['unknown_fraction']}) all_passable={a['all_cells_passable']}")
        if b["path_cells_comparison"]:
            for k, v in b["path_cells_comparison"].items():
                if isinstance(v, dict) and "identical" in v:
                    print(f"   {k}: identical={v['identical']} ({v['n_computed']} vs {v['n_asset']} cells)")
    print("-" * 92)
    print(f"reproduction_all_match={recon['reproduction_all_match']}  failed={recon['failed_checks']}")
    print(f"timing: edt={recon['reconstruction']['edt_ms']} ms  planning(all)={recon['reconstruction']['planning_ms_all']} ms  wall={recon['reconstruction']['wall_ms']} ms")
    print("=" * 92)


def _load_core(assets):
    """State + reconstructed EDT + grid + passable + components from occupancy only."""
    recon, scenes, edt, passable = build_reconstruction(assets)
    base = scenes[SCENES[0]]; state = base["state"]; grid = base["grid"]; r_cells = grid["robot_radius_cells"]
    comps = sorted(components(passable), key=len, reverse=True)
    comp_of = {}
    for k, cc in enumerate(comps):
        for c in cc:
            comp_of[c] = k
    return recon, state, edt, grid, passable, comps, comp_of


def _single_vectors(assets, start, goals, smoothing=True):
    recon, state, edt, grid, passable, comps, comp_of = _load_core(assets)
    r_cells = grid["robot_radius_cells"]
    out = []
    for k, goal in enumerate(goals):
        si = cinfo(start, state, edt, grid, comp_of, comps); gi = cinfo(goal, state, edt, grid, comp_of, comps)
        es = plan_esdf(state, edt, start, goal, r_cells)
        exp = plan_to_dict(es, state, edt, grid)
        v3 = plan_v3(state, edt, start, goal); v3d = plan_to_dict(v3, state, edt, grid)
        v3d["note"] = "v3 allow_unknown 1.5x, no clearance; UNSAFE comparison only"
        sm = make_smoothed(es["cells"], state, edt, grid) if (smoothing and es["reached"] and len(es["cells"]) >= 2) else None
        ui = ui_for(exp["status"], si, gi, exp)
        out.append({"id": f"custom_{k}_{goal[0]}_{goal[1]}", "group": "custom", "scene": "custom",
                    "start": list(start), "goal": list(goal), "start_label": f"START {start}", "goal_label": f"GOAL {goal}",
                    "start_info": si, "goal_info": gi, "expected_esdf": exp, "smoothed": sm, "v3_unsafe_reference": v3d, "ui": ui})
    return out, grid, (state, edt, comps, comp_of)


def main(argv=None):
    ap = argparse.ArgumentParser(description="on-device ESDF/A* reference planner (task-70 v16 + task-74 multi-goal/smoothing)")
    ap.add_argument("--assets-dir", default=None, help="directory containing nearfield_scene_*.json (default: Android app assets, else out_nearfield/android)")
    ap.add_argument("--out", default=None, help="output JSON path (default: goal_vectors.json with --goal-vectors; reconstruction.json only in default mode; none with --goal unless given)")
    ap.add_argument("--scene", choices=["all", "safe", "refused", "v3"], default="all", help="(default reconstruction mode) which scene summary to run/print")
    ap.add_argument("--no-smooth", action="store_true", help="(default mode) skip optional smoothing")
    ap.add_argument("--strict", action="store_true", help="exit 1 if any check fails")
    ap.add_argument("--quiet", action="store_true")
    # task-74 additions
    ap.add_argument("--goal-vectors", action="store_true", help="build multi-goal goal_vectors.json suite (task-74); does NOT touch reconstruction.json")
    ap.add_argument("--goal", action="append", default=None, type=parse_cell, help="custom goal cell 'i,j' (repeatable); default start = S0 [35,22]")
    ap.add_argument("--start", default=None, type=parse_cell, help="custom start cell 'i,j' (with --goal; default S0)")
    ap.add_argument("--smoothing", action="store_true", help="with --goal: include clearance-preserving smoothing reference")
    args = ap.parse_args(argv)
    assets = Path(args.assets_dir) if args.assets_dir else (DEFAULT_ASSETS if DEFAULT_ASSETS.exists() else FALLBACK_ASSETS)

    if args.goal_vectors:
        suite = build_goal_suite(assets)
        out = Path(args.out) if args.out else GOAL_VECTORS_PATH
        out.write_text(json.dumps(suite, ensure_ascii=False, indent=2), encoding="utf-8")
        if not args.quiet:
            print_goal_suite(suite)
            print(f"wrote {out} ({out.stat().st_size / 1024:.1f} KB)")
        if args.strict and not suite["all_match"]:
            return 1
        return 0

    if args.goal:
        start = args.start if args.start else DEFAULT_S0
        vecs, grid, _ = _single_vectors(assets, start, args.goal, smoothing=args.smoothing)
        if not args.quiet:
            for v in vecs:
                print_goal_single(v)
        if args.out:
            Path(args.out).write_text(json.dumps({"schema": "xunjing.dense_nav.ondevice_goal_single.v1", "start": start, "vectors": vecs}, ensure_ascii=False, indent=2), encoding="utf-8")
            if not args.quiet:
                print(f"wrote {args.out}")
        if args.strict:
            bad = []
            for v in vecs:
                e = v["expected_esdf"]; si = v["start_info"]; gi = v["goal_info"]
                if e["status"] == "ok":
                    if not (e["unknown_cells_on_path"] == 0 and e["min_clearance_m"] >= 0.30 - 1e-9 and e["cells"][0] == v["start"] and e["cells"][-1] == v["goal"]):
                        bad.append(v["id"])
                elif e["status"] in ("start_not_passable", "goal_not_passable", "out_of_bounds"):
                    if e["expanded"] != 0 or e["n_cells"] != 0:
                        bad.append(v["id"])
            if bad:
                if not args.quiet:
                    print("STRICT FAILED:", bad)
                return 1
        return 0

    # default task-70 reconstruction mode (backward compatible; writes reconstruction.json only if --out given or no --goal*)
    recon, scenes, edt, passable = build_reconstruction(assets)
    out = Path(args.out) if args.out else HERE / "reconstruction.json"
    out.write_text(json.dumps(recon, ensure_ascii=False, indent=2), encoding="utf-8")
    if not args.quiet:
        print_summary(recon)
        print(f"wrote {out} ({out.stat().st_size / 1024:.1f} KB)")
    if args.strict and not recon["reproduction_all_match"]:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
