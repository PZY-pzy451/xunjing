#!/usr/bin/env python3
"""Render SVG visualisations from spatial_demo JSON outputs (stdlib only).

Usage (from spatial_map/):
    python3 scripts/visualize.py --out out

Produces:
    out/synthetic_room_3d.svg          room cloud + 6 RANSAC planes + 3 3D lines
    out/synthetic_nav_grid_path.svg    metric occupancy grid + A* raw/smoothed path
    out/real_map_3d.svg                real mono map cloud + planes + trajectory
    out/real_map_grid_path.svg         real relative-projection grid + A* path
"""

import argparse
import json
import math
import os
import sys
from xml.sax.saxutils import escape


def load(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def fnum(v, nd=3):
    if v is None:
        return "null"
    return f"{v:.{nd}f}"


def svg_header(w, h, title):
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'viewBox="0 0 {w} {h}" font-family="Microsoft YaHei, Noto Sans CJK SC, Segoe UI, Arial, sans-serif">\n'
        f"<title>{escape(title)}</title>\n"
        f'<rect x="0" y="0" width="{w}" height="{h}" fill="#ffffff"/>\n'
    )


def add_text(lines, x, y, text, size=14, weight="normal", fill="#1f2937", anchor="start"):
    lines.append(
        f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" font-weight="{weight}" '
        f'fill="{fill}" text-anchor="{anchor}">{escape(text)}</text>'
    )


def wrap_text(text, max_chars):
    out, cur = [], ""
    for ch in text:
        if ch == "\n":
            if cur:
                out.append(cur)
                cur = ""
            continue
        cur += ch
        if len(cur) >= max_chars:
            out.append(cur)
            cur = ""
    if cur:
        out.append(cur)
    return out


PLANE_COLORS = ["#e4572e", "#2e86ab", "#f2a541", "#4c956c", "#8e6c8a", "#d1495b", "#3d5a80", "#6a994e"]
LINE_COLOR = "#7b2cbf"


def convex_hull(points):
    """Andrew monotone chain; points = [(x, y), ...]."""
    pts = sorted(set((round(x, 3), round(y, 3)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def make_3d_svg(scene, geometry, out_path, title, subtitle, plane_key="inlier_indices",
                trajectory=None, semantic=None, object_centers=None, start=None, goal=None):
    W, H = 1400, 900
    left, right, top, bottom = 70, 350, 85, 80
    plot_w = W - left - right
    plot_h = H - top - bottom
    # Fixed orthographic view: z is up; az/elev chosen for a readable 3/4 view.
    az = math.radians(38.0)
    el = math.radians(24.0)

    def raw_project(p):
        x, y, z = p
        sx = x * math.cos(az) - y * math.sin(az)
        sy = z * math.cos(el) - (x * math.sin(az) + y * math.cos(az)) * math.sin(el)
        return sx, -sy  # SVG y down

    all_pts = list(scene.get("points", scene.get("map_points", [])))
    for pl in geometry.get("planes", []):
        pass
    proj0 = [raw_project(p) for p in all_pts] if all_pts else [(0, 0)]
    min_x = min(p[0] for p in proj0)
    max_x = max(p[0] for p in proj0)
    min_y = min(p[1] for p in proj0)
    max_y = max(p[1] for p in proj0)
    span_x = max(max_x - min_x, 1e-9)
    span_y = max(max_y - min_y, 1e-9)
    scale = min(plot_w / span_x, plot_h / span_y) * 0.92
    cx = (min_x + max_x) / 2.0
    cy = (min_y + max_y) / 2.0

    def project(p):
        sx, sy = raw_project(p)
        return left + plot_w / 2 + (sx - cx) * scale, top + plot_h / 2 + (sy - cy) * scale

    lines = [svg_header(W, H, title)]
    add_text(lines, left, 38, title, size=24, weight="bold")
    add_text(lines, left, 62, subtitle, size=13, fill="#475569")
    lines.append(f'<rect x="{left}" y="{top}" width="{plot_w}" height="{plot_h}" fill="#fbfcfe" stroke="#cbd5e1"/>')

    planes = geometry.get("planes", [])
    # Draw translucent convex hulls of plane inlier points, large planes first so
    # smaller planes stay visible.
    order = sorted(range(len(planes)), key=lambda i: -planes[i].get("inlier_count", 0))
    for oi, pi in enumerate(order):
        pl = planes[pi]
        idxs = pl.get(plane_key, [])
        pts2d = [project(all_pts[i]) for i in idxs if 0 <= i < len(all_pts)]
        if len(pts2d) < 3:
            continue
        hull = convex_hull(pts2d)
        if len(hull) < 3:
            continue
        col = PLANE_COLORS[pi % len(PLANE_COLORS)]
        d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in hull) + " Z"
        lines.append(f'<path d="{d}" fill="{col}" fill-opacity="0.10" stroke="{col}" stroke-opacity="0.55" stroke-width="1.4"/>')

    # Points: plane inliers in plane color, residual grey, rails purple.
    assigned = {}
    for pi, pl in enumerate(planes):
        for i in pl.get(plane_key, []):
            assigned[i] = pi
    residual_set = set(geometry.get("residual_indices", []))
    rail_ids = set()
    for ln in geometry.get("lines", []):
        for i in ln.get("inlier_indices", []):
            rail_ids.add(i)
    for i, p in enumerate(all_pts):
        px, py = project(p)
        if i in rail_ids:
            continue  # drawn as line segments below
        if i in assigned:
            col = PLANE_COLORS[assigned[i] % len(PLANE_COLORS)]
            r = 1.8
            op = 0.85
        elif i in residual_set:
            col = "#9aa5b1"
            r = 1.8
            op = 0.75
        else:
            col = "#9aa5b1"
            r = 1.5
            op = 0.55
        lines.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="{r}" fill="{col}" fill-opacity="{op}"/>')

    # 3D line segments.
    for ln in geometry.get("lines", []):
        a = project(ln["start"])
        b = project(ln["end"])
        lines.append(f'<line x1="{a[0]:.1f}" y1="{a[1]:.1f}" x2="{b[0]:.1f}" y2="{b[1]:.1f}" stroke="{LINE_COLOR}" stroke-width="4" stroke-linecap="round" stroke-opacity="0.9"/>')

    # Trajectory / semantic / objects.
    if trajectory:
        pts = [project(p) for p in trajectory]
        if len(pts) >= 2:
            d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
            lines.append(f'<path d="{d}" fill="none" stroke="#00a6a6" stroke-width="2.8" stroke-opacity="0.95"/>')
    if semantic:
        for p in semantic:
            x, y = project(p)
            lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3.2" fill="#f97316" stroke="#7c2d12" stroke-width="0.8"/>')
    if object_centers:
        for p in object_centers:
            x, y = project(p)
            lines.append(f'<path d="M {x:.1f},{y-6:.1f} L {x+6:.1f},{y:.1f} L {x:.1f},{y+6:.1f} L {x-6:.1f},{y:.1f} Z" fill="#f59e0b" stroke="#92400e" stroke-width="1"/>')
    if start is not None:
        x, y = project(start)
        lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#16a34a" stroke="#ffffff" stroke-width="2"/>')
    if goal is not None:
        x, y = project(goal)
        lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#dc2626" stroke="#ffffff" stroke-width="2"/>')
    cam = scene.get("camera_position")
    if cam is not None:
        x, y = project(cam)
        lines.append(f'<path d="M {x:.1f},{y-9:.1f} L {x+9:.1f},{y+8:.1f} L {x-9:.1f},{y+8:.1f} Z" fill="#111827" stroke="#ffffff" stroke-width="1.5"/>')

    # Legend panel.
    lx = W - right + 24
    ly = top + 6
    add_text(lines, lx, ly, "图例 / Legend", size=17, weight="bold")
    ly += 28
    for pi, pl in enumerate(planes):
        col = PLANE_COLORS[pi % len(PLANE_COLORS)]
        lines.append(f'<rect x="{lx}" y="{ly-11}" width="14" height="14" fill="{col}" fill-opacity="0.75"/>')
        nm = {"horizontal": "水平", "vertical": "竖直", "slanted": "倾斜", "unknown": "方向未知"}.get(pl.get("orientation", "unknown"), pl.get("orientation", ""))
        add_text(lines, lx + 22, ly, f"P{pl['id']}  {pl['inlier_count']} pts  RMS {pl['rms']:.3f}", size=13)
        ly += 20
        add_text(lines, lx + 22, ly, f"   n=({pl['normal'][0]:.2f},{pl['normal'][1]:.2f},{pl['normal'][2]:.2f}) d={pl['d']:.2f}  {nm}", size=11, fill="#64748b")
        ly += 20
    ly += 6
    lines.append(f'<line x1="{lx}" y1="{ly-8}" x2="{lx+16}" y2="{ly-8}" stroke="{LINE_COLOR}" stroke-width="4"/>')
    add_text(lines, lx + 22, ly, f"3D lines: {len(geometry.get('lines', []))}  (inliers={sum(l['inlier_count'] for l in geometry.get('lines', []))})", size=13)
    ly += 22
    lines.append(f'<circle cx="{lx+7}" cy="{ly-4}" r="3" fill="#9aa5b1"/>')
    add_text(lines, lx + 22, ly, f"residual points: {geometry.get('residual_count', 0)}", size=13)
    ly += 22
    if trajectory:
        lines.append(f'<line x1="{lx}" y1="{ly-5}" x2="{lx+16}" y2="{ly-5}" stroke="#00a6a6" stroke-width="3"/>')
        add_text(lines, lx + 22, ly, f"camera trajectory ({len(trajectory)} poses)", size=13)
        ly += 22
    if semantic:
        lines.append(f'<circle cx="{lx+7}" cy="{ly-4}" r="3.5" fill="#f97316"/>')
        add_text(lines, lx + 22, ly, f"semantic points: {len(semantic)}", size=13)
        ly += 22
    if start is not None:
        lines.append(f'<circle cx="{lx+7}" cy="{ly-4}" r="6" fill="#16a34a"/>')
        add_text(lines, lx + 22, ly, "A* start", size=13)
        ly += 21
    if goal is not None:
        lines.append(f'<circle cx="{lx+7}" cy="{ly-4}" r="6" fill="#dc2626"/>')
        add_text(lines, lx + 22, ly, "A* goal", size=13)
        ly += 21
    if cam is not None:
        add_text(lines, lx + 22, ly, "reference camera", size=13)
        ly += 21

    # Footer note lines.
    note = scene.get("note") or ""
    if note:
        fy = H - 52
        for ln in wrap_text(note, 120)[:3]:
            add_text(lines, left, fy, ln, size=11, fill="#64748b")
            fy += 15
    lines.append("</svg>\n")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return out_path


def make_grid_svg(scene, grid, path, anchor, out_path, title, subtitle, points=None,
                  trajectory=None, start=None, goal=None, relative_warning=False):
    W, H = 1400, 900
    left, right, top, bottom = 60, 380, 85, 75
    plot_w = W - left - right
    plot_h = H - top - bottom
    cols, rows = grid["cols"], grid["rows"]
    cell = min(plot_w / cols, plot_h / rows)
    grid_w = cols * cell
    grid_h = rows * cell
    gx = left + (plot_w - grid_w) / 2
    gy = top + (plot_h - grid_h) / 2

    def cell_rect(i, j):
        # j=0 is the first row along +v (bottom of the plot)
        x = gx + i * cell
        y = gy + (rows - 1 - j) * cell
        return x, y

    def world_to_px(p):
        # map world -> local cell coordinates via anchor frame, same as C++.
        origin = grid["origin"]
        u = grid["u_axis"]
        v = grid["v_axis"]
        cu = grid["cell_units"]
        du = sum((p[k] - origin[k]) * u[k] for k in range(3)) / cu
        dv = sum((p[k] - origin[k]) * v[k] for k in range(3)) / cu
        return gx + du * cell, gy + (rows - dv) * cell

    lines = [svg_header(W, H, title)]
    add_text(lines, left, 38, title, size=24, weight="bold")
    add_text(lines, left, 62, subtitle, size=13, fill="#475569")
    lines.append(f'<rect x="{gx}" y="{gy}" width="{grid_w}" height="{grid_h}" fill="#f8fafc" stroke="#94a3b8"/>')

    # Run-length merge cells by state per row to keep SVG small.
    state_color = {0: "#f8fafc", 1: "#d8f3df", 2: "#334155"}
    cells = grid["cells"]
    for j in range(rows):
        i = 0
        while i < cols:
            st = cells[j * cols + i]
            k = i + 1
            while k < cols and cells[j * cols + k] == st:
                k += 1
            if st != 0:
                x, y = cell_rect(i, j)
                lines.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{(k-i)*cell:.2f}" height="{cell:.2f}" fill="{state_color.get(st, "#eee")}"/>')
            i = k

    # Subtle occupancy tint over unknown cells omitted; draw obstacle points as dots?
    # Overlay projected points if requested (only semantic/selected, keep light).
    if points:
        step = max(1, len(points) // 500)
        for p in points[::step]:
            x, y = world_to_px(p)
            if gx <= x <= gx + grid_w and gy <= y <= gy + grid_h:
                lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="0.8" fill="#64748b" fill-opacity="0.25"/>')

    if trajectory:
        pts = [world_to_px(p) for p in trajectory]
        if len(pts) >= 2:
            d = "M " + " L ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
            lines.append(f'<path d="{d}" fill="none" stroke="#0e7490" stroke-width="2.2" stroke-dasharray="5 4" stroke-opacity="0.9"/>')
    if path and path.get("reached"):
        raw = path.get("world_points", [])
        sm = path.get("smoothed_world_points", [])
        if raw:
            d = "M " + " L ".join("%.1f,%.1f" % world_to_px(p) for p in raw)
            lines.append(f'<path d="{d}" fill="none" stroke="#2563eb" stroke-width="2.2" stroke-opacity="0.55"/>')
        if sm:
            d = "M " + " L ".join("%.1f,%.1f" % world_to_px(p) for p in sm)
            lines.append(f'<path d="{d}" fill="none" stroke="#16a34a" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/>')
            for p in sm:
                x, y = world_to_px(p)
                lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3" fill="#16a34a"/>')
        if path.get("cells"):
            for c in path["cells"]:
                x, y = cell_rect(c[0], c[1])
                lines.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{cell:.2f}" height="{cell:.2f}" fill="none" stroke="#16a34a" stroke-width="0.8" stroke-opacity="0.65"/>')
    if start is not None:
        x, y = world_to_px(start)
        lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#16a34a" stroke="#ffffff" stroke-width="2"/>')
        add_text(lines, x + 10, y - 8, "START", size=12, weight="bold", fill="#166534")
    if goal is not None:
        x, y = world_to_px(goal)
        lines.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="7" fill="#dc2626" stroke="#ffffff" stroke-width="2"/>')
        add_text(lines, x + 10, y - 8, "GOAL", size=12, weight="bold", fill="#991b1b")

    # Axis indicator at bottom-left of grid.
    ax, ay = gx + 14, gy + grid_h - 16
    lines.append(f'<line x1="{ax}" y1="{ay}" x2="{ax+38}" y2="{ay}" stroke="#0f172a" stroke-width="2"/>')
    lines.append(f'<line x1="{ax}" y1="{ay}" x2="{ax}" y2="{ay-38}" stroke="#0f172a" stroke-width="2"/>')
    add_text(lines, ax + 42, ay + 4, "u", size=13, weight="bold")
    add_text(lines, ax - 4, ay - 42, "v", size=13, weight="bold")

    # Legend / stats panel.
    lx = W - right + 22
    ly = top + 6
    add_text(lines, lx, ly, "图例 / Legend", size=17, weight="bold")
    ly += 28
    for col, label in [("#d8f3df", "Free (observed traversable)"), ("#334155", "Occupied (obstacle + inflation)"), ("#f8fafc", "Unknown")]:
        lines.append(f'<rect x="{lx}" y="{ly-12}" width="16" height="16" fill="{col}" stroke="#94a3b8"/>')
        add_text(lines, lx + 24, ly, label, size=13)
        ly += 23
    lines.append(f'<line x1="{lx}" y1="{ly-5}" x2="{lx+16}" y2="{ly-5}" stroke="#2563eb" stroke-width="2.2"/>')
    add_text(lines, lx + 24, ly, "A* raw cell-centre path", size=13)
    ly += 22
    lines.append(f'<line x1="{lx}" y1="{ly-5}" x2="{lx+16}" y2="{ly-5}" stroke="#16a34a" stroke-width="4"/>')
    add_text(lines, lx + 24, ly, "LOS-smoothed path", size=13)
    ly += 22
    if trajectory:
        lines.append(f'<line x1="{lx}" y1="{ly-5}" x2="{lx+16}" y2="{ly-5}" stroke="#0e7490" stroke-width="2" stroke-dasharray="5 4"/>')
        add_text(lines, lx + 24, ly, "camera trajectory", size=13)
        ly += 22
    ly += 10
    add_text(lines, lx, ly, "网格 / Grid", size=16, weight="bold")
    ly += 24
    stats = grid.get("stats", {})
    metric_txt = f"{grid['cell_m']:.3f} m" if grid.get("metric") else f"{grid['cell_units']:.3f} VO units (NOT m)"
    info = [
        f"size: {cols} x {rows} cells",
        f"cell: {metric_txt}",
        f"free / occ / unknown: {stats.get('free_cells','?')} / {stats.get('occupied_cells','?')} / {stats.get('unknown_cells','?')}",
        f"inflation: {grid.get('options',{}).get('inflation_radius_units', 0):.2f} units",
        f"anchor mode: {grid.get('anchor_mode','?')}",
        f"metric: {grid.get('metric')}   gravity_aligned: {grid.get('gravity_aligned')}",
    ]
    for s in info:
        add_text(lines, lx, ly, s, size=12, fill="#334155")
        ly += 19
    ly += 8
    add_text(lines, lx, ly, "A* 规划 / Path", size=16, weight="bold")
    ly += 24
    if path:
        plen = f"{path.get('path_length_m',0):.3f} m" if path.get("metric") else f"{path.get('path_length_units',0):.3f} VO units"
        slen = f"{path.get('smoothed_length_m',0):.3f} m" if path.get("metric") else f"{path.get('smoothed_length_units',0):.3f} VO units"
        pinfo = [
            f"reached: {path.get('reached')}   status: {path.get('status')}",
            f"cells: {len(path.get('cells', []))}   expanded: {path.get('expanded')}",
            f"raw length: {path.get('path_length_cells',0):.2f} cells = {plen}",
            f"smoothed: {slen}",
            f"allow_unknown: {path.get('options',{}).get('allow_unknown')}  cost={path.get('path_cost',0):.2f}",
        ]
        for s in pinfo:
            add_text(lines, lx, ly, s, size=12, fill="#334155")
            ly += 19
        if path.get("message"):
            for ln in wrap_text(path["message"], 46)[:2]:
                add_text(lines, lx, ly, ln, size=11, fill="#64748b")
                ly += 15
    ly += 8
    if relative_warning:
        for ln in wrap_text("RELATIVE DEMO ONLY — arbitrary projection frame; NOT gravity-aligned and NOT metric. cell_units are VO relative units; path_length_m is intentionally 0.", 48):
            add_text(lines, lx, ly, ln, size=12, weight="bold", fill="#b45309")
            ly += 17
    note = grid.get("note", "")
    if note:
        ly += 4
        for ln in wrap_text(note, 56)[:4]:
            add_text(lines, lx, ly, ln, size=10, fill="#64748b")
            ly += 14

    lines.append("</svg>\n")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return out_path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="out")
    args = ap.parse_args()
    out = args.out
    os.makedirs(out, exist_ok=True)
    made = []

    # ---- synthetic room 3D --------------------------------------------------
    p_scene = os.path.join(out, "synthetic_room_scene.json")
    p_geom = os.path.join(out, "synthetic_room_geometry.json")
    if os.path.exists(p_scene) and os.path.exists(p_geom):
        scene = load(p_scene)
        geom = load(p_geom)
        scene["note"] = ("Synthetic 8x6x2.8 m room, Gaussian noise sigma=0.012 m, 24 outliers; "
                         "3 free-standing rails/posts. Planes=6, lines=3; units=m. "
                         "This is a synthetic ground-truth scene for algorithm validation, not real sensor data.")
        made.append(make_3d_svg(
            scene, geom, os.path.join(out, "synthetic_room_3d.svg"),
            "合成房间：多平面 + 3D 线段 RANSAC",
            "Synthetic room (metres): 6 planes (floor/ceiling/4 walls) + 3 rails/posts + 24 outliers | transparent hulls = plane inliers",
            trajectory=None, start=None, goal=None))

    # ---- synthetic nav grid + A* -------------------------------------------
    p_scene = os.path.join(out, "synthetic_nav_scene.json")
    p_grid = os.path.join(out, "synthetic_nav_grid.json")
    p_path = os.path.join(out, "synthetic_nav_path.json")
    p_anchor = os.path.join(out, "synthetic_nav_anchor.json")
    if all(os.path.exists(p) for p in (p_scene, p_grid, p_path, p_anchor)):
        scene = load(p_scene)
        grid = load(p_grid)
        path = load(p_path)
        anchor = load(p_anchor)
        made.append(make_grid_svg(
            scene, grid, path, anchor, os.path.join(out, "synthetic_nav_grid_path.svg"),
            "合成仓库导航：2D 占据栅格 + A* 绕障",
            "Synthetic 8x6 m room, partial barrier at x=0 (gap y>0.8 m) + 2 crates | 0.25 m grid, 0.30 m inflation, 8-connected A*, LOS smoothing",
            points=None, trajectory=None, start=scene.get("start_world"), goal=scene.get("goal_world")))

    # ---- real map 3D --------------------------------------------------------
    p_scene = os.path.join(out, "real_map_scene.json")
    p_geom = os.path.join(out, "real_map_geometry.json")
    if os.path.exists(p_scene) and os.path.exists(p_geom):
        scene = load(p_scene)
        geom = load(p_geom)
        scene["note"] = ("REAL v2.1 mono map.json (EuRoC MH01 offline replay, pure monocular, relative scale, NO gravity/IMU). "
                         "6 planes fitted in VO units at threshold 0.20; 0 robust 3D lines from residual. "
                         "Sparse/noisy cloud -> partial support only; not metric.")
        made.append(make_3d_svg(
            scene, geom, os.path.join(out, "real_map_3d.svg"),
            "真实 v2.1 单目地图：平面结构（相对单位，无重力）",
            "Real mono map: 600 points / 113 poses | 6 RANSAC planes (top plane 151/600 inliers, RMS~0.10) | 0 3D lines | trajectory cyan, semantic orange",
            trajectory=scene.get("trajectory"), semantic=scene.get("semantic_points"),
            object_centers=scene.get("object_centers"),
            start=scene.get("start_world"), goal=scene.get("goal_world")))

    # ---- real relative grid + A* -------------------------------------------
    p_scene = os.path.join(out, "real_map_scene.json")
    p_grid = os.path.join(out, "real_map_grid.json")
    p_path = os.path.join(out, "real_map_path.json")
    p_anchor = os.path.join(out, "real_map_anchor.json")
    if all(os.path.exists(p) for p in (p_scene, p_grid, p_path, p_anchor)):
        scene = load(p_scene)
        grid = load(p_grid)
        path = load(p_path)
        anchor = load(p_anchor)
        made.append(make_grid_svg(
            scene, grid, path, anchor, os.path.join(out, "real_map_grid_path.svg"),
            "真实 v2.1 地图：相对投影网格 + A* 演示（非重力/非米制）",
            "REAL mono map, relative fallback frame up=(0,0,1), forward=(0,1,0), cell=0.25 VO units, corridor 0.6, all map points as obstacles",
            points=None, trajectory=scene.get("trajectory"),
            start=scene.get("start_world"), goal=scene.get("goal_world"), relative_warning=True))

    for p in made:
        print("wrote", p, os.path.getsize(p), "bytes")
    if not made:
        print("no outputs found in", out)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
