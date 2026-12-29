#!/usr/bin/env python3
"""Preview rendering for dense_semantic (pure numpy + PIL + matplotlib; no cv2).

- semantic_views.png      4 views of semantic-coloured mesh (PIL painter z-sort, two-sided Lambert)
- original_vs_semantic.png original grayscale vs overlay (semantic+gray unlabeled) vs semantic
- dynamic_removed_views.png static-only mesh after Person removal (2 views) + hole note
- semantic_histogram.png  vertex class histogram + coverage bars (matplotlib)
- keyframes_projection.jpg 4 real keyframes: accepted/rejected hybrid boxes + projected Person vertices
"""
import json
import os
import struct
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

DS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(DS)
XUNJING = os.path.dirname(RESEARCH)
ANDROID = os.path.join(XUNJING, "android")
OUT = os.path.join(DS, "out")
PREV = os.path.join(OUT, "preview")
WORK = os.path.join(RESEARCH, "dense_recon", "work")
MAP_JSON = os.path.join(ANDROID, "artifacts", "v3.1.0-hybrid-detector", "device-run", "mono_maps", "map_20261228_102517", "map.json")
FONT = r"C:\Windows\Fonts\msyh.ttc"
DARK = (11, 17, 24)
DARK01 = tuple(c / 255.0 for c in DARK)


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


def read_xmesh(path):
    b = open(path, "rb").read()
    magic, ver, hb, V, T = struct.unpack_from("<4sIIII", b, 0)
    bmin = np.array(struct.unpack_from("<3f", b, 20)); bmax = np.array(struct.unpack_from("<3f", b, 32))
    po, no, co, io, flags = struct.unpack_from("<5I", b, 44)
    pos = np.frombuffer(b, dtype="<f4", count=V * 3, offset=po).reshape(-1, 3).astype(np.float64)
    nrm = np.frombuffer(b, dtype=np.int8, count=V * 3, offset=no).reshape(-1, 3).astype(np.float64) / 127.0
    col = np.frombuffer(b, dtype=np.uint8, count=V * 4, offset=co).reshape(-1, 4)[:, :3].astype(np.float64)
    idx = np.frombuffer(b, dtype="<u4", count=T * 3, offset=io).reshape(-1, 3).astype(np.int64)
    return pos, nrm, col, idx


def look_at(eye, target, up):
    eye = np.array(eye, dtype=np.float64); target = np.array(target, dtype=np.float64); up = np.array(up, dtype=np.float64)
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return eye, np.stack([r, u, -f], axis=0)  # rows: right, up, back(-forward)


def render_mesh(pos, nrm, idx, rgb, eye, target, up, W=880, H=640, fov=48.0, bg=DARK, ambient=0.34, light=None, caption=""):
    eye, R = look_at(eye, target, up)
    pc = (pos - eye[None, :]) @ R.T  # x right, y up, z = -forward (negative in front)
    depth = -pc[:, 2]
    f = (W / 2.0) / np.tan(np.radians(fov) / 2.0)
    valid = depth > 0.3
    sx = W / 2.0 + f * pc[:, 0] / np.where(valid, depth, 1.0)
    sy = H / 2.0 - f * pc[:, 1] / np.where(valid, depth, 1.0)
    # face geometry in camera space
    tri = idx
    p0, p1, p2 = pc[tri[:, 0]], pc[tri[:, 1]], pc[tri[:, 2]]
    fn = np.cross(p1 - p0, p2 - p0)
    fn_n = np.linalg.norm(fn, axis=1)
    ok = (fn_n > 1e-9) & valid[tri].all(axis=1)
    # cull: triangle facing away from camera (front face normal has positive dot with direction to eye = -centroid)
    fn_unit = fn / np.maximum(fn_n, 1e-12)[:, None]
    centroid = (p0 + p1 + p2) / 3.0
    facing = (fn_unit * (-centroid)).sum(1)  # >0 faces camera
    ok &= facing > 0
    tri2 = tri[ok]; fn2 = fn_unit[ok]; cen = centroid[ok]; dep = depth[tri2].mean(1)
    sxy = np.stack([sx, sy], axis=1)[tri2]  # N,3,2
    # screen area
    area = np.abs((sxy[:, 1, 0] - sxy[:, 0, 0]) * (sxy[:, 2, 1] - sxy[:, 0, 1]) - (sxy[:, 2, 0] - sxy[:, 0, 0]) * (sxy[:, 1, 1] - sxy[:, 0, 1])) / 2.0
    ok2 = area > 0.8
    tri2 = tri2[ok2]; fn2 = fn2[ok2]; cen = cen[ok2]; dep = dep[ok2]; sxy = sxy[ok2]
    order = np.argsort(-dep)  # far -> near (painter)
    tri2 = tri2[order]; fn2 = fn2[order]; cen = cen[order]; sxy = sxy[order]
    if light is None:
        light = np.array([-0.35, 0.55, -0.75]); light /= np.linalg.norm(light)
    # two-sided lambert with headlight-ish direction
    sh = ambient + (1 - ambient) * np.abs(fn2 @ light)
    sh = np.clip(sh, 0, 1)
    vcol = rgb[tri2].mean(1) * sh[:, None]
    vcol = np.clip(vcol, 0, 255).astype(np.uint8)
    img = Image.new("RGB", (W, H), bg)
    dr = ImageDraw.Draw(img)
    # only triangles whose bbox intersects image
    for k in range(len(tri2)):
        pts = sxy[k]
        if pts[:, 0].max() < 0 or pts[:, 0].min() > W or pts[:, 1].max() < 0 or pts[:, 1].min() > H:
            continue
        c = tuple(int(x) for x in vcol[k])
        dr.polygon([(float(pts[0, 0]), float(pts[0, 1])), (float(pts[1, 0]), float(pts[1, 1])), (float(pts[2, 0]), float(pts[2, 1]))], fill=c)
    if caption:
        dr = ImageDraw.Draw(img)
        dr.rectangle([0, 0, W, 44], fill=bg)
        dr.text((12, 8), caption, font=font(16), fill=(238, 243, 250))
    return img


def mesh_in_display_frame(pos, nrm, meta, mp):
    tr = mp["trajectory"]
    Rs = np.array([t["Rwc"] for t in tr], dtype=np.float64).reshape(-1, 3, 3)
    ts = np.array([t["twc"] for t in tr], dtype=np.float64)
    up = -(Rs[:, :, 1]).mean(0); up /= np.linalg.norm(up)
    fwd = Rs[:, :, 2].mean(0); fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up); right /= np.linalg.norm(right)
    fwd2 = np.cross(up, right); fwd2 /= np.linalg.norm(fwd2)
    B = np.stack([right, fwd2, up], axis=1)  # world -> display basis
    pd = (pos - ts[0][None, :]) @ B
    nd = nrm @ B
    return pd, nd, right, fwd2, up, ts[0]


def main():
    t0 = time.time()
    os.makedirs(PREV, exist_ok=True)
    meta = json.load(open(os.path.join(RESEARCH, "dense_recon", "out", "dense_meta.json"), encoding="utf-8"))
    mp = json.load(open(MAP_JSON, encoding="utf-8"))
    pos, nrm, orig_rgb, idx = read_xmesh(os.path.join(OUT, "dense_semantic.xmesh"))
    pos_o, nrm_o, overlay_rgb, idx_o = read_xmesh(os.path.join(OUT, "dense_semantic_overlay.xmesh"))
    pos_rm, nrm_rm, rgb_rm, idx_rm = read_xmesh(os.path.join(OUT, "dense_dynamic_removed.xmesh"))
    lab = json.load(open(os.path.join(OUT, "dense_semantic_labels.json"), encoding="utf-8"))
    metrics = json.load(open(os.path.join(OUT, "metrics.json"), encoding="utf-8"))
    pd, nd, right, fwd2, up, ts0 = mesh_in_display_frame(pos, nrm, meta, mp)
    pdr, ndr, _, _, _, _ = mesh_in_display_frame(pos_rm, nrm_rm, meta, mp)
    print("display bounds", np.round(pd.min(0), 1), np.round(pd.max(0), 1))

    # canonical display coords: x=right, y=fwd, z=up
    views = [
        ("V0 front-left", (-30, 4, 18), (6, 28, 4), (0, 0, 1)),
        ("V1 front-right", (38, 4, 20), (6, 28, 4), (0, 0, 1)),
        ("V2 high front", (6, 1, 34), (6, 29, 3), (0, 0, 1)),
        ("V3 top-down", (6, 28, 70), (6, 28, 0), (0, -1, 0)),
    ]
    W, H = 900, 640
    # semantic views contact sheet 2x2
    tiles = []
    for name, eye, tgt, upv in views:
        cap = f"{name} — dense semantic colours: Person 橙红 | floor 沙 | wall 蓝 | ceiling 紫 | unlabeled 深灰"
        im = render_mesh(pd, nd, idx, lab["vertices_compact"] and np.array([next(c["rgb"] for c in lab["labels"] if c["id"] == int(l)) for l in lab["vertices_compact"]["class_id"]], dtype=np.float64), eye, tgt, upv, W, H, caption=cap)
        tiles.append(im)
    sheet = Image.new("RGB", (W * 2, H * 2 + 62), DARK)
    dr = ImageDraw.Draw(sheet)
    dr.text((14, 8), "EuRoC MH01 dense mesh (42,025 V / 70,735 T) — per-vertex hybrid semantics + structure heuristic (task-33)", font=font(21), fill=(240, 244, 250))
    dr.text((14, 34), f"Object detector labels: Person only, {metrics['coverage']['object_semantic_vertices']} V ({metrics['coverage']['object_semantic_pct']}%); structure heuristic (floor/wall/ceiling) {metrics['coverage']['structure_heuristic_pct']}%; unlabeled {metrics['coverage']['unlabeled_pct']}%. No semantic GT; colors = semantic_mvp_v3 fixed palette + custom structure colors.", font=font(14), fill=(165, 180, 196))
    for i, im in enumerate(tiles):
        sheet.paste(im, ((i % 2) * W, 62 + (i // 2) * H))
    sheet.save(os.path.join(PREV, "semantic_views.png"))
    print("wrote semantic_views.png")

    # original vs overlay vs semantic (front-left)
    name, eye, tgt, upv = views[0]
    im_sem = render_mesh(pd, nd, idx, np.array([next(c["rgb"] for c in lab["labels"] if c["id"] == int(l)) for l in lab["vertices_compact"]["class_id"]], dtype=np.float64), eye, tgt, upv, W, H, caption="semantic colours (unlabeled = neutral dark)")
    im_ovl = render_mesh(pd, nd, idx, overlay_rgb, eye, tgt, upv, W, H, caption="overlay: labeled = semantic colour, unlabeled = original grayscale")
    pd0, nd0, _, _, _, _ = mesh_in_display_frame(pos, nrm, meta, mp)
    orig_col = read_xmesh(os.path.join(RESEARCH, "dense_recon", "out", "dense.xmesh"))[2]
    im_orig = render_mesh(pd0, nd0, idx, orig_col, eye, tgt, upv, W, H, caption="original dense_recon mesh (EuRoC grayscale vertex colour)")
    sheet = Image.new("RGB", (W * 3, H + 56), DARK)
    dr = ImageDraw.Draw(sheet)
    dr.text((14, 8), "Front-left view: original grayscale | overlay (semantic where labeled, gray where unlabeled) | full semantic colours", font=font(20), fill=(240, 244, 250))
    for i, im in enumerate([im_orig, im_ovl, im_sem]):
        sheet.paste(im, (i * W, 56))
    sheet.save(os.path.join(PREV, "original_vs_semantic.png"))
    print("wrote original_vs_semantic.png")

    # dynamic removed views (2)
    tiles = []
    for name, eye, tgt, upv in views[:2]:
        cap = f"{name} — static-only mesh after Person removal: {metrics['dynamic']['static_vertices']} V / {metrics['dynamic']['static_triangles']} T (removed {metrics['dynamic']['dynamic_vertices']} V / {metrics['dynamic']['dynamic_triangles']} T)"
        tiles.append(render_mesh(pdr, ndr, idx_rm, rgb_rm, eye, tgt, upv, W, H, caption=cap))
    sheet = Image.new("RGB", (W * 2, H + 62), DARK)
    dr = ImageDraw.Draw(sheet)
    dr.text((14, 8), "Dynamic removal experiment: all triangles touching Person-labelled vertices removed (no inpainting); see metrics.json for hole/boundary/component stats", font=font(19), fill=(240, 244, 250))
    dr.text((14, 34), f"Person vertices {metrics['dynamic']['dynamic_vertices']} ({metrics['dynamic']['dynamic_pct']}% of V); triangles removed {metrics['dynamic']['dynamic_triangles']} ({metrics['dynamic']['dynamic_triangles_pct']}% of T); boundary edges {metrics['dynamic']['topology_before']['boundary_edges']} -> {metrics['dynamic']['topology_after']['boundary_edges']}; components {metrics['dynamic']['components_before']['triangle_components']} -> {metrics['dynamic']['components_after']['triangle_components']} (net boundary unchanged: person-only fragments vanish + new boundary around removed patch)", font=font(13), fill=(165, 180, 196))
    for i, im in enumerate(tiles):
        sheet.paste(im, (i * W, 62))
    sheet.save(os.path.join(PREV, "dynamic_removed_views.png"))
    print("wrote dynamic_removed_views.png")

    # histogram / coverage
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    hist = sorted(metrics["class_histogram"], key=lambda h: h["vertices"])
    fig, axs = plt.subplots(1, 2, figsize=(13.5, 4.6), gridspec_kw={"width_ratios": [1.55, 1]})
    ax = axs[0]
    cols = ["#" + "".join(f"{c:02X}" for c in next(x["rgb"] for x in lab["labels"] if x["id"] == h["id"])) for h in hist]
    ax.barh([h["en"] for h in hist], [h["vertices"] for h in hist], color=cols, edgecolor="#0B1118")
    for i, h in enumerate(hist):
        ax.text(h["vertices"] + 150, i, f"{h['vertices']} ({h['pct']:.1f}%)", va="center", fontsize=9, color="#e6ecf2")
    ax.set_xlim(0, max(h["vertices"] for h in hist) * 1.28); ax.set_facecolor(DARK01); ax.set_title("Vertex label histogram (42,025 V)", fontsize=11, color="#eef3f9")
    ax.tick_params(colors="#c7d2de", labelsize=9); [s.set_color("#39424d") for s in ax.spines.values()]
    ax2 = axs[1]
    cov = metrics["coverage"]; dy = metrics["dynamic"]
    bars = [("object detector\n(Person only)", cov["object_semantic_vertices"], cov["object_semantic_pct"], "#EF7150"),
            ("structure heuristic\n(floor+wall+ceiling)", cov["structure_heuristic_vertices"], cov["structure_heuristic_pct"], "#7FA3C4"),
            ("unlabeled", cov["unlabeled_vertices"], cov["unlabeled_pct"], "#4B5560"),
            ("dynamic (Person)\ntriangles removed", dy["dynamic_triangles"], dy["dynamic_triangles_pct"], "#e45756")]
    ax2.barh([b[0] for b in bars], [b[2] for b in bars], color=[b[3] for b in bars], edgecolor="#0B1118")
    for i, b in enumerate(bars):
        ax2.text(b[2] + 1.5, i, f"{b[2]:.1f}%", va="center", fontsize=9, color="#e6ecf2")
    ax2.set_xlim(0, 100); ax2.set_xlabel("% of vertices (last bar: % of triangles)", fontsize=8, color="#c7d2de"); ax2.set_facecolor(DARK01)
    ax2.set_title("Coverage & dynamic removal", fontsize=11, color="#eef3f9"); ax2.tick_params(colors="#c7d2de", labelsize=8); [s.set_color("#39424d") for s in ax2.spines.values()]
    fig.patch.set_facecolor(DARK01); fig.tight_layout(); fig.savefig(os.path.join(PREV, "semantic_histogram.png"), dpi=140, facecolor=DARK01); plt.close(fig)
    print("wrote semantic_histogram.png")

    # annotated keyframes: accepted/rejected boxes + projected Person vertices
    hybrid = json.load(open(os.path.join(DS, "work", "detections", "hybrid_detections.json"), encoding="utf-8"))
    frames_pose = {int(t["frame"]): t for t in mp["trajectory"]}
    dets = {r["frame"]: r for r in hybrid["frames_detail"]}
    with_det = [fr for fr in sorted(dets) if dets[fr]["accepted"]]
    picks = [with_det[0], with_det[len(with_det) // 3], with_det[2 * len(with_det) // 3], with_det[-1]]
    K = meta["intrinsics"]; fx, fy, cx, cy = K["fx"], K["fy"], K["cx"], K["cy"]
    person_mask = np.array(lab["vertices_compact"]["class_id"]) == 381
    cells = []
    CW, CH = 752, 480
    for fr in picks:
        img = Image.open(os.path.join(WORK, "images", f"frame_{fr:03d}.png")).convert("RGB")
        dr = ImageDraw.Draw(img)
        d = dets[fr]
        for det in d["raw"]:
            x1, y1, x2, y2 = det["xyxy"]
            if det["accepted_for_mesh"]:
                c = (239, 113, 80)  # Person fixed colour
                dr.rectangle([x1, y1, x2, y2], outline=c, width=3)
                labtxt = f"ACCEPTED {det['class_en']} {det['score']:.2f} -> Person(381)"
                tb = dr.textbbox((0, 0), labtxt, font=font(14)); tw, th = tb[2] - tb[0], tb[3] - tb[1]
                tx = max(0, min(int(x1), CW - tw - 8)); ty = max(0, int(y1) - th - 8)
                dr.rectangle([tx, ty, tx + tw + 8, ty + th + 6], fill=c)
                dr.text((tx + 4, ty + 2), labtxt, font=font(14), fill=(20, 16, 12))
            else:
                c = (255, 80, 80)
                # dashed box
                for xx in range(int(x1), int(x2), 14):
                    dr.line([xx, y1, min(xx + 7, x2), y1], fill=c, width=2); dr.line([xx, y2, min(xx + 7, x2), y2], fill=c, width=2)
                for yy in range(int(y1), int(y2), 14):
                    dr.line([x1, yy, x1, min(yy + 7, y2)], fill=c, width=2); dr.line([x2, yy, x2, min(yy + 7, y2)], fill=c, width=2)
                labtxt = f"REJECTED {det['class_en']} {det['score']:.2f} area={det['area_frac']*100:.0f}% borders={det['touches_borders']}"
                dr.text((max(4, int(x1) + 4), max(4, int(y1) + 4)), labtxt, font=font(13), fill=(255, 120, 120))
        # project Person-labelled vertices
        t = frames_pose[fr]; Rwc = np.array(t["Rwc"], dtype=np.float64).reshape(3, 3); twc = np.array(t["twc"], dtype=np.float64)
        P = pos[person_mask]
        pc = (P - twc[None, :]) @ Rwc
        z = pc[:, 2]; ok = z > 0.05
        u = fx * pc[:, 0] / np.where(ok, z, 1) + cx; v = fy * pc[:, 1] / np.where(ok, z, 1) + cy
        ok &= (u >= 0) & (u < CW - 1) & (v >= 0) & (v < CH - 1)
        for uu, vv in zip(u[ok], v[ok]):
            dr.ellipse([uu - 2, vv - 2, uu + 2, vv + 2], fill=(84, 240, 160))
        cap = f"frame {fr:03d} | raw dets {len(d['raw'])} | accepted Person {len(d['accepted'])} | Person(381) vertices projected: {int(ok.sum())} (green)"
        cell = Image.new("RGB", (CW, CH + 36), DARK); cell.paste(img, (0, 36)); ImageDraw.Draw(cell).text((8, 8), cap, font=font(15), fill=(238, 243, 250))
        cells.append(cell)
    sheet = Image.new("RGB", (CW * 2, (CH + 36) * 2 + 56), DARK)
    dr = ImageDraw.Draw(sheet)
    dr.text((12, 8), "Hybrid detections on real undistorted keyframes: COCO-320 .35 + OIV7-320 new_indoor .25 | solid orange = accepted Person box; dashed red = rejected whole-scene box", font=font(18), fill=(240, 244, 250))
    dr.text((12, 34), "Green dots = Person(381)-labelled mesh vertices projected (v3.1 pose + pinhole K; frames undistorted). No semantic GT.", font=font(14), fill=(165, 180, 196))
    for i, c in enumerate(cells):
        sheet.paste(c, ((i % 2) * CW, 56 + (i // 2) * (CH + 36)))
    sheet.save(os.path.join(PREV, "keyframes_projection.jpg"), quality=92)
    print("wrote keyframes_projection.jpg; picks", picks, f"in {time.time()-t0:.1f}s")


if __name__ == "__main__":
    main()
