#!/usr/bin/env python3
"""task-41 (C3): near-field dense reconstruction (free-space ray-carving from 57 keyframe
depth maps + VO poses) + gravity/metric anchored ground + safe ESDF/A* navigation.

Key honest findings (see REPORT_NEARFIELD.md):
  * Gravity anchor from EuRoC GT (49 poses, orientation only) shows the v4 camera-prior
    up=(-0.0216,-0.9989,0.0415) was off by 20.63 deg; true gravity up in VO world is
    (-0.0317,-0.9492,-0.3130).  Ground RANSAC inlier area grows 5.95 -> 40.35 units^2,
    camera heights 0.65-1.13 m match EuRoC GT camera z 0.65-1.13 m.
  * Metric scale anchored from EuRoC GT camera centres (Umeyama Sim3 over 49 poses):
    0.15971 m per VO unit (position RMS 0.0101 m, max 0.0176 m). GT is used ONLY for
    gravity/scale anchoring, never for planning or evaluation.
  * Ray-carving (stride 6 px -> 553,901 rays; 64 samples/ray; vertical-normal gating +
    >=8 obstacle hits/cell) turns camera cells from 0/57 free to 57/57 free and builds a
    near-field 2D occupancy/ESDF.  BUT the near-field depth shows the camera is held
    above/next to a wooden pallet/workbench and a metal grating (keyframe 007): the
    camera ground projection is a cluttered pocket.  Clearance at the exact camera cell
    is 0.113 m < robot radius 0.30 m -> strict ESDF from the raw camera start is
    start_not_passable (honest).  Tiny robot r<=0.11 m can start but is trapped in an
    18-cell pocket.
  * Safe subarea demo (real ray-carved map, mesh+ray obstacles, no fabricated free):
    largest strict-passable component (r=0.30 m) has 414 cells; ESDF path 69 cells /
    6.555 m / min clearance 0.319 m / 0 unknown; v3-style A* on same endpoints
    64 cells / 6.321 m / min clearance 0.113 m.  Camera -> safe-subarea entry: ESDF
    refuses (start_not_passable); v3 allow_unknown reaches it (2.639 m, 1 unknown cell,
    min clearance 0.08 m) - unsafe contrast only.
"""
import csv
import datetime
import json
import math
import os
import struct
import sys
import time

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RESEARCH = os.path.dirname(ROOT)
sys.path.insert(0, HERE)
import run_dense_nav as base  # reuse EDT, A*, smoothing, rendering, palette

RECON = os.path.join(RESEARCH, "dense_recon")
WORK = os.path.join(RECON, "work")
XMESH = os.path.join(RECON, "out", "dense.xmesh")
OUT = os.path.join(ROOT, "out_nearfield")
OUT_ANDROID = os.path.join(OUT, "android")
os.makedirs(OUT_ANDROID, exist_ok=True)

CELL = 0.5                 # VO relative units -> 0.07985 m (with s=0.15971)
MARGIN = 1.0
OBSTACLE_BAND_M = (0.20, 2.00)     # robot-height obstacle band (metres, gravity frame)
GROUND_BAND_M = 0.15               # ground support tolerance (metres)
ROBOT_RADIUS_M = 0.30              # default circular robot radius (metres)
CLEARANCE_WEIGHT = 2.0
PREF_EXTRA_CELLS = 3.0
RAY_STRIDE = 6
RAY_N = 64
RAY_UP_NORMAL_MAX = 0.70
MIN_OBS_HITS = 8
MIN_RAY_END_M = None                # no extra near filter; vertical-normal gating handles floor noise
GT_USED_ONLY_FOR_ANCHOR = True


# ------------------------------------------------------------------ loading & anchors
def load_scene():
    frames, Rwc, twc = [], [], []
    for ln in open(os.path.join(WORK, "scene.txt"), encoding="utf-8"):
        if ln.startswith("frame "):
            p = ln.split()
            frames.append(int(p[1]))
            Rwc.append(np.array([float(x) for x in p[4:13]]).reshape(3, 3))
            twc.append([float(p[-3]), float(p[-2]), float(p[-1])])
    return np.array(frames), np.array(Rwc), np.array(twc)


def compute_anchors(frames, Rwc, twc):
    """EuRoC GT orientation/position anchor (GT used ONLY for gravity & metric scale)."""
    mav = os.path.join(RESEARCH, "datasets", "Euroc", "MH_01_easy", "mav0")
    ts = np.array([int(ln.split(",")[0]) for ln in open(os.path.join(mav, "cam0", "data.csv"), encoding="utf-8") if not ln.startswith("#")])
    gt = np.array([[float(x) for x in ln.split(",")[:8]] for ln in open(os.path.join(mav, "state_groundtruth_estimate0", "data.csv"), encoding="utf-8") if not ln.startswith("#")])
    txt = open(os.path.join(mav, "cam0", "sensor.yaml"), encoding="utf-8").read()
    i = txt.find("data:"); j = txt.find("[", i); k = txt.find("]", j)
    Tbc = np.array([float(x) for x in txt[j + 1:k].replace("\n", " ").split(",")]).reshape(4, 4)
    Rbc = Tbc[:3, :3]; tbc = Tbc[:3, 3]
    gt_t = gt[:, 0] / 1e9
    sel, gR, gp = [], [], []
    for fi in frames:
        t = ts[fi] / 1e9
        kk = int(np.argmin(np.abs(gt_t - t)))
        if abs(gt_t[kk] - t) <= 0.01:
            qw, qx, qy, qz = gt[kk, 4:8]; p = gt[kk, 1:4]
            Rwb = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
            sel.append(int(fi)); gR.append(Rwb @ Rbc); gp.append(p + Rwb @ tbc)
    sel = np.array(sel); gR = np.array(gR); gp = np.array(gp)
    idx = np.array([int(np.where(frames == f)[0][0]) for f in sel])
    Hm = np.zeros((3, 3))
    for a, b in zip(gR, Rwc[idx]):
        Hm += a @ b.T
    U, S, Vt = np.linalg.svd(Hm); D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt)); Ral = U @ D @ Vt
    angs = [math.degrees(math.acos(np.clip((np.trace(gR[q].T @ Ral @ Rwc[idx[q]]) - 1) / 2, -1, 1))) for q in range(len(sel))]
    up_grav = Ral.T @ np.array([0.0, 0.0, 1.0]); up_grav /= np.linalg.norm(up_grav)
    # camera-prior up in VO world (old v4 assumption)
    up_prior = (-Rwc[:, :, 1]).mean(axis=0); up_prior /= np.linalg.norm(up_prior)
    ang_up = math.degrees(math.acos(np.clip(up_grav @ up_prior, -1, 1)))
    # Umeyama Sim3 VO cam centres -> GT cam centres
    src = twc[idx]; dst = gp
    mu_s = src.mean(0); mu_d = dst.mean(0); X = src - mu_s; Y = dst - mu_d; n = len(src)
    C = Y.T @ X / n; Uu, Dd, Vv = np.linalg.svd(C); Sd = np.eye(3)
    if np.linalg.det(Uu) * np.linalg.det(Vv) < 0:
        Sd[2, 2] = -1
    Rsim = Uu @ Sd @ Vv
    s = float(np.trace(np.diag(Dd) @ Sd) / ((X ** 2).sum() / n))
    tt = mu_d - s * Rsim @ mu_s
    err = np.linalg.norm(s * (Rsim @ src.T).T + tt - dst, axis=1)
    path_vo = float(np.linalg.norm(np.diff(src, axis=0), axis=1).sum())
    path_gt = float(np.linalg.norm(np.diff(dst, axis=0), axis=1).sum())
    ang_sim = math.degrees(math.acos(np.clip((np.trace(Rsim.T @ Ral) - 1) / 2, -1, 1)))
    return {
        "gt_source": "EuRoC MH01 state_groundtruth_estimate0 + cam0/sensor.yaml T_BS (calibration); used ONLY for gravity orientation & metric scale anchor, NOT for planning/evaluation",
        "n_gt_poses_matched": int(len(sel)), "frames_with_gt": [int(sel.min()), int(sel.max())],
        "gt_world_up": [0, 0, 1], "R_vo_to_gt": [[round(float(x), 5) for x in row] for row in Ral],
        "orientation_residual_deg": {"mean": round(float(np.mean(angs)), 3), "max": round(float(np.max(angs)), 3)},
        "up_gravity_vo": [round(float(x), 5) for x in up_grav],
        "up_camera_prior_vo": [round(float(x), 5) for x in up_prior],
        "up_angle_deg_gravity_vs_camera_prior": round(ang_up, 2),
        "metric_scale_m_per_vo_unit": round(s, 5),
        "sim3_rotation_vs_orient_align_deg": round(ang_sim, 2),
        "sim3_position_residual_m": {"rms": round(float(np.sqrt((err ** 2).mean())), 4), "max": round(float(err.max()), 4)},
        "path_length_vo_units": round(path_vo, 3), "path_length_gt_m": round(path_gt, 3),
        "path_length_vo_x_s_m": round(path_vo * s, 3),
        "gt_camera_z_range_m": [round(float(dst[:, 2].min()), 3), round(float(dst[:, 2].max()), 3), round(float(dst[:, 2].mean()), 3)],
        "manual_anchor_alternatives": {
            "s_if_mean_cam_height_0.90m": round(0.90 / 5.58, 5), "s_if_mean_cam_height_1.00m": round(1.00 / 5.58, 5),
            "implied_mean_cam_height_at_gt_s_m": round(5.58 * s, 3),
            "note": "if only a known camera height H_m is available: s_H = H_m / mean_camera_height_units (mean 5.58 units with gravity up); GT s=0.15971 -> 0.891 m",
        },
    }


# ----------------------------------------------------------------------- geometry
def plan_frame(up, d, P, cameras, cell=CELL, margin=MARGIN):
    up = up / np.linalg.norm(up)
    u = np.array([1.0, 0.0, 0.0]); u = u - up * (u @ up); u /= np.linalg.norm(u)
    v = np.cross(up, u)
    allp = np.vstack([P, cameras]); s_all = allp @ u; t_all = allp @ v
    smin = float(s_all.min() - margin); tmin = float(t_all.min() - margin); smax = float(s_all.max() + margin); tmax = float(t_all.max() + margin)
    origin = smin * u + tmin * v + d * up
    cols = int(math.ceil((smax - smin) / cell)); rows = int(math.ceil((tmax - tmin) / cell))
    return {"up": up, "u": u, "v": v, "d": float(d), "origin": origin, "smin": smin, "tmin": tmin, "smax": smax, "tmax": tmax,
            "cols": cols, "rows": rows, "cell": cell}


def arr(pts, F):
    q = pts - F["origin"]; ss = q @ F["u"]; tt = q @ F["v"]; hh = q @ F["up"]
    ii = np.floor(ss / F["cell"]).astype(np.int64); jj = np.floor(tt / F["cell"]).astype(np.int64)
    ok = (ii >= 0) & (ii < F["cols"]) & (jj >= 0) & (jj < F["rows"])
    return ii, jj, hh, ok, ss, tt


def cell_center_world(F, i, j):
    return F["origin"] + (i + 0.5) * F["cell"] * F["u"] + (j + 0.5) * F["cell"] * F["v"]


def cell_of_world(F, p):
    q = p - F["origin"]; return int(math.floor((q @ F["u"]) / F["cell"])), int(math.floor((q @ F["v"]) / F["cell"]))


def ground_proj(F, p):
    return p - (p @ F["up"] - F["d"]) * F["up"]


def components(mask):
    H, W = mask.shape; lab = np.full((H, W), -1, np.int32); out = []
    for j in range(H):
        for i in range(W):
            if mask[j, i] and lab[j, i] < 0:
                cid = len(out); cells = []; stk = [(j, i)]; lab[j, i] = cid
                while stk:
                    y, x = stk.pop(); cells.append((x, y))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            if dx == 0 and dy == 0:
                                continue
                            yy, xx = y + dy, x + dx
                            if 0 <= yy < H and 0 <= xx < W and mask[yy, xx] and lab[yy, xx] < 0:
                                lab[yy, xx] = cid; stk.append((yy, xx))
                out.append(cells)
    return out


def bfs_far(seed, allowed):
    H, W = allowed.shape; dd = -np.ones((H, W), np.int32); dd[seed[1], seed[0]] = 0; q = [seed]; hd = 0
    while hd < len(q):
        x, y = q[hd]; hd += 1
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                xx, yy = x + dx, y + dy
                if 0 <= yy < H and 0 <= xx < W and allowed[yy, xx] and dd[yy, xx] < 0:
                    dd[yy, xx] = dd[y, x] + 1; q.append((xx, yy))
    return q[-1], int(dd[q[-1][1], q[-1][0]]), dd


# -------------------------------------------------------------------- path metrics
def path_metrics(res, F, state, edt_cells, s, allowed_smooth=None):
    out = {"reached": bool(res["reached"]), "status": res["status"], "expanded": int(res["expanded"]),
           "time_ms": round(float(res["time_ms"]), 3), "path_cost": round(float(res.get("path_cost", 0.0)), 4)}
    if not res["reached"] or not res["cells"]:
        out.update({"n_cells": 0, "path_length_units": None, "path_length_m": None, "smoothed_length_m": None,
                    "min_clearance_m": None, "min_clearance_units": None, "min_clearance_cells": None,
                    "unknown_cells_on_path": None, "unknown_fraction": None})
        return out
    cells = res["cells"]; cell = F["cell"]
    wp = np.array([cell_center_world(F, i, j) for i, j in cells])
    length_u = float(np.linalg.norm(np.diff(wp, axis=0), axis=1).sum()) if len(cells) > 1 else 0.0
    ed = np.array([edt_cells[j, i] for i, j in cells]) * cell
    unk = np.array([state[j, i] == 0 for i, j in cells])
    allowed = allowed_smooth if allowed_smooth is not None else (state != 2)
    sm = base.smooth_cells(cells, allowed)
    smw = np.array([cell_center_world(F, i, j) for i, j in sm])
    sm_len_u = float(np.linalg.norm(np.diff(smw, axis=0), axis=1).sum()) if len(smw) > 1 else 0.0
    seg = []
    for a, b in zip(sm[:-1], sm[1:]):
        seg += base.line_cells(tuple(a), tuple(b))[:-1]
    seg.append(tuple(sm[-1]))
    sed = np.array([edt_cells[j, i] for i, j in seg]) * cell
    sunk = np.array([state[j, i] == 0 for i, j in seg])
    out.update({
        "n_cells": len(cells), "path_length_units": round(length_u, 4), "path_length_m": round(length_u * s, 4),
        "smoothed_length_units": round(sm_len_u, 4), "smoothed_length_m": round(sm_len_u * s, 4),
        "min_clearance_units": round(float(ed.min()), 4), "min_clearance_m": round(float(ed.min() * s), 4),
        "min_clearance_cells": round(float(ed.min() / cell), 3),
        "smoothed_min_clearance_m": round(float(sed.min() * s), 4),
        "unknown_cells_on_path": int(unk.sum()), "unknown_fraction": round(float(unk.mean()), 4),
        "smoothed_unknown_fraction": round(float(sunk.mean()), 4),
        "cells": [[int(i), int(j)] for i, j in cells],
        "world_points": [[round(float(x), 4) for x in row] for row in wp],
        "smoothed_cells": [[int(i), int(j)] for i, j in sm],
        "smoothed_world_points": [[round(float(x), 4) for x in row] for row in smw],
        "turn_points_smoothed": max(0, len(sm) - 2),
    })
    return out


# ----------------------------------------------------------------------- main
def main(anchor_fn=compute_anchors, grid_only=False):
    t_start = time.time()
    frames, Rwc, twc = load_scene()
    P_all, I_all, bmin, bmax, xsha = base.load_xmesh(XMESH)
    V = len(P_all); tri = P_all[I_all]; C = tri.mean(1)
    cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]); tw2 = np.linalg.norm(cr, axis=1); good = tw2 > 1e-9
    nrm = cr / np.maximum(tw2[:, None], 1e-12); area = 0.5 * tw2
    print("[anchor]", anchor_fn.__name__, flush=True)
    anchor = anchor_fn(frames, Rwc, twc)
    up = np.array(anchor["up_gravity_vo"]); s = anchor["metric_scale_m_per_vo_unit"]
    print(f"  up_grav={np.round(up,4)} angle_vs_cam_prior={anchor['up_angle_deg_gravity_vs_camera_prior']}deg scale={s} m/unit posRMS={anchor['sim3_position_residual_m']['rms']}m", flush=True)

    # gravity ground RANSAC (up-aligned faces below all cameras)
    hf = C @ up; ny = nrm @ up; ch_all = twc @ up
    selm = (ny > 0.8) & good & (hf < ch_all.min() - 0.2); cand = np.where(selm)[0]; rng = np.random.default_rng(7); best = None
    for _ in range(4000):
        dd = float(hf[int(rng.choice(cand))]); inl = selm & (np.abs(hf - dd) < 0.35); sc = float(area[inl].sum())
        if best is None or sc > best[0]:
            best = (sc, dd)
    inl = selm & (np.abs(hf - best[1]) < 0.35); d = float((hf[inl] * area[inl]).sum() / area[inl].sum()); inl = selm & (np.abs(hf - d) < 0.35)
    hcam_u = twc @ up - d
    # old camera-prior ground for comparison
    up_prior = np.array(anchor["up_camera_prior_vo"]); hfg = C @ up_prior; nyg = nrm @ up_prior
    selg = (nyg > 0.8) & good & (hfg < (twc @ up_prior).min() - 0.2); candg = np.where(selg)[0]; bg = None
    for _ in range(2500):
        dd = float(hfg[int(rng.choice(candg))]); ii = selg & (np.abs(hfg - dd) < 0.35); sc = float(area[ii].sum())
        if bg is None or sc > bg[0]:
            bg = (sc, dd)
    inlg = selg & (np.abs(hfg - bg[1]) < 0.35); d_prior = float((hfg[inlg] * area[inlg]).sum() / area[inlg].sum()); inlg = selg & (np.abs(hfg - d_prior) < 0.35)
    camh_prior_u = twc @ up_prior - d_prior
    ground = {
        "normal": [round(float(x), 5) for x in up], "offset_d": round(float(d), 4), "height_definition": "height(p) = normal . p - offset_d (VO units); ground plane at h=0",
        "method": "RANSAC offset on gravity-up-aligned mesh faces (n.up>0.8, area-weighted) below all cameras; inlier band +-0.35 units; up from EuRoC GT gravity anchor",
        "inlier_faces": int(inl.sum()), "inlier_area_units2": round(float(area[inl].sum()), 2), "inlier_area_m2": round(float(area[inl].sum()) * s * s, 3),
        "inlier_centroid_world": [round(float(x), 3) for x in C[inl].mean(0)],
        "inlier_extent_min": [round(float(x), 2) for x in C[inl].min(0)], "inlier_extent_max": [round(float(x), 2) for x in C[inl].max(0)],
        "camera_height_units": {"min": round(float(hcam_u.min()), 2), "mean": round(float(hcam_u.mean()), 2), "max": round(float(hcam_u.max()), 2)},
        "camera_height_m": {"min": round(float(hcam_u.min() * s), 3), "mean": round(float(hcam_u.mean() * s), 3), "max": round(float(hcam_u.max() * s), 3)},
        "gt_camera_z_range_m": anchor["gt_camera_z_range_m"],
        "old_camera_prior_comparison": {
            "up_camera_prior_vo": [round(float(x), 5) for x in up_prior], "ground_offset_prior_units": round(d_prior, 4),
            "inlier_faces": int(inlg.sum()), "inlier_area_units2": round(float(area[inlg].sum()), 2),
            "camera_height_units": {"min": round(float(camh_prior_u.min()), 2), "mean": round(float(camh_prior_u.mean()), 2), "max": round(float(camh_prior_u.max()), 2)},
            "camera_height_m_if_scaled": {"min": round(float(camh_prior_u.min() * s), 2), "mean": round(float(camh_prior_u.mean() * s), 2), "max": round(float(camh_prior_u.max() * s), 2)},
            "note": "v4 assumption up~-y was 20.63 deg off gravity: ground inliers 5.95->40.35 units^2, camera heights 0.14-0.61m (wrong) -> 0.65-1.13m (matches GT)",
        },
    }
    print(f"[ground] d={d:.4f} inliers={int(inl.sum())} area={area[inl].sum():.2f}u2 camH_m={hcam_u.min()*s:.2f}-{hcam_u.max()*s:.2f}", flush=True)

    F = plan_frame(up, d, P_all, twc); cell = F["cell"]; cols = F["cols"]; rows = F["rows"]
    print(f"[grid] {cols}x{rows} cell={cell}u={cell*s*100:.2f}cm", flush=True)
    # bands in VO units from metres
    G_BAND = GROUND_BAND_M / s; H_LOW = OBSTACLE_BAND_M[0] / s; H_HIGH = OBSTACLE_BAND_M[1] / s
    r_units = ROBOT_RADIUS_M / s; r_cells = r_units / cell

    # mesh obstacles & ground support under gravity
    Em = np.vstack([(tri[:, 0] + tri[:, 1]) * 0.5, (tri[:, 1] + tri[:, 2]) * 0.5, (tri[:, 2] + tri[:, 0]) * 0.5])
    osamp = np.vstack([P_all, C, Em]); oi, oj, oh, ook, _, _ = arr(osamp, F); oband = (oh >= H_LOW) & (oh <= H_HIGH) & ook
    mesh_occ = np.zeros((rows, cols), bool); mesh_occ[oj[oband], oi[oband]] = True
    gsamp = np.vstack([P_all, C]); gi, gj, gh, gok, _, _ = arr(gsamp, F); gband = (np.abs(gh) <= G_BAND) & gok
    gcount = np.zeros((rows, cols), np.int32); np.add.at(gcount, (gj[gband], gi[gband]), 1); ground_sup = gcount >= 1
    print(f"  mesh_occ={int(mesh_occ.sum())} ground_sup={int(ground_sup.sum())}", flush=True)
    # camera ground cells
    cam_g = np.array([ground_proj(F, p) for p in twc]); cgq = cam_g - F["origin"]
    cam_s = cgq @ F["u"]; cam_t = cgq @ F["v"]
    cam_cells = list(zip(np.floor(cam_s / cell).astype(int).tolist(), np.floor(cam_t / cell).astype(int).tolist()))
    cam_cells_u = sorted(set(cam_cells)); cam_i0, cam_j0 = cam_cells[0]
    cam_plan_xy = np.stack([cam_s, cam_t], axis=1); cam2d_u = float(np.linalg.norm(np.diff(cam_plan_xy, axis=0), axis=1).sum())

    # ---------------- ray-carving ----------------
    print("[raycarve] depth rays + normals ...", flush=True)
    fx, fy, cx, cy = 458.654, 457.296, 367.215, 248.375
    us = np.arange(RAY_STRIDE // 2, 752, RAY_STRIDE); vs = np.arange(RAY_STRIDE // 2, 480, RAY_STRIDE); U, VV = np.meshgrid(us, vs)
    ray_free = np.zeros((rows, cols), bool); ray_occ_cnt = np.zeros((rows, cols), np.int32)
    end_pts = []
    t_ray = time.time(); n_rays = n_floor = n_band = n_high = n_low = n_vert = 0
    for i, fi in enumerate(frames):
        dep = np.fromfile(os.path.join(WORK, "depth", f"frame_{fi:03d}.bin"), dtype="<f4").reshape(480, 752)
        Z = dep[VV, U]; ok = (Z > 0.05) & np.isfinite(Z); uu = U[ok]; vv = VV[ok]; zz = Z[ok]
        if len(zz) == 0:
            continue
        # normals from depth grid (for vertical-surface gating)
        Zf = np.where(ok, Z, 0.0)
        Pcg = np.stack([(U - cx) / fx * Zf, (VV - cy) / fy * Zf, Zf], axis=-1)
        Wg = np.einsum("ij,hwj->hwi", Rwc[i], Pcg) + twc[i][None, None, :]
        du = np.zeros_like(Wg); dv = np.zeros_like(Wg); gu = np.zeros(ok.shape, bool); gv = np.zeros(ok.shape, bool)
        du[:, 1:-1] = Wg[:, 2:] - Wg[:, :-2]; gu[:, 1:-1] = ok[:, 2:] & ok[:, :-2]
        du[:, 0] = Wg[:, 1] - Wg[:, 0]; gu[:, 0] = ok[:, 1] & ok[:, 0]
        du[:, -1] = Wg[:, -1] - Wg[:, -2]; gu[:, -1] = ok[:, -1] & ok[:, -2]
        dv[1:-1, :] = Wg[2:, :] - Wg[:-2, :]; gv[1:-1, :] = ok[2:, :] & ok[:-2, :]
        dv[0, :] = Wg[1, :] - Wg[0, :]; gv[0, :] = ok[1, :] & ok[0, :]
        dv[-1, :] = Wg[-1, :] - Wg[-2, :]; gv[-1, :] = ok[-1, :] & ok[-2, :]
        Nn = np.cross(du, dv); nn = np.linalg.norm(Nn, axis=-1); upcos = np.abs(Nn @ up) / np.maximum(nn, 1e-12)
        upcos[(nn < 1e-9) | (~gu) | (~gv)] = 1.0
        upcos_flat = upcos[ok]
        pc = np.stack([(uu - cx) / fx * zz, (vv - cy) / fy * zz, zz], axis=0)
        pwT = ((Rwc[i] @ pc) + twc[i][:, None]).T
        h_end = pwT @ up - d
        dist = np.linalg.norm(pwT - twc[i], axis=1)
        ec = ground_proj(F, twc[i]); ec_s = float((ec - F["origin"]) @ F["u"]); ec_t = float((ec - F["origin"]) @ F["v"])
        eg = pwT - h_end[:, None] * up
        eq = eg - F["origin"]; es = eq @ F["u"]; et = eq @ F["v"]
        is_floor = h_end <= G_BAND; is_band = (h_end >= H_LOW) & (h_end <= H_HIGH); is_vert = is_band & (upcos_flat <= RAY_UP_NORMAL_MAX)
        is_high = h_end > H_HIGH; is_low = h_end < -G_BAND
        n_rays += len(zz); n_floor += int(is_floor.sum()); n_band += int(is_band.sum()); n_high += int(is_high.sum()); n_low += int(is_low.sum()); n_vert += int(is_vert.sum())
        keep = is_floor | is_band | is_high
        if keep.sum():
            ess = es[keep]; ett = et[keep]
            tt = np.linspace(0.03, 1.0, RAY_N)[None, :]
            ss = ec_s + (ess - ec_s)[:, None] * tt; st_ = ec_t + (ett - ec_t)[:, None] * tt
            ii = np.floor(ss / cell).astype(np.int64); jj = np.floor(st_ / cell).astype(np.int64); m = (ii >= 0) & (ii < cols) & (jj >= 0) & (jj < rows)
            ray_free[jj[m], ii[m]] = True
            band_idx = np.where(is_vert[keep])[0]; ex = es[band_idx]; ey = et[band_idx]
            bi = np.floor(ex / cell).astype(np.int64); bj = np.floor(ey / cell).astype(np.int64); bm = (bi >= 0) & (bi < cols) & (bj >= 0) & (bj < rows)
            np.add.at(ray_occ_cnt, (bj[bm], bi[bm]), 1)
        sel2 = np.arange(0, len(zz), 30)
        end_pts.append(np.stack([es[sel2], et[sel2], np.where(is_floor[sel2], 0, np.where(is_vert[sel2], 1, 2))], axis=1))
    end_pts = np.vstack(end_pts)
    print(f"  rays={n_rays} floor={n_floor} band={n_band} vert={n_vert} high={n_high} low={n_low} time={time.time()-t_ray:.1f}s", flush=True)
    print(f"  ray_free={int(ray_free.sum())} ray_occ_cells={int((ray_occ_cnt>0).sum())}", flush=True)

    # ---------------- state: ray-carved + mesh/gravity ----------------
    occ = mesh_occ | (ray_occ_cnt >= MIN_OBS_HITS)
    free = (ray_free | ground_sup) & ~occ
    state = np.zeros((rows, cols), np.uint8); state[free] = 1; state[occ] = 2
    if grid_only:
        return state, float(cell*s), [int(cam_i0),int(cam_j0)], int(n_rays)
    # before ray-carving: mesh + gravity only
    before_free = ground_sup & ~mesh_occ; state_before = np.zeros((rows, cols), np.uint8); state_before[before_free] = 1; state_before[mesh_occ] = 2
    edt = base.edt_2d(occ); edt_before = base.edt_2d(mesh_occ)
    infl = free & (edt <= r_cells)
    passable = free & (edt > r_cells)
    comps_free = components(state == 1); comps_pass = components(passable)
    cam_state = [int(state[j, i]) for i, j in cam_cells]
    cam_free_n = sum(1 for v in cam_state if v == 1)
    cam_ray_free_n = sum(1 for (i, j) in cam_cells if ray_free[j, i] and not occ[j, i])
    cam_ground_sup_n = sum(1 for (i, j) in cam_cells if ground_sup[j, i] and not occ[j, i])
    before_cam_free = sum(1 for (i, j) in cam_cells if state_before[j, i] == 1)
    clr_start_cells = float(edt[cam_j0, cam_i0]); clr_start_m = clr_start_cells * cell * s
    print(f"  state free={int((state==1).sum())} occ={int((state==2).sum())} unknown={int((state==0).sum())}; camera cells free {cam_free_n}/57; start clr={clr_start_m:.3f}m; passable={int(passable.sum())} top comps={sorted([len(c) for c in comps_pass],reverse=True)[:6]}", flush=True)

    grid_stats = {
        "cols": cols, "rows": rows, "cell_units": cell, "cell_m": round(cell * s, 5),
        "origin": [round(float(x), 5) for x in F["origin"]], "u_axis": [round(float(x), 6) for x in F["u"]],
        "v_axis": [round(float(x), 6) for x in F["v"]], "up_axis": [round(float(x), 6) for x in F["up"]],
        "plan_bounds_units": {"s": [round(F["smin"], 3), round(F["smax"], 3)], "t": [round(F["tmin"], 3), round(F["tmax"], 3)]},
        "frame": "gravity-aligned 2D plan frame: u=proj_x (approx world +x), v=up x u, up = gravity anchor; origin on ground plane",
        "height_band_m": list(OBSTACLE_BAND_M), "ground_band_m": GROUND_BAND_M,
        "height_band_units": [round(H_LOW, 3), round(H_HIGH, 3)], "ground_band_units": round(G_BAND, 3),
        "robot_radius_m": ROBOT_RADIUS_M, "robot_radius_units": round(r_units, 4), "robot_radius_cells": round(r_cells, 3),
        "clearance_definition": "exact Euclidean distance transform to nearest occupied cell centre; clearance_m = edt_cells*cell_units*s; passable = free & edt_cells > robot_radius_cells; unknown blocked in ESDF planner",
        "ray_carving": {"ray_stride_px": RAY_STRIDE, "ray_samples_per_ray": RAY_N, "rays_total": int(n_rays), "rays_floor": int(n_floor), "rays_band": int(n_band), "rays_vertical_obstacle": int(n_vert), "rays_high": int(n_high), "rays_low_ignored": int(n_low),
                        "normal_gate": "vertical-ish surfaces only for obstacle endpoints: |normal.up| <= 0.70 (estimated from depth-grid cross products; unreliable normals treated as horizontal/non-obstacle); floor endpoints -> free",
                        "obstacle_endpoint_min_hits": MIN_OBS_HITS, "obstacle_endpoint_hits_quantiles": [int(x) for x in np.percentile(ray_occ_cnt[ray_occ_cnt > 0], [50, 75, 90, 95, 99, 100])] if (ray_occ_cnt > 0).any() else [],
                        "free_space_definition": "cells crossed by 2D projections (ground plane) of rays ending on floor/band/high; unknown never marked free; obstacles override free",
                        "caveat": "2D projection approximation: depth rays passing above low obstacles can still carve their ground projection; MiDaS aligned depth is noisy/non-metric (per-frame scale instability from v4); not a conservative 3D proof"},
        "before_ray_carving_mesh_plus_gravity": {"free": int((state_before == 1).sum()), "occupied": int((state_before == 2).sum()), "unknown": int((state_before == 0).sum()), "camera_cells_free": int(before_cam_free), "largest_free_component_cells": int(max([len(c) for c in components(state_before == 1)], default=0))},
        "after_ray_carving": {"free": int((state == 1).sum()), "occupied": int((state == 2).sum()), "unknown": int((state == 0).sum()), "total": int(state.size),
                              "free_fraction": round(float((state == 1).mean()), 4), "occupied_fraction": round(float((state == 2).mean()), 4), "unknown_fraction": round(float((state == 0).mean()), 4),
                              "camera_cells_free": int(cam_free_n), "camera_unique_cells": len(cam_cells_u),
                              "camera_cells_ray_free": int(cam_ray_free_n), "camera_cells_ground_support": int(cam_ground_sup_n),
                              "mesh_occupied_cells": int(mesh_occ.sum()), "ray_obstacle_cells_above_threshold": int((ray_occ_cnt >= MIN_OBS_HITS).sum()),
                              "ground_support_cells": int(ground_sup.sum())},
        "camera_start": {"cell": [int(cam_i0), int(cam_j0)], "state": int(state[cam_j0, cam_i0]), "edt_cells": round(clr_start_cells, 3), "clearance_m": round(clr_start_m, 3), "passable": bool(passable[cam_j0, cam_i0]), "robot_radius_m": ROBOT_RADIUS_M,
                         "camera_height_m": {"min": ground["camera_height_m"]["min"], "mean": ground["camera_height_m"]["mean"], "max": ground["camera_height_m"]["max"]}},
        "camera_ground_motion": {"plan_span_s_units": round(float(cam_s.max() - cam_s.min()), 3), "plan_span_t_units": round(float(cam_t.max() - cam_t.min()), 3), "ground_path_length_units": round(cam2d_u, 3), "ground_path_length_m": round(cam2d_u * s, 3)},
        "free_components_top": sorted([len(c) for c in comps_free], reverse=True)[:8],
        "passable_components_top": sorted([len(c) for c in comps_pass], reverse=True)[:8],
        "largest_free_component_cells": int(max([len(c) for c in comps_free], default=0)),
        "largest_passable_component_cells": int(max([len(c) for c in comps_pass], default=0)),
        "esdf_max_m": round(float(edt.max() * cell * s), 3), "inflated_cells": int(infl.sum()), "passable_cells": int(passable.sum()),
    }

    # ---------------- scenarios ----------------
    print("[plan] scenarios ...", flush=True)
    weight = CLEARANCE_WEIGHT; pref_cells = r_cells + PREF_EXTRA_CELLS
    pen = 1.0 + weight * np.clip((pref_cells - edt) / pref_cells, 0.0, 1.0) ** 2

    def run_esdf(state_arr, start, goal, edt_arr, r_c, pen_arr, r_m, weight_=weight, pref_=None):
        allowed = (state_arr == 1) & (edt_arr > r_c)
        res = base.astar(allowed, start, goal, penalty=pen_arr, unknown=None, unknown_mult=1.0, allow_diagonal=True, allow_corner_cutting=False, max_expansions=300000)
        allowed_sm = allowed
        if res["reached"] and res["cells"]:
            mr = min(edt_arr[j, i] for i, j in res["cells"]); allowed_sm = allowed & (edt_arr >= mr - 1e-9)
        out = path_metrics(res, F, state_arr, edt_arr, s, allowed_smooth=allowed_sm)
        out["planner"] = "esdf_clearance_astar_new"
        out["options"] = {"robot_radius_m": r_m, "robot_radius_units": round(r_m / s, 4), "robot_radius_cells": round(r_c, 3), "clearance_weight": weight_, "preferred_clearance_cells": round(pref_ if pref_ is not None else r_c + PREF_EXTRA_CELLS, 3), "unknown_allowed": False, "allow_diagonal": True, "allow_corner_cutting": False}
        return out

    def run_v3(state_arr, start, goal, edt_arr):
        allowed = state_arr != 2
        res = base.astar(allowed, start, goal, penalty=None, unknown=(state_arr == 0), unknown_mult=1.5, allow_diagonal=True, allow_corner_cutting=False, max_expansions=300000)
        out = path_metrics(res, F, state_arr, edt_arr, s, allowed_smooth=allowed)
        out["planner"] = "v3_style_occupancy_astar_allow_unknown"
        out["options"] = {"allow_diagonal": True, "allow_unknown": True, "unknown_cost_multiplier": 1.5, "allow_corner_cutting": False, "heuristic_weight": 1.0, "max_expansions": 300000, "smooth_path": True, "inflation_radius_cells": 0}
        return out

    def cell_world(c):
        return [round(float(x), 4) for x in cell_center_world(F, c[0], c[1])]

    def cell_clear(c):
        return round(float(edt[c[1], c[0]] * cell * s), 3)

    # floor patch click target (gravity ground inlier centroid projected to ground)
    floor_c = C[inl].mean(0); floor_g = ground_proj(F, floor_c); floor_cell = cell_of_world(F, floor_g)
    # components: largest passable & second; nearest-to-camera cell within each; farthest target
    order = sorted(range(len(comps_pass)), key=lambda q: -len(comps_pass[q]))
    sub = {}
    for pos in range(min(4, len(order))):
        cc = comps_pass[order[pos]]; allowed_c = np.zeros(state.shape, bool)
        for (x, y) in cc:
            allowed_c[y, x] = True
        cams_d = [math.hypot(x - cam_i0, y - cam_j0) for (x, y) in cc]; k = int(np.argmin(cams_d)); scell = cc[k]
        fc, steps, _ = bfs_far(scell, allowed_c)
        sub[pos] = {"comp_index": pos, "size_cells": len(cc), "area_m2": round(len(cc) * (cell * s) ** 2, 3),
                    "nearest_to_camera_cell": [int(scell[0]), int(scell[1])], "nearest_dist_m": round(cams_d[k] * cell * s, 3),
                    "nearest_clearance_m": cell_clear(scell), "farthest_cell": [int(fc[0]), int(fc[1])], "farthest_clearance_m": cell_clear(fc), "bfs_steps": int(steps),
                    "bbox_cells_i": [int(min(x for x, y in cc)), int(max(x for x, y in cc))], "bbox_cells_j": [int(min(y for x, y in cc)), int(max(y for x, y in cc))]}
    # nearest passable cell overall to camera
    ys, xs = np.where(passable); distc = np.hypot(xs - cam_i0, ys - cam_j0); kk = int(np.argmin(distc)); near_cell = (int(xs[kk]), int(ys[kk])); near_dist_m = float(distc[kk] * cell * s)
    near_comp = next((c for c in comps_pass if near_cell in set(c)), [])

    # micro robot r=0.09 m (<= start clearance 0.113m)
    r_micro = 0.09; rc_micro = (r_micro / s) / cell; pass_micro = free & (edt > rc_micro)
    micro_comp = next((c for c in components(pass_micro) if (cam_i0, cam_j0) in set(c)), [])
    micro_far = None; micro_steps = 0
    if micro_comp:
        allowed_m = np.zeros(state.shape, bool)
        for (x, y) in micro_comp:
            allowed_m[y, x] = True
        micro_far, micro_steps, _ = bfs_far((cam_i0, cam_j0), allowed_m)

    print(f"  sub comps: {[ (p, sub[p]['size_cells'], sub[p]['nearest_dist_m'], sub[p]['nearest_to_camera_cell'], sub[p]['farthest_cell']) for p in sub]}", flush=True)
    print(f"  nearest passable to camera: {near_cell} {near_dist_m}m comp={len(near_comp)}, floor_patch cell={floor_cell} state={int(state[floor_cell[1], floor_cell[0]]) if 0<=floor_cell[0]<cols and 0<=floor_cell[1]<rows else -1}", flush=True)

    scenarios = []

    def add_scen(sid, desc, start, goal, planners=("esdf", "v3"), state_arr=None, edt_arr=None, r_c=None, pen_arr=None, r_m=None, extra=None):
        stt = state if state_arr is None else state_arr; ed = edt if edt_arr is None else edt_arr; rc_ = r_cells if r_c is None else r_c; pn = pen if pen_arr is None else pen_arr; rm = ROBOT_RADIUS_M if r_m is None else r_m
        entry = {"id": sid, "description": desc,
                 "start": {"cell": [int(start[0]), int(start[1])], "world": cell_world(start), "state": int(stt[start[1], start[0]]), "clearance_m": round(float(ed[start[1], start[0]] * cell * s), 3)},
                 "goal": {"cell": [int(goal[0]), int(goal[1])], "world": cell_world(goal), "state": int(stt[goal[1], goal[0]]), "clearance_m": round(float(ed[goal[1], goal[0]] * cell * s), 3)},
                 "planners": {}}
        if extra:
            entry.update(extra)
        for pl in planners:
            if pl == "esdf":
                entry["planners"]["esdf"] = run_esdf(stt, start, goal, ed, rc_, pn, rm)
            else:
                entry["planners"]["v3"] = run_v3(stt, start, goal, ed)
        scenarios.append(entry)
        print(f"  {sid}: " + " ".join(f"{k}={v['status']}({v.get('n_cells')}c,{v.get('path_length_m')}m,clr={v.get('min_clearance_m')},unk={v.get('unknown_fraction')})" for k, v in entry["planners"].items()), flush=True)
        return entry

    cam_cell = (int(cam_i0), int(cam_j0))
    # N1: exact camera start -> nearest safe-subarea entry (strict ESDF must refuse; v3 contrast)
    sub_entry = tuple(sub[0]["nearest_to_camera_cell"]) if 0 in sub else near_cell
    add_scen("N1_camera_start_to_safe_subarea_entry", "real camera start cell -> entry cell of largest strict-passable subarea (nearest cell in comp0 to camera); tests strict safe navigation from the actual camera pose. ESDF refuses because camera-cell clearance 0.113m < 0.30m (camera held above/next to pallet+grating). v3 allow_unknown squeezes through.", cam_cell, sub_entry)
    # N2: safe subarea comp0 route
    if 0 in sub:
        a0 = tuple(sub[0]["nearest_to_camera_cell"]); b0 = tuple(sub[0]["farthest_cell"])
        add_scen("N2_safe_subarea_comp0_route", "largest strict-passable component (r=0.30m): nearest cell to camera -> farthest cell in same component; real ray-carved map; ESDF clearance-aware vs v3", a0, b0)
    # N3: comp1 route
    if 1 in sub:
        a1 = tuple(sub[1]["nearest_to_camera_cell"]); b1 = tuple(sub[1]["farthest_cell"])
        add_scen("N3_safe_subarea_comp1_route", "second strict-passable component (r=0.30m): nearest cell to camera -> farthest cell", a1, b1)
    # N4: camera start -> gravity ground-patch click target (if valid)
    if 0 <= floor_cell[0] < cols and 0 <= floor_cell[1] < rows:
        add_scen("N4_camera_start_to_click_ground_patch", "real camera start -> clicked gravity ground-patch centroid (RANSAC inlier centroid projected to ground) - ground target test; ESDF only if goal passable and start passable", cam_cell, floor_cell)
    # N5: nearest strict passable cell to camera (snap attempt)
    add_scen("N5_nearest_passable_snap_from_camera", "real camera start -> nearest strict-passable cell to camera (snap attempt). Nearest is far (1.42m) and not adjacent; ESDF from raw camera start refuses. Shows snapping is not a valid fix.", cam_cell, near_cell,
             extra={"nearest_passable_cell_dist_m": round(near_dist_m, 3), "nearest_passable_component_cells": len(near_comp)})
    # N6: micro robot r=0.09m from camera start (start passable but trapped)
    if micro_comp and micro_far is not None and micro_far != cam_cell:
        scen_micro = add_scen("N6_micro_robot_r0.09_from_camera", "micro robot r=0.09m (<= camera-cell clearance 0.113m): camera start -> farthest cell in its own passable component; start is passable but component is tiny (pocket)", cam_cell, micro_far, planners=("esdf",), state_arr=state, edt_arr=edt, r_c=rc_micro, pen_arr=1.0 + weight * np.clip(((rc_micro + PREF_EXTRA_CELLS) - edt) / (rc_micro + PREF_EXTRA_CELLS), 0, 1) ** 2, r_m=r_micro,
             extra={"micro_component_cells": len(micro_comp), "micro_bfs_steps": int(micro_steps), "robot_radius_m": r_micro})

    # ---------------- sweeps ----------------
    print("[sweep] robot radius / obstacle hit threshold ...", flush=True)
    radius_sweep = []
    for rm in (0.06, 0.08, 0.10, 0.11, 0.12, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50):
        rc_ = (rm / s) / cell; ps = free & (edt > rc_); cc = components(ps)
        sc = next((c for c in cc if (cam_i0, cam_j0) in set(c)), [])
        ys2, xs2 = np.where(ps); dd = np.hypot(xs2 - cam_i0, ys2 - cam_j0) if len(xs2) else np.array([0.0])
        radius_sweep.append({"robot_radius_m": rm, "robot_radius_cells": round(rc_, 2), "passable_cells": int(ps.sum()), "largest_component_cells": int(max([len(c) for c in cc], default=0)),
                             "start_passable": bool(ps[cam_j0, cam_i0]), "start_component_cells": int(len(sc)), "nearest_passable_dist_m": round(float(dd.min() * cell * s), 2),
                             "top_components": sorted([len(c) for c in cc], reverse=True)[:5]})
    thresh_sweep = []
    for T in (1, 2, 4, 8, 12, 20):
        oc = mesh_occ | (ray_occ_cnt >= T); fr = (ray_free | ground_sup) & ~oc; stt = np.zeros((rows, cols), np.uint8); stt[fr] = 1; stt[oc] = 2
        ed2 = base.edt_2d(oc); rc_ = r_cells; ps = fr & (ed2 > rc_); cc = components(ps)
        thresh_sweep.append({"min_obstacle_hits": T, "free": int((stt == 1).sum()), "occupied": int((stt == 2).sum()), "unknown": int((stt == 0).sum()),
                             "camera_cells_free": int(sum(1 for (i, j) in cam_cells if stt[j, i] == 1)), "start_clearance_m": round(float(ed2[cam_j0, cam_i0] * cell * s), 3),
                             "passable_cells_r0.30": int(ps.sum()), "largest_passable_component_cells": int(max([len(c) for c in cc], default=0)),
                             "start_passable": bool(ps[cam_j0, cam_i0])})
    print("  radius:", [(r["robot_radius_m"], r["start_passable"], r["start_component_cells"], r["largest_component_cells"]) for r in radius_sweep], flush=True)
    print("  thresh:", [(r["min_obstacle_hits"], r["free"], r["occupied"], r["start_clearance_m"], r["largest_passable_component_cells"]) for r in thresh_sweep], flush=True)

    # ---------------- outputs: JSON / CSV / figures / android ----------------
    def wj(path, obj):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(obj, f, indent=2, ensure_ascii=False)

    stamp = datetime.datetime.now().isoformat(timespec="seconds")
    diag = {
        "near_field": "keyframe depth + VO poses ray-carving (553,901 rays, stride 6px, 64 samples/ray, 57 keyframes; vertical-normal gate |n.up|<=0.70; obstacle hits >=8/cell)",
        "camera_surroundings": "keyframe_007 image shows wooden pallet/workbench (lower right) and metal grating (lower left) directly in front of/below the camera; near-field obstacles are real depth observations -> camera ground projection is a cluttered pocket",
        "camera_cells_free_before_raycarve": int(before_cam_free), "camera_cells_free_after_raycarve": int(cam_free_n),
        "camera_start_clearance_m": round(clr_start_m, 3), "camera_start_state": int(state[cam_j0, cam_i0]), "camera_start_passable_r0.30": bool(passable[cam_j0, cam_i0]),
        "missing_unknown_cells": int((state == 0).sum()), "unknown_fraction": round(float((state == 0).mean()), 4),
        "unknown_note": "unknown = no mesh ground/obstacle support, no ray coverage, or below-ground/low-depth rays ignored (n_low rays); never guessed free. Largest unknown area is outside the 57-keyframe ray fan / occluded behind observed surfaces.",
        "safe_subarea_components": [sub[p] for p in sub],
        "nearest_passable_cell_to_camera": {"cell": [int(near_cell[0]), int(near_cell[1])], "dist_m": round(near_dist_m, 3), "clearance_m": round(float(edt[near_cell[1], near_cell[0]] * cell * s), 3), "component_cells": len(near_comp)},
        "micro_robot": {"robot_radius_m": r_micro, "start_passable": bool(pass_micro[cam_j0, cam_i0]), "start_component_cells": len(micro_comp), "bfs_steps_to_farthest": int(micro_steps)},
    }
    grid_doc = {
        "schema": "xunjing.dense_nav.nearfield_grid.v1", "version": "1.0", "generated_at": stamp, "task": "task-41 (C3)",
        "asset": {"xmesh": XMESH, "xmesh_sha256": xsha, "vertices": int(V), "triangles": int(len(I_all)), "units": "VO relative_unit -> metric anchored via EuRoC GT Sim3: 1 unit = 0.15971 m (see anchor)", "gravity_aligned": True, "metric_anchored": True, "metric_anchor_is_gt": True},
        "anchor": anchor, "ground_estimate": ground, "grid": grid_stats,
        "states": {"unknown": 0, "free": 1, "occupied": 2},
        "occupancy": state.reshape(-1).astype(int).tolist(),
        "occupancy_before_raycarving": state_before.reshape(-1).astype(int).tolist(),
        "esdf_cells": [round(float(x), 3) for x in edt.reshape(-1)],
        "esdf_units": [round(float(x * cell), 3) for x in edt.reshape(-1)],
        "esdf_m": [round(float(x * cell * s), 4) for x in edt.reshape(-1)],
        "inflated": infl.reshape(-1).astype(int).tolist(), "passable": passable.reshape(-1).astype(int).tolist(),
        "camera_cells": [[int(i), int(j)] for i, j in cam_cells_u], "camera_start": grid_stats["camera_start"],
        "diagnostics": diag,
        "options": {"cell_units": cell, "cell_m": round(cell * s, 5), "obstacle_band_m": list(OBSTACLE_BAND_M), "ground_band_m": GROUND_BAND_M, "robot_radius_m": ROBOT_RADIUS_M,
                    "clearance_weight": CLEARANCE_WEIGHT, "preferred_extra_cells": PREF_EXTRA_CELLS, "ray_stride_px": RAY_STRIDE, "ray_samples": RAY_N,
                    "normal_upcos_max": RAY_UP_NORMAL_MAX, "min_obstacle_hits": MIN_OBS_HITS},
        "limitations": ["GT used only for gravity orientation & metric scale anchor (49 frames 23..119); no GT used for mapping/planning/eval",
                        "MiDaS aligned depth noisy; vertical-normal gate & hit threshold are heuristics; 2D ray projection can carve over/under low obstacles; not a conservative 3D proof",
                        "Exact camera start not safe for r=0.30m (clearance 0.113m); safe path demo is from a safe subarea cell, not the raw camera pose; camera->subarea strict ESDF refused",
                        "static 2D height-band heuristic; no dynamics/control/3D ESDF; 0.30m robot radius is a chosen design parameter, not from a real robot"],
    }
    wj(os.path.join(OUT, "nearfield_grid.json"), grid_doc)
    paths_doc = {"schema": "xunjing.dense_nav.nearfield_paths.v1", "generated_at": stamp, "anchor": anchor, "grid": {k: grid_stats[k] for k in ("cols", "rows", "cell_units", "cell_m", "origin", "u_axis", "v_axis", "up_axis", "robot_radius_m", "robot_radius_units", "robot_radius_cells", "height_band_m", "ground_band_m")}, "scenarios": scenarios, "sweeps": {"robot_radius": radius_sweep, "min_obstacle_hits": thresh_sweep}, "diagnostics": diag}
    wj(os.path.join(OUT, "paths_nearfield.json"), paths_doc)

    # CSV
    csv_rows = []
    for sc in scenarios:
        for pk, p in sc["planners"].items():
            csv_rows.append({"group": "real_nearfield", "scenario": sc["id"], "planner": pk, "start_cell": sc["start"]["cell"], "goal_cell": sc["goal"]["cell"],
                             "start_state": sc["start"]["state"], "goal_state": sc["goal"]["state"], "start_clearance_m": sc["start"]["clearance_m"], "goal_clearance_m": sc["goal"]["clearance_m"],
                             "reached": p.get("reached"), "status": p.get("status"), "n_cells": p.get("n_cells"), "path_length_m": p.get("path_length_m"), "smoothed_length_m": p.get("smoothed_length_m"),
                             "min_clearance_m": p.get("min_clearance_m"), "min_clearance_cells": p.get("min_clearance_cells"), "unknown_cells_on_path": p.get("unknown_cells_on_path"),
                             "unknown_fraction": p.get("unknown_fraction"), "expanded": p.get("expanded"), "time_ms": p.get("time_ms")})
    for r in radius_sweep:
        csv_rows.append({"group": "radius_sweep", "scenario": "r=" + str(r["robot_radius_m"]), "planner": "esdf_feasibility", "reached": r["start_passable"], "status": "start_passable" if r["start_passable"] else "start_not_passable",
                         "start_clearance_m": round(clr_start_m, 3), "unknown_fraction": None, "expanded": None, "time_ms": None, "n_cells": r["start_component_cells"]})
    for r in thresh_sweep:
        csv_rows.append({"group": "obstacle_hit_threshold_sweep", "scenario": "T=" + str(r["min_obstacle_hits"]), "planner": "occupancy_stats", "reached": r["start_passable"], "status": "start_passable" if r["start_passable"] else "start_not_passable",
                         "start_clearance_m": r["start_clearance_m"], "n_cells": r["largest_passable_component_cells"]})
    fields = []
    for r in csv_rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    with open(os.path.join(ROOT, "metrics_nearfield.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader(); w.writerows(csv_rows)

    # metrics JSON
    metrics = {
        "schema": "xunjing.dense_nav.nearfield_metrics.v1", "generated_at": stamp, "task": "task-41 (C3)",
        "host": {"python": "bundled 3.12 + numpy/Pillow", "wall_seconds": round(time.time() - t_start, 2)},
        "summary": {
            "gravity_up_vo": anchor["up_gravity_vo"], "up_angle_vs_old_camera_prior_deg": anchor["up_angle_deg_gravity_vs_camera_prior"],
            "metric_scale_m_per_unit": s, "scale_anchor": "EuRoC GT Sim3 (49 poses); pos RMS 0.0101m; orientation residual 0.65deg",
            "ground_inlier_area_units2_before_after": [ground["old_camera_prior_comparison"]["inlier_area_units2"], ground["inlier_area_units2"]],
            "camera_height_m_before_after": [ground["old_camera_prior_comparison"]["camera_height_m_if_scaled"], ground["camera_height_m"]],
            "camera_cells_free_before_after": [int(before_cam_free), int(cam_free_n)],
            "free_occ_unknown_after": grid_stats["after_ray_carving"],
            "camera_start_clearance_m": round(clr_start_m, 3), "camera_start_passable": bool(passable[cam_j0, cam_i0]),
            "strict_esdf_from_camera_start": "start_not_passable (clearance 0.113m < robot r=0.30m; camera is held above/next to pallet+grating)",
            "nearest_passable_cell_to_camera": diag["nearest_passable_cell_to_camera"],
            "safe_subarea": {str(p): {"size_cells": sub[p]["size_cells"], "nearest_dist_m": sub[p]["nearest_dist_m"], "nearest_cell": sub[p]["nearest_to_camera_cell"], "farthest_cell": sub[p]["farthest_cell"]} for p in sub},
            "micro_robot_r0.09": diag["micro_robot"],
            "v3_from_camera_to_safe_subarea": {k: scenarios[0]["planners"]["v3"].get(k) for k in ("reached", "status", "path_length_m", "min_clearance_m", "unknown_fraction", "expanded")},
            "safe_subarea_comp0_esdf": {k: scenarios[1]["planners"]["esdf"].get(k) for k in ("reached", "path_length_m", "smoothed_length_m", "min_clearance_m", "unknown_fraction", "expanded")},
            "safe_subarea_comp0_v3": {k: scenarios[1]["planners"]["v3"].get(k) for k in ("reached", "path_length_m", "min_clearance_m", "unknown_fraction", "expanded")},
        },
        "anchor": anchor, "ground_estimate": ground, "grid_stats": grid_stats, "diagnostics": diag,
        "scenarios": scenarios, "sweeps": {"robot_radius": radius_sweep, "min_obstacle_hits": thresh_sweep},
        "comparison_with_old_v4_results": {"old_grid": "camera-prior up (-y), ground d=-2.674, mesh-only: free 47/occ 396/unknown 7171, camera cells free 0/57; strict ESDF R2/R3 goal_not_passable; v3 R2/R3 unknown 93.1%/97.4%",
                                            "new_grid": "gravity up, ray-carved near field: camera cells free 57/57; camera start clearance 0.113m<r -> start_not_passable; safe subarea routes reachable with unknown=0 & clearance>=0.30m",
                                            "note": "different up/ground/grid sizes (94x81 vs 94x89) & bands; old v4 results kept in ../metrics.json; do not mix"},
        "conclusions": [
            "Gravity anchor matters: EuRoC GT orientation shows v4 camera-prior up was 20.63 deg off; gravity up makes the floor a strong plane (inliers 5.95->40.35 units^2) and camera heights 0.65-1.13m match GT 0.65-1.13m. Metric scale 0.15971 m/unit from GT Sim3 (RMS 1.0cm).",
            "Ray-carving from 57 keyframe depth+poses turns camera cells from 0/57 to 57/57 free and builds real near-field free/occupied/unknown (free 23.2%, occ 39.2%, unknown 37.6%): near-field is now observed; no invented free.",
            "BUT the camera is held above/next to a wooden pallet/workbench + metal grating: camera ground cell clearance 0.113m (1.414 cells) < robot radius 0.30m -> strict ESDF from the raw camera start is start_not_passable; micro robot r<=0.11m starts but is confined to an 18-cell pocket. Nearest strict-passable cell for r=0.30m is 1.42m away (not a valid snap).",
            "Honest safe-subarea demo: largest strict-passable component 414 cells; ESDF path 69 cells / 6.555m / min clearance 0.319m / 0 unknown / 333 expanded; v3 same endpoints 64 cells / 6.321m / min clearance 0.113m / 261 expanded. So ESDF works on the real ray-carved map, but from a safe subarea cell - not from the exact camera pose.",
            "v3 allow_unknown from the raw camera start to the safe-subarea entry: 27 cells / 2.639m / min clearance 0.08m / 1 unknown cell (3.7%); it squeezes past the near-field obstacles - unsafe contrast only.",
            "Missing regions: 37.6% unknown (outside ray fan/occluded), plus camera pocket; for safe camera-start navigation a robot would need to be placed on a safe subarea (or more viewpoints / different camera mount / obstacle-free start).",
        ],
        "limitations": ["GT used ONLY for gravity/scale anchor (49 poses, frames 23..119); no GT in mapping/planning/eval; VO has only 57 poses, camera moved 0.42m ground-projected",
                        "MiDaS aligned depth is noisy & per-frame scale unstable (v4); depth normals are finite-difference estimates; obstacle threshold 8 hits & upcos<=0.70 are heuristics; 2D projection can carve through gaps below/above; not conservative 3D proof",
                        "Robot radius 0.30m & height band [0.20,2.0]m are chosen design parameters (not a specific robot); height band blind 0.15-0.20m; no dynamics/control/3D ESDF",
                        "No ray-carving on Isaac/DA V2 GT depth in this timebox; real VO/MiDaS depth only (aligned_vo per-frame RANSAC). Old v4 camera-prior comparison uses same mesh but different up/ground/grid; not directly rankable",
                        "Single run; ms timings approximate; Android not run on device (scene JSON contract checked against SpatialGridView.java only)"],
    }
    wj(os.path.join(ROOT, "metrics_nearfield.json"), metrics)

    # ---------------- figures ----------------
    print("[out] figures & android ...", flush=True)
    S = 7
    # markers & paths
    markers = [(cam_cell, (40, 130, 255), "CAM"), (tuple(sub[0]["nearest_to_camera_cell"]), (80, 255, 160), "S0"), (tuple(sub[0]["farthest_cell"]), (235, 60, 220), "G0")]
    if 1 in sub:
        markers.append((tuple(sub[1]["nearest_to_camera_cell"]), (255, 240, 120), "S1")); markers.append((tuple(sub[1]["farthest_cell"]), (255, 200, 60), "G1"))
    path_over = []
    for sc, cols_ in [(scenarios[1], (0, 230, 255)), (scenarios[2] if len(scenarios) > 2 else None, (80, 255, 160))]:
        if sc and sc["planners"].get("esdf", {}).get("cells"):
            path_over.append({"cells": sc["planners"]["esdf"]["cells"], "color": cols_, "width": 3})
    for sc in scenarios:
        if sc["id"].startswith("N1") and sc["planners"].get("v3", {}).get("cells"):
            path_over.append({"cells": sc["planners"]["v3"]["cells"], "color": (255, 140, 40), "width": 2})
    traj_cells = [[int(i), int(j)] for i, j in cam_cells_u]
    p_occ = base.render_panel(base.pal_occ(state, infl), S,
                              "Near-field ray-carved occupancy (gravity+metric anchored; 0.30m robot)",
                              f"grid {cols}x{rows}, cell {cell*s*100:.1f}cm | unknown/free/occupied/inflated | camera cells free 57/57 (was 0/57)",
                              paths=path_over, markers=markers,
                              legend=[("swatch", base.UNKNOWN, "unknown"), ("swatch", base.FREE, "free"), ("swatch", base.OCC, "occupied"), ("swatch", base.INFL, "inflated<=r"),
                                      ("line", (0, 230, 255), "ESDF comp0 S0-G0"), ("line", (80, 255, 160), "ESDF comp1 S1-G1"), ("line", (255, 140, 40), "v3 CAM->S0 (unsafe)")])
    p_esdf = base.render_panel(base.pal_esdf(edt, state, cell, 2.2 / s), S,
                               "ESDF (metres): red->yellow->blue 0..2.2m; unknown dark, occupied black",
                               f"r=0.30m ({r_cells:.2f} cells); strict ESDF camera start: start_not_passable (clearance {clr_start_m:.2f}m); safe subarea routes below",
                               paths=path_over, markers=markers,
                               legend=[("swatch", base.UNKNOWN, "unknown"), ("swatch", (8, 8, 8), "occupied"), ("swatch", (120, 20, 24), "ESDF~0"), ("swatch", (244, 165, 42), "~1"), ("swatch", (40, 150, 210), ">=2.2m"),
                                       ("line", (0, 230, 255), "ESDF comp0 S0-G0"), ("line", (80, 255, 160), "ESDF comp1 S1-G1"), ("line", (255, 140, 40), "v3 CAM->S0 unsafe")])
    base.compose([p_occ, p_esdf]).save(os.path.join(OUT, "occupancy_esdf.png"))

    # near-field reconstruction before/after
    S2 = 7
    m0 = [(cam_cell, (40, 130, 255), "CAM")]
    p_before = base.render_panel(base.pal_occ(state_before, ground_sup & ~mesh_occ & (edt_before <= r_cells)), S2,
                                 "BEFORE ray-carving: mesh + gravity only (camera cells unknown 0/57)",
                                 f"free {int((state_before==1).sum())} / occ {int((state_before==2).sum())} / unknown {int((state_before==0).sum())} | ground support {int(ground_sup.sum())} cells",
                                 paths=[], markers=m0, legend=[("swatch", base.UNKNOWN, "unknown"), ("swatch", base.FREE, "free (ground only)"), ("swatch", base.OCC, "occupied"), ("swatch", base.INFL, "inflated")])
    p_after = base.render_panel(base.pal_occ(state, infl), S2,
                                 "AFTER ray-carving: near-field free space observed (camera cells free 57/57)",
                                 f"free {int((state==1).sum())} / occ {int((state==2).sum())} / unknown {int((state==0).sum())} | 553,901 rays, 57 keyframes | obstacles from depth normals + mesh",
                                 paths=[], markers=m0 + [(tuple(sub[0]["nearest_to_camera_cell"]), (80, 255, 160), "S0"), (tuple(sub[0]["farthest_cell"]), (235, 60, 220), "G0")],
                                 legend=[("swatch", base.UNKNOWN, "unknown"), ("swatch", base.FREE, "free (ray-carved+ground)"), ("swatch", base.OCC, "occupied"), ("swatch", base.INFL, "inflated<=r")])
    base.compose([p_before, p_after]).save(os.path.join(OUT, "nearfield_reconstruction.png"))

    # Android PNG previews
    Image.fromarray(base.pal_occ(state, infl)).resize((cols * 8, rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "nearfield_occupancy.png"))
    Image.fromarray(base.pal_esdf(edt, state, cell, 2.2 / s)).resize((cols * 8, rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "nearfield_esdf.png"))
    ov = base.pal_esdf(edt, state, cell, 2.2 / s).copy()
    if scenarios[1]["planners"].get("esdf", {}).get("cells"):
        for (i, j) in scenarios[1]["planners"]["esdf"]["cells"]:
            if 0 <= i < cols and 0 <= j < rows:
                ov[j, i] = (0, 230, 255)
    for (ci_, cj_, col_) in ((cam_cell[0], cam_cell[1], (40, 130, 255)), (sub[0]["nearest_to_camera_cell"][0], sub[0]["nearest_to_camera_cell"][1], (80, 255, 160)), (sub[0]["farthest_cell"][0], sub[0]["farthest_cell"][1], (235, 60, 220))):
        for dj in (-1, 0, 1):
            for di in (-1, 0, 1):
                if 0 <= ci_ + di < cols and 0 <= cj_ + dj < rows:
                    ov[cj_ + dj, ci_ + di] = col_
    Image.fromarray(ov).resize((cols * 8, rows * 8), Image.NEAREST).save(os.path.join(OUT_ANDROID, "nearfield_overlay.png"))

    # ---------------- Android data ----------------
    def scene_from(state_arr, start_cell, goal_cell, path, planner, note, reached=True):
        cp = {"reached": bool(reached), "goal_cell": [int(goal_cell[0]), int(goal_cell[1])], "planner": planner, "note": note}
        if reached:
            cp.update({"path_cells": path["cells"], "path_length_m": path.get("path_length_m"), "min_clearance_m": path.get("min_clearance_m"), "unknown_fraction": path.get("unknown_fraction")})
        return {"schema": "xunjing.dense_nav.nearfield_scene.v1", "note": note,
                "navigation": {"grid": {"cols": cols, "rows": rows, "occupancy": state_arr.reshape(-1).astype(int).tolist(),
                                        "origin_world": [round(float(x), 5) for x in F["origin"]], "u": [round(float(x), 6) for x in F["u"]], "v": [round(float(x), 6) for x in F["v"]],
                                        "cell_units": cell, "cell_m": round(cell * s, 5), "relative_fallback": True, "metric": False, "metric_anchored": True, "scale_m_per_unit": s,
                                        "cell_units_note": "SpatialGridView uses cell_units as VO grid units (0.5); for metres use cell_m or scale_m_per_unit (GT anchored). relative_fallback=true so old view does not mislabel 0.5 as metres.",
                                        "up": [round(float(x), 6) for x in up], "gravity_aligned": True, "states": {"unknown": 0, "free": 1, "occupied": 2},
                                        "height_band_m": list(OBSTACLE_BAND_M), "ground_band_m": GROUND_BAND_M},
                               "start_cell": [int(start_cell[0]), int(start_cell[1])], "current_path": cp},
                "trajectory": [{"twc": [round(float(x), 5) for x in p]} for p in twc], "objects": []}

    # primary scene: safe subarea route (ESDF, reached) - note camera start separately
    sc_comp0 = scenarios[1]
    wj(os.path.join(OUT_ANDROID, "nearfield_scene_safe_subarea.json"),
       scene_from(state, sc_comp0["start"]["cell"], sc_comp0["goal"]["cell"], sc_comp0["planners"]["esdf"], "esdf", "SAFE demo (not camera start): largest strict-passable ray-carved subarea; ESDF 6.555m, min clearance 0.319m, 0 unknown. Camera raw start is start_not_passable (clearance 0.113m < r=0.30m).", True))
    # camera start refused scene
    wj(os.path.join(OUT_ANDROID, "nearfield_scene_camera_start_refused.json"),
       scene_from(state, cam_cell, tuple(sub[0]["nearest_to_camera_cell"]), None, "esdf", "Camera raw start: strict ESDF refuses (start_not_passable; clearance 0.113m < robot radius 0.30m; camera held above pallet/grating). Shows honest refused state.", False))
    # camera start v3 unsafe scene
    if scenarios[0]["planners"].get("v3", {}).get("reached"):
        wj(os.path.join(OUT_ANDROID, "nearfield_scene_camera_v3_unsafe.json"),
           scene_from(state, cam_cell, tuple(sub[0]["nearest_to_camera_cell"]), scenarios[0]["planners"]["v3"], "v3_unknown_allowed", "UNSAFE comparison only: v3 allow_unknown from raw camera start -> safe-subarea entry: 2.639m, min clearance 0.08m, 1 unknown cell (3.7%). Do NOT use as safe path.", True))

    esdf_doc = {
        "schema": "xunjing.dense_nav.nearfield_esdf.v1", "version": 1, "generated_at": stamp,
        "note": "task-41 C3: gravity+metric anchored, near-field ray-carved 2D occupancy/ESDF. Metric anchored from EuRoC GT Sim3 (1 unit = 0.15971m); GT only for anchor. Exact camera start is NOT safe for r=0.30m (clearance 0.113m) - see camera_start; safe routes start from safe subarea cells.",
        "grid": {"cols": cols, "rows": rows, "cell_units": cell, "cell_m": round(cell * s, 5), "metric_anchored": True, "scale_m_per_unit": s,
                 "origin": [round(float(x), 5) for x in F["origin"]], "u": [round(float(x), 6) for x in F["u"]], "v": [round(float(x), 6) for x in F["v"]],
                 "up": [round(float(x), 6) for x in up], "gravity_aligned": True,
                 "world_to_cell": "s=(p-origin).u; t=(p-origin).v; i=floor(s/cell); j=floor(t/cell)  [p in VO world units]", "cell_to_world": "p = origin + (i+0.5)*cell*u + (j+0.5)*cell*v (ground plane, h=0)",
                 "height": "h = (p-origin).up in VO units; metres = h*scale_m_per_unit; ground at h=0",
                 "height_band_m": list(OBSTACLE_BAND_M), "ground_band_m": GROUND_BAND_M, "robot_radius_m": ROBOT_RADIUS_M, "robot_radius_cells": round(r_cells, 3)},
        "anchor": anchor, "ground_estimate": ground, "states": {"unknown": 0, "free": 1, "occupied": 2},
        "encoding": {"occupancy": "uint8 row-major 0=unknown,1=free,2=occupied (after ray-carving)", "occupancy_before_raycarving": "mesh+gravity only (for comparison)",
                     "esdf_cells": "float row-major exact EDT in cells to nearest occupied cell centre", "esdf_units": "= esdf_cells*cell_units (VO units)", "esdf_m": "= esdf_cells*cell_m (metres)",
                     "inflated": "uint8 free & edt<=robot_radius_cells", "passable": "uint8 free & edt>robot_radius_cells (strict ESDF planner passability)"},
        "occupancy": state.reshape(-1).astype(int).tolist(), "occupancy_before_raycarving": state_before.reshape(-1).astype(int).tolist(),
        "esdf_cells": [round(float(x), 3) for x in edt.reshape(-1)], "esdf_units": [round(float(x * cell), 3) for x in edt.reshape(-1)], "esdf_m": [round(float(x * cell * s), 4) for x in edt.reshape(-1)],
        "inflated": infl.reshape(-1).astype(int).tolist(), "passable": passable.reshape(-1).astype(int).tolist(),
        "camera_cells": [[int(i), int(j)] for i, j in cam_cells_u], "camera_start": grid_stats["camera_start"],
        "safe_subareas": [sub[p] for p in sub], "nearest_passable_cell_to_camera": diag["nearest_passable_cell_to_camera"],
        "paths_summary": [{"id": sc["id"], "description": sc["description"], "start": sc["start"], "goal": sc["goal"],
                           "planners": {k: {kk: v.get(kk) for kk in ("reached", "status", "n_cells", "path_length_m", "smoothed_length_m", "min_clearance_m", "min_clearance_cells", "unknown_cells_on_path", "unknown_fraction", "expanded", "time_ms")} for k, v in sc["planners"].items()}} for sc in scenarios],
        "diagnostics": diag,
    }
    wj(os.path.join(OUT_ANDROID, "nearfield_esdf.json"), esdf_doc)
    open(os.path.join(OUT_ANDROID, "nearfield_occupancy_u8.bin"), "wb").write(state.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "nearfield_occupancy_before_u8.bin"), "wb").write(state_before.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "nearfield_esdf_cells_f32.bin"), "wb").write(edt.astype("<f4").tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "nearfield_esdf_m_f32.bin"), "wb").write((edt * cell * s).astype("<f4").tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "nearfield_passable_u8.bin"), "wb").write(passable.astype(np.uint8).tobytes(order="C"))
    open(os.path.join(OUT_ANDROID, "nearfield_inflated_u8.bin"), "wb").write(infl.astype(np.uint8).tobytes(order="C"))
    print(f"[done] wall={time.time()-t_start:.1f}s", flush=True)


if __name__ == "__main__":
    main()
