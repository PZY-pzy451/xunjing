#!/usr/bin/env python3
"""task-49: offline loop-closure pipeline for mono_vo 2.2 loop DB (EuRoC 600).

Pipeline (NO GT used for detection/verification/optimization; GT only for final evaluation):
 1) Read loop_db.bin ("MOEV2LOP" v1: ORB kps/desc + 3D landmarks + T_wc + segment_id + frame_idx)
    recorded by mono_vo_cli --loop-closure 1 (persistent across auto-resets), plus the baseline
    trajectory_tum.txt / frames.csv.
 2) Candidate filtering (deployment rules, no GT):
      - same segment: frame gap >= 70, VO path length > 3.5 x median step, local motion not static;
      - different segments: temporal gap >= 8, both keyframes locally moving (drops static tail).
 3) Geometric verification: ORB kNN ratio 0.75 + crossCheck fallback; old 3D -> query 2D
    PnP-RANSAC (4 px) + LM; accept if inliers >= 18, inlier ratio >= 0.35, inlier RMS <= 2.5 px.
    NMS: best candidate per (query keyframe, old segment).
 4) Cross-segment Sim3: from verified loop pairs collect (query camera centre in its own world,
    PnP camera centre in old world); rotation-consistency cluster (< 8 deg), Umeyama Sim3 with
    residual gating; align all segments (with >=3 pairs) to segment 0.
 5) Pose graph: nodes = tracked keyframes; odometry edges (consecutive keyframes same segment,
    relative SE3 from VO in common world) + loop unary constraints (PnP pose in common world,
    Huber robust); 6-DoF right-perturbation Gauss-Newton with numeric Jacobians; gauge = first
    node.  Corrections propagated to all frames by left-correction of the nearest keyframe.
 6) Evaluation (GT only here): before/after whole Sim3 ATE/RPE1s/rotOA, per original segment
    Sim3 ATE, accepted-loop GT truth (true loop = GT dist < 0.8 m & rot < 20 deg; strict <0.3m/10deg).
"""
import argparse
import csv
import json
import os
import struct
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402


# ----------------------------- loop DB parser -----------------------------
def parse_loop_db(path):
    with open(path, "rb") as f:
        data = f.read()
    off = 0

    def take(n):
        nonlocal off
        v = data[off:off + n]
        off += n
        return v

    magic = take(8)
    assert magic == b"MOEV2LOP", f"bad magic {magic!r}"
    ver, n = struct.unpack("<ii", take(8))
    assert ver == 1
    kfs = []
    for _ in range(n):
        fi, seg = struct.unpack("<ii", take(8))
        R = np.array(struct.unpack("<9d", take(72)), dtype=float).reshape(3, 3)
        t = np.array(struct.unpack("<3d", take(24)), dtype=float)
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t
        (nk,) = struct.unpack("<i", take(4))
        kps = np.zeros((nk, 2), dtype=np.float32)
        for k in range(nk):
            x, y, sz, ang, resp, octv, cls = struct.unpack("<fffffii", take(28))
            kps[k] = (x, y)
        pts = np.zeros((nk, 3), dtype=float)
        lm = np.full(nk, -1, dtype=int)
        for k in range(nk):
            x, y, z, lid = struct.unpack("<dddi", take(28))
            pts[k] = (x, y, z)
            lm[k] = lid
        desc = np.frombuffer(take(nk * 32), dtype=np.uint8).reshape(nk, 32).copy() if nk else np.zeros((0, 32), np.uint8)
        kfs.append({"frame": fi, "seg": seg, "T": T, "kps": kps, "pts": pts, "lm": lm, "desc": desc})
    return kfs


# ----------------------------- SE3 helpers -----------------------------
def invT(T):
    R = T[:3, :3]
    t = T[:3, 3]
    O = np.eye(4)
    O[:3, :3] = R.T
    O[:3, 3] = -R.T @ t
    return O


def pose_exp(d):
    R = cv2.Rodrigues(np.asarray(d[:3], dtype=float))[0]
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = d[3:]
    return T


def so3_log(R):
    w, _ = cv2.Rodrigues(np.asarray(R, dtype=float))
    return w.reshape(3)


def res_unary(T_meas, T_node):
    E = invT(T_meas) @ T_node
    return np.concatenate([so3_log(E[:3, :3]), E[:3, 3]])


def res_odom(T_meas, Ti, Tj):
    E = invT(T_meas) @ invT(Ti) @ Tj
    return np.concatenate([so3_log(E[:3, :3]), E[:3, 3]])


def sim3_compose(S, T):
    s, R_s, t_s = S
    O = np.eye(4)
    O[:3, :3] = R_s @ T[:3, :3]
    O[:3, 3] = s * (R_s @ T[:3, 3]) + t_s
    return O


def huber(norm, delta):
    if norm <= delta:
        return 1.0, 0.5 * norm * norm
    return delta / max(norm, 1e-12), delta * (norm - 0.5 * delta)


# ----------------------------- main -----------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--loop-db", default=os.path.join(ROOT, "results_loopclosure", "euroc_600_loopdb", "loop_db.bin"))
    ap.add_argument("--baseline-dir", default=os.path.join(ROOT, "results_loopclosure", "euroc_600_loopdb"))
    ap.add_argument("--out-dir", default=os.path.join(ROOT, "results_loopclosure", "euroc_600_loopclosed"))
    ap.add_argument("--euroc", default=os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0"))
    ap.add_argument("--no-optimize", action="store_true", help="debug: verify loops & Sim3 but skip pose graph")
    ap.add_argument("--json-out", default=os.path.join(ROOT, "results_loopclosure", "loopclosure_euroc600.json"))
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    cv2.setRNGSeed(12345)
    with open(os.path.join(args.baseline_dir, "calib_used.json")) as f:
        calib = json.load(f)
    K = np.array(calib["geometry_K"], dtype=float).reshape(3, 3)

    # ---- load baseline trajectory / frame metadata ----
    rows = list(csv.DictReader(open(os.path.join(args.baseline_dir, "frames.csv"))))
    nproc = len(rows)
    t_est, p_est, R_est = ev.load_est(os.path.join(args.baseline_dir, "trajectory_tum.txt"))
    frame_t = [float(r["t"]) for r in rows]
    frame_seg = [int(r["segment_id"]) for r in rows]
    frame_state = [r["state"] for r in rows]
    # match TUM poses to frames rows (pose_valid rows) in time order
    valid_rows = [i for i, r in enumerate(rows) if r["pose_valid"] == "1"]
    assert len(valid_rows) == len(t_est), (len(valid_rows), len(t_est))
    for k, i in enumerate(valid_rows):
        assert abs(frame_t[i] - t_est[k]) < 2e-3, (k, frame_t[i], t_est[k])
    frame_pose = {i: (t_est[k], p_est[k], R_est[k]) for k, i in enumerate(valid_rows)}
    seg_frames = {}
    for i in valid_rows:
        seg_frames.setdefault(frame_seg[i], []).append(i)
    for s in seg_frames:
        seg_frames[s].sort()
    median_step = {}
    for s, fl in seg_frames.items():
        ds = [np.linalg.norm(frame_pose[fl[k + 1]][1] - frame_pose[fl[k]][1]) for k in range(len(fl) - 1)]
        median_step[s] = float(np.median(ds)) if ds else 1.0
    print("segments:", {s: len(fl) for s, fl in seg_frames.items()}, "median_step:", {s: round(v, 3) for s, v in median_step.items()})

    # ---- load loop DB; keep tracked keyframes only ----
    kfs_all = parse_loop_db(args.loop_db)
    kfs = []
    for k in kfs_all:
        fi = k["frame"]
        if fi not in frame_pose:
            continue  # init-reference keyframes have no tracked VO pose; skip for loops/graph
        # pose in DB must equal VO pose at that frame (sanity)
        tk, pk, Rk = frame_pose[fi]
        k["t"] = tk
        k["seg"] = frame_seg[fi]
        kfs.append(k)
    kfs.sort(key=lambda x: x["frame"])
    N = len(kfs)
    print("loop_db kfs total:", len(kfs_all), "tracked:", N)

    # ---- per-keyframe local motion (deployment static detection) ----
    for k in kfs:
        seg = k["seg"]
        fi = k["frame"]
        fl = seg_frames[seg]
        local = 0.0
        for f in fl:
            if abs(f - fi) <= 6:
                local = max(local, float(np.linalg.norm(frame_pose[f][1] - k["T"][:3, 3])))
        k["local_motion"] = local
        k["moving"] = local > 2.0 * median_step[seg]
        k["nmapped"] = int(np.sum(k["lm"] >= 0))

    # ---- candidate filtering (no GT) ----
    def path_len(seg, f0, f1):
        fl = [f for f in seg_frames[seg] if f0 <= f <= f1]
        return float(sum(np.linalg.norm(frame_pose[fl[i + 1]][1] - frame_pose[fl[i]][1]) for i in range(len(fl) - 1)))

    pairs = []
    for ia in range(N):
        a = kfs[ia]
        for ib in range(ia + 1, N):
            b = kfs[ib]
            gap = b["frame"] - a["frame"]
            if a["seg"] == b["seg"]:
                if gap < 70:
                    continue
                if not (a["moving"] or b["moving"]):
                    continue
                pl = path_len(a["seg"], a["frame"], b["frame"])
                if pl < 3.5 * median_step[a["seg"]]:
                    continue
                if np.linalg.norm(a["T"][:3, 3] - b["T"][:3, 3]) < 1.5 * median_step[a["seg"]]:
                    continue
                kind = "same_seg"
            else:
                if gap < 8:
                    continue
                if not (a["moving"] and b["moving"]):
                    continue
                kind = "cross_seg"
            if a["nmapped"] < 25:
                continue
            pairs.append((ia, ib, kind))
    print("candidate pairs after deployment filters:", len(pairs))

    # ---- geometric verification (ORB match + PnP RANSAC) ----
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, False)
    bfc = cv2.BFMatcher(cv2.NORM_HAMMING, True)
    verified = []
    for ia, ib, kind in pairs:
        old = kfs[ia]
        q = kfs[ib]
        md = old["lm"] >= 0
        if int(md.sum()) < 25 or len(q["desc"]) < 40:
            continue
        knn = bf.knnMatch(q["desc"], old["desc"], k=2)
        good = [m[0] for m in knn if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
        corr = []
        seen_old = set()
        for m in good:
            oi = m.trainIdx
            if not md[oi] or oi in seen_old:
                continue
            seen_old.add(oi)
            corr.append((oi, m.queryIdx))
        if len(corr) < 20:
            # fallback crossCheck
            mm = bfc.match(q["desc"], old["desc"])
            corr = []
            seen_old = set()
            for m in mm:
                oi = m.trainIdx
                if m.distance > 64 or not md[oi] or oi in seen_old:
                    continue
                seen_old.add(oi)
                corr.append((oi, m.queryIdx))
        if len(corr) < 18:
            continue
        obj = np.array([old["pts"][oi] for oi, _ in corr], dtype=float).reshape(-1, 3)
        img = np.array([q["kps"][qi] for _, qi in corr], dtype=float).reshape(-1, 2)
        try:
            ok, rvec, tvec, inl = cv2.solvePnPRansac(
                obj, img, K, None, iterationsCount=400, reprojectionError=4.0,
                confidence=0.999, flags=cv2.SOLVEPNP_ITERATIVE)
        except cv2.error:
            continue
        if not ok or inl is None or len(inl) < 18:
            continue
        inl = inl.reshape(-1)
        try:
            rvec, tvec = cv2.solvePnPRefineLM(obj[inl], img[inl], K, None, rvec, tvec)
            proj, _ = cv2.projectPoints(obj[inl], rvec, tvec, K, None)
        except cv2.error:
            continue
        err = np.linalg.norm(proj.reshape(-1, 2) - img[inl], axis=1)
        rms = float(np.sqrt(np.mean(err ** 2)))
        ratio = len(inl) / float(len(corr))
        if rms > 2.5 or ratio < 0.35 or len(inl) < 18:
            continue
        Rwc = cv2.Rodrigues(rvec)[0].T
        twc = -Rwc @ tvec.reshape(3)
        verified.append({
            "old_frame": old["frame"], "new_frame": q["frame"], "old_seg": old["seg"], "new_seg": q["seg"],
            "kind": kind, "matches": len(corr), "inliers": int(len(inl)), "inlier_ratio": round(ratio, 3),
            "rms_px": round(rms, 3),
            "_T_pnp": np.block([[Rwc, twc.reshape(3, 1)], [np.zeros((1, 3)), np.ones((1, 1))]]),
            "_old": old, "_q": q,
        })
    print("verified pairs (all):", len(verified))

    # ---- NMS: best per (query keyframe, old segment) ----
    best = {}
    for v in verified:
        key = (v["new_frame"], v["old_seg"])
        if key not in best or (v["inliers"], -v["rms_px"]) > (best[key]["inliers"], -best[key]["rms_px"]):
            best[key] = v
    loops = sorted(best.values(), key=lambda v: (v["new_frame"], v["old_seg"]))
    print("loops after NMS:", len(loops))
    for v in loops:
        print("  loop %3d(seg%d) -> %3d(seg%d) %-8s match=%3d inl=%3d ratio=%.2f rms=%.2fpx" % (
            v["old_frame"], v["old_seg"], v["new_frame"], v["new_seg"], v["kind"],
            v["matches"], v["inliers"], v["inlier_ratio"], v["rms_px"]))

    # ---- GT truth (evaluation only; never used for filtering) ----
    gt_t, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", args.euroc)
    gt_p = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    gt_R = R_body @ R_BS[None, :, :]

    def gt_at(t):
        j = int(abs(gt_t - t).argmin())
        return gt_p[j], gt_R[j]

    def loop_truth(v):
        pa, Ra = gt_at(v["_old"]["t"])
        pb, Rb = gt_at(v["_q"]["t"])
        d = float(np.linalg.norm(pa - pb))
        rot = float(ev.rot_angle_deg(Ra.T @ Rb))
        return {"gt_dist_m": round(d, 3), "gt_rot_deg": round(rot, 2),
                "true_loop": bool(d < 0.8 and rot < 20.0), "strict_loop": bool(d < 0.3 and rot < 10.0)}
    for v in loops:
        v.update(loop_truth(v))
    n_true = sum(1 for v in loops if v["true_loop"])
    n_strict = sum(1 for v in loops if v["strict_loop"])
    print("accepted loops GT truth: true(<0.8m,<20deg)=%d strict(<0.3m,<10deg)=%d false=%d" % (
        n_true, n_strict, len(loops) - n_true))

    # ---- Sim3 alignment of segments to ref segment 0 via verified loops ----
    seg_pairs = {}
    for v in loops:
        seg_pairs.setdefault((v["old_seg"], v["new_seg"]), []).append(v)

    def fit_sim3(vs, tag=""):
        src = np.array([v["_q"]["T"][:3, 3] for v in vs])
        dst = np.array([v["_T_pnp"][:3, 3] for v in vs])
        # rotation consistency cluster: R_old_new = R_pnp * R_cur^T
        Rs = [v["_T_pnp"][:3, :3] @ v["_q"]["T"][:3, :3].T for v in vs]
        keep = list(range(len(vs)))
        if len(vs) >= 3:
            best_keep = keep
            for i in range(len(vs)):
                cand = [j for j in range(len(vs)) if ev.rot_angle_deg(Rs[i].T @ Rs[j]) < 8.0]
                if len(cand) > len(best_keep):
                    best_keep = cand
            keep = best_keep
        src = src[keep]
        dst = dst[keep]
        if len(src) < 3:
            print("  fit", tag, "n=", len(vs), "rotkeep=", len(keep), "-> <3 after rotation cluster")
            return None
        R, t, s = ev.umeyama(src, dst, True)
        # residual gating (no GT): residual relative to spread
        err = np.linalg.norm(s * (R @ src.T).T + t - dst, axis=1)
        spread = float(np.median(np.linalg.norm(dst - dst.mean(axis=0), axis=1)))
        # PnP poses in the old (drifted) map scatter by ~0.2-0.4 old-world units; gate at 35% of
        # the loop-pair spatial spread (deployment rule; no GT). Rotation clustering + PnP +
        # inlier/RMS checks provide the primary false-positive rejection.
        thr = max(0.35 * spread, 0.15)
        keep2 = np.where(err <= thr)[0]
        print("  fit", tag, "n=%d rotkeep=%d spread=%.3f thr=%.3f errs=%s keep2=%d" % (
            len(vs), len(keep), spread, thr, np.round(err, 3).tolist(), len(keep2)))
        if len(keep2) < 3:
            return None
        R, t, s = ev.umeyama(src[keep2], dst[keep2], True)
        err2 = np.linalg.norm(s * (R @ src[keep2].T).T + t - dst[keep2], axis=1)
        return {"sim3": (float(s), R, t), "idx": [keep[i] for i in keep2], "resid": err2.tolist(),
                "spread": spread, "thr": thr, "n": int(len(keep2))}

    # align segments to reference 0 (BFS using (old,new) loop groups; old world is parent)
    align = {0: (1.0, np.eye(3), np.zeros(3))}
    sim3_info = {}
    changed = True
    while changed:
        changed = False
        for (so, sn), vs in seg_pairs.items():
            if so in align and sn not in align and so != sn:
                fit = fit_sim3(vs, f"{so}->{sn}")
                if fit is not None:
                    s, R, t = fit["sim3"]
                    if np.linalg.det(R) < 0.5 or not np.isfinite(s) or s <= 0:
                        continue
                    # compose seg->ref: for old segment so, its world -> ref is S_so; PnP pose is in so world.
                    # fit maps new (sn) world -> so world. so world -> ref: S_so.
                    s_so, R_so, t_so = align[so]
                    # p_ref = s_so R_so p_so + t_so ; p_so = s R p_sn + t
                    s_new = s_so * s
                    R_new = R_so @ R
                    t_new = s_so * (R_so @ t) + t_so
                    align[sn] = (float(s_new), R_new, t_new)
                    sim3_info[f"{sn}->{so}"] = {"fit": {"scale": float(s), "R": R.tolist(), "t": t.tolist()},
                                                "n_pairs": fit["n"], "resid_rms": float(np.sqrt(np.mean(np.square(fit["resid"])))),
                                                "spread": fit["spread"], "thr": fit["thr"], "parent": so}
                    changed = True
            elif sn in align and so not in align and so != sn:
                # loops connect query segment sn (already aligned) to old segment so: invert the fitted
                # mapping new(sn)->old(so) to align so to the reference too.
                fit = fit_sim3(vs, f"{so}->{sn}")
                if fit is None:
                    continue
                s, R, t = fit["sim3"]
                if np.linalg.det(R) < 0.5 or not np.isfinite(s) or s <= 0:
                    continue
                s_sn, R_sn, t_sn = align[sn]
                s_old = s_sn / s
                R_old = R_sn @ R.T
                t_old = t_sn - s_old * (R_old @ t)
                align[so] = (float(s_old), R_old, t_old)
                sim3_info[f"{so}->{sn}_inverted"] = {"fit": {"scale": float(s), "R": R.tolist(), "t": t.tolist()},
                                                      "n_pairs": fit["n"], "resid_rms": float(np.sqrt(np.mean(np.square(fit["resid"])))),
                                                      "spread": fit["spread"], "thr": fit["thr"], "parent": sn}
                changed = True
    print("segment alignments to ref 0:", {k: round(v[0], 4) for k, v in align.items()})

    # ---- build pose graph nodes ----
    node_of_kf = {id(k): i for i, k in enumerate(kfs)}
    init = []
    for k in kfs:
        s, R, t = align.get(k["seg"], (1.0, np.eye(3), np.zeros(3)))
        init.append(sim3_compose((s, R, t), k["T"]))
    T0 = [T.copy() for T in init]

    # odometry edges: consecutive keyframes in same segment
    odom_edges = []
    for s in sorted(set(k["seg"] for k in kfs)):
        seq = [i for i, k in enumerate(kfs) if k["seg"] == s]
        for a, b in zip(seq[:-1], seq[1:]):
            gap = kfs[b]["frame"] - kfs[a]["frame"]
            if gap > 36:
                continue
            T_meas = invT(T0[a]) @ T0[b]
            odom_edges.append({"i": a, "j": b, "meas": T_meas, "gap": gap})

    # loop unary constraints (in common ref world)
    loop_edges = []
    for v in loops:
        sn = v["new_seg"]
        if sn not in align:
            continue
        s_n, R_n, t_n = align[sn]
        # PnP pose is in old segment world (so); map old world -> ref using align[old_seg] (if old seg == new seg, same transform)
        so = v["old_seg"]
        s_o, R_o, t_o = align.get(so, (1.0, np.eye(3), np.zeros(3)))
        T_pnp = v["_T_pnp"]
        T_meas_ref = np.eye(4)
        T_meas_ref[:3, :3] = R_o @ T_pnp[:3, :3]
        T_meas_ref[:3, 3] = s_o * (R_o @ T_pnp[:3, 3]) + t_o
        # For same-segment loops, so == sn: align[sn] == align[so]; PnP pose is already in that segment world, so using align[so] is correct.
        bi = node_of_kf[id(v["_q"])]
        loop_edges.append({"node": bi, "meas": T_meas_ref, "inliers": v["inliers"], "old_frame": v["old_frame"],
                           "new_frame": v["new_frame"], "old_seg": so, "new_seg": sn})
    print("pose graph: nodes=%d odom_edges=%d loop_edges=%d" % (N, len(odom_edges), len(loop_edges)))

    # ---- Gauss-Newton pose graph (numeric Jacobians, Huber IRLS) ----
    def total_cost(Ts):
        c = 0.0
        for e in odom_edges:
            r = res_odom(e["meas"], Ts[e["i"]], Ts[e["j"]])
            n = float(np.linalg.norm(r))
            c += 0.5 * n * n if n <= 0.25 else 0.25 * (n - 0.125)
        for e in loop_edges:
            r = res_unary(e["meas"], Ts[e["node"]])
            n = float(np.linalg.norm(r))
            c += (min(2.0, e["inliers"] / 30.0)) * (0.5 * n * n if n <= 0.25 else 0.25 * (n - 0.125))
        return c

    if not args.no_optimize and loop_edges:
        Ts = [T.copy() for T in T0]
        free = list(range(1, N))  # fix node 0 (gauge)
        col_of = {n: 6 * k for k, n in enumerate(free)}
        P = 6 * len(free)
        eps = 1e-6
        cost0 = total_cost(Ts)
        for it in range(18):
            H = np.zeros((P, P))
            b = np.zeros(P)
            # odometry
            for e in odom_edges:
                i, j = e["i"], e["j"]
                r = res_odom(e["meas"], Ts[i], Ts[j])
                n = float(np.linalg.norm(r))
                w, _ = huber(n, 0.25)
                cols = []
                for nid in (i, j):
                    if nid in col_of:
                        cols.append((col_of[nid], nid))
                J = np.zeros((6, 6 * len(cols)))
                for ci, (c0, nid) in enumerate(cols):
                    for k in range(6):
                        d = np.zeros(6)
                        d[k] = eps
                        Tp = [T.copy() for T in Ts]
                        Tp[nid] = Tp[nid] @ pose_exp(d)
                        rp = res_odom(e["meas"], Tp[i], Tp[j])
                        J[:, ci * 6 + k] = (rp - r) / eps
                allc = []
                for c0, nid in cols:
                    allc.extend(range(c0, c0 + 6))
                Jp = J
                H[np.ix_(allc, allc)] += w * (Jp.T @ Jp)
                b[allc] += w * (Jp.T @ r)
            # loop unary
            for e in loop_edges:
                nid = e["node"]
                if nid not in col_of:
                    continue
                r = res_unary(e["meas"], Ts[nid])
                n = float(np.linalg.norm(r))
                w_base = min(2.0, e["inliers"] / 30.0)
                wh, _ = huber(n, 0.25)
                w = w_base * wh
                c0 = col_of[nid]
                J = np.zeros((6, 6))
                for k in range(6):
                    d = np.zeros(6)
                    d[k] = eps
                    Tp = Ts[nid] @ pose_exp(d)
                    rp = res_unary(e["meas"], Tp)
                    J[:, k] = (rp - r) / eps
                H[c0:c0 + 6, c0:c0 + 6] += w * (J.T @ J)
                b[c0:c0 + 6] += w * (J.T @ r)
            for k in range(6):
                H[6 * 0 + k, 6 * 0 + k] += 1e-6
            try:
                dx = np.linalg.solve(H + 1e-2 * np.eye(P), -b)
            except np.linalg.LinAlgError:
                break
            if not np.all(np.isfinite(dx)):
                break
            # backtracking line search (avoid the large initial overshoot of a raw GN step)
            step = 1.0
            accepted = False
            newc = cost0
            for _ls in range(10):
                Ts_try = [T.copy() for T in Ts]
                for nid in free:
                    c0 = col_of[nid]
                    Ts_try[nid] = Ts_try[nid] @ pose_exp(step * dx[c0:c0 + 6])
                ctry = total_cost(Ts_try)
                if np.isfinite(ctry) and ctry < cost0 - 1e-9:
                    Ts = Ts_try
                    newc = ctry
                    accepted = True
                    break
                step *= 0.5
            print("  GN iter %2d cost %.4f -> %.4f (ls step %.3g) |dx|max=%.3g" % (
                it, cost0, newc, step, float(np.max(np.abs(dx)))))
            if not accepted or abs(cost0 - newc) < 1e-7:
                if accepted:
                    cost0 = newc
                break
            cost0 = newc
        Topt = Ts
    else:
        Topt = [T.copy() for T in T0]

    # ---- propagate keyframe corrections to all frames ----
    # keyframe node original pose (in its segment world) and optimized pose (common world, identity Sim3 for seg0)
    kf_orig = [kfs[i]["T"] for i in range(N)]
    kf_opt = Topt
    by_seg = {}
    for i, k in enumerate(kfs):
        by_seg.setdefault(k["seg"], []).append(i)
    for s in by_seg:
        by_seg[s].sort(key=lambda i: kfs[i]["frame"])

    corr_poses = {}
    for i in valid_rows:
        f = i
        s = frame_seg[f]
        t, p, R = frame_pose[f]
        Tf = np.eye(4)
        Tf[:3, :3] = R
        Tf[:3, 3] = p
        ids = by_seg.get(s, [])
        if not ids:
            corr_poses[i] = Tf.copy()
            continue
        # nearest keyframe in the same segment
        ki = min(ids, key=lambda j: abs(kfs[j]["frame"] - f))
        Tc = kf_opt[ki] @ invT(kf_orig[ki]) @ Tf
        corr_poses[i] = Tc

    # write corrected TUM (same timestamps as baseline TUM; only valid rows)
    out_tum = os.path.join(args.out_dir, "trajectory_tum.txt")

    def pose_to_q(R):
        q = cv2.Rodrigues(R)[0].reshape(3)
        a = float(np.linalg.norm(q))
        if a < 1e-12:
            return (0.0, 0.0, 0.0, 1.0)
        ax = q / a
        return (float(ax[0] * np.sin(a / 2)), float(ax[1] * np.sin(a / 2)), float(ax[2] * np.sin(a / 2)), float(np.cos(a / 2)))

    with open(out_tum, "w") as f:
        for i in valid_rows:
            T = corr_poses[i]
            qx, qy, qz, qw = pose_to_q(T[:3, :3])
            f.write("%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n" % (
                frame_t[i], T[0, 3], T[1, 3], T[2, 3], qx, qy, qz, qw))
    # copy frames.csv / calib for the corrected run
    with open(os.path.join(args.baseline_dir, "frames.csv")) as fi, open(os.path.join(args.out_dir, "frames.csv"), "w") as fo:
        fo.write(fi.read())
    with open(os.path.join(args.baseline_dir, "calib_used.json")) as fi, open(os.path.join(args.out_dir, "calib_used.json"), "w") as fo:
        fo.write(fi.read())
    print("wrote", out_tum)

    # ---- evaluation: before vs after (GT only here) ----
    def eval_traj(tum_path, label):
        te, pe, Re = ev.load_est(tum_path)
        keep = []
        for k in range(len(te)):
            j = int(abs(gt_t - te[k]).argmin())
            if abs(gt_t[j] - te[k]) <= 0.011:
                keep.append((k, j))
        ks = np.array([x[0] for x in keep])
        js = np.array([x[1] for x in keep])
        pe, Re, pg, Rg, tte = pe[ks], Re[ks], gt_p[js], gt_R[js], te[ks]
        R_s, t_s, s = ev.umeyama(pe, pg, True)
        pe_al = s * (R_s @ pe.T).T + t_s
        Re_al = np.einsum("ij,njk->nik", R_s, Re)
        err = np.linalg.norm(pe_al - pg, axis=1)
        R_ao = Rg[0] @ Re[0].T
        Re_ao = np.einsum("ij,njk->nik", R_ao, Re)
        rot_ao = np.array([ev.rot_angle_deg(Rg[k].T @ Re_ao[k]) for k in range(len(ks))])
        r10 = ev.rpe(tte, pg, Rg, pe_al, Re_al, 1.0)
        # per original segment
        seg_res = {}
        # map matched index -> frame idx via time
        t_to_frame = {round(frame_t[i], 4): i for i in valid_rows}
        fkeys = []
        for tt in tte:
            cand = int(np.argmin([abs(frame_t[i] - tt) for i in valid_rows]))
            fkeys.append(valid_rows[cand])
        for s_id in sorted(set(frame_seg[i] for i in valid_rows)):
            sel = np.array([k for k, f in enumerate(fkeys) if frame_seg[f] == s_id])
            if len(sel) < 5:
                continue
            Rs2, ts2, ss2 = ev.umeyama(pe[sel], pg[sel], True)
            pe2 = ss2 * (Rs2 @ pe[sel].T).T + ts2
            e2 = np.linalg.norm(pe2 - pg[sel], axis=1)
            seg_res[str(s_id)] = {"n": int(len(sel)), "ate_rmse_m": float(np.sqrt(np.mean(e2 ** 2))), "sim3_scale": float(ss2)}
        return {"label": label, "n": int(len(ks)), "whole": {
            "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))), "ate_mean_m": float(err.mean()),
            "ate_max_m": float(err.max()), "terminal_m": float(err[-1]),
            "rot_rmse_deg_orientation_anchored": float(np.sqrt(np.mean(rot_ao ** 2))),
            "rpe_1.0s_trans_rmse_m": r10.get("trans_rmse_m", 0.0), "rpe_1.0s_rot_rmse_deg": r10.get("rot_rmse_deg", 0.0),
            "sim3_scale": float(s), "gt_path_m": float(np.sum(np.linalg.norm(np.diff(pg, axis=0), axis=1)))},
            "segments": seg_res}

    before = eval_traj(os.path.join(args.baseline_dir, "trajectory_tum.txt"), "before_loop_closure")
    after = eval_traj(out_tum, "after_loop_closure")
    print("BEFORE:", json.dumps(before["whole"]))
    print(" AFTER:", json.dumps(after["whole"]))
    print(" BEFORE segments:", json.dumps(before["segments"]))
    print("  AFTER segments:", json.dumps(after["segments"]))

    # loop list JSON
    loops_json = []
    for v in loops:
        loops_json.append({k: v[k] for k in ("old_frame", "new_frame", "old_seg", "new_seg", "kind", "matches",
                                             "inliers", "inlier_ratio", "rms_px", "gt_dist_m", "gt_rot_deg",
                                             "true_loop", "strict_loop")})
    out = {
        "task": "task-49 loop closure + Sim3/PnP verification + pose graph (EuRoC MH01 600)",
        "note": "Candidate/verification/Sim3/pose-graph use NO GT; GT only used for loop truth labels and final ATE/RPE. "
                "Offline post-processing of mono_vo 2.2 loop DB; NOT integrated online in engine/Android yet.",
        "loop_db_kfs_total": len(kfs_all), "tracked_kfs": N,
        "candidate_pairs": len(pairs), "verified_pairs": len(verified), "accepted_loops": len(loops),
        "accepted_true_loops": n_true, "accepted_strict_loops": n_strict, "accepted_false_loops": len(loops) - n_true,
        "loops": loops_json,
        "segment_sim3": {k: {"scale": v["fit"]["scale"], "parent": v["parent"], "n_pairs": v["n_pairs"],
                             "resid_rms": v["resid_rms"], "spread": v["spread"], "thr": v["thr"]}
                         for k, v in sim3_info.items()},
        "segment_alignment_to_ref0_scale": {str(k): float(v[0]) for k, v in align.items()},
        "pose_graph": {"nodes": N, "odom_edges": len(odom_edges), "loop_edges": len(loop_edges),
                       "optimized": bool(not args.no_optimize),
                       "gauge": "node 0 fixed; 6-DoF right perturbation; Huber delta 0.25 world units; "
                                "odom weight 1; loop weight min(2, inliers/30); GN 18 iters"},
        "before": before, "after": after,
    }
    with open(args.json_out, "w") as f:
        json.dump(out, f, indent=2)
    print("wrote", args.json_out)


if __name__ == "__main__":
    main()
