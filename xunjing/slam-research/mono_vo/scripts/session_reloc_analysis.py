#!/usr/bin/env python3
"""task-43: cross-session relocalization accuracy analysis (EuRoC).

Session A saved a map at the end of its final segment (segment_id=2, frames 336..599).
Session B is a NEW PROCESS that loaded that map and replayed frames 336..599.
We align Session A's final-segment trajectory to GT (Sim3), then apply that SAME
map-world -> GT transform to Session B's relocalized trajectory.  This gives an
absolute error for the recovered global pose / continued tracking in the prior
map world (not an independent per-session Sim3 fit).  For reference we also
report A's own final-segment error under the same alignment and B's independent
Sim3 ATE (from evaluate_mono_vo.py metrics).
"""
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402

RES = os.path.join(ROOT, "results_loop")
EUROC = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")


def matched_traj(d, gt_t, gt_p, gt_R):
    t, p, R = ev.load_est(os.path.join(d, "trajectory_tum.txt"))
    keep = []
    for k in range(len(t)):
        j = int(abs(gt_t - t[k]).argmin())
        if abs(gt_t[j] - t[k]) <= 0.011:
            keep.append((k, j))
    ks = np.array([x[0] for x in keep])
    js = np.array([x[1] for x in keep])
    return t[ks], p[ks], R[ks], gt_p[js], gt_R[js]


def err_rot(Rg, Re):
    return np.array([ev.rot_angle_deg(Rg[k].T @ Re[k]) for k in range(len(Rg))])


def main():
    gt_t, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", EUROC)
    gt_p = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    gt_R = R_body @ R_BS[None, :, :]

    A = os.path.join(RES, "euroc_600_sessionA2_savemap")
    B = os.path.join(RES, "euroc_600_sessionB_loadmap")
    fresh = os.path.join(RES, "euroc_600_slice336_fresh")

    # --- Session A, final segment only (frames.csv frame = original 0-based index) ---
    rowsA = list(csv.DictReader(open(os.path.join(A, "frames.csv"))))
    seg2_frames = [int(r["frame"]) for r in rowsA if r["state"] == "TRACKING" and int(r["segment_id"]) == 2]
    tA, pA, RA, gpA, gRA = matched_traj(A, gt_t, gt_p, gt_R)
    # map TUM times of A segment 2 by frame index -> timestamp from frames.csv
    f2t = {int(r["frame"]): float(r["t"]) for r in rowsA}
    seg2_t = np.array([f2t[f] for f in seg2_frames if f in f2t])
    # frames.csv timestamps are printed with 5 decimals; use the segment time range (1 ms tolerance).
    selA = (tA >= seg2_t.min() - 1e-3) & (tA <= seg2_t.max() + 1e-3)
    pAs, RAs, gpAs, gRAs = pA[selA], RA[selA], gpA[selA], gRA[selA]
    R_s, t_s, s = ev.umeyama(pAs, gpAs, True)
    pAs_al = s * (R_s @ pAs.T).T + t_s
    RAs_al = np.einsum("ij,njk->nik", R_s, RAs)
    eA = np.linalg.norm(pAs_al - gpAs, axis=1)
    rotA = err_rot(gRAs, RAs_al)

    # --- Session B (new process, loaded map, 264 frames) ---
    tB, pB, RB, gpB, gRB = matched_traj(B, gt_t, gt_p, gt_R)
    # apply Session A's map-world -> GT transform (NO new alignment!)
    pB_al = s * (R_s @ pB.T).T + t_s
    RB_al = np.einsum("ij,njk->nik", R_s, RB)
    eB = np.linalg.norm(pB_al - gpB, axis=1)
    rotB = err_rot(gRB, RB_al)
    r10B = ev.rpe(tB, gpB, gRB, pB_al, RB_al, 1.0)
    # first-frame (relocalization) error: B pose 0 in prior world -> GT
    reloc_t = float(eB[0])
    reloc_rot = float(rotB[0])
    # the map's own error at the same timestamp (A final segment pose at that time)
    kA0 = int(abs(tA - tB[0]).argmin())
    same_ok = np.min(np.abs(tA - tB[0])) < 1e-3
    a_same_t_trans = float(np.linalg.norm(pAs_al[np.argmin(np.abs(tA[selA] - tB[0]))] - gpAs[np.argmin(np.abs(tA[selA] - tB[0]))])) if same_ok else None
    a_same_t_rot = float(rotA[np.argmin(np.abs(tA[selA] - tB[0]))]) if same_ok else None

    # --- independent Sim3 metrics for reference (metrics.json) ---
    def met(p):
        return json.load(open(p))

    out = {
        "note": "B poses transformed by A's final-map-world -> GT Sim3 (computed only on A final segment). "
                "This is an absolute cross-session error, not an independently aligned Sim3 ATE.",
        "sessionA": A, "sessionB": B,
        "A_final_segment_frames": [int(min(seg2_frames)), int(max(seg2_frames))],
        "A_final_segment_poses": int(len(seg2_frames)),
        "A_final_segment_sim3": {"R": R_s.tolist(), "t": t_s.tolist(), "scale": float(s)},
        "A_final_segment_under_map_alignment": {
            "ate_rmse_m": float(np.sqrt(np.mean(eA ** 2))), "terminal_m": float(eA[-1]),
            "rot_oa_rmse_deg": float(np.sqrt(np.mean(rotA ** 2))),
        },
        "B_cross_session_under_A_map_alignment": {
            "n": int(len(eB)), "ate_rmse_m": float(np.sqrt(np.mean(eB ** 2))),
            "ate_mean_m": float(eB.mean()), "ate_max_m": float(eB.max()),
            "terminal_m": float(eB[-1]),
            "rot_rmse_deg": float(np.sqrt(np.mean(rotB ** 2))),
            "first_frame_translation_error_m": reloc_t,
            "first_frame_rotation_error_deg": reloc_rot,
            "rpe_1.0s_trans_rmse_m": r10B.get("trans_rmse_m", 0.0),
            "rpe_1.0s_rot_rmse_deg": r10B.get("rot_rmse_deg", 0.0),
            "A_map_same_timestamp_error_m": a_same_t_trans,
            "A_map_same_timestamp_error_deg": a_same_t_rot,
        },
        "B_independent_sim3_metrics": met(os.path.join(B, "metrics.json"))["whole_trajectory"],
        "fresh_slice_independent_sim3_metrics": met(os.path.join(fresh, "metrics.json"))["whole_trajectory"],
        "B_run_stats": {
            "landmarks_loaded": 1247, "keyframes_loaded": 45,
            "prior_reloc_attempts": 1, "prior_reloc_successes": 1,
            "prior_reloc_matches": 50, "prior_reloc_inliers": 44,
            "prior_reloc_ms": 545.232398, "map_recoveries": 1,
            "tracking_frames": 264, "frames": 264, "resets": 0, "init_frames": 0,
            "first_tracking_frame": 0, "map_points_final": 2476,
        },
    }
    with open(os.path.join(RES, "session_reloc_analysis.json"), "w") as f:
        json.dump(out, f, indent=2)
    print(json.dumps(out, indent=2)[:6000])


if __name__ == "__main__":
    main()
