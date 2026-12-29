#!/usr/bin/env python3
"""task-43: HONEST loop-closure DETECTION probe (offline only; NOT integrated in the engine).

Samples ORB keyframes from EuRoC MH01 first 600 frames (every 10 frames), matches
non-adjacent pairs (index gap >= 100 frames), applies BFMatcher kNN ratio test and
a fundamental-matrix RANSAC geometric check, and labels candidates as "true loop"
if the GT camera poses at the two times are close (<0.8 m and <20 deg).  It does
NOT use map 3D points / PnP / Sim3 / pose graph, and no ATE/RPE improvement is
claimed (detection-only probe).  Any pose-graph optimization is NOT implemented
in mono_vo 2.1; this probe measures whether descriptor-based candidates are
reliable enough on this data to justify trying one.
"""
import csv
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
EUROC = os.path.join(ROOT, "..", "datasets", "Euroc", "MH_01_easy", "mav0")
OUT = os.path.join(ROOT, "results_loop", "loop_probe_euroc600.json")
sys.path.insert(0, HERE)
import evaluate_mono_vo as ev  # noqa: E402


def main():
    # frame timestamps from cam0/data.csv
    ts = []
    names = []
    with open(os.path.join(EUROC, "cam0", "data.csv")) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split(",")
            ts.append(int(p[0]) * 1e-9)
            names.append(p[1])
    gt_t, p_body, R_body, R_BS, t_BS = ev.load_gt("euroc", EUROC)
    gt_p = p_body + (R_body @ t_BS.reshape(3, 1)).reshape(-1, 3)
    gt_R = R_body @ R_BS[None, :, :]

    def gt_for_frame(i):
        j = int(abs(gt_t - ts[i]).argmin())
        return gt_p[j], gt_R[j]

    step = 10
    idxs = list(range(0, min(600, len(ts)), step))
    orb = cv2.ORB_create(nfeatures=600, scaleFactor=1.2, nlevels=8, fastThreshold=20)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, False)
    Ks, Ds, Pg, Rg = [], [], [], []
    for i in idxs:
        img = cv2.imread(os.path.join(EUROC, "cam0", "data", names[i]), cv2.IMREAD_GRAYSCALE)
        kp, des = orb.detectAndCompute(img, None)
        Ks.append(kp)
        Ds.append(des)
        p, R = gt_for_frame(i)
        Pg.append(p)
        Rg.append(R)
    print("keyframes:", len(idxs), "features avg:", np.mean([len(k) for k in Ks]))

    cands = []
    n_pairs = 0
    for a in range(len(idxs)):
        for b in range(a + 1, len(idxs)):
            # non-adjacent: at least 100 original frames apart
            if idxs[b] - idxs[a] < 100:
                continue
            n_pairs += 1
            if Ds[a] is None or Ds[b] is None or len(Ds[a]) < 20 or len(Ds[b]) < 20:
                continue
            knn = bf.knnMatch(Ds[a], Ds[b], k=2)
            good = [m[0] for m in knn if len(m) == 2 and m[0].distance < 0.75 * m[1].distance]
            if len(good) < 25:
                continue
            pa = np.float32([Ks[a][m.queryIdx].pt for m in good])
            pb = np.float32([Ks[b][m.trainIdx].pt for m in good])
            F, mask = cv2.findFundamentalMat(pa, pb, cv2.FM_RANSAC, 2.0, 0.999)
            inl = int(mask.sum()) if mask is not None else 0
            if inl < 20:
                continue
            d = float(np.linalg.norm(Pg[a] - Pg[b]))
            rot = float(ev.rot_angle_deg(Rg[a].T @ Rg[b]))
            true_loop = (d < 0.8 and rot < 20.0)
            cands.append({"frame_a": idxs[a], "frame_b": idxs[b], "matches": len(good),
                          "f_inliers": inl, "gt_dist_m": d, "gt_rot_deg": rot, "true_loop": true_loop})
    cands.sort(key=lambda c: -c["f_inliers"])
    true_c = [c for c in cands if c["true_loop"]]
    false_c = [c for c in cands if not c["true_loop"]]
    static_pairs = [c for c in cands if c["frame_a"] >= 395 and c["frame_b"] >= 395]
    moving_true = [c for c in true_c if not (c["frame_a"] >= 395 and c["frame_b"] >= 395)]
    out = {
        "note": "offline ORB similarity + F-RANSAC loop-candidate probe ONLY; no PnP/Sim3/pose graph; "
                "NOT integrated in mono_vo 2.1; no ATE/RPE claimed; true loop = GT dist<0.8m & rot<20deg",
        "keyframes": len(idxs), "step_frames": step, "pairs_checked": n_pairs,
        "candidates": len(cands), "true_candidates": len(true_c), "false_candidates": len(false_c),
        "candidates_both_frames_in_static_tail_395_599": len(static_pairs),
        "true_candidates_not_both_in_static_tail": len(moving_true),
        "false_candidates_detail": false_c[:10],
        "all_candidates": cands,
        "precision_if_threshold_f_inliers_ge_50": (
            round(sum(1 for c in cands if c["f_inliers"] >= 50 and c["true_loop"]) /
                  max(1, sum(1 for c in cands if c["f_inliers"] >= 50)), 3)),
        "top_candidates": cands[:20],
    }
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as f:
        json.dump(out, f, indent=2)
    print(json.dumps({k: v for k, v in out.items() if k != "top_candidates"}, indent=2))
    for c in cands[:12]:
        print(c)


if __name__ == "__main__":
    main()
