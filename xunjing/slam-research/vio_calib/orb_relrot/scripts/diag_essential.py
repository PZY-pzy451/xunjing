#!/usr/bin/env python3
"""Diagnostic: findEssentialMat mask vs recoverPose cheirality count, decomposeEssentialMat candidates vs GT.
Read-only on fixture; GT only for diagnostic (not used by C++ frontend)."""
import csv, json, os, sys
import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
VIO = os.path.abspath(os.path.join(HERE, "..", ".."))
FIX = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "xunjing_dynamic_calib_synthetic_euroc_40s")
BODY = os.path.join(VIO, "results", "dynamic_capture_test", "fixture", "body_gt_oracle.tum")
SENSOR = os.path.join(VIO, "..", "datasets", "Euroc", "MH_01_easy", "mav0", "cam0", "sensor.yaml")

def q2R(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])

def ang(R):
    return np.degrees(np.arccos(np.clip((np.trace(R)-1)/2, -1, 1)))

def load_gt():
    t = []; p = []; R = []
    for line in open(BODY):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        v = [float(x) for x in s.split()]
        t.append(v[0]); p.append(v[1:4]); R.append(q2R(v[4:8]))
    s = open(SENSOR).read(); i = s.find("T_BS:"); j = s.find("data:", i); lb = s.find("[", j); rb = s.find("]", lb)
    T = np.array([float(x) for x in s[lb+1:rb].replace("\n", " ").split(",")]).reshape(4, 4)
    Rbs = T[:3, :3]; tbs = T[:3, 3]
    R = np.array(R); p = np.array(p); t = np.array(t)
    Rc = R @ Rbs[None]
    pc = p + np.einsum("nij,j->ni", R, tbs)
    return t, pc, Rc

def load_frames():
    rows = list(csv.DictReader(open(os.path.join(FIX, "frames.csv"))))
    return rows

def main():
    rows = load_frames()
    meta = json.load(open(os.path.join(FIX, "meta.json")))
    it = meta["camera"]["intrinsics"]
    K = np.array([[it["fx"], 0, it["cx"]], [0, it["fy"], it["cy"]], [0, 0, 1]], float)
    D = np.array(it.get("distortion_coeffs", []), float)
    tb, pg, Rg = load_gt()
    orb = cv2.ORB_create(nfeatures=800, scaleFactor=1.2, nlevels=8, edgeThreshold=31, firstLevel=0, WTA_K=2,
                         scoreType=cv2.ORB_HARRIS_SCORE, patchSize=31, fastThreshold=20)
    imgs = []
    for i in range(60):
        g = cv2.imread(os.path.join(FIX, rows[i]["filename"]), cv2.IMREAD_GRAYSCALE)
        kp, des = orb.detectAndCompute(g, None)
        imgs.append((kp, des))
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
    print("pair | matches | E_mask | recover | GTang | R1ang R2ang | errR1 errR2 errR1T errR2T | err_recover | bestR")
    for i in range(24, 59):
        j = i + 1
        kp1, d1 = imgs[i]; kp2, d2 = imgs[j]
        knn = bf.knnMatch(d1, d2, k=2)
        used = set(); p1 = []; p2 = []
        for m in knn:
            if len(m) != 2: continue
            if m[0].distance < 0.75 * m[1].distance and m[0].distance <= 64 and m[0].trainIdx not in used:
                used.add(m[0].trainIdx); p1.append(kp1[m[0].queryIdx].pt); p2.append(kp2[m[0].trainIdx].pt)
        p1 = np.array(p1, np.float32); p2 = np.array(p2, np.float32)
        # no distortion first
        E, maskE = cv2.findEssentialMat(p1, p2, K, cv2.RANSAC, 0.999, 1.0)
        nE = int(maskE.sum()) if maskE is not None else -1
        rp = cv2.recoverPose(E, p1, p2, K)
        nrec, Rrec, trec, maskR = rp[0], rp[1], rp[2], rp[3]
        nrec = int(nrec)
        R1, R2, t = cv2.decomposeEssentialMat(E)
        # undistorted essential candidates
        u1 = cv2.undistortPoints(p1.reshape(-1, 1, 2), K, D, None, K).reshape(-1, 2)
        u2 = cv2.undistortPoints(p2.reshape(-1, 1, 2), K, D, None, K).reshape(-1, 2)
        Eu, maskEu = cv2.findEssentialMat(u1, u2, K, cv2.RANSAC, 0.999, 1.0)
        Ru1, Ru2, tu = cv2.decomposeEssentialMat(Eu)
        nEu = int(maskEu.sum()) if maskEu is not None else -1
        rpu = cv2.recoverPose(Eu, u1, u2, K)
        nrecu = int(rpu[0]); Rrecu = rpu[1]
        # GT relative rotation for frames i,j: body gt t in seconds; frame ts ns
        t1 = int(rows[i]["sensor_timestamp_ns"]) / 1e9; t2 = int(rows[j]["sensor_timestamp_ns"]) / 1e9
        i1 = int(np.abs(tb - t1).argmin()); i2 = int(np.abs(tb - t2).argmin())
        Rtrue = Rg[i2].T @ Rg[i1]  # R_{j<-i}
        ea = ang(Rtrue)
        eR1 = ang(R1.T @ Rtrue); eR2 = ang(R2.T @ Rtrue)
        eRec = ang(Rrec.T @ Rtrue)
        ue = min(ang(Ru1.T @ Rtrue), ang(Ru2.T @ Rtrue))
        H, hm = cv2.findHomography(u1, u2, cv2.RANSAC, 1.5)
        Hhat = H / H[2, 2]
        M = np.linalg.inv(K) @ Hhat @ K
        U, S, Vt = np.linalg.svd(M)
        RH = U @ Vt
        if np.linalg.det(RH) < 0:
            U[:, -1] *= -1; RH = U @ Vt
        eRH = ang(RH.T @ Rtrue)
        try:
            nh, Rhs, ths, ns = cv2.decomposeHomographyMat(Hhat, K)
            eHdec = min(ang(Rx.T @ Rtrue) for Rx in Rhs)
        except Exception:
            eHdec = -1.0
        print("%3d->%3d | %4d | %4d/%4d/%5d | GTang %5.2f | R1e %5.2f R2e %5.2f | RH %5.2f Hdec %5.2f | Rec %5.2f | und %5.2f | undRec %5d err %5.2f" % (
            i, j, len(p1), nEu, nE, nrec, ea, eR1, eR2, eRH, eHdec, eRec, ue, nrecu, ang(Rrecu.T @ Rtrue)))

if __name__ == "__main__":
    main()
