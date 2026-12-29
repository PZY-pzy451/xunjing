#!/usr/bin/env python3
"""Host-side painter's-algorithm preview of an on-device dense.xmesh (4 views).
Not GLES; only for report/sample evidence.  Usage: render_preview.py [out_dir]
"""
import os
import struct
import sys

import cv2
import numpy as np


def read_xmesh(path):
    d = open(path, "rb").read()
    assert d[:4] == b"XMSH"
    ver, hb, V, T = struct.unpack_from("<IIII", d, 4)
    bmin = np.array(struct.unpack_from("<fff", d, 20), np.float32)
    bmax = np.array(struct.unpack_from("<fff", d, 32), np.float32)
    pos, nrm, col, idx, flags = struct.unpack_from("<IIIII", d, 44)
    P = np.frombuffer(d, dtype="<f4", count=V * 3, offset=pos).reshape(V, 3).copy()
    N = np.frombuffer(d, dtype=np.int8, count=V * 3, offset=nrm).reshape(V, 3).astype(np.float32) / 127.0
    C = np.frombuffer(d, dtype=np.uint8, count=V * 4, offset=col).reshape(V, 4)[:, :3].astype(np.float32)
    F = np.frombuffer(d, dtype="<u4", count=T * 3, offset=idx).reshape(T, 3).astype(np.int32)
    return P, N, C, F, bmin, bmax


def main():
    out = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "out"))
    P, N, C, F, bmin, bmax = read_xmesh(os.path.join(out, "dense.xmesh"))
    os.makedirs(os.path.join(out, "preview"), exist_ok=True)
    W, H = 960, 720
    cent = P.mean(axis=0)
    dists = np.linalg.norm(P - cent, axis=1)
    rad = float(np.percentile(dists, 85))
    up = np.array([0.0, -1.0, 0.0], np.float32)
    u0 = np.array([1.0, 0.0, 0.0], np.float32)
    u0 = u0 - np.dot(u0, up) * up
    u0 /= np.linalg.norm(u0)
    v0 = np.cross(up, u0)
    views = [(0.55, 0.32), (2.35, 0.25), (4.10, 0.38), (5.50, 0.22)]
    f = 0.95 * H
    # precompute face data
    a, b, c = P[F[:, 0]], P[F[:, 1]], P[F[:, 2]]
    fn = np.cross(b - a, c - a)
    fn /= np.maximum(np.linalg.norm(fn, axis=1, keepdims=True), 1e-9)
    fcol = (C[F[:, 0]] + C[F[:, 1]] + C[F[:, 2]]) / 3.0
    imgs = []
    for vi, (az, el) in enumerate(views):
        direction = np.cos(el) * (np.cos(az) * u0 + np.sin(az) * v0) + np.sin(el) * up
        direction /= np.linalg.norm(direction)
        cam = cent + 2.35 * rad * direction
        fwd = cent - cam
        fwd /= np.linalg.norm(fwd)
        right = np.cross(fwd, up)
        right /= np.linalg.norm(right)
        upc = np.cross(right, fwd)
        # projection
        rel = P - cam
        xs = rel @ right
        ys = rel @ upc
        zs = rel @ fwd
        px = W * 0.5 + f * xs / np.maximum(zs, 1e-6)
        py = H * 0.5 - f * ys / np.maximum(zs, 1e-6)
        # face mean depth & lambert (two-sided headlight)
        fz = (zs[F[:, 0]] + zs[F[:, 1]] + zs[F[:, 2]]) / 3.0
        light = cam - cent
        light /= np.linalg.norm(light)
        ndl = np.abs(fn @ light)
        shade = 0.42 + 0.72 * ndl
        order = np.argsort(-fz)
        img = np.zeros((H, W, 3), np.uint8)
        for y in range(H):
            img[y, :, :] = (24 + y * 20 // H, 18 + y * 14 // H, 16 + y * 8 // H)
        for t in order:
            if fz[t] <= 0.02:
                continue
            pts = np.array([[px[F[t, 0]], py[F[t, 0]]], [px[F[t, 1]], py[F[t, 1]]], [px[F[t, 2]], py[F[t, 2]]]], np.float32)
            if pts[:, 0].max() < 0 or pts[:, 0].min() >= W or pts[:, 1].max() < 0 or pts[:, 1].min() >= H:
                continue
            col = np.clip(fcol[t] * shade[t], 0, 255).astype(np.int32)
            cv2.fillConvexPoly(img, np.round(pts).astype(np.int32), (int(col[2]), int(col[1]), int(col[0])), lineType=cv2.LINE_AA)
        cv2.putText(img, "Xunjing on-device dense_recon (host render, VO relative units) view %d" % vi,
                    (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (232, 238, 244), 1, cv2.LINE_AA)
        cv2.putText(img, "%d vertices / %d triangles / %d points" % (len(P), len(F), len(P)),
                    (14, H - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (180, 190, 200), 1, cv2.LINE_AA)
        cv2.imwrite(os.path.join(out, "preview", "view_%d.png" % vi), img)
        imgs.append(img)
    sheet = np.zeros((H * 2, W * 2, 3), np.uint8)
    for i, im in enumerate(imgs):
        sheet[(i // 2) * H:(i // 2 + 1) * H, (i % 2) * W:(i % 2 + 1) * W] = im
    cv2.imwrite(os.path.join(out, "preview", "contact_sheet.png"), sheet)
    print("wrote", os.path.join(out, "preview", "view_0..3.png"), "and contact_sheet.png")


if __name__ == "__main__":
    main()
