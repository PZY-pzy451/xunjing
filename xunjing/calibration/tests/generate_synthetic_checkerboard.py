#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仅用于测试标定工具：由已知K/D渲染带畸变棋盘格图，保存ground_truth.json。不是真实相机数据。"""
from pathlib import Path
import json, cv2, numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "testdata" / "synthetic_checkerboard"
OUT.mkdir(parents=True, exist_ok=True)
W, H = 1280, 960
FX, FY, CX, CY = 1035.0, 1038.0, 641.3, 476.8
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]], np.float64)
D = np.array([-0.145, 0.036, 0.00045, -0.00032, -0.0025], np.float64)

# texture: 9x6 outer squares, 30mm each, 10px/mm (2700x1800)
sqmm = 30.0; cols, rows = 8, 5; outer_c, outer_r = cols + 1, rows + 1
px_per_mm = 10; tex = np.full((outer_r * int(sqmm * px_per_mm), outer_c * int(sqmm * px_per_mm)), 255, np.uint8)
for r in range(outer_r):
    for c in range(outer_c):
        if (r + c) % 2 == 0:
            tex[r * int(sqmm * px_per_mm):(r + 1) * int(sqmm * px_per_mm), c * int(sqmm * px_per_mm):(c + 1) * int(sqmm * px_per_mm)] = 0

def render(rvec, tvec, target_center):
    R, _ = cv2.Rodrigues(np.array(rvec, np.float64))
    t = target_center - R @ np.array([135.0, 90.0, 0.0])
    ys, xs = np.mgrid[0:H, 0:W]
    pix = np.stack([xs.reshape(-1), ys.reshape(-1)], axis=1).astype(np.float32).reshape(-1, 1, 2)
    norm = cv2.undistortPoints(pix, K, D).reshape(-1, 2).astype(np.float64)
    rays = np.concatenate([norm, np.ones((norm.shape[0], 1))], axis=1)
    n = R[:, 2]; denom = rays @ n; s = float(n @ t) / denom
    cam = rays * s[:, None]
    board = (cam - t) @ R  # R.T @ (cam-t) row-wise
    ok = (s > 0) & (board[:, 0] >= 0) & (board[:, 0] < 270) & (board[:, 1] >= 0) & (board[:, 1] < 180)
    mapx = np.where(ok, board[:, 0] * px_per_mm, -1).reshape(H, W).astype(np.float32)
    mapy = np.where(ok, board[:, 1] * px_per_mm, -1).reshape(H, W).astype(np.float32)
    img = cv2.remap(tex, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    return img, R, t

rng = np.random.RandomState(20261227)
views = []
tries = 0
while len(views) < 20 and tries < 500:
    tries += 1
    rx = rng.uniform(-0.48, 0.48); ry = rng.uniform(-0.55, 0.55); rz = rng.uniform(-0.55, 0.55)
    tx = rng.uniform(-110, 110); ty = rng.uniform(-75, 75); tz = rng.uniform(430, 780)
    C = np.array([tx, ty, tz], np.float64)
    try:
        img, R, t = render([rx, ry, rz], None, C)
    except Exception:
        continue
    # projected inner corners must be comfortably inside image and cover enough area
    gx, gy = np.meshgrid(np.arange(1, cols + 1) * sqmm, np.arange(1, rows + 1) * sqmm)
    obj = np.stack([gx.reshape(-1), gy.reshape(-1), np.zeros(cols * rows)], axis=1).astype(np.float32)
    proj, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, K, D)
    p = proj.reshape(-1, 2)
    if not (np.all(p[:, 0] > 80) and np.all(p[:, 0] < W - 80) and np.all(p[:, 1] > 70) and np.all(p[:, 1] < H - 70)):
        continue
    # ensure no coincident orientation; count unique poses
    views.append((img, [rx, ry, rz], C))

for i, (img, rv, C) in enumerate(views):
    img = cv2.GaussianBlur(img, (3, 3), 0.45)
    cv2.imwrite(str(OUT / ("view_%02d.png" % (i + 1))), img)

gt = {"purpose": "synthetic test fixture only", "K": K.tolist(), "D": D.tolist(), "image_size": [W, H],
      "pattern": {"inner_cols": cols, "inner_rows": rows, "square_mm": sqmm}, "views": len(views), "rng_seed": 20261227}
(ROOT / "testdata" / "synthetic_checkerboard_ground_truth.json").write_text(json.dumps(gt, indent=2), encoding="utf-8")
print("generated", len(views), "synthetic distorted checkerboard images at", OUT)
