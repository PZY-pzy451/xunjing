#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成A4横向300dpi标定板PNG（WSL OpenCV4.2）。打印必须选“实际大小/100%”，不要适合页面。
打印后实测30mm方格；若打印机缩放，实测每格毫米数传给calibrate_phone.py的--square-mm。
"""
from pathlib import Path
import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "boards"
OUT.mkdir(exist_ok=True)
DPI = 300
A4W, A4H = 3508, 2480
SQUARE_MM = 30.0
SQUARE_PX = int(round(SQUARE_MM / 25.4 * DPI))  # 354 px


def checkerboard():
    inner_c, inner_r = 8, 5
    sq_c, sq_r = inner_c + 1, inner_r + 1  # 9 x 6 squares
    board = np.full((sq_r * SQUARE_PX, sq_c * SQUARE_PX), 255, np.uint8)
    for r in range(sq_r):
        for c in range(sq_c):
            if (r + c) % 2 == 0:
                y0, y1 = r * SQUARE_PX, (r + 1) * SQUARE_PX
                x0, x1 = c * SQUARE_PX, (c + 1) * SQUARE_PX
                board[y0:y1, x0:x1] = 0
    canvas = np.full((A4H, A4W), 255, np.uint8)
    h, w = board.shape
    x0 = (A4W - w) // 2
    y0 = (A4H - h) // 2
    canvas[y0:y0+h, x0:x0+w] = board
    cv2.imwrite(str(OUT / "checkerboard_8x5_30mm_A4_300dpi.png"), canvas)
    return w, h, x0, y0


def charuco(sx, sy, square_mm, marker_mm, dict_id, paper_w=A4W, paper_h=A4H, margin_px=160, name=None):
    aruco = cv2.aruco
    d = aruco.Dictionary_get(dict_id) if hasattr(aruco, "Dictionary_get") else aruco.getPredefinedDictionary(dict_id)
    board = aruco.CharucoBoard_create(sx, sy, square_mm, marker_mm, d)
    square_px = int(round(square_mm / 25.4 * DPI))
    # 先按精确像素尺寸绘制板面再居中贴到A4/A3白纸，避免draw()自动缩放改变方格物理尺寸。
    bw, bh = sx * square_px + 2 * margin_px, sy * square_px + 2 * margin_px
    if hasattr(board, "draw"):
        img = board.draw((bw, bh), marginSize=margin_px)
    else:
        img = aruco.drawPlanarBoard(board, (bw, bh), marginSize=margin_px)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    assert bw <= paper_w and bh <= paper_h, (bw, bh, paper_w, paper_h)
    canvas = np.full((paper_h, paper_w), 255, np.uint8)
    x0, y0 = (paper_w - bw) // 2, (paper_h - bh) // 2
    canvas[y0:y0 + bh, x0:x0 + bw] = img
    if name is None:
        name = "charuco_%dx%d_%dmm_A4_300dpi.png" % (sx, sy, int(square_mm))
    cv2.imwrite(str(OUT / name), canvas)
    return canvas.shape, square_px, bw, bh


if __name__ == "__main__":
    print("checkerboard", checkerboard())
    print("charuco_A4", charuco(8, 5, 30.0, 22.5, cv2.aruco.DICT_4X4_50, name="charuco_8x5_30mm_A4_300dpi.png"))
    print("charuco_A3", charuco(10, 7, 40.0, 30.0, cv2.aruco.DICT_4X4_100, paper_w=4961, paper_h=3508, margin_px=100, name="charuco_10x7_40mm_A3_300dpi.png"))
    print("saved to", OUT)
