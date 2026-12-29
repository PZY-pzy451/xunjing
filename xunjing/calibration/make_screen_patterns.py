#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成用于电脑屏幕全屏显示的标定图案（当前主机2560x1440,16:9）。
用途：手机拍摄屏幕上的ChArUco/棋盘格照片，直接用 calibrate_phone.py 标定。
注意：屏幕图案只用于单相机内参/畸变；最终最高精度仍建议以后用实物A3哑光板复测。
"""
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "screen_patterns"
OUT.mkdir(exist_ok=True)
W, H = 2560, 1440

def charuco():
    sx, sy = 14, 8
    sq = 170
    margin = 40
    bw, bh = sx * sq + 2 * margin, sy * sq + 2 * margin
    assert bw <= W and bh <= H
    aruco = cv2.aruco
    d = aruco.Dictionary_get(aruco.DICT_4X4_100) if hasattr(aruco, "Dictionary_get") else aruco.getPredefinedDictionary(aruco.DICT_4X4_100)
    board = aruco.CharucoBoard_create(sx, sy, 25.0, 18.75, d)
    img = board.draw((bw, bh), marginSize=margin)
    if img.ndim == 3:
        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    canvas = np.full((H, W), 255, np.uint8)
    x0, y0 = (W - bw) // 2, (H - bh) // 2
    canvas[y0:y0+bh, x0:x0+bw] = img
    cv2.imwrite(str(OUT / "charuco_screen_14x8_2560x1440.png"), canvas)
    return canvas.shape, sq, (x0, y0, bw, bh)

def checker():
    sq = 170
    sc, sr = 14, 8  # outer squares -> inner corners13x7
    board = np.full((sr * sq, sc * sq), 255, np.uint8)
    for r in range(sr):
        for c in range(sc):
            if (r + c) % 2 == 0:
                board[r*sq:(r+1)*sq, c*sq:(c+1)*sq] = 0
    canvas = np.full((H, W), 255, np.uint8)
    x0, y0 = (W - sc*sq)//2, (H - sr*sq)//2
    canvas[y0:y0+sr*sq, x0:x0+sc*sq] = board
    cv2.imwrite(str(OUT / "checkerboard_screen_13x7_2560x1440.png"), canvas)
    return canvas.shape, sq, (x0, y0, sc*sq, sr*sq)

if __name__ == "__main__":
    print("charuco", charuco())
    print("checkerboard", checker())
