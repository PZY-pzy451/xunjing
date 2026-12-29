#!/usr/bin/env python3
"""Recreate the small keyframe input dirs used for DA V2 (every 4th EuRoC frame) and Isaac (every 12th RGB PNG).

Usage: python scripts/prepare_keyframes.py
Outputs: dense_depth/.cache/euroc_key4/frame_000,004,...,116.jpg and dense_depth/.cache/isaac_key/000000,000012,....png
(Cleared at delivery to keep the tree small; needs the Android replay assets + Isaac sim output, both exist in repo.)
"""
import os
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
EUROC = r"D:\视觉仓储\xunjing\android\app\src\main\assets\mono\replay_euroc_mh01"
ISAAC = r"D:\视觉仓储\xunjing\slam-research\isaac_sim\out\warehouse_smoke_01\cam0"
CACHE = os.path.join(ROOT, ".cache")

euroc_out = os.path.join(CACHE, "euroc_key4")
os.makedirs(euroc_out, exist_ok=True)
n = 0
for f in sorted(os.listdir(EUROC)):
    if not f.endswith(".jpg"):
        continue
    try:
        idx = int(os.path.splitext(f)[0].split("_")[-1])
    except ValueError:
        continue
    if idx % 4 == 0:
        shutil.copy2(os.path.join(EUROC, f), os.path.join(euroc_out, f))
        n += 1
print(f"euroc_key4: {n} frames -> {euroc_out}")

isaac_out = os.path.join(CACHE, "isaac_key")
os.makedirs(isaac_out, exist_ok=True)
m = 0
for f in sorted(os.listdir(ISAAC)):
    if not f.endswith(".png"):
        continue
    try:
        idx = int(os.path.splitext(f)[0])
    except ValueError:
        continue
    if idx % 12 == 0 and idx <= 96:
        shutil.copy2(os.path.join(ISAAC, f), os.path.join(isaac_out, f))
        m += 1
print(f"isaac_key: {m} frames -> {isaac_out}")
