# -*- coding: utf-8 -*-
"""在Windows电脑屏幕全屏显示标定图案，供手机拍摄。
运行: D:\\DevEnv\\TFT_Lens\\runtimes\\python313\\python.exe show_screen_pattern.py
操作: 1=ChArUco推荐, 2=棋盘格, ESC=退出。拍摄时保持此窗口在前台且不要被遮挡。
"""
import sys, ctypes
from pathlib import Path
try:
    ctypes.windll.shcore.SetProcessDpiAwareness(2)
except Exception:
    pass
import tkinter as tk
from PIL import Image, ImageTk

ROOT = Path(__file__).resolve().parent / "screen_patterns"
PATTERNS = {
    "1": ("ChArUco 14×8 (推荐)", ROOT / "charuco_screen_14x8_2560x1440.png"),
    "2": ("Checkerboard 13×7内角点", ROOT / "checkerboard_screen_13x7_2560x1440.png"),
}
root = tk.Tk()
root.title("寻径标定屏幕")
root.attributes("-fullscreen", True)
root.configure(bg="white", cursor="none")
screen_w, screen_h = root.winfo_screenwidth(), root.winfo_screenheight()
canvas = tk.Canvas(root, width=screen_w, height=screen_h, bg="white", highlightthickness=0)
canvas.pack(fill="both", expand=True)
photos = {}
for key, (label, path) in PATTERNS.items():
    if not path.exists():
        continue
    im = Image.open(path).convert("RGB")
    if im.size != (screen_w, screen_h):
        im = im.resize((screen_w, screen_h), Image.Resampling.NEAREST if im.size[0] < screen_w else Image.Resampling.LANCZOS)
    photos[key] = ImageTk.PhotoImage(im)
photo_on_canvas = None

def show(key):
    global photo_on_canvas
    if key not in photos:
        return
    canvas.delete("all")
    photo_on_canvas = photos[key]
    canvas.create_image(0, 0, image=photo_on_canvas, anchor="nw")
    root.title(PATTERNS[key][0])

def on_key(event):
    k = event.keysym.lower()
    if k == "escape":
        root.destroy()
    elif k in PATTERNS:
        show(k)

root.bind("<Key>", on_key)
show("1" if "1" in photos else next(iter(photos), None))
print("Screen=%dx%d, patterns=%s, ESC退出" % (screen_w, screen_h, list(photos)))
root.mainloop()
