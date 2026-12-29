#!/usr/bin/env python3
"""temp probe: inspect semantic_mvp yolo_cli predict JSON schema on real EuRoC/Isaac frames."""
import json
import os
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SM = os.path.join(ROOT, "semantic_mvp")
EU = os.path.join(ROOT, "datasets", "Euroc", "MH_01_easy", "mav0", "cam0")
IS = os.path.join(ROOT, "isaac_sim", "out", "warehouse_smoke_01")
eu_files = []
with open(os.path.join(EU, "data.csv")) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        eu_files.append(os.path.join(EU, "data", line.split(",")[1]))
imgs = [eu_files[i] for i in (0, 30, 100, 300, 500)] + [os.path.join(IS, "cam0", f"{k:06d}.png") for k in (0, 30, 60, 90)]
out = "/tmp/yolo_probe2.json"
cmd = [os.path.join(SM, "build", "yolo_cli"), "predict", "--model", os.path.join(SM, "models", "yolov8n-320.onnx"),
       "--size", "320", "--images", ",".join(imgs), "--conf", "0.20", "--iou", "0.45", "--out", out]
r = subprocess.run(cmd, capture_output=True, text=True)
print("return", r.returncode)
print(r.stderr[-1200:])
d = json.load(open(out))
print("top keys:", list(d.keys()))
for k, v in d.items():
    if isinstance(v, list):
        print("list key", k, "len", len(v), "first keys", list(v[0].keys()) if v and isinstance(v[0], dict) else type(v[0]) if v else None)
print(json.dumps(d, ensure_ascii=False)[:1800])
