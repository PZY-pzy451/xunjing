#!/usr/bin/env python3
"""Export official Ultralytics YOLO weights to fixed-shape ONNX models.

Usage (from semantic_mvp root, with an environment that has ultralytics + torch + onnx + onnxslim):
    python scripts/export_models.py --weights models/yolov8n.pt --sizes 640 416 320
    python scripts/export_models.py --weights models/yolo11n.pt --sizes 320

The official .pt weights are downloaded from the Ultralytics GitHub release
(see scripts/download_assets.ps1) and are licensed AGPL-3.0.
"""
import argparse
import json
import os
import sys
import time


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--sizes", nargs="+", type=int, default=[640, 416, 320])
    ap.add_argument("--opset", type=int, default=12)
    ap.add_argument("--out-dir", default="models")
    ap.add_argument("--tag", default=None, help="output name tag, default <weights-stem>")
    args = ap.parse_args()

    import ultralytics
    import torch
    from ultralytics import YOLO

    print(f"ultralytics={ultralytics.__version__} torch={torch.__version__} onnx={__import__('onnx').__version__}")
    weights = os.path.abspath(args.weights)
    stem = args.tag or os.path.splitext(os.path.basename(weights))[0]
    os.makedirs(args.out_dir, exist_ok=True)
    manifest = {"weights": weights, "sizes": {}, "opset": args.opset}
    model = YOLO(weights)
    for size in args.sizes:
        t0 = time.time()
        out = model.export(
            format="onnx",
            imgsz=size,
            opset=args.opset,
            simplify=True,
            dynamic=False,
            batch=1,
            half=False,
            device="cpu",
            nms=False,
        )
        out = str(out)
        target = os.path.abspath(os.path.join(args.out_dir, f"{stem}-{size}.onnx"))
        if os.path.abspath(out) != target:
            os.replace(out, target)
        manifest["sizes"][str(size)] = {"file": os.path.basename(target), "bytes": os.path.getsize(target)}
        print(f"exported {target} ({os.path.getsize(target)} bytes) in {time.time()-t0:.1f}s")
    out_json = os.path.join(args.out_dir, f"{stem}_export_manifest.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    print("wrote", out_json)
    return 0


if __name__ == "__main__":
    sys.exit(main())
