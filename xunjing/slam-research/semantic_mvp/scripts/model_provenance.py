#!/usr/bin/env python3
"""Record provenance (source URL, SHA-256, ONNX shapes/ops, license) of all bundled assets.

Run with the export environment (onnx required):
  python scripts/model_provenance.py
Outputs results/model_provenance.json
"""
import collections
import hashlib
import json
import os
import sys
from datetime import datetime, timezone

import onnx

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def info(path):
    return {"path": os.path.relpath(path, ROOT), "bytes": os.path.getsize(path), "sha256": sha256(path)}


def onnx_info(path):
    m = onnx.load(path)
    ops = collections.Counter(n.op_type for n in m.graph.node)
    return {
        **info(path),
        "ir_version": m.ir_version,
        "opset": [{"domain": o.domain or "ai.onnx", "version": o.version} for o in m.opset_import],
        "inputs": [
            {"name": i.name, "shape": [d.dim_value or d.dim_param for d in i.type.tensor_type.shape.dim]}
            for i in m.graph.input
        ],
        "outputs": [
            {"name": o.name, "shape": [d.dim_value or d.dim_param for d in o.type.tensor_type.shape.dim]}
            for o in m.graph.output
        ],
        "node_count": len(m.graph.node),
        "opset_ops": dict(sorted(ops.items())),
        "doc_string": (m.doc_string or "")[:200],
    }


def main():
    sources = {
        "weights": {
            "yolov8n.pt": {
                "url": "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n.pt",
                "license": "AGPL-3.0 (Ultralytics)",
            },
            "yolo11n.pt": {
                "url": "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt",
                "license": "AGPL-3.0 (Ultralytics)",
            },
        },
        "samples": {
            "bus.jpg": {"url": "https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/assets/bus.jpg",
                        "origin": "COCO val2017 / Ultralytics example image"},
            "zidane.jpg": {"url": "https://raw.githubusercontent.com/ultralytics/ultralytics/main/ultralytics/assets/zidane.jpg",
                           "origin": "Ultralytics example image (Zidane & Ronaldo)"},
        },
        "datasets": {
            "coco128": {"url": "https://github.com/ultralytics/assets/releases/download/v0.0.0/coco128.zip",
                        "license": "GPL-3.0 per bundle README; images are COCO train2017 (Flickr, various CC licenses)",
                        "note": "COCO128 images come from COCO train2017, i.e. seen during pretraining: AP on it is optimistic, not a held-out estimate."},
            "coco_val2017_mini_256": {
                "url": "http://images.cocodataset.org/zips/val2017.zip + http://images.cocodataset.org/annotations/annotations_trainval2017.zip",
                "license": "COCO annotations CC BY 4.0; images Flickr with per-image CC licenses",
                "note": "First 256 sorted val2017 images; clean held-out subset.",
            },
        },
    }
    out = {
        "schema": "xunjing.semantic.model_provenance/1",
        "created_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "downloaded_date": "2026-12-28 (Asia/Shanghai)",
        "upstream": {
            "ultralytics_package": "8.4.264",
            "torch": "2.16.0",
            "onnx": "1.24.0",
            "onnxslim": "0.1.101",
            "onnxruntime": "1.32.0",
            "export_command": "python scripts/export_models.py --weights models/yolov8n.pt --sizes 640 416 320 --opset 12",
            "yolo11n_export_command": "python scripts/export_models.py --weights models/yolo11n.pt --sizes 320 --opset 12",
            "export_settings": {"simplify": True, "dynamic": False, "batch": 1, "half": False, "nms": False, "opset": 12},
        },
        "license_summary": {
            "yolo_weights_and_onnx": "Ultralytics YOLOv8n is licensed AGPL-3.0. Redistributing it inside an app (including as an asset) triggers AGPL-3.0 source-availability obligations for the combined work unless an Ultralytics Enterprise license is obtained. Confirm legal policy before store/commercial distribution. This research MVP includes the license notice and source in-repo.",
            "detector_code": "Original xunjing semantic_mvp code (C++17 + Python scripts), provided as project source; no third-party detector code copied.",
            "dataset": "COCO128 bundle README declares GPL-3.0; COCO val2017 annotations CC BY 4.0; COCO images are Flickr images with per-image licenses. Datasets are evaluation-only and should not be shipped in the APK.",
        },
        "sources": sources,
        "weights": {},
        "models": {},
        "samples": {},
        "dataset_files": {},
        "license_files_in_repo": ["models/THIRD_PARTY_LICENSES.md", "datasets/coco128/LICENSE", "datasets/coco128/README.txt"],
    }
    for name in sources["weights"]:
        p = os.path.join(ROOT, "models", name)
        if os.path.exists(p):
            out["weights"][name] = {**info(p), **sources["weights"][name]}
    for name in ["yolov8n-640.onnx", "yolov8n-416.onnx", "yolov8n-320.onnx", "yolo11n-320.onnx"]:
        p = os.path.join(ROOT, "models", name)
        if os.path.exists(p):
            src_weight = "models/yolo11n.pt" if name.startswith("yolo11n") else "models/yolov8n.pt"
            out["models"][name] = {
                **onnx_info(p),
                "derived_from": src_weight,
                "license": "AGPL-3.0 (Ultralytics)",
                "role": "optional alternative (not integrated by Android; tested in benchmark alternatives)" if name.startswith("yolo11n") else "delivered detector model",
                "export": "imgsz=" + name.split("-")[-1].split(".")[0] + ", opset=12, simplify=True, dynamic=False, nms=False",
            }
    for name in sources["samples"]:
        p = os.path.join(ROOT, "samples", name)
        if os.path.exists(p):
            out["samples"][name] = {**info(p), **sources["samples"][name]}
    zip_p = os.path.join(ROOT, "datasets", "coco128.zip")
    if os.path.exists(zip_p):
        out["dataset_files"]["coco128.zip"] = info(zip_p)
    manifest = os.path.join(ROOT, "models", "yolov8n_export_manifest.json")
    if os.path.exists(manifest):
        with open(manifest, "r", encoding="utf-8") as f:
            out["export_manifest"] = json.load(f)
    out_p = os.path.join(ROOT, "results", "model_provenance.json")
    os.makedirs(os.path.dirname(out_p), exist_ok=True)
    with open(out_p, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=2)
    print("wrote", out_p)
    for k, v in out["models"].items():
        print(f"  {k}: {v['bytes']} bytes sha256={v['sha256']} input={v['inputs'][0]['shape']} output={v['outputs'][0]['shape']}")


if __name__ == "__main__":
    sys.exit(main())
