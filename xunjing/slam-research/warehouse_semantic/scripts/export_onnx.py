#!/usr/bin/env python3
"""Export trained warehouse segmentation checkpoint to static ONNX (softmax probs output) + ORT verification."""
import argparse
import hashlib
import json
import os
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src"))
from models import build_model, SegProbWrapper  # noqa: E402
from dataset import load_labels, load_split, find_image, find_mask, load_mask, preprocess_image, IMAGENET_MEAN, IMAGENET_STD  # noqa: E402

NUM_CLASSES = 7


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default=os.path.join(SRC, "results", "unet_small", "best.pt"))
    ap.add_argument("--data-root", default=os.path.join(os.path.dirname(SRC), "isaac_semantic", "data_rl"))
    ap.add_argument("--out", default=os.path.join(SRC, "models", "warehouse_unet_small.onnx"))
    ap.add_argument("--opset", type=int, default=13)
    ap.add_argument("--skip-ort", action="store_true")
    args = ap.parse_args()
    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    arch = ck.get("arch", "unet"); base = ck.get("base", 24); size = tuple(ck.get("size", [384, 288])); class_names = ck.get("class_names")
    net = build_model(arch, NUM_CLASSES, base=base, pretrained=False)
    net.load_state_dict(ck["state_dict"]); net.eval()
    wrap = SegProbWrapper(net).eval()
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    dummy = torch.randn(1, 3, size[1], size[0])
    # verify wrapper == softmax
    with torch.no_grad():
        a = wrap(dummy); b = torch.softmax(net(dummy), 1)
    assert float((a - b).abs().max()) < 1e-6
    torch.onnx.export(wrap, dummy, args.out, opset_version=args.opset, input_names=["images"], output_names=["probs"],
                      dynamic_axes=None, do_constant_folding=True, dynamo=False)
    raw_bytes = os.path.getsize(args.out)
    print(f"[export] wrote {args.out} ({raw_bytes/1e6:.2f} MB)")
    # simplify with onnxslim if available
    try:
        import onnx, onnxslim
        m = onnx.load(args.out)
        try:
            m = onnx.shape_inference.infer_shapes(m)
        except Exception:
            pass
        s = onnxslim.slim(m, model_check=False)
        tmp = args.out + ".slim.onnx"
        onnx.save(s, tmp)
        os.replace(tmp, args.out)
        print(f"[export] onnxslim simplified -> {os.path.getsize(args.out)/1e6:.2f} MB")
    except Exception as e:
        print("[export] onnxslim skipped:", str(e)[:120])

    meta = {"schema": "xunjing.warehouse_semantic.onnx/1", "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "onnx_file": os.path.basename(args.out), "bytes": os.path.getsize(args.out), "sha256": sha(args.out), "opset": args.opset,
            "arch": arch, "base": base, "params": sum(p.numel() for p in net.parameters()), "num_classes": NUM_CLASSES, "class_names": class_names,
            "input": {"name": "images", "shape": [1, 3, size[1], size[0]], "layout": "NCHW float32 RGB", "resize": f"RGB bilinear to {size[0]}x{size[1]}", "normalize": "x/255 then ImageNet mean [0.485,0.456,0.406] std [0.229,0.224,0.225]"},
            "output": {"name": "probs", "shape": [1, NUM_CLASSES, size[1], size[0]], "layout": "NCHW float32 softmax probabilities (sum over C = 1)", "postprocess": "argmax over C -> uint8 class ids at model res; bilinear-upsample probs (or logits) to source 640x480 for display; class ids 0..6"},
            "preprocess": "see input.normalize; BGR->RGB first if using OpenCV imread",
            "training_split": {"train": 70, "val": 15, "test": 15, "split_file": "isaac_semantic/split.json"},
            "dataset": "Isaac Sim warehouse_smoke_01 synthetic P0 (camera-only, single straight aisle, 100 frames 640x480); masks from task-38 isaac_semantic (synthetic GT; no real warehouse data)",
            "weights_origin": "trained from scratch in this task (PyTorch CPU); no external pretrained weights used" if arch == "unet" else f"torchvision MobileNetV3-Large encoder pretrained={ck.get('args',{}).get('pretrained',False)} + custom decoder; see LICENSE notes",
            "license": "Project-trained weights; training data synthetic Isaac Sim per task-38; torchvision BSD-3-Clause if pretrained encoder used. Not validated on real warehouse imagery."}
    with open(args.out.replace(".onnx", "_meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)
    # labels table (colors from isaac_semantic if available; else fixed fallback)
    try:
        labels = load_labels(args.data_root)
    except Exception:
        labels = {}
    fallback_colors = ["#7F8C8D", "#A6ACAF", "#D5D8DC", "#5DADE2", "#F5B041", "#EC7063", "#BB8FCE"]
    ltab = []
    for c in range(NUM_CLASSES):
        e = labels.get(c, {"en": class_names[c] if class_names and c < len(class_names) else f"class_{c}", "zh": "", "color": None, "rgb": None})
        col = e.get("color") or fallback_colors[c]
        rgb = e.get("rgb")
        if rgb is None:
            rgb = [int(col[i:i + 2], 16) for i in (1, 3, 5)] if isinstance(col, str) and col.startswith("#") else [128, 128, 128]
        ltab.append({"id": c, "en": e.get("en", f"class_{c}"), "zh": e.get("zh", ""), "color": col if isinstance(col, str) and col.startswith("#") else "#%02X%02X%02X" % tuple(rgb), "rgb": list(rgb)})
    with open(args.out.replace(".onnx", "_labels.json"), "w", encoding="utf-8") as f:
        json.dump({"schema": "xunjing.warehouse_semantic.labels/1", "num_classes": NUM_CLASSES, "classes": ltab,
                   "id_note": "pixel value = class id 0..6; semantics as above; see metrics for per-class held-out IoU"}, f, ensure_ascii=False, indent=1)

    if args.skip_ort:
        return
    # ORT verification on test frames
    import onnxruntime as ort
    t0 = time.time()
    sess = ort.InferenceSession(args.out, providers=["CPUExecutionProvider"])
    iname = sess.get_inputs()[0].name
    split = load_split(args.data_root); test_ids = split["test"]
    conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    agree = []
    for i in test_ids:
        ip = find_image(args.data_root, i); mp = find_mask(args.data_root, "test", i)
        img = Image.open(ip).convert("RGB"); gt = load_mask(mp)
        x = preprocess_image(img, size)[None]
        prob = sess.run(None, {iname: x})[0][0]
        pred = prob.argmax(0).astype(np.uint8)
        up = F.interpolate(torch.from_numpy(prob).unsqueeze(0), size=(gt.shape[0], gt.shape[1]), mode="bilinear", align_corners=False)[0].numpy()
        pred_full = up.argmax(0)
        g = gt.reshape(-1).astype(np.int64); p = pred_full.reshape(-1)
        valid = (g >= 0) & (g < NUM_CLASSES)
        conf += np.bincount(g[valid] * NUM_CLASSES + p[valid], minlength=NUM_CLASSES * NUM_CLASSES).reshape(NUM_CLASSES, NUM_CLASSES)
    tp = np.diag(conf).astype(float); iou = tp / np.maximum(conf.sum(0) + conf.sum(1) - tp, 1e-9)
    present = conf.sum(1) > 0
    miou = float(np.nanmean(iou[present]))
    meta["ort_verification"] = {"test_miou_full": round(miou, 4), "test_pixel_accuracy": round(float(tp.sum() / max(1, conf.sum())), 4), "per_class_iou": {class_names[c]: (round(float(iou[c]), 4) if present[c] else None) for c in range(NUM_CLASSES)}, "seconds": round(time.time() - t0, 2)}
    print("[ORT] test full mIoU", round(miou, 4), "acc", round(float(tp.sum() / max(1, conf.sum())), 4), {class_names[c]: (round(float(iou[c]), 3) if present[c] else None) for c in range(NUM_CLASSES)})
    with open(args.out.replace(".onnx", "_meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
