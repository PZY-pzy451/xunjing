#!/usr/bin/env python3
"""Export home_indoor_seg UNet (25 classes) to Android-ready ONNX; verify with ONNX Runtime on held-out test.
Usage: venv python scripts/export_onnx_home.py --ckpt results/unet_small_home/best.pt --out models/home_unet_small.onnx
"""
import argparse, hashlib, json, os, sys, time
import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src"))
from models import build_model, SegProbWrapper  # noqa: E402
from dataset import load_labels, load_split, find_image, find_mask, load_mask, preprocess_image  # noqa: E402

NUM_CLASSES = 25; IGNORE = 255


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", default=os.path.join(SRC, "results", "unet_small_home", "best.pt"))
    ap.add_argument("--out", default=os.path.join(SRC, "models", "home_unet_small.onnx"))
    ap.add_argument("--opset", type=int, default=13)
    args = ap.parse_args()
    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    size = tuple(ck["size"]); base = ck["base"]; arch = ck.get("arch", "unet"); names = ck["class_names"]
    net = build_model(arch, NUM_CLASSES, base=base, pretrained=False); net.load_state_dict(ck["state_dict"]); net.eval()
    wrap = SegProbWrapper(net).eval()
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    dummy = torch.randn(1, 3, size[1], size[0])
    t0 = time.time()
    torch.onnx.export(wrap, dummy, args.out, opset_version=args.opset, input_names=["images"], output_names=["probs"], dynamo=False)
    try:
        from onnxslim import slim
        slim(args.out, args.out)
    except Exception as e:
        print("[export] onnxslim skipped:", e)
    print(f"[export] wrote {args.out} ({os.path.getsize(args.out)/1e6:.2f} MB) in {time.time()-t0:.1f}s")
    labels = load_labels(SRC); lab_arr = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    out_lab = args.out.replace(".onnx", "_labels.json")
    json.dump({"schema": "xunjing.home_indoor_seg.onnx_labels/1", "num_classes": NUM_CLASSES, "ignore": IGNORE, "classes": lab_arr,
               "note": "0..23 = home_indoor_det 24 target classes (same IDs/colors), 24 = background (not covered by any COCO annotation), 255=ignore only for GT (ONNX outputs no 255)."}, open(out_lab, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # ONNX Runtime verification on held-out test
    import onnxruntime as ort
    sess = ort.InferenceSession(args.out, providers=["CPUExecutionProvider"]); iname = sess.get_inputs()[0].name; oname = sess.get_outputs()[0].name
    files = load_split(SRC)["test"]; conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    for fn in files:
        img = Image.open(find_image(SRC, "test", fn)).convert("RGB"); gt = load_mask(find_mask(SRC, "test", fn))
        x = preprocess_image(img, size)[None]
        prob = sess.run(None, {iname: x})[0][0]  # [C,h,w]
        # bilinear upsample probs to source size, then argmax (same as torch full-res eval)
        up = np.stack([np.asarray(Image.fromarray(p.astype(np.float32), mode="F").resize((gt.shape[1], gt.shape[0]), Image.BILINEAR)) for p in prob], 0)
        pred = up.argmax(0).astype(np.int64); valid = gt < NUM_CLASSES
        conf += np.bincount(gt[valid].astype(np.int64) * NUM_CLASSES + pred[valid], minlength=NUM_CLASSES * NUM_CLASSES).reshape(NUM_CLASSES, NUM_CLASSES)
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan); pres = conf.sum(1) > 0
    miou25 = float(np.nanmean(iou[pres])); miou24 = float(np.nanmean(iou[:24])); acc = float(tp.sum() / max(1, conf.sum()))
    meta = {"schema": "xunjing.home_indoor_seg.onnx_meta/1", "task": "task-50", "onnx_file": os.path.basename(args.out), "bytes": os.path.getsize(args.out), "sha256": sha(args.out), "opset": args.opset,
            "arch": arch, "base": base, "params": int(sum(p.numel() for p in net.parameters())), "train_size_wh": list(size), "input": {"name": iname, "shape": sess.get_inputs()[0].shape, "dtype": "float32", "range": [0, 1], "note": "RGB, resize 320x240 bilinear, /255, ImageNet mean [.485,.456,.406] / std [.229,.224,.225]; NCHW"},
            "output": {"name": oname, "shape": sess.get_outputs()[0].shape, "note": "softmax probabilities [1,25,240,320]; argmax -> class id 0..24 (0..23 target, 24 background); upsample probability channels bilinear to source size then argmax recommended"},
            "classes": lab_arr, "ignore": IGNORE, "ort_verification_test": {"n": len(files), "miou_all25": round(miou25, 4), "miou_target24": round(miou24, 4), "pixel_accuracy": round(acc, 4), "note": "ORT full-res, ignore 255"},
            "training": {"data": "COCO val2017 instances segmentation polygons/RLE -> real semantic GT, 24 home-indoor classes + background; 699 images split 489/104/106 (same as home_indoor_det)", "epochs": ck.get("args", {}).get("epochs"), "best_epoch": ck.get("best_epoch"), "best_val_miou_target24": ck.get("best_val_miou"), "loss": "CE(weight, ignore 255, ls .03)+0.5 Dice", "pretrained": False, "seed": ck.get("args", {}).get("seed")},
            "license": "From-scratch UNet weights trained on COCO val2017 segmentation annotations; COCO annotations CC BY 4.0; images Flickr per-image (only 5 sample test images copied for demo); no AGPL/Ultralytics code involved in this model; PyTorch/torchvision BSD-3, OpenCV Apache-2.0.",
            "android": {"replace": "v6/v8 warehouse UNet semantic page (old demo)", "input_size": list(size), "num_classes": 25, "preprocess": "RGB resize 320x240 bilinear; /255; ImageNet mean/std; NCHW", "postprocess": "probs [1,25,240,320] -> bilinear upsample each prob channel to source image size -> argmax -> class id; palette 24 target + background #202020; ignore never output at inference"}}
    json.dump(meta, open(args.out.replace(".onnx", "_meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[ORT] test full: mIoU_all25={miou25:.4f} mIoU_target24={miou24:.4f} acc={acc:.4f}; wrote {out_lab} / meta")


if __name__ == "__main__":
    main()
