#!/usr/bin/env python3
"""Export pretrained DeepLabV3-MobileNetV3-Large home 25-class model to ONNX (softmax probs [1,25,240,320]).
Usage: venv python scripts/export_onnx_deeplab.py --ckpt results/deeplab_home/best.pt --out models/home_deeplab_mobilenet.onnx
"""
import argparse, hashlib, json, os, sys, time
import numpy as np
import torch
import torch.nn as nn
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src"))
from dataset import load_labels, load_split, find_image, find_mask, load_mask, preprocess_image  # noqa: E402

NUM_CLASSES = 25; IGNORE = 255


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--ckpt", default=os.path.join(SRC, "results", "deeplab_home", "best.pt")); ap.add_argument("--out", default=os.path.join(SRC, "models", "home_deeplab_mobilenet.onnx")); ap.add_argument("--opset", type=int, default=13); args = ap.parse_args()
    from torchvision.models.segmentation import deeplabv3_mobilenet_v3_large
    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False); size = tuple(ck["size"]); cn = ck["class_names"]
    net = deeplabv3_mobilenet_v3_large(weights=None, weights_backbone=None, num_classes=NUM_CLASSES, aux_loss=True); net.load_state_dict(ck["state_dict"]); net.eval()

    class W(nn.Module):
        def __init__(self, base): super().__init__(); self.base = base
        def forward(self, x):
            o = self.base(x); return torch.softmax(o["out"] if isinstance(o, dict) else o, dim=1)
    w = W(net).eval(); os.makedirs(os.path.dirname(args.out), exist_ok=True); dummy = torch.randn(1, 3, size[1], size[0]); t0 = time.time()
    torch.onnx.export(w, dummy, args.out, opset_version=args.opset, input_names=["images"], output_names=["probs"], dynamo=False)
    try:
        from onnxslim import slim
        slim(args.out, args.out)
    except Exception as e: print("[export] onnxslim skipped:", e)
    print(f"[export] wrote {args.out} ({os.path.getsize(args.out)/1e6:.2f} MB) in {time.time()-t0:.1f}s")
    lab_arr = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    json.dump({"schema": "xunjing.home_indoor_seg.onnx_labels/1", "num_classes": NUM_CLASSES, "ignore": IGNORE, "classes": lab_arr, "note": "0..23 = home_indoor_det 24 target classes (same IDs/colors), 24 = background; 255=ignore GT only."}, open(args.out.replace(".onnx", "_labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    import onnxruntime as ort
    sess = ort.InferenceSession(args.out, providers=["CPUExecutionProvider"]); iname = sess.get_inputs()[0].name; oname = sess.get_outputs()[0].name
    files = load_split(SRC)["test"]; conf = np.zeros((NUM_CLASSES, NUM_CLASSES), dtype=np.int64)
    for fn in files:
        img = Image.open(find_image(SRC, "test", fn)).convert("RGB"); gt = load_mask(find_mask(SRC, "test", fn)); x = preprocess_image(img, size)[None]
        prob = sess.run(None, {iname: x})[0][0]; up = np.stack([np.asarray(Image.fromarray(p.astype(np.float32), mode="F").resize((gt.shape[1], gt.shape[0]), Image.BILINEAR)) for p in prob], 0)
        pred = up.argmax(0).astype(np.int64); valid = gt < NUM_CLASSES; conf += np.bincount(gt[valid].astype(np.int64) * NUM_CLASSES + pred[valid], minlength=NUM_CLASSES * NUM_CLASSES).reshape(NUM_CLASSES, NUM_CLASSES)
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan); pres = conf.sum(1) > 0
    meta = {"schema": "xunjing.home_indoor_seg.onnx_meta/1", "task": "task-50", "model": "torchvision deeplabv3_mobilenet_v3_large (COCO/VOC pretrained; backbone frozen; 25-class head fine-tuned)", "onnx_file": os.path.basename(args.out), "bytes": os.path.getsize(args.out), "sha256": sha(args.out), "opset": args.opset,
            "arch": "deeplabv3_mobilenet_v3_large", "params_total": sum(p.numel() for p in net.parameters()), "train_size_wh": list(size), "input": {"name": iname, "shape": sess.get_inputs()[0].shape, "dtype": "float32", "note": "RGB 320x240, /255, ImageNet mean [.485,.456,.406]/std [.229,.224,.225]; NCHW"},
            "output": {"name": oname, "shape": sess.get_outputs()[0].shape, "note": "softmax probs [1,25,240,320]; argmax after bilinear prob upsample to source; 0..23 targets, 24 background"},
            "classes": lab_arr, "ignore": IGNORE, "ort_verification_test": {"n": len(files), "miou_target24": round(float(np.nanmean(iou[:24])), 4), "miou_all25": round(float(np.nanmean(iou[pres])), 4), "pixel_accuracy": round(float(tp.sum() / max(1, conf.sum())), 4)},
            "training": {"data": "COCO val2017 home-indoor 24+background GT (same 699 images/split)", "epochs": ck.get("args", {}).get("epochs"), "best_epoch": ck.get("best_epoch"), "best_val_miou_target24": ck.get("best_val_miou_target24"), "freeze_backbone": bool(ck.get("args", {}).get("freeze_backbone")), "pretrained": ck.get("pretrained"), "loss": "CE(weight,ignore255,ls.03)+0.5 Dice+0.4 aux CE"},
            "license": "torchvision DeepLabV3-MobileNetV3-Large pretrained COCO_WITH_VOC_LABELS_V1 weights (BSD-3-Clause torchvision; weights trained on COCO/VOC); fine-tuned on COCO val2017 segmentation annotations (CC BY 4.0; images Flickr per-image); OpenCV Apache-2.0."}
    json.dump(meta, open(args.out.replace(".onnx", "_meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[ORT] test mIoU_target24={meta['ort_verification_test']['miou_target24']:.4f} all25={meta['ort_verification_test']['miou_all25']:.4f} acc={meta['ort_verification_test']['pixel_accuracy']:.4f}; wrote labels/meta")


if __name__ == "__main__":
    main()
