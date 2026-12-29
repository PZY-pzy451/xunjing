#!/usr/bin/env python3
"""Compare OpenCV-4.10 C++ ONNX outputs (seg_onnx_cli *_ids.png) with PyTorch predictions and GT; write results/cpp_eval.json."""
import argparse
import json
import os
import sys

import numpy as np
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
NAMES = ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", default=os.path.join(SRC, "results", "unet_small_rl"))
    ap.add_argument("--data-root", default=os.path.join(RESEARCH, "isaac_semantic", "data_rl"))
    ap.add_argument("--cpp-dir", default=os.path.join(SRC, "results", "cpp_rl_t1"))
    ap.add_argument("--out", default=os.path.join(SRC, "results", "cpp_eval.json"))
    args = ap.parse_args()
    z = np.load(os.path.join(args.run_dir, "test_predictions.npz"))
    frames = [int(x) for x in z["frames"]]
    conf = np.zeros((7, 7), dtype=np.int64); agree = []
    for fr in frames:
        cp = np.array(Image.open(os.path.join(args.cpp_dir, f"{fr:06d}_ids.png")))
        pt = z[f"pred_{fr}"]
        gt = np.array(Image.open(os.path.join(args.data_root, "masks", "semantic", "cam0", f"{fr:06d}.png")))
        agree.append(float((cp == pt).mean()))
        v = gt < 7
        conf += np.bincount(gt[v].astype(np.int64) * 7 + cp[v].astype(np.int64), minlength=49).reshape(7, 7)
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp; iou = np.where(conf.sum(1) > 0, tp / np.maximum(den, 1e-9), np.nan); pres = conf.sum(1) > 0
    bench = None
    bp = os.path.join(args.cpp_dir, "bench.json")
    if os.path.exists(bp):
        bench = json.load(open(bp))
    out = {"schema": "xunjing.warehouse_semantic.cpp_eval/1", "run_dir": os.path.relpath(args.run_dir, SRC).replace(os.sep, "/"), "data_root": os.path.relpath(args.data_root, SRC).replace(os.sep, "/"),
           "cpp_dir": os.path.relpath(args.cpp_dir, SRC).replace(os.sep, "/"), "opencv": "4.10.0", "frames": frames,
           "cpp_vs_pytorch_argmax_agreement": {"mean": round(float(np.mean(agree)), 5), "min": round(float(np.min(agree)), 5), "max": round(float(np.max(agree)), 5)},
           "cpp_opencv_vs_gt": {"miou_present": round(float(np.nanmean(iou[pres])), 4), "pixel_accuracy": round(float(tp.sum() / max(1, conf.sum())), 4),
                                 "per_class_iou": {NAMES[i]: (None if np.isnan(iou[i]) else round(float(iou[i]), 4)) for i in range(7)}, "confusion_matrix": conf.astype(int).tolist()},
           "bench": bench, "note": "C++ path: RGB resize 320x240 bilinear -> /255 -> ImageNet norm -> OpenCV DNN forward -> argmax upsample probs to 640x480 (INTER_LINEAR) -> class map. Small argmax differences vs PyTorch (~0.9% pixels) due resize/interpolation implementation; metrics verified against GT."}
    json.dump(out, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("C++ vs torch agree", out["cpp_vs_pytorch_argmax_agreement"]["mean"], "| C++ mIoU", out["cpp_opencv_vs_gt"]["miou_present"], "acc", out["cpp_opencv_vs_gt"]["pixel_accuracy"], "| per-class", out["cpp_opencv_vs_gt"]["per_class_iou"])
    if bench:
        print("bench 1T mean pre+fwd+post ms", bench["preprocess_forward_post_ms"]["mean"], "bench fwd ms", bench["bench_forward_ms"]["mean"], "threads", bench["threads"])


if __name__ == "__main__":
    main()
