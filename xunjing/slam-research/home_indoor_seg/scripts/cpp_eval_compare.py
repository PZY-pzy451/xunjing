#!/usr/bin/env python3
"""Compare OpenCV 4.10 C++ ONNX outputs (results/cpp_t1/<stem>_ids.png) with PyTorch preds & GT; write results/cpp_eval.json."""
import argparse, json, os
import numpy as np
from PIL import Image

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NUM = 25; IGNORE = 255


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cpp-dir", default=os.path.join(SRC, "results", "cpp_t1"))
    ap.add_argument("--out", default=os.path.join(SRC, "results", "cpp_eval.json"))
    ap.add_argument("--run-dir", default=os.path.join(SRC, "results", "unet_small_home"))
    args = ap.parse_args()
    z = np.load(os.path.join(args.run_dir, "test_predictions.npz")); files = [str(x) for x in z["files"]]
    names = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]; cn = [c["en"] for c in names]
    conf = np.zeros((NUM, NUM), dtype=np.int64); agree = []
    for i, fn in enumerate(files):
        stem = os.path.splitext(fn)[0]
        cp = np.array(Image.open(os.path.join(args.cpp_dir, stem + "_ids.png")))
        pt = z[f"pred_{i}"]; gt = np.array(Image.open(os.path.join(SRC, "dataset", "masks", "test", stem + ".png")))
        agree.append(float((cp == pt).mean())); v = gt < NUM
        conf += np.bincount(gt[v].astype(np.int64) * NUM + cp[v].astype(np.int64), minlength=NUM * NUM).reshape(NUM, NUM)
    tp = np.diag(conf).astype(float); den = conf.sum(0) + conf.sum(1) - tp; iou = np.where(den > 0, tp / np.maximum(den, 1), np.nan); pres = conf.sum(1) > 0
    bench = json.load(open(os.path.join(args.cpp_dir, "bench.json"))) if os.path.exists(os.path.join(args.cpp_dir, "bench.json")) else None
    out = {"schema": "xunjing.home_indoor_seg.cpp_eval/1", "task": "task-50", "cpp_dir": os.path.relpath(args.cpp_dir, SRC).replace(os.sep, "/"), "frames": len(files), "opencv": "4.10.0",
           "cpp_vs_pytorch_argmax_agreement": {"mean": round(float(np.mean(agree)), 5), "min": round(float(np.min(agree)), 5), "max": round(float(np.max(agree)), 5)},
           "cpp_opencv_vs_gt": {"miou_all25": round(float(np.nanmean(iou[pres])), 4), "miou_target24": round(float(np.nanmean(iou[:24])), 4), "pixel_accuracy": round(float(tp.sum() / max(1, conf.sum())), 4),
                                "bg_iou": round(float(iou[24]), 4), "per_class_iou": {cn[i]: (None if np.isnan(iou[i]) else round(float(iou[i]), 4)) for i in range(NUM)}},
           "bench": bench, "note": "C++ path: RGB resize 320x240 bilinear -> /255 -> ImageNet mean/std -> OpenCV 4.10 DNN forward -> softmax probs [1,25,240,320] -> bilinear upsample each prob channel to source size -> argmax -> class map. Small argmax differences vs PyTorch (~<1%) from resize/interpolation."}
    json.dump(out, open(args.out, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("C++ vs torch agree", out["cpp_vs_pytorch_argmax_agreement"]["mean"], "| C++ mIoU_all25", out["cpp_opencv_vs_gt"]["miou_all25"], "mIoU_target24", out["cpp_opencv_vs_gt"]["miou_target24"], "acc", out["cpp_opencv_vs_gt"]["pixel_accuracy"], "bgIoU", out["cpp_opencv_vs_gt"]["bg_iou"])
    print("C++ per-class:", out["cpp_opencv_vs_gt"]["per_class_iou"])


if __name__ == "__main__":
    main()
