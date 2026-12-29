#!/usr/bin/env python3
"""Assemble benchmark.json / metrics.json / android_ready + SHA256SUMS for task-50 (home indoor 24+background seg)."""
import hashlib, json, os, shutil
from datetime import datetime, timezone

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
RUN = "unet_small_home"


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def load(rel, default=None):
    p = os.path.join(SRC, rel)
    return json.load(open(p, encoding="utf-8")) if os.path.exists(p) else default


def info(rel):
    p = os.path.join(SRC, rel)
    return {"path": rel.replace(os.sep, "/"), "bytes": os.path.getsize(p), "sha256": sha(p)} if os.path.exists(p) else None


def main():
    labels = load("labels.json"); stats = load("seg_stats.json"); metrics = load(f"results/{RUN}/metrics.json"); baseline = load("results/eval/warehouse_unet_crossdomain.json")
    cpp = load("results/cpp_eval.json"); cpp1 = load("results/cpp_t1/bench.json"); cpp2 = load("results/cpp_t2/bench.json")
    meta = load("models/home_unet_small_meta.json"); history = load(f"results/{RUN}/history.json")
    rss = {}
    for tag in ["t1", "t2"]:
        p = os.path.join(SRC, "results", f"cpp_{tag}.log")
        if os.path.exists(p):
            for line in open(p, encoding="utf-8", errors="replace"):
                if "Maximum resident set size" in line: rss[tag] = int(line.split(":")[-1].strip())
    mf = metrics["test_full"]; miou24 = round(mf["miou_target24"], 4); miou25 = round(mf["miou_present_all25"], 4)
    import numpy as _np
    _conf = _np.array(mf["confusion_matrix"], dtype=_np.int64)
    _tp_fg = int(_np.diag(_conf)[:24].sum()); _pred_fg = int(_conf[:, :24].sum()); _gt_fg = int(_conf[:24, :].sum())
    home_fg_iou = round(_tp_fg / max(1, _pred_fg + _gt_fg - _tp_fg), 4)
    tf = metrics.get("test_per_frame_full", []); p24 = [x["miou_target24_present"] for x in tf if x.get("miou_target24_present") is not None]
    summary = {"headline": f"Real COCO val2017 polygon/RLE semantic GT for the same 699 home-indoor images & split as home_indoor_det (24 target classes + background; ignore 255 for crowd/non-target COCO objects): train 489 / val 104 / test 106. UNetSmall from scratch (1.21M params, 4.8MB fp32; 320x240; 16 epochs CPU): held-out test full-res mIoU_target24 {miou24:.4f} / mIoU_all25(incl bg) {miou25:.4f} / pixel acc {mf['pixel_accuracy']:.4f} / bg IoU {mf['bg_iou']:.4f}. Warehouse UNet (Isaac 7-class) zero-shot on same home GT: target mIoU 0 / naive all->bg mIoU25 0.0266 / binary foreground IoU 0.3094 (class spaces disjoint). ONNX 25-class [1,25,240,320] softmax -> OpenCV 4.10 C++ verified; host latency; Android-ready for v9 replacing warehouse UNet old demo.",
               "primary_model": {"file": "models/home_unet_small.onnx", "bytes": meta["bytes"], "sha256": meta["sha256"], "params": metrics["params"], "input": [1, 3, 240, 320], "output": [1, 25, 240, 320], "output_type": "softmax probs (24 targets 0..23 + background 24; ignore 255 only GT)"},
               "test_full": {"miou_target24": miou24, "miou_all25": miou25, "pixel_accuracy": round(mf["pixel_accuracy"], 4), "bg_iou": round(mf["bg_iou"], 4), "fwiou": round(mf["fwiou"], 4), "per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in mf["per_class"].items()}},
               "test_per_frame": {"miou_target24_present_min": round(min(p24), 4) if p24 else None, "miou_target24_present_mean": round(float(sum(p24) / max(1, len(p24))), 4) if p24 else None, "miou_target24_present_max": round(max(p24), 4) if p24 else None, "n": len(p24)},
               "cross_domain_baseline_warehouse_unet": baseline["naive_all_to_background"], "binary_foreground_baseline": baseline["binary_nonstuff_foreground"], "warehouse_pred_distribution_on_home_pixels": baseline["warehouse_pred_distribution_on_home_labeled_pixels"],
               "binary_foreground_home_unet": {"iou": home_fg_iou, "note": "home-trained UNet: any target class (gt/pred <24) vs rest; ignore 255 excluded; compare with warehouse binary non-stuff foreground IoU " + str(baseline["binary_nonstuff_foreground"]["iou"])},
               "onnx_runtime_test": meta.get("ort_verification_test"), "cpp_opencv410": cpp["cpp_opencv_vs_gt"], "cpp_argmax_agreement_vs_pytorch": cpp["cpp_vs_pytorch_argmax_agreement"], "cpp_bench_t1": cpp1, "cpp_bench_t2": cpp2, "cpp_rss_kb": rss,
               "training": {"arch": metrics["arch"], "base": metrics["base"], "params": metrics["params"], "epochs": metrics["hyperparams"]["epochs"], "best_epoch": metrics["best_epoch"], "batch": metrics["hyperparams"]["batch"], "lr": metrics["hyperparams"]["lr"], "seed": metrics["hyperparams"]["seed"], "threads": metrics["hyperparams"]["threads"], "train_time_s": metrics["train_time_s"], "best_val_miou_target24": metrics["best_val_miou_target24"], "resized_test_miou_target24": metrics["test_resized"]["miou_target24"], "resized_test_miou_all25": metrics["test_resized"]["miou_present_all25"], "val_full_miou_target24": metrics["val_full"]["miou_target24"], "val_full_miou_all25": metrics["val_full"]["miou_present_all25"]},
               "data": {"source": "COCO val2017 instances_val2017.json segmentation polygons/RLE; same 699 images & split as home_indoor_det (train 489/val 104/test 106)", "labels": "0..23 = home_indoor_det 24 target classes (same order/colors); 24 = background; 255 = ignore (GT only): crowd + non-target COCO objects (person/pets/food/vehicles/...)", "background_definition": "pixels not covered by any COCO annotation (walls/floor/misc stuff); non-target COCO objects = ignore 255", "ignore_pct": {"train": stats["splits"]["train"]["ignore_pct"], "val": stats["splits"]["val"]["ignore_pct"], "test": stats["splits"]["test"]["ignore_pct"]}, "bg_pct_of_labeled": {"train": stats["splits"]["train"]["background_pct_of_labeled"], "test": stats["splits"]["test"]["background_pct_of_labeled"]}, "sanity": stats["sanity"], "class_pct_of_labeled_test": stats["splits"]["test"]["class_pct_of_labeled"], "images_with_class_test": stats["splits"]["test"]["images_with_class"], "note": "COCO has no home/indoor flag; same heuristic indoor subset as home_indoor_det (may include retail/display/storage interiors; not verified private homes; no person/pets/vehicle classes; polygon GT not hand-refined)."},
               "limitations": ["Real COCO val2017 segmentation GT (polygons/RLE, 5718 target instances + 2668 ignore instances on 699 images), but 24-class subset + background; non-target COCO objects and crowd are ignore 255 (not background); background = pixels not covered by any COCO annotation (walls/floor/misc stuff) => ~66.7% of labeled pixels; imbalanced (toaster ~0.009% train).",
                               "COCO has no home/indoor label: same heuristic 699-image subset as home_indoor_det (strong indoor seeds + target-rich + no outdoor indicators); may include retail/display/storage interiors (e.g. 000000571804 display cabinet); not verified private homes; no depth/3D; no video; images are Flickr web photos (COCO annotations CC BY 4.0; images per-image Flickr license; only 5 sample images copied for demo).",
                               "UNetSmall from scratch (no pretrained weights), 320x240 input (objects small; resize loses detail), 16 epochs CPU, single seed, no TTA/hyperparameter search/ensemble; mIoU is moderate: many small/occluded objects and 24 fine-grained classes; background dominates; rare classes noisy (n_gt pixels small). Per-class IoU in metrics; mIoU_target24 is primary; mIoU_all25 incl background also reported (higher because bg IoU high).",
                               "Cross-domain baseline: warehouse UNet outputs 7 disjoint classes (floor/wall/ceiling/shelf/pallet/carton/other); cannot predict any home target class -> target mIoU 0; naive all->bg gives bg IoU 0.666 & mIoU25 0.0266; binary non-stuff foreground IoU 0.3094; this is a structural label-space mismatch baseline, not an architecture comparison. No fine-tune transfer of warehouse UNet was done (timebox).",
                               "C++ OpenCV 4.10 ONNX verified on host (106 images, 1T/2T) — see numbers; AVD/physical device not tested by semantic-dev; Android v9 integration pending by android-build; no quantization/NCNN/TFLite; host numbers not phone FPS. ONNX output [1,25,240,320] softmax; argmax after bilinear prob upsample.",
                               "Metrics: full-res (original COCO image sizes) eval with ignore 255; pixel accuracy & IoUs computed only on labeled pixels; background included in all25; no instance mAP/panoptic/thing-stuff boundary metrics; polygons overlap handling: large->small draw + non-target ignore may mark occluded target pixels ignore; ann_area_ratio median 1.058 (polygon rasterization/overlap)."],
               "on_device": None, "artifacts": {}}
    files = ["README.md", "REPORT.md", "INTEGRATION.md", "labels.json", "split.json", "seg_stats.json", "contact_sheet_gt.jpg", "contact_sheet_pred.jpg",
             "scripts/make_seg_masks.py", "scripts/train_seg_home.py", "scripts/eval_warehouse_baseline.py", "scripts/export_onnx_home.py", "scripts/cpp_eval_compare.py", "scripts/make_figures_home_seg.py", "scripts/assemble_benchmark.py", "scripts/build_host.sh", "scripts/run_cpp_verify.sh", "src/models.py", "src/dataset.py", "src/seg_onnx_cli.cpp",
             "models/home_unet_small.onnx", "models/home_unet_small_meta.json", "models/home_unet_small_labels.json", "models/home_unet_small.pt",
             f"results/{RUN}/best.pt", f"results/{RUN}/history.json", f"results/{RUN}/metrics.json", f"results/{RUN}/test_predictions.npz",
             f"results/{RUN}/figures/training_curve.png", f"results/{RUN}/figures/per_class_iou.png", f"results/{RUN}/figures/contact_sheet.jpg",
             "results/eval/warehouse_unet_crossdomain.json", "results/cpp_eval.json", "results/cpp_t1/bench.json", "results/cpp_t2/bench.json", "results/cpp_t1.log", "results/cpp_t2.log",
             "figures/crossdomain_comparison.png", "samples/sample_list.json"]
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg"]:
        files.append("samples/" + s)
    for f in files:
        if os.path.exists(os.path.join(SRC, f)): summary["artifacts"][f] = info(f)
    # ensure samples copied from home_indoor_det
    det = os.path.join(RESEARCH, "home_indoor_det", "samples")
    os.makedirs(os.path.join(SRC, "samples"), exist_ok=True)
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg", "sample_list.json"]:
        p = os.path.join(det, s)
        if os.path.exists(p) and not os.path.exists(os.path.join(SRC, "samples", s)): shutil.copy2(p, os.path.join(SRC, "samples", s))
    bench = {"schema": "xunjing.home_indoor_seg.benchmark/1", "task": "task-50 C7: real COCO home-indoor 24-class semantic segmentation + lightweight UNet (replace warehouse UNet old demo)", "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"), "summary": summary, "metrics_full": metrics, "baseline_crossdomain": baseline, "seg_stats": stats, "onnx_meta": meta, "cpp_eval": cpp, "training_history": history.get("history", [])}
    # add samples to artifacts after copy
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg", "sample_list.json"]:
        f = "samples/" + s
        if os.path.exists(os.path.join(SRC, f)): summary["artifacts"][f] = info(f)
    for p in [os.path.join(SRC, "benchmark.json"), os.path.join(SRC, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    compact = {"schema": "xunjing.home_indoor_seg.metrics/1", "task": "task-50", "summary": summary, "limitations": summary["limitations"]}
    json.dump(compact, open(os.path.join(SRC, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # android_ready
    ar = os.path.join(SRC, "android_ready"); os.makedirs(os.path.join(ar, "samples"), exist_ok=True); os.makedirs(os.path.join(ar, "preview"), exist_ok=True); os.makedirs(os.path.join(ar, "samples", "renders"), exist_ok=True)
    copies = ["models/home_unet_small.onnx", "models/home_unet_small_meta.json", "models/home_unet_small_labels.json", "models/home_unet_small.pt", "labels.json", "src/seg_onnx_cli.cpp", "INTEGRATION.md", "README.md", "REPORT.md", "benchmark.json", "metrics.json", "seg_stats.json", "split.json"]
    for rel in copies:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, os.path.basename(p)))
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg", "sample_list.json"]:
        p = os.path.join(SRC, "samples", s)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "samples", s))
    for s in ["000000540502", "000000037740", "000000445658", "000000000632", "000000571804"]:
        for src, dst in [(f"results/cpp_t1/{s}_color.png", f"samples/renders/{s}_pred_color.png")]:
            p = os.path.join(SRC, src)
            if os.path.exists(p): shutil.copy2(p, os.path.join(ar, dst))
    for rel in ["figures/crossdomain_comparison.png", f"results/{RUN}/figures/training_curve.png", f"results/{RUN}/figures/per_class_iou.png", f"results/{RUN}/figures/contact_sheet.jpg", "contact_sheet_gt.jpg", "contact_sheet_pred.jpg", "results/eval/warehouse_unet_crossdomain.json", "results/cpp_eval.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "preview", os.path.basename(p)))
    def sums(root, skip=("SHA256SUMS.txt",)):
        lines = []
        for dp, _, fs in os.walk(root):
            for f in sorted(fs):
                if f in skip: continue
                p = os.path.join(dp, f); lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(ar); sums(os.path.join(SRC, "models"))
    print("wrote benchmark/metrics/android_ready; artifacts", len(summary["artifacts"]), "| test mIoU_target24", miou24, "all25", miou25, "acc", round(mf["pixel_accuracy"], 4), "| cpp", cpp["cpp_opencv_vs_gt"]["miou_target24"], cpp["cpp_opencv_vs_gt"]["miou_all25"])
    print("android files:", sum(len(fs) for _, _, fs in os.walk(ar)))


if __name__ == "__main__":
    main()
