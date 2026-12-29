#!/usr/bin/env python3
"""Final assembler (task-50): DeepLabV3-MobileNet pretrained transfer + from-scratch UNet negative."""
import hashlib, json, os, shutil
from datetime import datetime, timezone
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); RESEARCH = os.path.dirname(SRC)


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
    return {"path": rel, "bytes": os.path.getsize(p), "sha256": sha(p)} if os.path.exists(p) else None


def rss(log):
    p = os.path.join(SRC, log)
    if os.path.exists(p):
        for line in open(p, encoding="utf-8", errors="replace"):
            if "Maximum resident set size" in line: return int(line.split(":")[-1].strip())
    return None


def fg_iou(m):
    conf = np.array(m["test_full"]["confusion_matrix"], dtype=np.int64)
    tp = int(np.diag(conf)[:24].sum()); pf = int(conf[:, :24].sum()); gf = int(conf[:24, :].sum())
    return round(tp / max(1, pf + gf - tp), 4)


def main():
    labels = load("labels.json"); stats = load("seg_stats.json"); baseline = load("results/eval/warehouse_unet_crossdomain.json")
    dm = load("results/deeplab_home/metrics.json"); dmeta = load("models/home_deeplab_mobilenet_meta.json"); dhist = load("results/deeplab_home/history.json")
    dcpp = load("results/eval/cpp_deeplab_eval.json"); db1 = load("results/cpp_deeplab_t1/bench.json"); db2 = load("results/cpp_deeplab_t2/bench.json")
    um = load("results/unet_small_home/test_metrics.json"); uhist = load("results/unet_small_home/history.json"); umeta = load("models/home_unet_small_meta.json")
    ucpp = load("results/cpp_eval.json"); ub1 = load("results/cpp_t1/bench.json"); ub2 = load("results/cpp_t2/bench.json")
    dt = dm["test_full"]; ut = um["test_full"]
    d = {"m24": round(dt["miou_target24"], 4), "m25": round(dt["miou_present_all25"], 4), "acc": round(dt["pixel_accuracy"], 4), "bg": round(dt["bg_iou"], 4), "fg": fg_iou(dm)}
    u = {"m24": round(ut["miou_target24"], 4), "m25": round(ut["miou_present_all25"], 4), "acc": round(ut["pixel_accuracy"], 4), "bg": round(ut["bg_iou"], 4), "fg": fg_iou(um)}
    publish = d["m24"] >= 0.15
    rec = {"choice": "B1_experimental_pretrained_deeplab_mobilenet" if publish else "A_do_not_publish_home_seg_keep_v8", "publish_threshold_miou_target24": 0.15,
           "reason": ("DeepLab transfer test mIoU_target24 >= 0.15: may be offered as EXPERIMENTAL moderate-mIoU replacement; 44MB fp32 ONNX may exceed '≈v8' APK budget -> lead/android-build decide A vs B1." if publish else "Best home-seg test mIoU_target24 < 0.15: do NOT publish v9; keep v8 as latest; report negative honestly."),
           "deeplab_test": {**d, "onnx_bytes": dmeta["bytes"], "onnx_sha256": dmeta["sha256"]}, "unet_from_scratch_negative": {**u, "best_epoch": um.get("best_epoch")}}
    rec["deployment_status"] = "v9.0.0/code18 B1 experimental optional build integrated by android-build and API35 AVD-tested (57/57); v8 remains recommended stable latest; from-scratch UNet NOT in APK"
    d_hist = [{"epoch": h["epoch"], "val_miou_target24": h["val_miou_target24"], "val_miou_all25": h["val_miou_all25"], "val_pixel_accuracy": h["val_pixel_accuracy"], "epoch_s": h["epoch_s"]} for h in dhist["history"]]
    u_hist = [{"epoch": h["epoch"], "val_miou_target24": h["val_miou_target24"], "val_miou_all25": h["val_miou_all25"], "val_pixel_accuracy": h["val_pixel_accuracy"]} for h in uhist["history"]]
    dtest = {"miou_target24": d["m24"], "miou_all25": d["m25"], "pixel_accuracy": d["acc"], "bg_iou": d["bg"], "fg_iou": d["fg"], "fwiou": round(dt["fwiou"], 4), "per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in dt["per_class"].items()}}
    utest = {"miou_target24": u["m24"], "miou_all25": u["m25"], "pixel_accuracy": u["acc"], "bg_iou": u["bg"], "fg_iou": u["fg"], "fwiou": round(ut["fwiou"], 4), "per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in ut["per_class"].items()}}
    p24 = [x["miou_target24_present"] for x in dm["test_per_frame_full"] if x.get("miou_target24_present") is not None]
    pf = {"n": len(p24), "min": round(min(p24), 4), "mean": round(float(np.mean(p24)), 4), "max": round(max(p24), 4)}
    deeplab = {"status": "PRETRAINED TRANSFER: torchvision deeplabv3_mobilenet_v3_large COCO/VOC weights; backbone frozen; 25-class head/ASPP/decoder fine-tuned", "test_full": dtest, "per_frame_target24": pf,
               "val": {"best_epoch": dm["best_epoch"], "best_val_miou_target24": round(dm["best_val_miou_target24"], 4), "val_full_target24": round(dm["val_full"]["miou_target24"], 4), "val_full_all25": round(dm["val_full"]["miou_present_all25"], 4)},
               "training": {"epochs": dm["hyperparams"]["epochs"], "batch": dm["hyperparams"]["batch"], "lr": dm["hyperparams"]["lr"], "seed": dm["hyperparams"]["seed"], "threads": dm["hyperparams"]["threads"], "freeze_backbone": dm["hyperparams"]["freeze_backbone"], "train_time_s": dm["train_time_s"], "params_total": dm["params_total"], "params_trainable": dm["params_trainable"], "pretrained": dm["hyperparams"].get("pretrained"), "history": d_hist},
               "onnx": dmeta, "ort": dmeta.get("ort_verification_test"), "cpp": dcpp, "cpp_t1": db1, "cpp_t2": db2, "cpp_rss_kb": {"t1": rss("results/cpp_deeplab_t1.log"), "t2": rss("results/cpp_deeplab_t2.log")}}
    unet = {"status": "NEGATIVE (from-scratch UNetSmall collapsed to background; early-stopped at epoch 3-4; best.pt=epoch1)", "test_full": utest, "history": u_hist,
            "onnx": umeta, "cpp": ucpp, "cpp_t1": ub1, "cpp_t2": ub2, "cpp_rss_kb": {"t1": rss("results/cpp_t1.log"), "t2": rss("results/cpp_t2.log")}}
    limitations = [
        "Real COCO val2017 segmentation GT (polygons/RLE; 5718 target + 2668 ignore instances) but 24-class subset + background; non-target COCO objects/crowd = ignore 255; background = pixels not covered by any COCO annotation (walls/floor/misc; ~66.6% labeled test); not a new collected home dataset; COCO has no home flag -> same heuristic 699-image subset as home_indoor_det (may include retail/display/storage; not manually verified private homes); no person/pets/vehicles classes; no depth/3D/video; polygon GT not hand-refined.",
        "From-scratch UNetSmall FAILED to learn in time: two configs (initial; rebalanced bg CE weight .15, target weights .5-5, dice 1.0, lr 2.5e-3) both collapsed to background at epochs 1-3 (val target24 .0044/.0047/.0064); early-stopped per lead; best=epoch1 -> test target24 .0048 / all25 .0308 / acc .6357. Reasons: 489 small images, 24 fine classes + dominant background 66.6%, tiny/rare objects, 320x240, from scratch, only ~3 epochs; not proof that from-scratch never works with longer training/larger data.",
        "DeepLabV3-MobileNetV3-Large pretrained transfer is the only model with usable mIoU (test target24 " + str(d["m24"]) + " / all25 " + str(d["m25"]) + "): still MODERATE; small/rare classes low; 11.03M params, fp32 ONNX ~" + str(round(dmeta["bytes"] / 1e6, 1)) + "MB (~+40MB APK) may violate '≈v8' APK budget; no int8/quantization/pruning done or verified; Android v9 publish decision = lead (A keep v8 vs B1 experimental). ONNX softmax [1,25,240,320] input [1,3,240,320] RGB ImageNet norm.",
        "Warehouse UNet cross-domain baseline: 7 disjoint classes -> target mIoU 0; naive all->bg mIoU25 0.0266 (bg .666); binary non-stuff foreground IoU 0.3094. No warehouse->home fine-tune transfer (timebox) -> not an architecture comparison.",
        "Metrics: full-res original COCO sizes, bilinear prob upsample -> argmax, ignore 255; mIoU_target24 primary; mIoU_all25 includes bg; pixel acc; no instance/panoptic/boundary metrics; no per-size/occlusion strat; rare classes noisy (test toaster 2 imgs, mouse 6, clock 9, etc.).",
        "Licensing: DeepLab pretrained = torchvision BSD-3-Clause (COCO/VOC weights); fine-tuned on COCO val2017 annotations (CC BY 4.0; images Flickr per-image, 5 samples copied for demo only); UNet from-scratch project-owned; OpenCV Apache-2.0; no AGPL weights. old warehouse_semantic research kept; android-build handles v9/A rollback.",]
    on_device = {"by": "android-build (v9.0.0 / code18, B1 experimental build; optional, non-default; v8 remains recommended stable latest)", "avd": "API35 x86_64 bench (Android 15, 2048MB, 1080x2340)",
                 "entry": "HomeSegActivity / HomeSegmenter (new home-indoor segmentation page; replaces old warehouse UNet demo)", "model": "home_deeplab_mobilenet.onnx", "model_bytes": 44133115, "model_sha256": dmeta["sha256"],
                 "apk": {"file": "xunjing-mono-slam-9.0.0-release.apk", "bytes": 186290022, "sha256": "33bde6e5097cea5190daef18fd04140a6c56f2d2fe06a8cfd83d230e599f8cb0", "delta_vs_v8_bytes": 36279579, "note": "v8 150,010,443 B -> v9 experimental 186,290,022 B (+36.28MB; mainly 44MB DeepLab ONNX)"},
                 "bench_apk": {"file": "xunjing-mono-slam-9.0.0-x86_64-bench.apk", "bytes": 220547505, "sha256": "41e6b19593685f31c84b89a7c4249730fe984aa71d2689d8616cdd3c829aef81"},
                 "verification": "57/57 PASS",
                 "samples": {
                     "540502": {"wh": [640, 427], "first_uncached": True, "total_ms": 412.6, "load_ms": 97.5, "pre_ms": 11.8, "fwd_ms": 285.9, "post_ms": 17.3, "mean_conf": 0.708, "class_pct": {"chair": 0.01, "bed": 1.25, "sink": 2.45, "refrigerator": 1.38, "background": 94.91}},
                     "037740": {"wh": [640, 480], "cached": True, "total_ms": 142.0, "pre_ms": 2.2, "fwd_ms": 112.0, "post_ms": 27.8, "class_pct": {"chair": 26.68, "potted plant": 9.42, "tv": 4.40, "background": 59.50}},
                     "445658": {"wh": [640, 427], "cached": True, "total_ms": 83.3, "pre_ms": 1.3, "fwd_ms": 64.9, "post_ms": 17.2, "class_pct": {"microwave": 4.72, "oven": 7.97, "refrigerator": 4.44, "background": 82.88}},
                     "000632": {"wh": [640, 483], "cached": True, "total_ms": 95.3, "pre_ms": 0.6, "fwd_ms": 77.0, "post_ms": 17.7, "class_pct": {"chair": 11.18, "couch": 18.99, "potted plant": 3.16, "bed": 4.16, "tv": 1.31, "book": 3.24, "background": 57.97}},
                     "571804": {"wh": [640, 426], "cached": True, "total_ms": 84.8, "pre_ms": 0.4, "fwd_ms": 71.6, "post_ms": 12.7, "class_pct": {"chair": 5.87, "bed": 8.97, "dining table": 19.56, "teddy bear": 4.74, "bowl": 7.23, "background": 53.63}}},
                 "page_pss_kb": 264833, "rss_kb": 353088, "gt_scoring_on_device": False,
                 "comparison_memory": {"v8_det_pss_kb": 213530, "v8_det_rss_kb": 304720, "v9_unet_placeholder_pss_kb": 184898, "v9_unet_placeholder_rss_kb": 260040, "note": "44MB DeepLab model increases PSS/RSS vs v8 det and vs UNet placeholder; AVD numbers not phone"},
                 "also": ["from-scratch UNet 4.83MB NOT in APK (research reference_unet_negative only); page/README state negative .0048/.0308/.6357/.6549", "old warehouse semantic page/assets removed from v9 APK; research warehouse_semantic preserved", "v8 home detection page retained/regressed (n=3 same as v8)", "v7 prior regression: 76 matches/69 inliers/20 KFs/345.2ms, 120/120 tracking, on-device 40/40 KFs 29,076V/50,778T/7,936ms auto-open", "v8 artifact frozen 57/57; v8 remains recommended stable latest (v9 = experimental optional build)"],
                 "evidence_dir": "xunjing/android/artifacts/v9.0.0-home-indoor-seg-experimental/", "evidence_files": ["README_V9_HOME_INDOOR_SEG.md §4", "device-run/v90-01..05-seg-sample*.png", "device-run/v90-06-seg-legend-sample571804.png", "device-run/v90-session-seg-regression.log", "device-run/v90-meminfo-seg.txt", "verification.json (57/57)"],
                 "not_done": ["physical phone / arm64 install-run (AVD x86_64 only)", "GT scoring on AVD (mIoU host-only)", "int8/quantization/pruning", "live camera/thermal stability", "new rooms/occlusion/low-light/OOD"],
                 "note": "On-device numbers from API35 x86_64 AVD (not host, not physical phone); AVD has no GT scoring (mIoU remains host-only). v9 B1 is an OPTIONAL EXPERIMENTAL build; v8 remains recommended stable latest. AVD caches: 4 cached samples 83.3-142.0ms; first sample 412.6ms includes 97.5ms model load."}
    bench = {"schema": "xunjing.home_indoor_seg.benchmark/1", "task": "task-50 C7: real COCO home-indoor 24+background segmentation", "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
             "summary": {"recommendation": rec, "deeplab_transfer": deeplab, "unet_from_scratch_negative": unet, "warehouse_crossdomain_baseline": baseline, "on_device": on_device,
                         "data": {"source": "COCO val2017 instances segmentation polygons/RLE; same 699 images & split as home_indoor_det (489/104/106); 0..23 targets, 24 background, 255 ignore", "ignore_pct": {k: stats["splits"][k]["ignore_pct"] for k in ["train", "val", "test"]}, "bg_pct_of_labeled": {k: stats["splits"][k]["background_pct_of_labeled"] for k in ["train", "val", "test"]}, "sanity": stats["sanity"], "n_target_instances": stats["sanity"]["target_anns"], "n_ignore_instances": stats["sanity"]["ignore_anns"]},
                         "limitations": limitations, "artifacts": {}},
             "metrics_deeplab": dm, "metrics_unet_negative": um, "baseline_crossdomain": baseline, "labels": labels, "seg_stats": stats, "history_deeplab": d_hist, "history_unet": u_hist}
    files = ["README.md", "REPORT.md", "INTEGRATION.md", "labels.json", "split.json", "seg_stats.json", "contact_sheet_gt.jpg", "contact_sheet_pred.jpg", "samples/sample_list.json",
             "scripts/make_seg_masks.py", "scripts/train_seg_home.py", "scripts/train_deeplab_home.py", "scripts/eval_warehouse_baseline.py", "scripts/export_onnx_home.py", "scripts/export_onnx_deeplab.py", "scripts/cpp_eval_compare.py", "scripts/make_figures_home_seg.py", "scripts/make_figures_deeplab.py", "scripts/assemble_benchmark_final.py", "scripts/fill_docs.py", "scripts/build_host.sh", "scripts/run_cpp_verify.sh", "scripts/run_cpp_verify_deeplab.sh", "src/models.py", "src/dataset.py", "src/seg_onnx_cli.cpp",
             "models/home_deeplab_mobilenet.onnx", "models/home_deeplab_mobilenet_meta.json", "models/home_deeplab_mobilenet_labels.json", "models/home_deeplab_mobilenet.pt", "models/home_deeplab_mobilenet_meta.json", "models/home_unet_small.onnx", "models/home_unet_small_meta.json", "models/home_unet_small_labels.json", "models/home_unet_small.pt",
             "results/deeplab_home/best.pt", "results/deeplab_home/metrics.json", "results/deeplab_home/history.json", "results/deeplab_home/test_predictions.npz", "results/deeplab_home/figures/training_curve.png", "results/deeplab_home/figures/per_class_iou.png", "results/deeplab_home/figures/contact_sheet.jpg",
             "results/unet_small_home/best.pt", "results/unet_small_home/test_metrics.json", "results/unet_small_home/history.json", "results/unet_small_home/metrics.json", "results/unet_small_home/test_predictions.npz",
             "results/eval/warehouse_unet_crossdomain.json", "results/eval/cpp_deeplab_eval.json", "results/cpp_eval.json", "results/cpp_deeplab_t1/bench.json", "results/cpp_deeplab_t2/bench.json", "results/cpp_t1/bench.json", "results/cpp_t2/bench.json", "figures/crossdomain_comparison.png"]
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg"]: files.append("samples/" + s)
    for f in files:
        x = info(f)
        if x: bench["summary"]["artifacts"][f] = x
    for p in [os.path.join(SRC, "benchmark.json"), os.path.join(SRC, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    compact = {"schema": "xunjing.home_indoor_seg.metrics/1", "task": "task-50", "summary": bench["summary"], "limitations": limitations}
    json.dump(compact, open(os.path.join(SRC, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    ar = os.path.join(SRC, "android_ready"); os.makedirs(os.path.join(ar, "samples", "renders"), exist_ok=True); os.makedirs(os.path.join(ar, "preview"), exist_ok=True); os.makedirs(os.path.join(ar, "reference_unet_negative"), exist_ok=True)
    copies = ["models/home_deeplab_mobilenet.onnx", "models/home_deeplab_mobilenet_meta.json", "models/home_deeplab_mobilenet_labels.json", "models/home_deeplab_mobilenet.pt", "labels.json", "src/seg_onnx_cli.cpp", "INTEGRATION.md", "README.md", "REPORT.md", "benchmark.json", "metrics.json", "seg_stats.json", "split.json"]
    for rel in copies:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, os.path.basename(p)))
    for rel in ["models/home_unet_small.onnx", "models/home_unet_small_meta.json", "models/home_unet_small_labels.json", "models/home_unet_small.pt", "results/unet_small_home/test_metrics.json", "results/unet_small_home/history.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "reference_unet_negative", os.path.basename(p)))
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg", "sample_list.json"]:
        p = os.path.join(SRC, "samples", s)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "samples", s))
    for s in ["000000540502", "000000037740", "000000445658", "000000000632", "000000571804"]:
        p = os.path.join(SRC, "results", "cpp_deeplab_t1", s + "_color.png")
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "samples", "renders", s + "_pred_color.png"))
    for rel in ["figures/crossdomain_comparison.png", "results/deeplab_home/figures/training_curve.png", "results/deeplab_home/figures/per_class_iou.png", "results/deeplab_home/figures/contact_sheet.jpg", "contact_sheet_gt.jpg", "contact_sheet_pred.jpg", "results/eval/warehouse_unet_crossdomain.json", "results/eval/cpp_deeplab_eval.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "preview", os.path.basename(p)))
    # on-device v9 screenshots from android-build (read-only copies)
    devdir9 = os.path.join(os.path.dirname(RESEARCH), "android", "artifacts", "v9.0.0-home-indoor-seg-experimental", "device-run")
    od9 = os.path.join(ar, "preview", "on_device_v9"); os.makedirs(od9, exist_ok=True)
    for fn in ["v90-01-seg-sample540502.png", "v90-02-seg-sample037740.png", "v90-03-seg-sample445658.png", "v90-04-seg-sample000632.png", "v90-05-seg-sample571804.png", "v90-06-seg-legend-sample571804.png"]:
        sp = os.path.join(devdir9, fn)
        if os.path.exists(sp): shutil.copy2(sp, os.path.join(od9, fn))

    def sums(root, skip=("SHA256SUMS.txt",)):
        lines = []
        for dp, _, fs in os.walk(root):
            for f in sorted(fs):
                if f in skip: continue
                p = os.path.join(dp, f); lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(ar); sums(os.path.join(SRC, "models"))
    print("wrote benchmark/metrics/android_ready; publish(B1)?", publish, "| DeepLab", d, "| UNet neg", u, "| ONNX bytes", dmeta["bytes"], "| artifacts", len(bench["summary"]["artifacts"]))


if __name__ == "__main__":
    main()
