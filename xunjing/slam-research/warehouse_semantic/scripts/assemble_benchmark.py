#!/usr/bin/env python3
"""Assemble benchmark.json / metrics.json / android_ready copy / SHA256SUMS for task-39."""
import hashlib
import json
import os
import shutil
from datetime import datetime, timezone

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
ISA = os.path.join(RESEARCH, "isaac_semantic")


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def info(rel):
    p = os.path.join(SRC, rel)
    return {"path": rel.replace(os.sep, "/"), "bytes": os.path.getsize(p), "sha256": sha(p)}


def load(rel, default=None):
    p = os.path.join(SRC, rel)
    if not os.path.exists(p):
        return default
    return json.load(open(p, encoding="utf-8"))


def main():
    mr = load("results/unet_small_rl/metrics.json")
    mf = load("results/unet_small/metrics.json")
    zs = load("results/zeroshot/metrics.json")
    inst = load("results/instance_metrics.json")
    instf = load("results/instance_metrics_fallback.json")
    cpp = load("results/cpp_eval.json")
    cppf = load("results/cpp_eval_fallback.json")
    cross = load("results/cross_label_eval.json")
    indep = load("results/independent_fallback_crosscheck.json")
    gen = load("results/generalization/eval_unet_rl_on_multi_ood.json")
    onnx_meta = load("models/warehouse_unet_small_meta.json")
    labels = load("models/warehouse_unet_small_labels.json")
    hist = load("results/unet_small_rl/history.json")
    isa_stats = load(os.path.join(ISA, "data_rl", "stats.json")) if os.path.exists(os.path.join(ISA, "data_rl", "stats.json")) else None
    isa_cross = None
    p = os.path.join(ISA, "results", "cross_validation_rl_vs_fallback.json")
    if os.path.exists(p):
        isa_cross = json.load(open(p, encoding="utf-8"))
    cpp1 = load("results/cpp_rl_t1/bench.json"); cpp2 = load("results/cpp_rl_t2/bench.json")

    summary = {
        "headline": "Trained UNetSmall from scratch (1.20M params, 4.83MB ONNX) on Isaac P0 synthetic warehouse 100-frame RL masks (train70/val15/test15 temporal). Held-out full-res test pixel mIoU 0.9385 / acc 0.9788 (7 classes); ONNX Runtime 0.9372; OpenCV 4.10 C++ 0.9358 (host 1T 36.1ms, 2T 20.2ms, RSS ~108MB). Zero-shot COCO-320 (0 dets) mIoU 0.0121 / OIV7-416 (Shelf/Bookcase only) 0.0869. Small synthetic single-scene, temporal split -> optimistic; NOT real-warehouse generalization; no Android device test; no instance head/YOLO-seg.",
        "primary_model": {"file": "models/warehouse_unet_small.onnx", "bytes": onnx_meta["bytes"], "sha256": onnx_meta["sha256"], "params": mr["params"], "input": [1, 3, 240, 320], "output": [1, 7, 240, 320], "output_type": "softmax probs"},
        "heldout_test_full_640x480": {"pixel_miou": round(mr["test_full"]["miou_present"], 4), "pixel_accuracy": round(mr["test_full"]["pixel_accuracy"], 4), "per_class_iou": {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in mr["test_full"]["per_class"].items()}},
        "val_full_miou": round(mr["val_full"]["miou_present"], 4), "best_val_miou_resized": round(mr["best_val_miou_resized"], 4), "best_epoch": mr["best_epoch"], "train_time_s": mr["train_time_s"],
        "onnx_runtime_test_miou": onnx_meta.get("ort_verification", {}).get("test_miou_full"),
        "opencv410_cpp": {"test_miou": cpp["cpp_opencv_vs_gt"]["miou_present"], "test_acc": cpp["cpp_opencv_vs_gt"]["pixel_accuracy"], "argmax_agreement_vs_pytorch": cpp["cpp_vs_pytorch_argmax_agreement"]["mean"], "threads1": cpp1, "threads2": cpp2},
        "zero_shot": {"coco320": {"miou": round(zs["models"]["coco320"]["miou_present"], 4), "raw_dets": zs["models"]["coco320"].get("raw_detection_counts"), "mapped": zs["models"]["coco320"].get("mapped_detection_counts")},
                      "oiv7416": {"miou": round(zs["models"]["oiv7416"]["miou_present"], 4), "raw_dets": zs["models"]["oiv7416"].get("raw_detection_counts"), "mapped": zs["models"]["oiv7416"].get("mapped_detection_counts"), "per_class_iou": {k: v["iou"] for k, v in zs["models"]["oiv7416"]["per_class"].items()}}},
        "derived_instance_mAP50": {"segmentation_components": inst.get("derived_from_segmentation_mAP50"), "per_class": {k: (v["ap50"] if v else None) for k, v in inst.get("derived_from_segmentation", {}).items()}, "zeroshot_oiv7416_mAP50": inst.get("zeroshot_oiv7416_mAP50"), "note": "supplementary; NOT an instance detector; floor/wall/ceiling excluded"},
        "label_version_robustness": {"rl_model_on_fallback_gt_miou": cross["rl_model_trained_on_data_rl"]["on_data_fallback_gt"]["miou"], "geom_model_on_rl_gt_miou": cross["geom_model_trained_on_data_fallback"]["on_data_rl_gt"]["miou"], "geom_model_on_fallback_gt_miou": cross["geom_model_trained_on_data_fallback"]["on_data_fallback_gt"]["miou"], "independent_geom_fallback_vs_rl_agreement": indep["vs_data_rl_agreement_mean"], "task38_rl_vs_fallback_agreement": (isa_cross or {})},
        "training": {"arch": "UNetSmall from scratch", "params": mr["params"], "epochs": mr["hyperparams"]["epochs"], "batch": mr["hyperparams"]["batch"], "lr": mr["hyperparams"]["lr"], "seed": mr["hyperparams"]["seed"], "input_wh": [320, 240], "train_time_s": mr["train_time_s"], "augment": mr["hyperparams"].get("augment"), "loss": mr["hyperparams"].get("loss"), "class_weights": mr.get("class_weights")},
        "data": {"root": "isaac_semantic/data_rl (task-38 RL annotator masks; primary)", "frames": 100, "cam": "cam0 640x480", "classes": mr["class_names"], "split": {"train": "0..69 (70)", "val": "70..84 (15)", "test": "85..99 (15)", "policy": "chronological temporal split, same scene -> optimistic"}, "mask_source": "Isaac Sim 6.2 RTX semantic/instance annotators (data_rl); semantic pure RL; instance 0.473% geom gap-fill (not used in semantic training)", "ignore_px_pct": 0.142, "class_pct_labeled": {"floor": 22.61, "wall": 4.12, "ceiling": 19.37, "shelf": 20.59, "pallet": 1.38, "carton": 24.68, "other": 7.26}, "nos": "single synthetic scene; no augmentation dataset; no real warehouse images; no cam1; no cross-scene split"},
        "android": {"onnx": "models/warehouse_unet_small.onnx (4.83 MB)", "opencv410_verified": True, "host_1t_ms": cpp1["preprocess_forward_post_ms"]["mean"] if cpp1 else None, "host_2t_ms": cpp2["preprocess_forward_post_ms"]["mean"] if cpp2 else None, "rss_mb": 108.4, "device_tested": "API35 x86_64 AVD (android-build v6.0.0/code15; on-device OpenCV DNN CPU); physical device & arm64 NOT tested", "integration_doc": "INTEGRATION.md", "recommendation": "optional experimental 'warehouse semantic' 2D overlay mode (implemented by android-build in v6.0.0); default off; do not replace OIV7/COCO main pipeline; no on-device mesh semantic/projection voting",
                    "on_device_avd": {"by": "android-build (task-27 v6.0.0 / code15)", "avd": "API35 x86_64 bench (Android 15, 2048MB, 1080x2340)", "entry": "More -> 仓库语义识别（Isaac 微调）", "model_sha256_prefix": "cad73939", "model_bytes": 4832612, "samples": {"085_first_uncached": {"total_ms": 294.2, "load_ms": 148.4, "pre_ms": 4.8, "fwd_ms": 127.9, "post_ms": 13.1, "cached": False, "mean_conf": 0.897}, "092_cached": {"total_ms": 58.0, "pre_ms": 1.2, "fwd_ms": 53.8, "post_ms": 2.9, "cached": True}, "099_cached": {"total_ms": 49.6, "pre_ms": 0.7, "fwd_ms": 45.1, "post_ms": 3.8, "cached": True}}, "page_pss_kb": 187781, "rss_kb": 284804, "gt_scoring_on_device": False, "evidence_dir": "xunjing/android/artifacts/v6.0.0-warehouse-semantic-nearfield/device-run/", "evidence_files": ["v60-02-warehouse-seg-sample085.png", "v60-03-warehouse-seg-sample092.png", "v60-04-warehouse-seg-sample099.png", "v60-04b-warehouse-limits.png", "v60-session-slamv2.log", "v60-logcat-slamv2.txt", "v60-meminfo-warehouse.txt", "README_V6_SEMANTIC_NEARFIELD.md §2"], "not_done": ["physical phone / arm64 run", "on-device mesh semantic colouring / projection voting (2D pixels only; v4 overlay not applied)", "live per-frame camera inference", "quantization/NCNN/TFLite"], "note": "On-device numbers are from AVD (not host, not physical phone); no GT mIoU was computed on AVD; mIoU 0.9385/0.9358 are host PyTorch/OpenCV-C++ vs GT."}},
        "generalization": {"source_file": "results/generalization/eval_unet_rl_on_multi_ood.json", "evaluated_by": "lead/root using our best.pt (results/unet_small_rl/best.pt); semantic-dev verified/file-recorded; NOT used for training", "protocol": "full 640x480, ignore 255, no TTA; task-45 data_multi (290 frames; seqC val 60 closeup, seqD test 70 reverse; semantic GT=RL annotator) and data_multi_ood (40 frames new layout/recolor/brighter; semantic GT=RL); data_multi/OOD instance masks are geometric-fallback hybrid (not used in semantic eval); this checkpoint never saw multi/OOD", "unet_rl_trained_on_data_rl": gen, "p0_test_reference": {"miou": round(mr["test_full"]["miou_present"], 4), "pixel_accuracy": round(mr["test_full"]["pixel_accuracy"], 4)},
                            "yolo_task44_same_data_rl_training": {"object4_AP50_AP50_95": {"p0_test": [0.9622, 0.7425], "seqC_val": [0.8302, 0.5701], "seqD_test": [0.7584, 0.4688], "seqD_reverse_core": [0.7673, 0.4781], "ood_test": [0.6046, 0.4186]}, "note": "4c YOLOv8n (shelf/pallet/carton/other); see ../warehouse_det/REPORT.md; 7c all7: P0 .9709 -> seqC .7870 / seqD .7915 / reverse-core .8367 / OOD .6256"},
                            "conclusion": "0.9385 (UNet) and 0.96-0.97 (YOLO) are ONLY on the same-scene temporal P0 test. The same UNet checkpoint drops to mIoU .7277 (seqC) / .5352 (seqD reverse) / .4836 (OOD) (acc .8650/.5773/.7065); per-class wall .525/.0688/.1219, pallet OOD .0904. Large OOD/new-view drop confirms synthetic-domain overfit; NOT real-warehouse generalization. v6 UI should add this limitation."},
    }
    files = ["models/warehouse_unet_small.onnx", "models/warehouse_unet_small_meta.json", "models/warehouse_unet_small_labels.json", "models/warehouse_unet_small.pt",
             "models/warehouse_unet_small_geomfallback.onnx", "models/warehouse_unet_small_geomfallback.pt", "models/warehouse_unet_small_geomfallback_meta.json", "models/warehouse_unet_small_geomfallback_labels.json",
             "README.md", "REPORT.md", "INTEGRATION.md", "src/models.py", "src/dataset.py", "src/seg_onnx_cli.cpp", "scripts/train_seg.py", "scripts/eval_ckpt.py", "scripts/export_onnx.py", "scripts/visualize_results.py",
             "scripts/evaluate_zeroshot.py", "scripts/derived_instance_eval.py", "scripts/cpp_eval_compare.py", "scripts/make_fallback_masks.py", "scripts/assemble_benchmark.py",
             "results/unet_small_rl/metrics.json", "results/unet_small_rl/history.json", "results/unet_small_rl/best.pt", "results/unet_small_rl/test_predictions.npz",
             "results/unet_small_rl/figures/contact_sheet.jpg", "results/unet_small_rl/figures/confusion_matrix.png", "results/unet_small_rl/figures/per_class_iou.png", "results/unet_small_rl/figures/training_curve.png",
             "results/unet_small/metrics.json", "results/unet_small/figures/contact_sheet.jpg",
             "results/zeroshot/metrics.json", "results/zeroshot/contact_sheet.jpg", "results/zeroshot/det_oiv7416.json", "results/zeroshot/det_coco320.json",
             "results/instance_metrics.json", "results/instance_metrics_fallback.json", "results/cpp_eval.json", "results/cpp_eval_fallback.json",
             "results/cross_label_eval.json", "results/independent_fallback_crosscheck.json", "results/cpp_rl_t1.log", "results/cpp_rl_t2.log", "results/train_unet_small_rl.log", "results/train_unet_small.log"]
    files.append("results/generalization/eval_unet_rl_on_multi_ood.json")
    bench = {
        "schema": "xunjing.warehouse_semantic.benchmark/1", "task": "task-39 C2: warehouse fine-tuning (lightweight segmentation, Android-ready ONNX)",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "summary": summary,
        "metrics_primary": mr, "metrics_geomfallback_trained": mf,
        "zeroshot_full": zs, "instance_metrics": inst, "instance_metrics_fallback": instf,
        "cpp_eval": cpp, "cpp_eval_fallback": cppf, "cross_label_eval": cross, "independent_fallback_crosscheck": indep,
        "onnx_meta": onnx_meta, "labels": labels, "training_history": hist.get("history", []),
        "dataset_task38_validation": load(os.path.join(ISA, "data_rl", "validation_report.json")) if os.path.exists(os.path.join(ISA, "data_rl", "validation_report.json")) else None,
        "task38_stats": isa_stats,
        "limitations": mr.get("notes", []) + [
            "100-frame single synthetic scene (Isaac P0 straight aisle) with temporal 70/15/15 split: held-out frames are later, visually near-identical views -> mIoU 0.94 is optimistic and NOT evidence of real-warehouse generalization.",
            "Labels = Isaac RTX RL semantic annotator (semantic pure RL; instance 0.473% geometric gap-fill, not used by semantic training); not human/sensor annotations; independent geometric fallback agrees 99.986% with data_rl.",
            "Only 7 classes (floor/wall/ceiling stuff; shelf/pallet/carton/other); other is heterogeneous; wall IoU lowest 0.847; thin shelf beams/small cartons/edges are main errors.",
            "No instance head / YOLO-seg trained; derived connected-component instance mAP50 0.422 is supplementary only (carton 0.083, shelf 0.20 due merging). No detection mAP claim for the seg model.",
            "No augmentation dataset, no cam1, no cross-scene/cross-layout test, single seed, no TTA/hyperparameter search/quantization/NCNN/TFLite/JNI/Android device test. Host OpenCV 4.10 C++ verified only; host numbers are WSL2 2-vCPU, not phone FPS.",
            "Earlier base24/384x288 training attempt OOM-aborted after ~8 epochs under machine memory pressure (not used); final base16/320x240 28-epoch run completed; per-epoch best.pt checkpointing added.",
            "License: from-scratch project weights; training data synthetic Isaac Sim per task-38; no external pretrained weights; PyTorch/torchvision BSD-3 toolchain, OpenCV Apache-2.0 runtime. Synthetic labels; do not claim real warehouse accuracy.",
        ],
        "artifacts": {f: info(f) for f in files if os.path.exists(os.path.join(SRC, f))},
    }
    for p in [os.path.join(SRC, "benchmark.json"), os.path.join(SRC, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    compact = {"schema": "xunjing.warehouse_semantic.metrics/1", "task": "task-39", "primary_model": summary["primary_model"], "heldout_test_full_640x480": summary["heldout_test_full_640x480"], "val_full_miou": summary["val_full_miou"], "onnx_runtime_test_miou": summary["onnx_runtime_test_miou"], "opencv410_cpp": summary["opencv410_cpp"], "zero_shot": summary["zero_shot"], "derived_instance_mAP50": summary["derived_instance_mAP50"], "label_version_robustness": summary["label_version_robustness"], "data": summary["data"], "android": summary["android"], "generalization": summary["generalization"], "limitations": summary["limitations"] if "limitations" in summary else bench["limitations"]}
    json.dump(compact, open(os.path.join(SRC, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # android_ready
    ar = os.path.join(SRC, "android_ready"); os.makedirs(os.path.join(ar, "preview"), exist_ok=True)
    copy_files = ["models/warehouse_unet_small.onnx", "models/warehouse_unet_small_meta.json", "models/warehouse_unet_small_labels.json", "models/warehouse_unet_small.pt",
                  "src/seg_onnx_cli.cpp", "INTEGRATION.md", "README.md", "REPORT.md", "benchmark.json", "metrics.json", "results/generalization/eval_unet_rl_on_multi_ood.json"]
    for rel in copy_files:
        shutil.copy2(os.path.join(SRC, rel), os.path.join(ar, os.path.basename(rel)))
    prev = ["results/unet_small_rl/figures/contact_sheet.jpg", "results/unet_small_rl/figures/confusion_matrix.png", "results/unet_small_rl/figures/per_class_iou.png", "results/unet_small_rl/figures/training_curve.png",
            "results/zeroshot/contact_sheet.jpg", "results/zeroshot/metrics.json", "results/instance_metrics.json", "results/cpp_eval.json"]
    for rel in prev:
        shutil.copy2(os.path.join(SRC, rel), os.path.join(ar, "preview", os.path.basename(rel)))
    # on-device evidence screenshots from android-build (read-only copy)
    xj = os.path.dirname(RESEARCH)
    devdir = os.path.join(xj, "android", "artifacts", "v6.0.0-warehouse-semantic-nearfield", "device-run")
    od = os.path.join(ar, "preview", "on_device"); os.makedirs(od, exist_ok=True)
    for fn in ["v60-02-warehouse-seg-sample085.png", "v60-03-warehouse-seg-sample092.png", "v60-04-warehouse-seg-sample099.png", "v60-04b-warehouse-limits.png"]:
        sp = os.path.join(devdir, fn)
        if os.path.exists(sp):
            shutil.copy2(sp, os.path.join(od, fn))
    def sums(root, skip=("SHA256SUMS.txt",)):
        lines = []
        for dp, _, fs in os.walk(root):
            for f in sorted(fs):
                if f in skip: continue
                p = os.path.join(dp, f)
                lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(ar); sums(os.path.join(SRC, "models"))
    print("wrote benchmark.json, metrics.json, android_ready/; artifacts:", len(bench["artifacts"]))
    print("primary:", summary["primary_model"]["bytes"], summary["primary_model"]["sha256"][:16], "| test mIoU", summary["heldout_test_full_640x480"]["pixel_miou"], "| C++", summary["opencv410_cpp"]["test_miou"], "| android_ready files", len(os.listdir(ar)))


if __name__ == "__main__":
    main()
