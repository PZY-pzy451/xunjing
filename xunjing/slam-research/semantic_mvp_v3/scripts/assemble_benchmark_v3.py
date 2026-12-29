#!/usr/bin/env python3
"""Assemble benchmark.json (v3, task-21) from real outputs in results/."""
import hashlib
import json
import os
from datetime import datetime, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel, default=None):
    p = os.path.join(ROOT, rel)
    if not os.path.exists(p):
        return default
    return json.load(open(p, encoding="utf-8"))


def sha(rel):
    p = os.path.join(ROOT, rel)
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def info(rel):
    p = os.path.join(ROOT, rel)
    return {"path": rel, "bytes": os.path.getsize(p), "sha256": sha(rel)} if os.path.exists(p) else None


def slim_models(models, op_keys=("0.15", "0.20", "0.25", "0.30", "0.35", "0.45")):
    out = {}
    for k, m in models.items():
        rec = {kk: m[kk] for kk in ["map50", "map50_95", "num_gt_classes_present", "num_gt_boxes"] if kk in m}
        for kk in ["map50_common_subset", "map50_95_common_subset", "map50_new_subset", "map50_95_new_subset"]:
            if kk in m:
                rec[kk] = m[kk]
        ops = {}
        for ck in op_keys:
            op = m.get("operating_points", {}).get(ck)
            if op:
                ops[ck] = {kk: op[kk] for kk in ["tp", "fp", "fn", "precision", "recall", "f1"]}
        rec["operating_points"] = ops
        out[k] = rec
    return out


def main():
    cols = load("class_colors.json")
    tax = load("results/eval/oiv7subset__taxonomy.json")
    coco80 = load("results/eval/cocosubset__coco80.json")
    native = load("results/eval/oiv7subset__native_oiv7.json")
    fusion = load("results/eval/fusion.json")
    coco_ind = load("results/eval/cocoindoor__indoor_classes.json")
    summ = load("results/eval/summary.json")
    sel_oiv = load("results/oiv7_subset/selection.json")
    sel_coco = load("results/coco_indoor_subset/selection.json")
    test_log = open(os.path.join(ROOT, "results", "test_yolo.log"), encoding="utf-8", errors="replace").read()

    models = {}
    for nm, rel in [("oiv7_320", "models/yolov8n-oiv7-320.onnx"), ("oiv7_416", "models/yolov8n-oiv7-416.onnx"),
                    ("oiv7_640", "models/yolov8n-oiv7-640.onnx"),
                    ("coco_320", "../semantic_mvp/models/yolov8n-320.onnx"),
                    ("coco_416", "../semantic_mvp/models/yolov8n-416.onnx"),
                    ("coco_640", "../semantic_mvp/models/yolov8n-640.onnx")]:
        if os.path.exists(os.path.join(ROOT, rel)):
            models[nm] = {**info(rel), "input_size": int(nm.split("_")[1]),
                          "family": "oiv7-601" if nm.startswith("oiv7") else "coco-80"}

    latency = {}
    for nm in ["oiv7_320", "oiv7_416", "oiv7_640", "oiv7_320_core", "coco_320", "coco_416"]:
        latency[nm] = {}
        for t in [1, 2]:
            fn = f"results/bench/{nm}_t{t}.json"
            b = load(fn)
            if b:
                latency[nm][f"threads_{t}"] = {
                    "raw_file": fn, "threads": b["threads"], "warmup": b["warmup"], "iters": b["iters"],
                    "images": [x["file"] for x in b["images"]],
                    "aggregate": b["aggregate"], "load_ms": b["load_ms"],
                    "filter": "core" if nm.endswith("_core") else "all",
                }

    # per-class comparison table from fusion.json (already has gt, coco, oiv7, fused values)
    pct = fusion.get("per_class", [])
    key_table = [r for r in pct if r["gt"] > 0]
    key_table.sort(key=lambda r: (-r["gt"], r["taxonomy"]))

    oiv_sel = json.load(open(os.path.join(ROOT, "results", "oiv7_subset", "gt.json"), encoding="utf-8"))
    coco_sel = json.load(open(os.path.join(ROOT, "results", "coco_indoor_subset", "gt.json"), encoding="utf-8"))

    out = {
        "schema": "xunjing.semantic.benchmark/3",
        "case": "task-21: indoor-biased detection model study, same-data comparison, fixed per-class colors",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "detector_version": "xunjing-yolo/2.0.0",
        "summary": {
            "headline": "YOLOv8n-oiv7 (601 classes) adds valuable new indoor classes (cabinet/shelf, desk, door, window, curtain, lamp, box, ...) but is NOT a drop-in replacement for COCO YOLOv8n on common COCO classes. Best available: COCO primary + OIV7 auxiliary restricted to OIV7-only indoor classes (hybrid).",
            "key_numbers": {
                "coco_indoor_subset_200img_COCO80_mAP50": {k: coco80["models"][k]["map50"] for k in ["coco_320", "coco_416", "coco_640", "oiv7_320", "oiv7_416", "oiv7_640"]},
                "oiv7_indoor_subset_240img_unified37_mAP50": {k: tax["models"][k]["map50"] for k in ["coco_320", "coco_416", "coco_640", "oiv7_320", "oiv7_320_core", "oiv7_416", "oiv7_416_core", "oiv7_640"]},
                "oiv7_indoor_common_subset_mAP50": {k: tax["models"][k].get("map50_common_subset") for k in ["coco_320", "coco_416", "oiv7_320", "oiv7_416"]},
                "hybrid_fusion_unified37_mAP50": {k: fusion["variants"][k]["map50"] for k in ["fused_320", "fused_416", "fused_640"]},
                "oiv7_native_mAP50_124classes": {k: native["models"][k]["map50"] for k in ["oiv7_320", "oiv7_416", "oiv7_640"]},
                "host_latency_ms_1thread": {k: latency[k]["threads_1"]["aggregate"]["latency_ms"]["mean"] for k in latency if "threads_1" in latency[k]},
            },
            "recommendation": "A) timebox minimal: keep COCO-320 primary + fixed colors (class_colors.json coco80_fallback) + COCO indoor allowlist (47 ids) + conf 0.35. B) best quality: add OIV7-320 auxiliary with indoor_filter=3 (new_indoor 29 classes), conf 0.20-0.25, every 2-3 detections; keep COCO as primary. C) if single OIV7 only: use 416 with conf 0.20-0.25 and core allowlist; accept common-class drop.",
        },
        "environment": {
            "wsl": "Ubuntu 20.04.5 LTS WSL2, 2 logical CPUs (1 core x2 threads of Intel i9-14900KF), 1904 MB RAM + 5119 MB swap; g++ 9.4; OpenCV 4.10.0 source build (/opt/opencv-4.10.0)",
            "android_opencv": "4.10.0 (same as xunjing/android SDK)",
            "latency_protocol": "WSL2 host, OpenCV 4.10 DNN CPU, -O2, warmup 8 + 60 iters x 2 real indoor 640x480 images; full detect() = letterbox+blob+forward+decode+NMS; NOT phone performance.",
        },
        "tests": {"pass": int(test_log.split("RESULT: PASS=")[1].split()[0]) if "RESULT: PASS=" in test_log else None,
                  "fail": int(test_log.split("FAIL=")[1].split()[0]) if "FAIL=" in test_log else None,
                  "log": "results/test_yolo.log"},
        "models": models,
        "model_provenance": {
            "weights": [info("models/yolov8n-oiv7.pt")] if os.path.exists(os.path.join(ROOT, "models/yolov8n-oiv7.pt")) else [],
            "source_urls": {
                "weights": "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n-oiv7.pt",
                "classes": "https://storage.googleapis.com/openimages/v7/oidv7-class-descriptions-boxable.csv",
                "val_boxes": "https://storage.googleapis.com/openimages/v5/validation-annotations-bbox.csv",
                "val_images_meta": "https://storage.googleapis.com/openimages/2018_04/validation/validation-images-with-rotation.csv",
                "coco_val": "http://images.cocodataset.org/zips/val2017.zip ; http://images.cocodataset.org/annotations/annotations_trainval2017.zip",
                "ultralytics": "https://github.com/ultralytics/ultralytics",
            },
            "export": "ultralytics 8.4.264 / torch 2.16.0 / onnx 1.24.0 / onnxslim 0.1.101; export_models.py --weights models/yolov8n-oiv7.pt --sizes 320 416 640 --opset 12 (simplify=True, dynamic=False, batch=1, half=False, nms=False)",
            "input_shape": {"320": [1, 3, 320, 320], "416": [1, 3, 416, 416], "640": [1, 3, 640, 640]},
            "output_shape": {"320": [1, 605, 2100], "416": [1, 605, 3549], "640": [1, 605, 8400]},
            "class_count": 601,
            "class_count_note": "Ultralytics open-images-v7.yaml + downloaded oidv7-class-descriptions-boxable.csv both contain 601 boxable classes (0 Accordion .. 600 Zucchini); Google's docs round to 600. Model output attributes = 4 + 601 = 605.",
            "license": "YOLOv8n-oiv7 weights/ONNX: AGPL-3.0 (Ultralytics). COCO baseline same. OIV7/COCO datasets used for evaluation only (not shipped).",
        },
        "datasets": {
            "oiv7_indoor_subset": {
                "source": "Open Images V7 validation, annotation-only indoor selection (deterministic; not chosen by model outputs)",
                "num_images": oiv_sel["num_images"], "num_boxes": sum(len(v["boxes"]) for v in oiv_sel["images"].values()),
                "gt_file": "results/oiv7_subset/gt.json", "selection_file": "results/oiv7_subset/selection.json",
                "key_class_coverage": sel_oiv.get("key_class_coverage", {}),
                "notes": "OIV7 val is not in OIV7 train (clean for OIV7 model). COCO baseline may have seen some Flickr images in COCO train2017; overlap not measured. Thumbnails ~640px downloaded from Thumbnail300KURL (normalized GT boxes remain valid); licenses/authors recorded per image in selection.json. GT here excludes IsGroupOf/IsDepiction and uses Confidence==1.",
            },
            "coco_indoor_subset": {
                "source": "COCO val2017, annotation-only indoor selection (deterministic)",
                "num_images": coco_sel["num_images"], "num_boxes": sum(len(v["boxes"]) for v in coco_sel["images"].values()),
                "gt_file": "results/coco_indoor_subset/gt.json", "selection_file": "results/coco_indoor_subset/selection.json",
                "notes": "COCO val2017 is clean held-out for COCO model. OIV7 model may have seen some COCO val images during OIV7 pretraining (overlap not measured). iscrowd skipped.",
            },
            "prior_v1_clean_val_mini256": {"note": "v1 task-17 numbers (COCO model on first 256 val2017 images) remain in ../semantic_mvp/results/benchmark.json: COCO-320/416/640 mAP50 0.449/0.499/0.566. Different subset from the 200-image indoor subset, do not compare absolute values across subsets."},
        },
        "latency": latency,
        "accuracy": {
            "experiment_A_oiv7_indoor_subset_unified_taxonomy": {
                "description": "240 OIV7 val indoor images; GT mapped OIV7->unified indoor taxonomy (37 classes present; duplicate labels merged NMS 0.6); detections: COCO->taxonomy or OIV7->taxonomy (duplicates merged NMS 0.6); COCO-style AP, 101-pt, greedy match.",
                "models": slim_models(tax["models"]),
                "per_class_key_table": key_table,
                "raw_eval_file": "results/eval/oiv7subset__taxonomy.json",
            },
            "experiment_B_coco_indoor_subset_coco80": {
                "description": "200 COCO val2017 indoor images; COCO-80 GT; COCO model direct; OIV7 mapped OIV7->COCO-80 (defensible mapping only, merged NMS 0.7 per mapped class).",
                "models": slim_models(coco80["models"]),
                "raw_eval_file": "results/eval/cocosubset__coco80.json",
                "indoor_classes_only": {
                    "description": "Restricted to COCO indoor classes (GT & detections); 'allowlist' drops non-indoor COCO classes from detections.",
                    "variants": {k: {"all": {kk: v["all"][kk] for kk in ["map50", "map50_95"]},
                                     "allowlist": {kk: v["allowlist"][kk] for kk in ["map50", "map50_95"]},
                                     "op25_all": {kk: v["all"]["operating_points"]["0.25"][kk] for kk in ["tp", "fp", "fn", "precision", "recall"]},
                                     "op35_all": {kk: v["all"]["operating_points"]["0.35"][kk] for kk in ["tp", "fp", "fn", "precision", "recall"]},
                                     "op25_allow": {kk: v["allowlist"]["operating_points"]["0.25"][kk] for kk in ["tp", "fp", "fn", "precision", "recall"]},
                                     "op35_allow": {kk: v["allowlist"]["operating_points"]["0.35"][kk] for kk in ["tp", "fp", "fn", "precision", "recall"]}}
                                 for k, v in coco_ind["variants"].items()},
                    "raw_file": "results/eval/cocoindoor__indoor_classes.json",
                },
            },
            "experiment_C_oiv7_native_labels": {
                "description": "240 OIV7 val indoor images, native OIV7 labels (multi-label; IsGroupOf/IsDepiction excluded); OIV7 model evaluated per OIV7 class over 124 classes present. Supplementary: native labels overlap (Person/Man/Woman etc.).",
                "models": slim_models(native["models"]),
                "raw_eval_file": "results/eval/oiv7subset__native_oiv7.json",
            },
            "experiment_D_hybrid_fusion": {
                "description": "COCO primary (all taxonomy-mappable classes) + OIV7 auxiliary only for OIV7-only taxonomy classes (new_indoor, core allowlist used in eval; merged NMS 0.6); evaluated on 240 OIV7 indoor images unified taxonomy.",
                "variants": slim_models(fusion["variants"]),
                "new_only_taxonomy_classes": fusion["new_only_taxonomy_classes"],
                "per_class_key_table": fusion["per_class"],
                "raw_eval_file": "results/eval/fusion.json",
            },
            "evaluator_caveat": "Compact COCO-style evaluator in scripts/eval_v3.py (not pycocotools): 101-point interpolation, score-ordered greedy matching, IoU 0.50:0.05:0.95, AP over classes present in GT. Taxonomy mapping/merging is our evaluation construct (scripts/taxonomy.py); native AP is supplementary. Small GT counts (e.g., stairs/bathtub/toilet=2-5) make per-class AP noisy.",
        },
        "colors": {
            "file": "class_colors.json",
            "sha256": info("class_colors.json")["sha256"],
            "num_classes_oiv7": 601,
            "unique_colors": 601,
            "min_contrast_vs_dark_bg": cols["min_contrast_vs_bg"], "max_contrast": cols["max_contrast_vs_bg"],
            "dark_bg": cols["dark_background_reference"],
            "groups": cols["groups"],
            "allowlist_counts": {k: v["count"] for k, v in cols["allowlists"].items()},
            "coco80_indoor_allowlist_count": len(cols["coco80_fallback"]["indoor_allowlist"]["ids"]),
            "legend_png": ["results/legend/legend_indoor_core.png", "results/legend/legend_indoor_extended.png", "results/legend/legend_indoor_new_only.png"],
            "key_class_colors": {c["en"]: c["color"] for c in cols["classes"] if c["en"] in ["Person", "Chair", "Couch", "Table", "Kitchen & dining room table", "Television", "Laptop", "Bottle", "Mug", "Coffee cup", "Book", "Houseplant", "Bed", "Sink", "Cabinetry", "Shelf", "Box", "Door", "Window"]},
            "canonicalization": cols["canonicalization"],
        },
        "sample_comparison_images": {
            "dir": "results/compare/",
            "panels": "A COCO-320 baseline(conf .35) | B OIV7-320 core(conf .20) | C OIV7-416 core(conf .20) | D hybrid COCO-320 + OIV7-320 new-only(conf .20)",
            "files": ["living_room_tv_couch_compare.jpg", "kitchen_cabinets_sink_fridge_compare.jpg", "bookcase_person_books_compare.jpg", "living_room_dog_tv_compare.jpg"],
            "raw_detections_dir": "results/samples_v3/",
        },
        "android_recommendation": {
            "timebox_minimal": "Keep COCO yolov8n-320 primary; add class_colors.json; use coco80_fallback.classes colors + indoor_allowlist (47 ids); conf 0.35; no JNI changes needed.",
            "best_available_hybrid": "COCO-320/416 primary + OIV7-320/416 auxiliary only for new_indoor (29 classes, indoor_filter=3), conf 0.20-0.25, every 2-3 triggers; needs second handle + family-aware labels/colors (JSON or handle-aware JNI).",
            "single_model_oiv7": "OIV7-416 only, conf 0.20-0.25, core allowlist; accept major common-class accuracy drop; not recommended as sole replacement.",
            "thresholds": {"coco_primary": {"conf": 0.35, "iou": 0.45, "max_det": 50}, "oiv7_aux_new": {"conf": 0.20, "iou": 0.45, "max_det": 30}, "oiv7_single_416": {"conf": 0.20, "iou": 0.45, "max_det": 50}},
            "api_doc": "android_ready/README_ANDROID_V3.md",
            "arm64_compile_verified": "build/yolo_detector_v3_arm64.o (NDK 26.2.11394342 aarch64-linux-android29-clang++ -std=c++17 -O2 -Wall -Wextra, OpenCV Android 4.10 headers; 0 warnings)",
        },
        "caveats": [
            "Host = WSL2 2-vCPU; numbers are not phone FPS. No Android device/emulator measurement by semantic-dev; android-build must measure.",
            "OIV7 val subset is a deterministic annotation-selected indoor subset (not random over all 5000 val images); COCO subset is 200 images selected similarly. Per-class GT counts can be small; mAP is over classes present in GT.",
            "OIV7 val is clean for OIV7; COCO baseline may have seen some OIV7-val Flickr images in COCO train2017 (overlap not measured). COCO val is clean for COCO; OIV7 may have seen some COCO val images in OIV7 train (overlap not measured). Both models are public pretrained checkpoints; no fine-tuning was done.",
            "The unified 37-class taxonomy and OIV7->COCO-80 mapping are our evaluation constructs (scripts/taxonomy.py); taxonomy classes merge multiple native labels (e.g., Mug+Coffee cup->cup_mug; Table+Coffee table+Kitchen table->table; cabinet/shelf group). OIV7 native AP is reported separately and uses overlapping native labels.",
            "COCO-80 baseline gets AP=0 on OIV7-only taxonomy classes by construction (it has no such classes); that is a coverage difference, not a bug. Conversely OIV7->COCO-80 mapping only includes defensible mappings (44 COCO classes), so COCO classes without an OIV7 equivalent score 0 for OIV7.",
            "OIV7 class count is 601 (Ultralytics YAML + official oidv7-class-descriptions-boxable.csv); Google docs round to 600. Output attrs=605.",
            "OIV7 confidence scores are lower than COCO's for common objects; thresholds must be lower (0.20-0.25) and OIV7's overlapping hierarchy labels (Person/Man/Woman, Table/Coffee table, Couch/Studio couch) need canonicalization/allowlist for a clean UI (see class_colors.json canonicalization and allowlists).",
            "Latency measured with conf=0.25, iou=0.45, max_det=100, filter=all (plus one core variant); actual app conf/threshold and allowlist may change latency slightly (OIV7-320 core 29.8 vs 29.9 ms, negligible).",
            "No model fine-tuning, quantization, or other architectures (SUN RGB-D/NYUv2 fine-tuned detectors, YOLOv8s-oiv7, YOLO-World) were evaluated; only YOLOv8n-oiv7 and COCO YOLOv8n baseline. YOLOv8s-oiv7 / fine-tuned indoor models remain future options.",
            "Model weights (OIV7 and COCO) are AGPL-3.0 (Ultralytics); redistribution in APK triggers AGPL obligations or requires commercial license. Datasets evaluated only; not shipped in APK.",
        ],
        "artifacts_sha256": {},
    }

    for rel in ["models/yolov8n-oiv7-320.onnx", "models/yolov8n-oiv7-416.onnx", "models/yolov8n-oiv7-640.onnx",
                "models/yolov8n-oiv7.pt", "class_colors.json", "labels/labels_oiv7_601_zh.json",
                "labels/labels_coco80_zh.json", "labels/oiv7_allowlists.json",
                "results/test_yolo.log", "results/eval/fusion.json",
                "results/compare/kitchen_cabinets_sink_fridge_compare.jpg",
                "results/legend/legend_indoor_new_only.png"]:
        if os.path.exists(os.path.join(ROOT, rel)):
            out["artifacts_sha256"][rel] = {"bytes": os.path.getsize(os.path.join(ROOT, rel)), "sha256": sha(rel)}

    for p in [os.path.join(ROOT, "results", "benchmark.json"), os.path.join(ROOT, "benchmark.json")]:
        json.dump(out, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote benchmark.json (+ results/benchmark.json)")
    print("key numbers:")
    print(json.dumps(out["summary"]["key_numbers"], indent=1))


if __name__ == "__main__":
    main()
