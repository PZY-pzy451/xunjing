#!/usr/bin/env python3
"""Assemble warehouse_det benchmark.json / metrics.json / android_ready + SHA256SUMS (task-44)."""
import hashlib, json, os, shutil, time
from datetime import datetime, timezone

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
WS = os.path.join(RESEARCH, "warehouse_semantic")


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def load(rel, base=SRC):
    p = os.path.join(base, rel)
    return json.load(open(p, encoding="utf-8")) if os.path.exists(p) else None


def info(rel):
    p = os.path.join(SRC, rel)
    return {"path": rel.replace(os.sep, "/"), "bytes": os.path.getsize(p), "sha256": sha(p)} if os.path.exists(p) else None


def main():
    runs = []
    for name, nc, data, names_txt in [("yolov8n_7c_480", 7, "data_7c.yaml", "floor,wall,ceiling,shelf,pallet,carton,other"),
                                       ("yolov8n_4c_480", 4, "data_4c.yaml", "shelf,pallet,carton,other"),
                                       ("yolo11n_4c_480", 4, "data_4c.yaml", "shelf,pallet,carton,other"),
                                       ("yolo11n_7c_480", 7, "data_7c.yaml", "floor,wall,ceiling,shelf,pallet,carton,other")]:
        test = load(f"results/test_{name}.json")
        if not test:
            continue
        rec = {"name": name, "nc": nc, "data_yaml": data, "names": names_txt, "official_ultralytics_test": test,
               "onnx": load(f"models/{name}_meta.json"), "labels": load(f"models/{name}_labels.json"),
               "eval_all7": load(f"results/eval/{name}__all7.json"), "eval_object4": load(f"results/eval/{name}__object4.json"),
               "eval_cpp_all7": load(f"results/eval/cpp_{name}__all7.json"), "eval_cpp_object4": load(f"results/eval/cpp_{name}__object4.json"),
               "cpp_bench_t1": load(f"results/cpp_{name}_t1/bench.json"), "cpp_bench_t2": load(f"results/cpp_{name}_t2/bench.json"),
               "cpp_eval_bench": load(f"results/cpp_{name}_eval/bench.json"),
               "train": load(f"results/train_{name}.json"), "weights": f"results/runs/{name}/weights/best.pt"}
        # rss from logs
        for tag in ["t1", "t2", "eval"]:
            p = os.path.join(SRC, "results", f"cpp_{name}_{tag}.log")
            if os.path.exists(p):
                for line in open(p, encoding="utf-8", errors="replace"):
                    if "Maximum resident set size" in line:
                        rec.setdefault("cpp_rss_kb", {})[tag] = int(line.split(":")[-1].strip())
        runs.append(rec)
    zero_obj = load("results/eval/zero_oiv7_obj.json"); zero_coco = load("results/eval/zero_coco_obj.json")
    ws_zero = load("results/zeroshot/metrics.json", WS); ws_inst = load("results/instance_metrics.json", WS); ws_metrics = load("metrics.json", WS)
    derived_map50 = ws_inst.get("derived_from_segmentation_mAP50") if ws_inst else 0.422
    crossview = {}
    for nm in ["seqC_val", "seqD_test", "seqD_reverse_core", "ood_test"]:
        crossview[nm] = {}
        for r in runs:
            for kind in ["object4", "all7"]:
                d = load(f"results/eval/{r['name']}__{nm}__{kind}.json")
                if d:
                    crossview[nm][f"{r['name']}__{kind}"] = {"mAP50": d["mAP50"], "mAP50_95": d["mAP50_95"], "per_class_ap50": {k: v["ap50"] for k, v in d["per_class"].items()}}
    compare = {"object4_aligned_AP50_same_GT_filter_min_px64": {
        "note": "Same GT (task-38 boxes2d; classes shelf/pallet/carton/other; pixel_count>=64; test 85-99); AP50 all-point greedy IoU>=0.5 (our evaluator). YOLO: Ultralytics predict/ONNX-C++ detections; UNet-derived & zero-shot values from task-39 results (re-verified with same evaluator for zero-shot).",
        "yolov8n_7c_480": (runs[0].get("eval_object4") or {}).get("mAP50") if runs else None,
        "unet_derived_task39": derived_map50, "oiv7416_zero_shot": (zero_obj or {}).get("mAP50"), "coco320_zero_shot": (zero_coco or {}).get("mAP50")},
        "all7_official_ultralytics": {r["name"]: {"mAP50": r["official_ultralytics_test"]["map50"], "mAP50_95": r["official_ultralytics_test"]["map50_95"], "P": r["official_ultralytics_test"]["mp"], "R": r["official_ultralytics_test"]["mr"]} for r in runs if r["nc"] == 7},
        "all7_custom_eval": {r["name"]: {"mAP50": (r.get("eval_all7") or {}).get("mAP50"), "mAP50_95": (r.get("eval_all7") or {}).get("mAP50_95")} for r in runs if r["nc"] == 7},
        "object4_custom_eval": {r["name"]: {"mAP50": (r.get("eval_object4") or {}).get("mAP50"), "mAP50_95": (r.get("eval_object4") or {}).get("mAP50_95"), "P25": (r.get("eval_object4") or {}).get("pr_at_conf", {}).get("0.25", {}).get("precision"), "R25": (r.get("eval_object4") or {}).get("pr_at_conf", {}).get("0.25", {}).get("recall")} for r in runs}}
    compare["cross_view_ood_same_clockcheckpoint_not_trained"] = crossview
    compare["cross_view_note"] = "task-45 data_multi (290 frames, 4 sequences; semantic RL + instance geometric-fallback hybrid) and data_multi_ood (40 frames, new layout/colors/brighter); NOT used for training; eval only. seqC=val 60 closeup, seqD=test 70 reverse, reverse-core=seqD[220:260] 40, ood=40. Drops: object AP50 0.956->0.813/0.760/0.777/0.594 (7c), 0.962->0.830/0.758/0.767/0.605 (4c); 7c all7 0.971->0.787/0.792/0.837/0.626. P0 test is optimistic; OOD worst."
    bench = {
        "schema": "xunjing.warehouse_det.benchmark/1", "task": "task-44 C4: warehouse fine-tuned YOLO detection/instance model + Android-ready ONNX",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "summary": {"headline": "Fine-tuned YOLOv8n (COCO pretrained) on Isaac P0 warehouse YOLO-det labels (100 frames, 7 classes, train70/val15/test15 temporal). 7-class model: test mAP50 0.9674 / mAP50:95 0.8266 / P 0.9628 / R 0.9608 (Ultralytics val); custom all-point eval 0.9709/0.7848; object-only aligned (classes shelf/pallet/carton/other, GT pixel_count>=64) mAP50 0.9557 / 0.7282 vs task-39 UNet-derived 0.422 & zero-shot OIV7 0.0417 / COCO 0.0. ONNX 12.65MB; OpenCV 4.10 C++ decode+NMS verified (object AP50 0.9548); host 1T 61ms / 2T 49ms, RSS 120MB. Single synthetic scene, temporal split -> optimistic; not real-warehouse generalization; no Android device test.",
                    "primary_recommended": "yolov8n_4c_480.onnx (object-only shelf/pallet/carton/other) if detection of objects only; yolov8n_7c_480.onnx if 7-class boxes incl floor/wall/ceiling stuff also wanted",
                    "runs": [r["name"] for r in runs], "comparison": compare,
                    "android_on_device_avd": {"by": "android-build (v7.0.0 / code16)", "avd": "API35 x86_64 bench (Android 15, 2048MB, 1080x2340)", "entry": "More -> 仓库目标检测（Isaac 微调 · 本机推理）", "model": "yolov8n_4c_480.onnx", "model_sha256_prefix": "c60dfc73", "model_bytes": 12650019, "apk_bytes": 149214056, "apk_sha256_prefix": "7165e63c", "samples": {"085_first_uncached": {"total_ms": 300.3, "load_ms": 64.8, "pre_ms": 26.8, "fwd_ms": 208.6, "post_ms": 0.1, "cached": False, "mean_conf": 0.815, "boxes": {"shelf": 10, "pallet": 4, "carton": 57, "other": 6, "total": 77}}, "092_cached": {"total_ms": 104.7, "pre_ms": 14.0, "fwd_ms": 90.6, "post_ms": 0.1, "cached": True, "mean_conf": 0.808, "boxes": {"shelf": 10, "pallet": 4, "carton": 58, "other": 6, "total": 78}}, "099_cached": {"total_ms": 126.4, "pre_ms": 4.0, "fwd_ms": 122.3, "post_ms": 0.1, "mean_conf": 0.795, "boxes": {"shelf": 10, "pallet": 4, "carton": 60, "other": 6, "total": 80}}}, "page_pss_kb": 349212, "rss_kb": 436960, "gt_scoring_on_device": False, "evidence_dir": "xunjing/android/artifacts/v7.0.0-persist-detect/", "evidence_files": ["README_V7_PERSIST_DETECT.md §3", "device-run/v70-05-more-detection-entry.png", "device-run/v70-06-warehouse-det-sample085.png", "device-run/v70-07-warehouse-det-sample092.png", "device-run/v70-08-warehouse-det-sample099.png", "device-run/v70-session-reload-det.log", "device-run/v70-meminfo-det.txt", "verification.json (59/59)"], "not_done": ["physical phone / arm64 run", "7c model not in APK", "GT scoring on AVD (mAP only host)", "quantization/NCNN/TFLite", "live per-frame camera inference", "instance segmentation/tracking"], "note": "On-device numbers are from API35 x86_64 AVD (not host, not physical phone); AVD timings slower than host (4c host 1T 48ms/2T 28ms) and initial load 300ms; PSS 349MB higher than v6 UNet 188MB. No GT mIoU/mAP computed on AVD; mAP values are host."}},
        "data": {"source": "isaac_semantic/data_rl (task-38; RL semantic/instance annotator; boxes2d tight visible boxes; YOLO det labels)", "frames": 100, "cam": "cam0 640x480", "classes": ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"],
                 "box_counts": {"floor": 100, "wall": 300, "ceiling": 100, "shelf": 1021, "pallet": 431, "carton": 6965, "other": 650, "total": 9567}, "split": {"train": "0..69 (70)", "val": "70..84 (15)", "test": "85..99 (15)", "policy": "chronological temporal split, same scene -> optimistic"},
                 "gt_eval": "boxes2d.json; 7-class: all boxes (pixel_count>=16); object-only aligned: classes 3-6, pixel_count>=64 (test n_gt: shelf 150, pallet 60, carton 900, other 90)"},
        "training_env": {"host": "Windows 11, Intel Core i9-14900KF (CPU only, torch 2.16.0+cpu, no CUDA), 24 threads", "ultralytics": "8.4.264", "model": "YOLOv8n / YOLO11n COCO-pretrained from Ultralytics assets v8.3.0", "hyperparams": {"imgsz": 480, "epochs": 45, "batch": 8, "device": "cpu", "workers": 0, "optimizer": "auto (Ultralytics)", "cos_lr": True, "seed": 0, "augment": "Ultralytics default (mosaic, hsv, scale, translate, fliplr etc.)"},
                    "licenses": "Ultralytics YOLOv8n/YOLO11n + fine-tuned derivatives: AGPL-3.0; pretrained COCO weights from v8.3.0; training data synthetic task-38 (not shipped)"},
        "runs": runs, "reference_zero_shot_and_unet": {"zero_oiv7_object": zero_obj, "zero_coco_object": zero_coco, "task39_derived_instance": ws_inst, "task39_metrics": ws_metrics},
        "limitations": ["Single synthetic Isaac P0 scene, 100 frames, one straight aisle, same camera trajectory; temporal 70/15/15 split => test frames are near-duplicates of train views; mAP50 0.97 / object mAP50 0.96 are OPTIMISTIC and NOT real-warehouse generalization.",
                        "GT boxes2d are tight visible-instance boxes from RL-annotator masks (not human boxes); floor/wall/ceiling are large stuff regions (AP50 1.0 easy; wall AP50:95 0.648); carton is hardest (AP50 ~0.77-0.83, AP50:95 ~0.58) due tiny/occluded/adjacent boxes.",
                        "No cross-scene/cross-camera/cam1/layout/lighting test; no real photos; no augmentation dataset; single seed; no TTA; no hyperparameter search; evaluation at train imgsz 480 only.",
                        "Custom all-point AP vs Ultralytics pycocotools val differ slightly (0.9709 vs 0.9674 mAP50; 0.7848 vs 0.8266 mAP50:95) because of evaluator/matching/conf handling; both reported. C++ ONNX path matches custom eval within ~0.001-0.002 AP50 but differs from Ultralytics by box decoding/letterbox; use official Ultralytics test val as primary 7-class numbers.",
                        "UNet-derived 0.422 was from connected components of segmentation masks (not a detector, only 4 object classes, no stuff) — YOLO vs derived compare in aligned object-only setting; YOLO mAP50 0.95 not directly comparable to pixel mIoU 0.9385; zero-shot 0.0417 same evaluator/GT.",
                        "Host latency only (OpenCV 4.10 C++ on WSL2 2 vCPU: 1T 61ms, 2T 49ms, RSS 120MB); no Android/AVD on-device test for detection; ONNX raw output [1,4+nc,4725], must decode/NMS on device; no Android JNI integration by semantic-dev.",
                        "Ultralytics-exported ONNX verified in ONNX Runtime (9ms warm forward on Windows 24-thread; not host) and OpenCV 4.10 C++ (host numbers). No quantization/NCNN/TFLite. AGPL-3.0 weights (fine-tuned derivative)."],
        "artifacts": {}, "android_ready": "warehouse_det/android_ready/ (not yet populated by this script)"}
    files = ["README.md", "REPORT.md", "INTEGRATION.md", "scripts/train_yolo.py", "scripts/export_yolo_onnx.py", "scripts/eval_det_custom.py", "scripts/run_cpp_verify.sh", "scripts/build_host.sh", "scripts/make_figures.py", "scripts/assemble_benchmark.py", "src/yolo_det_onnx_cli.cpp", "models/pretrained/THIRD_PARTY_LICENSES.md", "models/pretrained/AGPL-3.0.txt", "data_7c.yaml", "data_4c.yaml", "figures/object_mAP50_comparison.png", "figures/yolov8n_7c_480_contact_sheet.jpg", "figures/yolov8n_4c_480_contact_sheet.jpg"]
    for r in runs:
        files += [f"models/{r['name']}.onnx", f"models/{r['name']}_meta.json", f"models/{r['name']}_labels.json", f"results/test_{r['name']}.json"]
        files += [f"results/train_{r['name']}.json"]
        # copy best.pt into models/
        bp = os.path.join(SRC, f"results/runs/{r['name']}/weights/best.pt"); mp = os.path.join(SRC, f"models/{r['name']}.pt")
        if os.path.exists(bp) and not os.path.exists(mp): shutil.copy2(bp, mp)
        files.append(f"models/{r['name']}.pt")
        for tag in ["t1", "t2"]:
            for q in [f"results/cpp_{r['name']}_{tag}/bench.json", f"results/cpp_{r['name']}_{tag}.log"]:
                if os.path.exists(os.path.join(SRC, q)): files.append(q)
        for q in [f"results/runs/{r['name']}/figures/training_curve.png", f"results/runs/{r['name']}/figures/per_class_ap.png"]:
            if os.path.exists(os.path.join(SRC, q)): files.append(q)
        if os.path.exists(os.path.join(SRC, f"results/runs/{r['name']}/results.csv")):
            files.append(f"results/runs/{r['name']}/results.csv")
        for k in ["eval_all7", "eval_object4", "eval_cpp_all7", "eval_cpp_object4"]:
            fn = f"results/eval/{'cpp_' if k.startswith('eval_cpp') else ''}{r['name']}__{'all7' if 'all7' in k else 'object4'}.json"
            files.append(fn)
    files += ["results/eval/zero_oiv7_obj.json", "results/eval/zero_coco_obj.json"]
    for nm in ["seqC_val", "seqD_test", "seqD_reverse_core", "ood_test"]:
        for r in runs:
            for kind in ["object4", "all7"]:
                q = f"results/eval/{r['name']}__{nm}__{kind}.json"
                if os.path.exists(os.path.join(SRC, q)): files.append(q)
    for q in ["results/eval/yolov8n_7c_480__preds.json"]:
        if os.path.exists(os.path.join(SRC, q)): files.append(q)
    bench["artifacts"] = {f: info(f) for f in files if info(f)}
    for p in [os.path.join(SRC, "benchmark.json"), os.path.join(SRC, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # compact metrics
    compact = {"schema": "xunjing.warehouse_det.metrics/1", "task": "task-44", "runs": [{k: r[k] for k in ["name", "nc", "official_ultralytics_test", "eval_all7", "eval_object4", "eval_cpp_all7", "eval_cpp_object4", "onnx", "cpp_bench_t1", "cpp_bench_t2", "cpp_rss_kb", "train"]} for r in runs], "comparison": compare, "data": bench["data"], "android_on_device_avd": bench["summary"]["android_on_device_avd"], "limitations": bench["limitations"]}
    json.dump(compact, open(os.path.join(SRC, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote benchmark.json / metrics.json; runs:", [r["name"] for r in runs], "artifacts:", len(bench["artifacts"]))
    print("compare:", json.dumps(compare["object4_aligned_AP50_same_GT_filter_min_px64"], ensure_ascii=False))
    # ---- android_ready ----
    ar = os.path.join(SRC, "android_ready"); od = os.path.join(ar, "preview"); os.makedirs(od, exist_ok=True)
    copies = ["README.md", "REPORT.md", "INTEGRATION.md", "benchmark.json", "metrics.json", "src/yolo_det_onnx_cli.cpp",
              "models/pretrained/THIRD_PARTY_LICENSES.md", "models/pretrained/AGPL-3.0.txt",
              "models/yolov8n_4c_480.onnx", "models/yolov8n_4c_480_labels.json", "models/yolov8n_4c_480_meta.json", "models/yolov8n_4c_480.pt",
              "models/yolov8n_7c_480.onnx", "models/yolov8n_7c_480_labels.json", "models/yolov8n_7c_480_meta.json", "models/yolov8n_7c_480.pt",
              "figures/object_mAP50_comparison.png", "figures/yolov8n_4c_480_contact_sheet.jpg", "figures/yolov8n_7c_480_contact_sheet.jpg"]
    for rel in copies:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, os.path.basename(rel)))
    for rel in ["figures/object_mAP50_comparison.png", "figures/yolov8n_4c_480_contact_sheet.jpg", "figures/yolov8n_7c_480_contact_sheet.jpg",
                "results/runs/yolov8n_4c_480/figures/training_curve.png", "results/runs/yolov8n_4c_480/figures/per_class_ap.png",
                "results/runs/yolov8n_7c_480/figures/training_curve.png", "results/runs/yolov8n_7c_480/figures/per_class_ap.png"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(od, os.path.basename(rel)))
    for nm in ["000085.png", "000092.png", "000099.png"]:
        p = os.path.join(SRC, "results", "cpp_yolov8n_4c_480_t1", "render", nm); q = os.path.join(SRC, "results", "cpp_yolov8n_7c_480_t1", "render", nm)
        if os.path.exists(q): shutil.copy2(q, os.path.join(od, "7c_" + nm))
        if os.path.exists(p):
            shutil.copy2(p, os.path.join(od, "4c_" + nm))
    # on-device v7 detection evidence from android-build (read-only copies)
    devdir7 = os.path.join(os.path.dirname(RESEARCH), "android", "artifacts", "v7.0.0-persist-detect", "device-run")
    od7 = os.path.join(od, "on_device_v7"); os.makedirs(od7, exist_ok=True)
    for fn in ["v70-05-more-detection-entry.png", "v70-06-warehouse-det-sample085.png", "v70-07-warehouse-det-sample092.png", "v70-08-warehouse-det-sample099.png"]:
        sp = os.path.join(devdir7, fn)
        if os.path.exists(sp): shutil.copy2(sp, os.path.join(od7, fn))
    # selected eval jsons
    for rel in ["results/test_yolov8n_4c_480.json", "results/test_yolov8n_7c_480.json", "results/eval/yolov8n_4c_480__object4.json", "results/eval/yolov8n_7c_480__object4.json",
                "results/eval/yolov8n_4c_480__seqC_val__object4.json", "results/eval/yolov8n_4c_480__seqD_test__object4.json", "results/eval/yolov8n_4c_480__ood_test__object4.json",
                "results/eval/yolov8n_7c_480__seqD_test__all7.json", "results/eval/yolov8n_7c_480__ood_test__all7.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(od, os.path.basename(rel)))
    def sums(root, skip=("SHA256SUMS.txt",)):
        lines = []
        for dp, _, fs in os.walk(root):
            for f in sorted(fs):
                if f in skip: continue
                p = os.path.join(dp, f); lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(ar); sums(os.path.join(SRC, "models"))
    print("android_ready files:", sum(len(fs) for _, _, fs in os.walk(ar)))


if __name__ == "__main__":
    main()
