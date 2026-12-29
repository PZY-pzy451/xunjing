#!/usr/bin/env python3
"""Assemble benchmark.json / metrics.json / android_ready + SHA256SUMS for task-47 (home indoor 24-class detection)."""
import hashlib, json, os, shutil
from datetime import datetime, timezone

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
FT = "yolov8n_home24_480"
ZS24 = "yolov8n_zeroshot24_480"
ZS80 = "yolov8n_coco80_480"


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
    labels = load("labels.json"); stats = load("stats.json"); split = load("split.json")
    zero = load("results/eval/zero_shot_coco_obj24.json"); zero_cpp = load("results/eval/cpp_zeroshot24_obj24.json"); zero_cpp80 = load("results/eval/cpp_zero_shot_coco_obj24.json")
    ft = load("results/eval/ft_home24_obj24.json"); official = load(f"results/test_{FT}.json")
    zs24 = load(f"models/{ZS24}_meta.json"); zs24l = load(f"models/{ZS24}_labels.json"); zs80 = load(f"models/{ZS80}_meta.json")
    ft_meta = load(f"models/{FT}_meta.json"); train = load(f"results/train_{FT}.json")
    cpp1 = load(f"results/cpp_{ZS24}_t1/bench.json"); cpp2 = load(f"results/cpp_{ZS24}_t2/bench.json"); cppe = load(f"results/cpp_{ZS24}_eval/bench.json")
    z80b1 = load(f"results/cpp_{ZS80}_t1/bench.json"); z80b2 = load(f"results/cpp_{ZS80}_t2/bench.json")
    rss = {}
    for tag in ["t1", "t2", "eval"]:
        p = os.path.join(SRC, "results", f"cpp_{ZS24}_{tag}.log")
        if os.path.exists(p):
            for line in open(p, encoding="utf-8", errors="replace"):
                if "Maximum resident set size" in line: rss[tag] = int(line.split(":")[-1].strip())
    on_device = {
        "by": "android-build (v8.0.0 / code17)", "avd": "API35 x86_64 bench (Android 15, 2048MB, 1080x2340)", "entry": "More -> 家庭室内物品检测（真实 COCO 24 类）",
        "model": "yolov8n_zeroshot24_480.onnx", "model_bytes": zs24["bytes"], "model_sha256": zs24["sha256"],
        "apk": {"file": "xunjing-mono-slam-8.0.0-release.apk", "bytes": 150010443, "sha256": "8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5", "arm64_only_clean_build": True},
        "bench_apk": {"file": "xunjing-mono-slam-8.0.0-x86_64-bench.apk", "bytes": 184251545, "sha256_prefix": "c7c0b687"},
        "verification": "55/55 PASS", "samples": {
            "540502": {"wh": [640, 427], "first_uncached": True, "total_ms": 606.2, "load_ms": 290.2, "pre_ms": 8.5, "fwd_ms": 307.4, "post_ms": 0.1, "mean_conf": 0.510, "boxes": 3, "classes": "dining table 1, microwave 1, refrigerator 1"},
            "037740": {"wh": [640, 480], "cached": True, "total_ms": 118.1, "pre_ms": 4.1, "fwd_ms": 113.9, "post_ms": 0.1, "mean_conf": 0.601, "boxes": 8, "classes": "chair 1, couch 1, potted plant 1, dining table 1, tv 2, mouse 1, book 1"},
            "445658": {"wh": [640, 427], "cached": True, "total_ms": 115.6, "pre_ms": 4.5, "fwd_ms": 111.0, "post_ms": 0.1, "mean_conf": 0.646, "boxes": 6, "classes": "microwave 1, oven 2, refrigerator 1, bottle 1, bowl 1"},
            "000632": {"wh": [640, 483], "cached": True, "total_ms": 104.3, "pre_ms": 5.5, "fwd_ms": 98.8, "post_ms": 0.1, "mean_conf": 0.528, "boxes": 8, "classes": "chair 1, potted plant 2, bed 1, tv 2, book 2"},
            "571804": {"wh": [640, 426], "cached": True, "total_ms": 135.5, "pre_ms": 9.6, "fwd_ms": 125.8, "post_ms": 0.1, "mean_conf": 0.442, "boxes": 4, "classes": "bottle 1, cup 1, bowl 2"}},
        "total_boxes_5_samples": 29, "avg_boxes_per_sample": 5.8, "note_on_box_count": "host 106-test avg 4.5 boxes/frame @ conf .25; these 5 samples are object-rich -> 5.8 avg (3/8/6/8/4), not a discrepancy; AVD conf .25/NMS .45",
        "page_pss_kb": 213530, "rss_kb": 304720, "gt_scoring_on_device": False,
        "early_coco320_prototype": {"boxes": [2, 5, 4, 4, 2], "note": "existing COCO-320+allowlist MonoYolo conf .35 prototype: only 2/5/4/4/2 boxes; NOT final; evidence session_20261228_165918.log; final APK uses zero-shot24 480 ONNX"},
        "also": ["old warehouse_det assets removed from APK; research warehouse_det/ preserved", "fine-tuned model NOT in APK (page states negative result)", "v6 UNet semantic page kept as 'old demo'", "v7 persistence/prior regression passed (120/120 tracking; prior 76 matches/69 inliers)"],
        "evidence_dir": "xunjing/android/artifacts/v8.0.0-home-indoor-det/", "evidence_files": ["README_V8_HOME_INDOOR_DET.md §5", "v80-01-home-det-sample540502.png", "v80-02-home-det-sample037740.png", "v80-03-home-det-sample445658.png", "v80-04-home-det-sample000632.png", "v80-05-home-det-sample571804.png", "v80-session-zeroshot-regression.log", "v80-meminfo-det.txt", "verification.json (55/55)"],
        "not_done": ["physical phone / arm64 run (AVD x86_64 only)", "GT scoring on AVD (AP only host)", "quantization/NCNN/TFLite", "live per-frame camera inference", "instance segmentation/tracking"],
        "note": "On-device numbers are from API35 x86_64 AVD (not host, not physical phone); AVD timings slower than host (52.5ms/31.9ms) and first call includes 290ms model load; AVD has no GT AP. mAP values are host-only."}
    # recommendation: zero-shot24 wins (0.5630 > 0.4730)
    rec = {"choice": "zero_shot_coco_pretrained_24class_allowlist", "model": f"models/{ZS24}.onnx", "model_bytes": zs24["bytes"], "model_sha256": zs24["sha256"],
           "why": "COCO-pretrained YOLOv8n (80-class) with 24 target class channels selected gives held-out mAP50 0.5630; fine-tuning 489 imgs/epochs1-7 was WORSE (custom mAP50 0.4730; official 0.4932) -> choose best (zero-shot/allowlist) honestly. The 24-class ONNX output [1,28,4725] fits v8's 24-class decoder unchanged.",
           "zero_shot_mAP50": zero["mAP50"], "zero_shot_mAP50_95": zero["mAP50_95"], "fine_tune_mAP50": ft["mAP50"], "fine_tune_mAP50_95": ft["mAP50_95"],
           "fine_tune_official_mAP50": official["map50"] if official else None, "fine_tune_official_mAP50_95": official["map50_95"] if official else None}
    pc = {}
    if ft and zero:
        for k in zero["per_class"]:
            pc[k] = {"n_gt": zero["per_class"][k]["n_gt"], "zero_shot_AP50": zero["per_class"][k]["ap50"], "zero_shot_AP50_95": zero["per_class"][k]["ap50_95"], "fine_tuned_AP50": ft["per_class"].get(k, {}).get("ap50"), "fine_tuned_AP50_95": ft["per_class"].get(k, {}).get("ap50_95")}
    bench = {
        "schema": "xunjing.home_indoor_det.benchmark/1", "task": "task-47 C6: real home-indoor detection data + YOLOv8n (24 classes; replace warehouse 4c in Android v8)",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "summary": {"headline": "Real COCO val2017 home-indoor subset (24 household classes; 699 selected images: train 489 / val 104 / test 106; 3844/954/920 instances). COCO-pretrained YOLOv8n zero-shot (24-class allowlist): held-out test mAP50 0.5630 / mAP50:95 0.3947 (custom all-point); zero-shot24 ONNX OpenCV C++ 0.5631/0.3939; host 1T 52.5ms / 2T 31.9ms, RSS ~114MB. Fine-tuning attempt (489 train imgs) was WORSE: best epoch 1 val, stopped at epoch 7/14; custom mAP50 0.4730 / 0.3252; official Ultralytics 0.4932 / 0.3388 -> not recommended, recorded as negative result. Recommended: COCO-pretrained zero-shot + 24-class allowlist ONNX (yolov8n_zeroshot24_480.onnx).",
                    "recommended": rec, "comparison": {"zero_shot_custom": {"mAP50": zero["mAP50"], "mAP50_95": zero["mAP50_95"], "P25": zero["pr_at_conf"]["0.25"]["precision"], "R25": zero["pr_at_conf"]["0.25"]["recall"], "P5": zero["pr_at_conf"]["0.5"]["precision"], "R5": zero["pr_at_conf"]["0.5"]["recall"]},
                                                      "fine_tuned_custom": {"mAP50": ft["mAP50"], "mAP50_95": ft["mAP50_95"], "P25": ft["pr_at_conf"]["0.25"]["precision"], "R25": ft["pr_at_conf"]["0.25"]["recall"], "P5": ft["pr_at_conf"]["0.5"]["precision"], "R5": ft["pr_at_conf"]["0.5"]["recall"]},
                                                      "fine_tuned_official": {"mAP50": official["map50"], "mAP50_95": official["map50_95"], "P": official["mp"], "R": official["mr"]} if official else None,
                                                      "zero_shot_cpp_opencv": {"mAP50": zero_cpp["mAP50"], "mAP50_95": zero_cpp["mAP50_95"], "P25": zero_cpp["pr_at_conf"]["0.25"]["precision"], "R25": zero_cpp["pr_at_conf"]["0.25"]["recall"]}, "per_class": pc}},
        "data": {"source": "COCO val2017 (images + instances_val2017.json); official COCO val split, held out from COCO train2017; 5000 images total", "download": "annotations_trainval2017.zip 252,907,541 B from S3 mirror; selected 699 val2017 images fetched individually from official COCO/S3 URLs (full 778MB val2017.zip not used; timebox); cache .cache/annotations_trainval2017.zip & .cache/images/", "selected_images": 699, "split": {"train": 489, "val": 104, "test": 106}, "instances": {"train": 3844, "val": 954, "test": 920}, "classes_24": labels["classes"], "selection_criteria": stats["criteria"], "selection_note": "COCO has no home/indoor flag. Candidate = strong indoor seed (couch/bed/dining table/tv/refrigerator/oven/microwave/sink/toaster/toilet; bbox>=0.8% img or >=2 seeds) + >=3 target instances + >=2 target classes + ZERO outdoor-indicator COCO classes (car/bus/truck/motorcycle/bicycle/boat/airplane/train/traffic light/stop sign/bench/fire hydrant/parking meter). 699/5000 candidates; class-coverage-first random split 489/104/106 (seed 20261229). Contact sheet spot-check: mostly residential kitchens/living rooms/bedrooms/bathrooms; some retail/display/storage interiors may remain; NOT verified private homes; no person/pets/vehicle classes.", "stats": stats},
        "training": {"fine_tune_attempt": {"model": "YOLOv8n COCO-pretrained -> 24 classes", "command": f"scripts/train_yolo.py --model models/pretrained/yolov8n.pt --data data_home24.yaml --imgsz 480 --epochs 14 --batch 8 --name {FT} --seed 0", "imgsz": 480, "batch": 8, "epochs_planned": 14, "epochs_run": 7, "stopped": "early-stopped at epoch 7/14 (best val = epoch 1, val mAP50 0.4336; later val mAP50 0.359-0.387) because clearly below zero-shot baseline 0.563; not hard-trained further", "seed": 0, "device": "cpu", "optimizer": "Ultralytics auto (default)", "train_seconds": train.get("train_seconds") if train else None, "hardware": "Windows, Intel i9-14900KF CPU-only, torch 2.16.0+cpu, ultralytics 8.4.264", "history_csv": "results/runs/yolov8n_home24_480/results.csv", "outcome": "NEGATIVE: fine-tune degraded accuracy vs COCO zero-shot (custom 0.4730 vs 0.5630 mAP50; official 0.4932). Likely causes: small data 489 imgs, short schedule, 80->24 head reinit + default LR, class imbalance/rare classes, catastrophic forgetting; COCO-pretrained already same-domain/classes."}, "zero_shot": {"model": "YOLOv8n COCO-pretrained (models/pretrained/yolov8n.pt, 80 classes) mapped to 24 target classes; evaluated with custom all-point evaluator; no fine-tuning"}, "baseline_style": "same COCO domain/classes (val2017 images unseen in COCO train2017); NOT a cross-domain comparison"},
        "models": {"recommended_zeroshot24": zs24, "recommended_labels": zs24l, "raw_zeroshot80": zs80, "fine_tuned_24class": ft_meta, "fine_tuned_labels": load(f"models/{FT}_labels.json")},
        "metrics": {"zero_shot_custom_all_point": zero, "zero_shot_cpp_opencv24": zero_cpp, "zero_shot_cpp_coco80": zero_cpp80, "fine_tuned_custom_all_point": ft, "fine_tuned_official_ultralytics": official,
                    "cpp_bench_zeroshot24_t1": cpp1, "cpp_bench_zeroshot24_t2": cpp2, "cpp_bench_zeroshot24_eval": cppe, "cpp_bench_zeroshot80_t1": z80b1, "cpp_bench_zeroshot80_t2": z80b2, "cpp_rss_kb_zeroshot24": rss},
        "on_device": on_device,
        "limitations": ["COCO val2017 subset (not a new home dataset; not collected by us; not a full home-scene benchmark). Official COCO val is disjoint from COCO train2017; zero-shot baseline is same-domain/same-class (COCO-pretrained YOLOv8n) — so this is a fair 24-class allowlist baseline, not cross-domain generalization evidence. Real home deployment still needs home-collected images / cross-domain evaluation.",
                        "COCO has no home/indoor tag: heuristic selection (strong indoor seeds + target-rich + no outdoor indicators) yields 699/5000 candidates; contact sheet shows mostly residential kitchens/living/bedroom/bathroom, but some retail/display/storage interiors remain (e.g. 000000571804 is a display shelf; 000000466986 store/kitchen); not verified as private homes; no person/pets; images are Flickr-style web photos. No depth/3D; single-image 2D boxes only.",
                        "Fine-tune was WORSE than COCO zero-shot (custom mAP50 0.4730 vs 0.5630; official 0.4932; stopped at epoch 7). Do NOT deploy fine-tuned weight as primary; recorded as negative result (small data 489 imgs, short schedule, head reinit/default LR, class imbalance/forgetting). Fine-tuned ONNX is included only as reference. Recommended model is COCO-pretrained + 24-class allowlist (zero-shot), not our trained weight.",
                        "Metrics are all-point custom AP (greedy per-image/class IoU, 10 thresholds) vs official Ultralytics pycocotools-style val for fine-tuned; zero-shot baseline has no official Ultralytics val (80-class head mismatch) and was evaluated with the same custom evaluator on the same GT/test as fine-tuned custom numbers. C++ OpenCV zero-shot24 matches custom within 0.001 mAP50. Rare classes: test n_gt toaster 2, teddy bear 3, toilet 5, cell phone 6, bed 7, mouse 7, microwave 7, clock 9 -> per-class AP noisy; hard classes book .133, vase .241, cup .358, clock .359, chair .448, remote .453, bottle .466, bowl .465.",
                        "Samples: 5 held-out test images copied for demo/report (540502 kitchen, 037740 living/desk, 445658 kitchen, 000632 bedroom, 571804 bathroom/display). COCO annotations CC BY 4.0; images have Flickr per-image licenses (not redistributed except these 5 sample images; training cache/dataset remains local).",
                        "Android v8.0.0/code17 integration DONE by android-build: zero-shot24 ONNX (same SHA) in APK; API35 x86_64 AVD on-device 5 samples: first 606.2ms (load 290.2/fwd 307.4), cached 104.3-135.5ms, 29 boxes/5 imgs (3/8/6/8/4; host 106-img avg 4.5/frame), PSS 213,530kB/RSS 304,720kB, no FATAL/OOM; AVD has NO GT scoring (mAP remains host-only); physical/arm64 NOT tested; old warehouse_det assets removed from APK (research kept); fine-tuned model NOT in APK. Host C++ latency/RSS: 1T 52.5ms / 2T 31.9ms, RSS ~114MB. Ultralytics YOLOv8n COCO pretrained + derivatives AGPL-3.0 (see licenses)."],
        "artifacts": {}}
    files = ["README.md", "REPORT.md", "INTEGRATION.md", "labels.json", "stats.json", "split.json", "gt.json", "data_home24.yaml", "contact_sheet.jpg", "samples/sample_list.json",
             "scripts/prepare_coco_indoor.py", "scripts/train_yolo.py", "scripts/export_yolo_onnx.py", "scripts/export_zeroshot.py", "scripts/export_zeroshot24.py", "scripts/eval_home_det.py", "scripts/make_figures_home.py", "scripts/assemble_benchmark.py", "scripts/run_cpp_verify_home.sh", "scripts/run_cpp_verify_zeroshot.sh", "scripts/run_cpp_verify_zeroshot24.sh", "scripts/build_host.sh", "src/yolo_det_onnx_cli.cpp",
             "models/pretrained/yolov8n.pt", "models/pretrained/yolo11n.pt", "models/pretrained/AGPL-3.0.txt", "models/pretrained/THIRD_PARTY_LICENSES.md",
             f"models/{ZS24}.onnx", f"models/{ZS24}_meta.json", f"models/{ZS24}_labels.json", f"models/{ZS80}.onnx", f"models/{ZS80}_meta.json", f"models/{ZS80}_labels.json",
             f"models/{FT}.onnx", f"models/{FT}_meta.json", f"models/{FT}_labels.json", f"models/{FT}.pt", "models/SHA256SUMS.txt",
             f"results/test_{FT}.json", f"results/train_{FT}.json", f"results/runs/{FT}/results.csv", f"results/runs/{FT}/figures/training_curve.png", f"results/runs/{FT}/figures/per_class_ap.png",
             "results/eval/zero_shot_coco_obj24.json", "results/eval/zero_shot_coco_preds.json", "results/eval/ft_home24_obj24.json", "results/eval/ft_home24_preds.json", "results/eval/cpp_zeroshot24_obj24.json", "results/eval/cpp_zero_shot_coco_obj24.json",
             f"results/cpp_{ZS24}_eval/bench.json", f"results/cpp_{ZS24}_t1/bench.json", f"results/cpp_{ZS24}_t2/bench.json", f"results/cpp_{ZS24}_eval.log", f"results/cpp_{ZS24}_t1.log", f"results/cpp_{ZS24}_t2.log",
             f"results/cpp_{ZS80}_t1/bench.json", f"results/cpp_{ZS80}_t2/bench.json", f"results/train_{FT}.log", "figures/ft_vs_zeroshot.png", "figures/finetune_samples_contact_sheet.jpg"]
    for s in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg"]:
        files.append("samples/" + s)
    for f in files:
        if os.path.exists(os.path.join(SRC, f)): bench["artifacts"][f] = info(f)
    for p in [os.path.join(SRC, "benchmark.json"), os.path.join(SRC, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    compact = {"schema": "xunjing.home_indoor_det.metrics/1", "task": "task-47", "summary": bench["summary"], "data": {k: bench["data"][k] for k in ["source", "download", "split", "instances", "classes_24", "selection_criteria", "selection_note"]}, "training": bench["training"], "models": bench["models"], "zero_shot_custom": zero, "zero_shot_cpp_opencv24": zero_cpp, "fine_tuned_custom": ft, "fine_tuned_official": official, "cpp_bench_zeroshot24_t1": cpp1, "cpp_bench_zeroshot24_t2": cpp2, "on_device": on_device, "limitations": bench["limitations"]}
    json.dump(compact, open(os.path.join(SRC, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    # android_ready
    ar = os.path.join(SRC, "android_ready"); os.makedirs(os.path.join(ar, "samples"), exist_ok=True); os.makedirs(os.path.join(ar, "preview"), exist_ok=True); os.makedirs(os.path.join(ar, "reference_finetuned"), exist_ok=True); os.makedirs(os.path.join(ar, "reference_coco80"), exist_ok=True)
    copies = [f"models/{ZS24}.onnx", f"models/{ZS24}_meta.json", f"models/{ZS24}_labels.json", "labels.json", "src/yolo_det_onnx_cli.cpp", "INTEGRATION.md", "README.md", "REPORT.md", "benchmark.json", "metrics.json", "samples/sample_list.json", "models/pretrained/AGPL-3.0.txt", "models/pretrained/THIRD_PARTY_LICENSES.md"]
    for rel in copies:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, os.path.basename(p)))
    for rel in [f"models/{FT}.onnx", f"models/{FT}_meta.json", f"models/{FT}_labels.json", f"models/{FT}.pt", f"results/test_{FT}.json", f"results/eval/ft_home24_obj24.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "reference_finetuned", os.path.basename(p)))
    for rel in [f"models/{ZS80}.onnx", f"models/{ZS80}_meta.json", f"models/{ZS80}_labels.json", "results/eval/cpp_zero_shot_coco_obj24.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "reference_coco80", os.path.basename(p)))
    for fn in ["000000540502.jpg", "000000037740.jpg", "000000445658.jpg", "000000000632.jpg", "000000571804.jpg"]:
        p = os.path.join(SRC, "samples", fn)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "samples", fn))
    for rel in ["figures/ft_vs_zeroshot.png", "figures/finetune_samples_contact_sheet.jpg", "contact_sheet.jpg", f"results/runs/{FT}/figures/training_curve.png", f"results/runs/{FT}/figures/per_class_ap.png",
                "results/eval/zero_shot_coco_obj24.json", "results/eval/ft_home24_obj24.json", f"results/test_{FT}.json", "results/eval/cpp_zeroshot24_obj24.json", "results/eval/cpp_zero_shot_coco_obj24.json", "stats.json", "split.json"]:
        p = os.path.join(SRC, rel)
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "preview", os.path.basename(p)))
    for fn in ["000000540502", "000000037740", "000000445658", "000000000632", "000000571804"]:
        p = os.path.join(SRC, "results", f"cpp_{ZS24}_t1", "render", fn + ".png")
        if os.path.exists(p): shutil.copy2(p, os.path.join(ar, "samples", "render_" + fn + ".png"))
    # on-device v8 screenshots from android-build (read-only copies)
    devdir8 = os.path.join(os.path.dirname(RESEARCH), "android", "artifacts", "v8.0.0-home-indoor-det", "device-run")
    od8 = os.path.join(ar, "preview", "on_device_v8"); os.makedirs(od8, exist_ok=True)
    for fn in ["v80-01-home-det-sample540502.png", "v80-02-home-det-sample037740.png", "v80-03-home-det-sample445658.png", "v80-04-home-det-sample000632.png", "v80-05-home-det-sample571804.png"]:
        sp = os.path.join(devdir8, fn)
        if os.path.exists(sp): shutil.copy2(sp, os.path.join(od8, fn))
    def sums(root, skip=("SHA256SUMS.txt",)):
        lines = []
        for dp, _, fs in os.walk(root):
            for f in sorted(fs):
                if f in skip: continue
                p = os.path.join(dp, f); lines.append(f"{sha(p)}  {os.path.relpath(p, root).replace(os.sep, '/')}")
        open(os.path.join(root, "SHA256SUMS.txt"), "w", encoding="utf-8", newline="\n").write("\n".join(lines) + "\n")
    sums(ar); sums(os.path.join(SRC, "models"))
    print("wrote benchmark/metrics/android_ready; artifacts", len(bench["artifacts"]), "| recommended zero-shot24", zs24["bytes"], zs24["sha256"][:16], "| zero", zero["mAP50"], zero["mAP50_95"], "| ft", ft["mAP50"], ft["mAP50_95"], "| official", official.get("map50"), official.get("map50_95"))
    print("android files:", sum(len(fs) for _, _, fs in os.walk(ar)))


if __name__ == "__main__":
    main()
