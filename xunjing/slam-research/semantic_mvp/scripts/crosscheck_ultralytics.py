#!/usr/bin/env python3
"""Cross-check our C++/OpenCV detector's AP with Ultralytics' own validator.

Runs Ultralytics YOLO(onnx).val() (ONNX Runtime backend, its own PIL letterbox +
NMS) on the same datasets / input sizes / thresholds (conf=0.001, iou=0.7,
max_det=300) and stores the reference metrics in results/ultralytics_ref/.

Also converts the COCO val2017 mini subset annotations to YOLO labels under
.cache/coco_val_mini so Ultralytics can validate it.

Run from semantic_mvp root with the export venv (ultralytics, torch, onnxruntime):
  python scripts/crosscheck_ultralytics.py
"""
import json
import os
import shutil
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REF_DIR = os.path.join(ROOT, "results", "ultralytics_ref")
COCO80 = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "backpack",
    "umbrella", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard", "sports ball",
    "kite", "baseball bat", "baseball glove", "skateboard", "surfboard", "tennis racket",
    "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
    "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair",
    "couch", "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink", "refrigerator",
    "book", "clock", "vase", "scissors", "teddy bear", "hair drier", "toothbrush",
]
NAME_TO_ID = {n: i for i, n in enumerate(COCO80)}


def prepare_val_mini_yolo():
    src = os.path.join(ROOT, ".cache", "coco_val", "val2017")
    ann = os.path.join(ROOT, ".cache", "coco_val", "annotations", "instances_val2017.json")
    dst = os.path.join(ROOT, ".cache", "coco_val_mini")
    img_dir = os.path.join(dst, "images", "val2017")
    lbl_dir = os.path.join(dst, "labels", "val2017")
    os.makedirs(img_dir, exist_ok=True)
    os.makedirs(lbl_dir, exist_ok=True)
    with open(ann, "r", encoding="utf-8") as f:
        coco = json.load(f)
    id2file = {im["id"]: im["file_name"] for im in coco["images"]}
    files = sorted(os.listdir(src))
    for fn in files:
        sp = os.path.join(src, fn)
        dp = os.path.join(img_dir, fn)
        if not os.path.exists(dp):
            shutil.copyfile(sp, dp)
    cat2cls = {}
    for c in coco["categories"]:
        if c["name"] in NAME_TO_ID:
            cat2cls[c["id"]] = NAME_TO_ID[c["name"]]
    per_img = {fn: [] for fn in files}
    for a in coco["annotations"]:
        if a.get("iscrowd", 0):
            continue
        fn = id2file.get(a["image_id"])
        if fn not in per_img:
            continue
        cls = cat2cls.get(a["category_id"])
        if cls is None:
            continue
        x, y, w, h = a["bbox"]
        im = next(i for i in coco["images"] if i["id"] == a["image_id"])
        W, H = im["width"], im["height"]
        x1, y1, x2, y2 = max(0.0, x), max(0.0, y), min(W, x + w), min(H, y + h)
        if x2 <= x1 or y2 <= y1:
            continue
        per_img[fn].append((cls, (x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H))
    for fn, boxes in per_img.items():
        stem = os.path.splitext(fn)[0]
        with open(os.path.join(lbl_dir, stem + ".txt"), "w", encoding="utf-8") as f:
            for cls, cx, cy, w, h in boxes:
                f.write(f"{cls} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}\n")
    print(f"prepared val mini YOLO layout: {len(files)} images, {sum(len(v) for v in per_img.values())} boxes -> {dst}")
    return dst


def write_yaml(path, data_root, val_rel, split="val"):
    # Ultralytics' check_det_dataset requires both train: and val: keys; this is a
    # validation-only yaml, so point both at the same evaluation split.
    lines = [
        f"path: {data_root.replace(os.sep, '/')}",
        f"train: {val_rel}",
        f"val: {val_rel}",
        "names:",
    ]
    for i, n in enumerate(COCO80):
        lines.append(f"  {i}: {n}")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("wrote", path)


def main():
    from ultralytics import YOLO

    os.makedirs(REF_DIR, exist_ok=True)
    val_mini = prepare_val_mini_yolo()
    yaml_coco128 = os.path.join(REF_DIR, "coco128_local.yaml")
    yaml_val = os.path.join(REF_DIR, "cocoval256_local.yaml")
    write_yaml(yaml_coco128, os.path.join(ROOT, "datasets", "coco128"), "images/train2017", split="val")
    write_yaml(yaml_val, val_mini, "images/val2017", split="val")

    jobs = [
        ("coco128", yaml_coco128),
        ("coco_val2017_mini256", yaml_val),
    ]
    summary = {
        "schema": "xunjing.semantic.ultralytics_val_ref/1",
        "note": "Reference only: Ultralytics YOLO(onnx).val() on the same ONNX + datasets (ONNX Runtime backend, its own preprocess/NMS). Not the C++ detector output.",
        "settings": {"conf": 0.001, "iou": 0.7, "max_det": 300, "batch": 1, "device": "cpu"},
        "runs": {},
    }
    for ds, yaml_path in jobs:
        for size in [640, 416, 320]:
            model_path = os.path.join(ROOT, "models", f"yolov8n-{size}.onnx")
            t0 = time.time()
            print(f"\n=== Ultralytics val: {ds} size={size} ===", flush=True)
            model = YOLO(model_path, task="detect")
            r = model.val(
                data=yaml_path, imgsz=size, conf=0.001, iou=0.7, max_det=300, batch=1,
                device="cpu", workers=0, verbose=False, plots=False, save_json=False, half=False,
            )
            rec = {
                "dataset": ds, "size": size, "model": os.path.relpath(model_path, ROOT).replace(os.sep, "/"),
                "map50": float(r.box.map50), "map50_95": float(r.box.map),
                "mp": float(r.box.mp), "mr": float(r.box.mr),
                "speed_ms": {k: float(v) for k, v in (r.speed or {}).items()},
                "elapsed_s": round(time.time() - t0, 2),
                "nt_per_class": int(len(r.box.ap50)) if hasattr(r.box, "ap50") else None,
            }
            summary["runs"][f"{ds}__{size}"] = rec
            print("RESULT", json.dumps(rec), flush=True)
            with open(os.path.join(REF_DIR, "ultralytics_val_ref.json"), "w", encoding="utf-8") as f:
                json.dump(summary, f, ensure_ascii=False, indent=2)
    print("crosscheck done ->", os.path.join(REF_DIR, "ultralytics_val_ref.json"))


if __name__ == "__main__":
    sys.exit(main())
