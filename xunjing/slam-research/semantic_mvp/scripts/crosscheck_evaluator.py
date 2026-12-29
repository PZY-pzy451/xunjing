#!/usr/bin/env python3
"""Isolate where the small C++ vs Ultralytics AP delta comes from.

Part A: run Ultralytics predict() on the val2017 mini set (same ONNX/settings),
dump its raw detections in our schema, and score them with OUR evaluate_coco.py.
If our evaluator returns ~the same mAP as Ultralytics val(), the evaluator is sound
and the residual delta is from preprocessing/box mapping, not scoring.

Part B: compare per-class AP50 (C++ detections + our evaluator vs Ultralytics real
detections + Ultralytics evaluator) for the same size, to see which classes differ.

Run with export venv: python scripts/crosscheck_evaluator.py --sizes 640 320
"""
import argparse
import json
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REF = os.path.join(ROOT, "results", "ultralytics_ref")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sizes", nargs="+", type=int, default=[640, 320])
    args = ap.parse_args()
    from ultralytics import YOLO

    val_dir = os.path.join(ROOT, ".cache", "coco_val_mini", "images", "val2017")
    ann = os.path.join(ROOT, ".cache", "coco_val", "annotations", "instances_val2017.json")
    out = {"note": "Part A: our evaluator on Ultralytics predict() detections; Part B: per-class AP50 deltas.",
           "evaluator_on_ultralytics_detections": {}, "per_class": {}}
    prev_path = os.path.join(REF, "crosscheck_evaluator.json")
    if os.path.exists(prev_path):
        with open(prev_path, encoding="utf-8") as f:
            prev = json.load(f)
        out["evaluator_on_ultralytics_detections"].update(prev.get("evaluator_on_ultralytics_detections", {}))
        out["per_class"].update(prev.get("per_class", {}))
    with open(os.path.join(REF, "ultralytics_val_ref.json"), encoding="utf-8") as f:
        ref = json.load(f)["runs"]

    for size in args.sizes:
        print(f"\n=== size {size}: Ultralytics predict() raw detections ===", flush=True)
        model = YOLO(os.path.join(ROOT, "models", f"yolov8n-{size}.onnx"), task="detect")
        t0 = time.time()
        raw = {"schema": "xunjing.semantic.yolo_eval_raw/1", "tool": "ultralytics predict dump (crosscheck)",
               "model": f"models/yolov8n-{size}.onnx", "input_size": size, "conf_threshold": 0.001,
               "iou_threshold": 0.7, "max_detections": 300, "images": []}
        rs = model.predict(source=val_dir, imgsz=size, conf=0.001, iou=0.7, max_det=300, device="cpu",
                           verbose=False, stream=True, save=False)
        for r in rs:
            fn = os.path.basename(r.path)
            h, w = r.orig_shape
            dets = []
            if r.boxes is not None and len(r.boxes) > 0:
                xyxy = r.boxes.xyxy.cpu().numpy()
                conf = r.boxes.conf.cpu().numpy()
                cls = r.boxes.cls.cpu().numpy().astype(int)
                for i in range(len(conf)):
                    x1, y1, x2, y2 = [float(v) for v in xyxy[i]]
                    dets.append({"class_id": int(cls[i]), "score": round(float(conf[i]), 6),
                                 "x1": round(x1, 2), "y1": round(y1, 2), "x2": round(x2, 2), "y2": round(y2, 2)})
            raw["images"].append({"file": fn, "width": w, "height": h, "detections": dets})
        raw["images"].sort(key=lambda im: im["file"])
        raw_p = os.path.join(REF, f"valmini_ultra_dets_{size}.json")
        with open(raw_p, "w", encoding="utf-8") as f:
            json.dump(raw, f, ensure_ascii=False)
        print(f"  dumped {sum(len(im['detections']) for im in raw['images'])} dets in {time.time()-t0:.1f}s -> {raw_p}")

        metrics_p = os.path.join(REF, f"valmini_ultra_eval_{size}.json")
        subprocess.run([sys.executable, os.path.join(ROOT, "scripts", "evaluate_coco.py"),
                        "--raw", raw_p, "--gt-format", "coco", "--annotations", ann,
                        "--dataset", "valmini_ultralytics_dets", "--op-confs", "0.25",
                        "--out", metrics_p], check=True, stdout=subprocess.DEVNULL)
        with open(metrics_p, encoding="utf-8") as f:
            mine = json.load(f)
        ref_map = ref[f"coco_val2017_mini256__{size}"]
        out["evaluator_on_ultralytics_detections"][str(size)] = {
            "our_evaluator_map50": mine["map50"], "our_evaluator_map50_95": mine["map50_95"],
            "ultralytics_val_map50": ref_map["map50"], "ultralytics_val_map50_95": ref_map["map50_95"],
            "evaluator_delta_map50": round(mine["map50"] - ref_map["map50"], 6),
            "evaluator_delta_map50_95": round(mine["map50_95"] - ref_map["map50_95"], 6),
        }
        print("  evaluator check:", out["evaluator_on_ultralytics_detections"][str(size)])

        # Part B: Ultralytics per-class AP50 from val() + our C++ per-class AP50 from stored metrics.
        r = model.val(data=os.path.join(REF, "cocoval256_local.yaml"), imgsz=size, conf=0.001, iou=0.7,
                      max_det=300, batch=1, device="cpu", workers=0, verbose=False, plots=False,
                      save_json=False, half=False)
        names = r.names if isinstance(r.names, dict) else {i: n for i, n in enumerate(r.names)}
        ultra_cls = {names[int(c)]: float(v) for c, v in zip(r.box.ap_class_index, r.box.ap50)}
        with open(os.path.join(ROOT, "results", f"cocoval256_metrics_{size}.json"), encoding="utf-8") as f:
            ours = json.load(f)["per_class"]
        rows = []
        for cname in sorted(set(ultra_cls) | set(ours)):
            u = ultra_cls.get(cname)
            o = ours.get(cname, {}).get("ap50")
            rows.append({"class": cname, "gt": ours.get(cname, {}).get("gt"),
                         "our_ap50": round(o, 6) if o is not None else None,
                         "ultra_ap50": round(u, 6) if u is not None else None,
                         "delta_ours_minus_ultra": round(o - u, 6) if (o is not None and u is not None) else None})
        rows.sort(key=lambda x: x["delta_ours_minus_ultra"] if x["delta_ours_minus_ultra"] is not None else 0)
        out["per_class"][str(size)] = rows
        print(f"  per-class delta: worst 5:")
        for row in rows[:5]:
            print("   ", row)
        print("  best 5:")
        for row in rows[-5:]:
            print("   ", row)
        with open(os.path.join(REF, "crosscheck_evaluator.json"), "w", encoding="utf-8") as f:
            json.dump(out, f, ensure_ascii=False, indent=2)
    print("done ->", os.path.join(REF, "crosscheck_evaluator.json"))


if __name__ == "__main__":
    main()
