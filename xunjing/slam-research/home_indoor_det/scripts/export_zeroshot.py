#!/usr/bin/env python3
"""Export COCO-pretrained YOLOv8n (80 classes) to OpenCV-DNN-compatible ONNX for the zero-shot home-indoor baseline.
Also writes 80-class labels + 24-target mapping (new ids) for runtime filtering.
"""
import hashlib, json, os, time
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def main():
    from ultralytics import YOLO
    m = YOLO(os.path.join(SRC, "models", "pretrained", "yolov8n.pt"))
    out = os.path.join(SRC, "models", "yolov8n_coco80_480.onnx")
    t0 = time.time()
    exp = m.export(format="onnx", imgsz=480, opset=12, simplify=True, dynamic=False, nms=False, half=False, device="cpu")
    import shutil
    if os.path.abspath(str(exp)) != os.path.abspath(out): shutil.copy2(str(exp), out)
    lab = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    target = {c["en"]: c for c in lab}
    names = m.names if isinstance(m.names, dict) else {i: n for i, n in enumerate(m.names)}
    labels = []
    for i in range(len(names)):
        nm = names[i]; t = target.get(nm)
        labels.append({"model_id": i, "en": nm, "is_target": t is not None, "new_id": t["id"] if t else None, "zh": t["zh"] if t else None, "color": t["color"] if t else "#808080"})
    json.dump({"schema": "xunjing.home_indoor_det.zero_shot_labels/1", "num_model_classes": len(names), "num_target_classes": len(lab), "classes": labels,
               "note": "COCO-pretrained YOLOv8n 80-class output; target 24 classes map via new_id (model index to new class id; same order as labels.json). Runtime: decode 84 channels [cx,cy,w,h,80 cls], then take argmax over the 24 target channels only (or argmax all then filter)."}, open(out.replace(".onnx", "_labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    import onnxruntime as ort
    sess = ort.InferenceSession(out, providers=["CPUExecutionProvider"]); iname = sess.get_inputs()[0].name; oname = sess.get_outputs()[0].name
    x = np.random.rand(1, 3, 480, 480).astype(np.float32); t1 = time.time(); o = sess.run(None, {iname: x})[0]; ms = (time.time() - t1) * 1000
    meta = {"schema": "xunjing.home_indoor_det.zeroshot_onnx_meta/1", "name": "yolov8n_coco80_480", "onnx_file": os.path.basename(out), "bytes": os.path.getsize(out), "sha256": sha(out), "opset": 12,
            "export": "ultralytics export format=onnx simplify=True dynamic=False nms=False half=False opset=12; input [1,3,480,480] RGB /255 square letterbox", "input": {"name": iname, "shape": sess.get_inputs()[0].shape},
            "output": {"name": oname, "shape": list(o.shape), "raw": "YOLOv8 detect raw [1,84,4725]: 4 box (xywh input-pixel) + 80 sigmoid class scores; no NMS"}, "ort_forward_ms": round(ms, 1), "target_classes": [c["en"] for c in lab], "license": "Ultralytics YOLOv8n COCO pretrained -> AGPL-3.0; COCO data CC BY 4.0 annotations / Flickr per-image images"}
    json.dump(meta, open(out.replace(".onnx", "_meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote", out, os.path.getsize(out), "sha", sha(out)[:16], "out shape", list(o.shape), "ort ms", round(ms, 1), "export_s", round(time.time() - t0, 1))


if __name__ == "__main__":
    main()
