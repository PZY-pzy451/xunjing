#!/usr/bin/env python3
"""Build a 24-class zero-shot ONNX from COCO-pretrained YOLOv8n by selecting the 24 target class channels
of the 80-class detection head (mathematically identical to COCO-pretrained + 24-class allowlist; no fine-tuning).
Output [1,28,4725] matches the 24-class Android decode (same layout as fine-tuned model), so v8 JNI works unchanged.
"""
import hashlib, json, os, shutil, time
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def decode(pred, conf, iou, nc):
    o = np.asarray(pred)
    if o.ndim == 3: o = o[0]
    pred = o.T if o.shape[0] == 4 + nc else o
    boxes = pred[:, :4]; scores = pred[:, 4:]; cls = scores.argmax(1); cf = scores[np.arange(len(pred)), cls]
    m = cf >= conf; boxes = boxes[m]; cf = cf[m]; cls = cls[m]
    b = np.empty_like(boxes); b[:, 0] = boxes[:, 0] - boxes[:, 2] / 2; b[:, 1] = boxes[:, 1] - boxes[:, 3] / 2; b[:, 2] = boxes[:, 0] + boxes[:, 2] / 2; b[:, 3] = boxes[:, 1] + boxes[:, 3] / 2
    keep = []
    for c in np.unique(cls):
        idx = np.where(cls == c)[0]; order = idx[np.argsort(-cf[idx])]
        while len(order):
            i = order[0]; keep.append(i)
            if len(order) == 1: break
            xx1 = np.maximum(b[i, 0], b[order[1:], 0]); yy1 = np.maximum(b[i, 1], b[order[1:], 1]); xx2 = np.minimum(b[i, 2], b[order[1:], 2]); yy2 = np.minimum(b[i, 3], b[order[1:], 3])
            inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
            iou_v = inter / ((b[i, 2] - b[i, 0]) * (b[i, 3] - b[i, 1]) + (b[order[1:], 2] - b[order[1:], 0]) * (b[order[1:], 3] - b[order[1:], 1]) - inter + 1e-9)
            order = order[1:][iou_v < iou]
    keep = np.array(keep, dtype=int); return b[keep], cf[keep], cls[keep]


def main():
    import torch
    from ultralytics import YOLO
    labels = json.load(open(os.path.join(SRC, "labels.json"), encoding="utf-8"))["classes"]
    names = [c["en"] for c in labels]
    m = YOLO(os.path.join(SRC, "models", "pretrained", "yolov8n.pt"))
    model = m.model; model.eval()
    mn = m.names if isinstance(m.names, dict) else {i: n for i, n in enumerate(m.names)}
    idx = [int(i) for i, n in mn.items() if n in names]
    order_idx = [idx[list(mn.values()).index(n)] if False else next(i for i, x in mn.items() if x == n) for n in names]
    print("[zs24] target model indices in label order:", order_idx)

    class W(torch.nn.Module):
        def __init__(self, base, sel):
            super().__init__(); self.base = base; self.register_buffer("sel", torch.tensor(sel, dtype=torch.long))
        def forward(self, x):
            y = self.base(x)
            p = y[0] if isinstance(y, (tuple, list)) else y
            return torch.cat([p[:, :4], p[:, 4 + self.sel]], dim=1)

    w = W(model, order_idx).eval()
    dummy = torch.randn(1, 3, 480, 480)
    out = os.path.join(SRC, "models", "yolov8n_zeroshot24_480.onnx")
    torch.onnx.export(w, dummy, out, opset_version=12, input_names=["images"], output_names=["output0"], do_constant_folding=True, dynamo=False)
    try:
        from onnxslim import slim
        slim(out, out)
    except Exception as e:
        print("[zs24] onnxslim skipped:", e)
    print("[zs24] exported", out, os.path.getsize(out), "sha", sha(out)[:16])

    # ORT verify vs 80-class COCO model predictions on first test image: mapped detections should match
    import onnxruntime as ort
    import cv2
    from PIL import Image
    sess = ort.InferenceSession(out, providers=["CPUExecutionProvider"]); iname = sess.get_inputs()[0].name; oname = sess.get_outputs()[0].name
    tdir = os.path.join(SRC, "dataset", "images", "test"); fn = sorted(os.listdir(tdir))[0]
    img = np.array(Image.open(os.path.join(tdir, fn)).convert("RGB"))[:, :, ::-1].copy()
    h, wd = img.shape[:2]; r = min(480 / h, 480 / wd); nw, nh = int(round(wd * r)), int(round(h * r)); rs = cv2.resize(img, (nw, nh)); canvas = np.full((480, 480, 3), 114, np.uint8); l = (480 - nw) // 2; t = (480 - nh) // 2; canvas[t:t + nh, l:l + nw] = rs
    x = (canvas[:, :, ::-1].astype(np.float32) / 255.0).transpose(2, 0, 1)[None]
    t0 = time.time(); p = sess.run(None, {iname: x})[0]; ms = (time.time() - t0) * 1000
    b, cf, cl = decode(p, 0.001, 0.6, 24)
    # 80-class model on same image
    m80 = YOLO(os.path.join(SRC, "models", "pretrained", "yolov8n.pt"))
    r80 = m80.predict(os.path.join(tdir, fn), imgsz=480, conf=0.001, iou=0.6, max_det=300, device="cpu", verbose=False, save=False)[0]
    b80 = r80.boxes.xyxy.cpu().numpy(); cf80 = r80.boxes.conf.cpu().numpy(); cl80 = r80.boxes.cls.cpu().numpy().astype(int)
    keep = np.isin(cl80, order_idx); b80 = b80[keep]; cf80 = cf80[keep]; cl80 = cl80[keep]
    # map 80 idx -> new id
    map80 = {int(i): k for k, i in enumerate(order_idx)}; cl80 = np.array([map80[int(c)] for c in cl80])
    # match top boxes (IoU>=0.5 same class)
    def iou(a, b):
        x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3]); inter = max(0, x2 - x1) * max(0, y2 - y1)
        return inter / max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    # map zs24 boxes from 480x480 letterbox back to original coords BEFORE matching against ultralytics boxes
    bo = b.copy(); bo[:, [0, 2]] = (bo[:, [0, 2]] - l) / r; bo[:, [1, 3]] = (bo[:, [1, 3]] - t) / r
    used = set(); nmatch = 0
    for i in range(len(b)):
        cand = [j for j in range(len(b80)) if j not in used and cl80[j] == cl[i]]
        if not cand: continue
        j = max(cand, key=lambda j: iou(bo[i], b80[j]))
        if iou(bo[i], b80[j]) >= 0.5: used.add(j); nmatch += 1
    print(f"[zs24] sample {fn}: zs24 dets={len(b)} 80class-target dets={len(b80)} matched>=0.5={nmatch} | out={list(p.shape)} ort_ms={ms:.1f}")
    # labels: 24 target only (same order as labels.json), plus mapping to COCO80 model index
    zl = {"schema": "xunjing.home_indoor_det.labels/1", "num_classes": 24, "classes": [{"id": c["id"], "en": c["en"], "zh": c["zh"], "color": c["color"], "coco80_model_index": int(order_idx[c["id"]]), "coco_ann_id": c.get("coco_id")} for c in labels],
          "note": "24-class ZERO-SHOT ONNX: selected target class channels from COCO-pretrained YOLOv8n 80-class head (no fine-tuning). Same 24-class order/colors as labels.json. Output [1,28,4725]. Equivalent to COCO-pretrained + 24-class allowlist."}
    json.dump(zl, open(out.replace(".onnx", "_labels.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    meta = {"schema": "xunjing.home_indoor_det.onnx_meta/1", "name": "yolov8n_zeroshot24_480", "kind": "zero_shot_coco_pretrained_24class_channel_selection", "onnx_file": os.path.basename(out), "bytes": os.path.getsize(out), "sha256": sha(out), "opset": 12,
            "source_weight": "models/pretrained/yolov8n.pt (COCO-pretrained, Ultralytics assets v8.3.0; AGPL-3.0)", "output_shape": list(p.shape), "input": {"name": iname, "shape": [1, 3, 480, 480]},
            "output": {"name": oname, "raw": "YOLOv8 raw [1,28,4725]: 4 xywh input-pixel + 24 sigmoid class scores (target subset of COCO 80 head); no NMS"},
            "postprocess": "conf>=thr -> argmax 24 scores; xyxy; class-aware NMS iou=.45 (eval .6); map back x/0.75, (y-60)/0.75; conf .25 recommended", "target_model_indices_coco80_order": order_idx,
            "ort_sample_check": {"file": fn, "zs24_dets": int(len(b)), "coco80_target_dets": int(len(b80)), "matched_iou>=0.5": int(nmatch), "ort_ms_1call": round(ms, 1)},
            "note": "No fine-tuning; selected 24 target class channels of COCO-pretrained YOLOv8n detection head. Equivalent to COCO-pretrained + 24-class allowlist, output tensor reduced 84->28 channels so Android 24-class decode (prepared for fine-tuned model) works unchanged.",
            "license": "Ultralytics YOLOv8n COCO pretrained -> AGPL-3.0; COCO annotations CC BY 4.0; images Flickr per-image licenses."}
    json.dump(meta, open(out.replace(".onnx", "_meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote labels/meta")


if __name__ == "__main__":
    main()
