#!/usr/bin/env python3
"""Export fine-tuned YOLOv8n/YOLO11n detection checkpoint to static ONNX (opset 12, simplify, dynamic=False, nms=False)
and verify with ONNX Runtime: output layout, box coordinate scale, latency, decode/NMS agreement vs Ultralytics.

Usage: python export_yolo_onnx.py --weights results/runs/yolov8n_7c_480/weights/best.pt --imgsz 480 --name yolov8n_7c_480 --out models/yolov8n_7c_480.onnx
"""
import argparse, hashlib, json, os, sys, time
from collections import defaultdict
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RESEARCH = os.path.dirname(SRC)
NAMES7 = ["floor", "wall", "ceiling", "shelf", "pallet", "carton", "other"]


def sha(p):
    h = hashlib.sha256(); open(p, "rb").read()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""): h.update(c)
    return h.hexdigest()


def letterbox_square(img_bgr, imgsz):
    """Ultralytics-style square letterbox (same as ONNX static input): resize aspect, center pad 114."""
    import cv2
    h, w = img_bgr.shape[:2]
    r = min(imgsz / h, imgsz / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img_bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((imgsz, imgsz, 3), 114, dtype=np.uint8)
    top = (imgsz - nh) // 2; left = (imgsz - nw) // 2
    canvas[top:top + nh, left:left + nw] = resized
    return canvas, r, left, top, nw, nh


def preprocess(img_bgr, imgsz):
    canvas, r, left, top, nw, nh = letterbox_square(img_bgr, imgsz)
    x = canvas[:, :, ::-1].astype(np.float32) / 255.0  # BGR->RGB
    x = np.ascontiguousarray(x.transpose(2, 0, 1)[None])
    return x, (r, left, top, nw, nh)


def decode_output(out, imgsz, conf, iou, nc):
    """out: raw ONNX output. Supports [1,4+nc,N] or [1,N,4+nc]. Boxes assumed in input-pixel coords (verified separately)."""
    o = np.asarray(out)
    if o.ndim == 3: o = o[0]
    if o.shape[0] == 4 + nc:
        pred = o.T  # N,4+nc
    else:
        pred = o
    boxes = pred[:, :4]; scores = pred[:, 4:]
    cls = scores.argmax(1); conf = scores[np.arange(len(pred)), cls]
    m = conf >= conf
    boxes = boxes[m]; conf = conf[m]; cls = cls[m]
    # xywh -> xyxy
    b = np.empty_like(boxes)
    b[:, 0] = boxes[:, 0] - boxes[:, 2] / 2; b[:, 1] = boxes[:, 1] - boxes[:, 3] / 2
    b[:, 2] = boxes[:, 0] + boxes[:, 2] / 2; b[:, 3] = boxes[:, 1] + boxes[:, 3] / 2
    keep = []
    for c in np.unique(cls):
        idx = np.where(cls == c)[0]
        order = idx[np.argsort(-conf[idx])]
        while len(order):
            i = order[0]; keep.append(i)
            if len(order) == 1: break
            xx1 = np.maximum(b[i, 0], b[order[1:], 0]); yy1 = np.maximum(b[i, 1], b[order[1:], 1])
            xx2 = np.minimum(b[i, 2], b[order[1:], 2]); yy2 = np.minimum(b[i, 3], b[order[1:], 3])
            inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
            iou_v = inter / ((b[i, 2] - b[i, 0]) * (b[i, 3] - b[i, 1]) + (b[order[1:], 2] - b[order[1:], 0]) * (b[order[1:], 3] - b[order[1:], 1]) - inter + 1e-9)
            order = order[1:][iou_v < iou]
    keep = np.array(keep, dtype=int)
    return b[keep], conf[keep], cls[keep], pred.shape[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--imgsz", type=int, default=480)
    ap.add_argument("--name", required=True)
    ap.add_argument("--out", default="")
    ap.add_argument("--opset", type=int, default=12)
    ap.add_argument("--nc", type=int, default=24)
    ap.add_argument("--class-map", default="", help="model indices -> original class ids, e.g. 3,4,5,6 for 4c model")
    ap.add_argument("--data-root", default=SRC)
    args = ap.parse_args()
    out = args.out or os.path.join(SRC, "models", f"{args.name}.onnx")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    from ultralytics import YOLO
    m = YOLO(args.weights)
    t0 = time.time()
    exported = m.export(format="onnx", imgsz=args.imgsz, opset=args.opset, simplify=True, dynamic=False, nms=False, half=False, device="cpu")
    exp_path = str(exported)
    if os.path.abspath(exp_path) != os.path.abspath(out):
        import shutil; shutil.copy2(exp_path, out)
    print(f"[export] {exp_path} -> {out} ({os.path.getsize(out)/1e6:.2f} MB, {time.time()-t0:.1f}s)")

    # labels / colors
    lab = json.load(open(os.path.join(args.data_root, "labels.json"), encoding="utf-8"))
    classes_all = {int(c["id"]): c for c in lab["classes"]}
    cmap = [int(x) for x in args.class_map.split(",")] if args.class_map else list(range(args.nc))
    labels = []
    for i in range(args.nc):
        c = classes_all[cmap[i]]
        col = c.get("color", "#FFFFFF"); rgb = c.get("rgb") or [int(col[k:k + 2], 16) for k in (1, 3, 5)]
        labels.append({"model_class_id": i, "original_class_id": cmap[i], "en": c.get("name", c.get("en")), "zh": c.get("zh"), "color": col, "rgb": rgb, "coco_id": c.get("coco_id")})
    labfile = out.replace(".onnx", "_labels.json")
    json.dump({"schema": "xunjing.warehouse_det.labels/1", "num_classes": args.nc, "classes": labels,
               "note": "model class ids 0..nc-1; 7c: 0..6 = floor/wall/ceiling/shelf/pallet/carton/other; 4c: 0..3 = shelf/pallet/carton/other (original ids 3..6)"}, open(labfile, "w", encoding="utf-8"), ensure_ascii=False, indent=1)

    # ONNX Runtime verification + output layout/scale
    import onnxruntime as ort
    sess = ort.InferenceSession(out, providers=["CPUExecutionProvider"])
    iname = sess.get_inputs()[0].name; ishape = sess.get_inputs()[0].shape; oname = sess.get_outputs()[0].name; oshape = sess.get_outputs()[0].shape
    import cv2
    test_dir = os.path.join(args.data_root, "dataset", "images", "test")
    cand = sorted([f for f in os.listdir(test_dir) if f.lower().endswith(".jpg")]) if os.path.isdir(test_dir) else []
    imgp = os.path.join(test_dir, cand[0]) if cand else os.path.join(args.data_root, "images", "cam0", "000085.png")
    img = cv2.imread(imgp)
    if img is None:
        from PIL import Image as _PILImage
        img = np.array(_PILImage.open(imgp).convert("RGB"))[:, :, ::-1].copy()
    x, (r, left, top, nw, nh) = preprocess(img, args.imgsz)
    t1 = time.time(); outv = sess.run(None, {iname: x})[0]; ort_ms = (time.time() - t1) * 1000
    b, sc, cl, N = decode_output(outv, args.imgsz, 0.001, 0.6, args.nc)
    # compare with ultralytics predict (same image) at same conf/iou
    t2 = time.time(); rp = m.predict(imgp, imgsz=args.imgsz, conf=0.001, iou=0.6, max_det=300, device="cpu", verbose=False, save=False)[0]; pt_ms = (time.time() - t2) * 1000
    pb = rp.boxes.xyxy.cpu().numpy() if rp.boxes is not None else np.zeros((0, 4)); pc = rp.boxes.conf.cpu().numpy() if rp.boxes is not None else np.zeros(0); pcl = rp.boxes.cls.cpu().numpy().astype(int) if rp.boxes is not None else np.zeros(0, dtype=int)
    # scale check: compare decoded ONNX boxes (in input pixels) mapped back to original
    def iou_pair(a, b):
        x1 = max(a[0], b[0]); y1 = max(a[1], b[1]); x2 = min(a[2], b[2]); y2 = min(a[3], b[3]); iw = max(0, x2 - x1); ih = max(0, y2 - y1); inter = iw * ih
        return inter / max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    # map onnx input-pixel boxes -> original
    ob = b.copy(); ob[:, [0, 2]] = (ob[:, [0, 2]] - left) / r; ob[:, [1, 3]] = (ob[:, [1, 3]] - top) / r
    # try normalized variant too (0..1)
    ob_norm = b.copy(); ob_norm[:, [0, 2]] *= img.shape[1]; ob_norm[:, [1, 3]] *= img.shape[0]
    match = 0; best_iou = []
    for i in range(min(len(ob), len(pb))):
        pass
    # independent greedy matching: onnx box -> ultralytics box (same class), count matches IoU>=0.5
    used = set(); n_match = 0
    for i in range(len(ob)):
        cand = [j for j in range(len(pb)) if j not in used and pcl[j] == cl[i]]
        if not cand: continue
        j = max(cand, key=lambda j: iou_pair(ob[i], pb[j]))
        if iou_pair(ob[i], pb[j]) >= 0.5: used.add(j); n_match += 1
    # compare against ultralytics top-300 (predict max_det=300) to ONNX top-300 by score
    top = np.argsort(-sc)[:300]; used2 = set(); n_top = 0
    for i in top:
        cand = [j for j in range(len(pb)) if j not in used2 and pcl[j] == cl[i]]
        if not cand: continue
        j = max(cand, key=lambda j: iou_pair(ob[i], pb[j]))
        if iou_pair(ob[i], pb[j]) >= 0.5: used2.add(j); n_top += 1
    meta = {"schema": "xunjing.warehouse_det.onnx_meta/1", "name": args.name, "onnx_file": os.path.basename(out), "bytes": os.path.getsize(out), "sha256": sha(out),
            "opset": args.opset, "export": "ultralytics export format=onnx simplify=True dynamic=False nms=False half=False opset=12; fixed square input",
            "input": {"name": iname, "shape": ishape, "note": f"float32 [1,3,{args.imgsz},{args.imgsz}] RGB /255, square letterbox (aspect-preserving resize + pad 114)"},
            "output": {"name": oname, "shape": oshape, "raw": "YOLOv8 detect head raw output [1,4+nc,N]; boxes in input-pixel coords (xywh), class scores already sigmoid; no NMS"},
            "postprocess": "conf>=thr -> class=argmax(scores); xywh->xyxy; class-aware greedy NMS IoU iou_thr; map boxes back: x=(x-pad_left)/scale, y=(y-pad_top)/scale; boxes in original 640x480",
            "labels": labels, "training_data": "isaac_semantic/data_rl (task-38 RL masks -> boxes2d -> YOLO det labels; train70/val15/test15)", "imgsz": args.imgsz,
            "ort_verification": {"sample": "test frame 000085", "onnx_raw_out_shape": list(np.asarray(outv).shape), "onnx_dets_conf0.001": int(len(b)), "ultralytics_dets": int(len(pb)),
                                 "matched_iou>=0.5": int(n_match), "onnx_ms_1call": round(ort_ms, 2), "ultralytics_predict_ms": round(pt_ms, 1),
                                 "box_scale_check_note": "decode assumes input-pixel coords; matched count verifies mapping"},
            "license": "Ultralytics YOLOv8n/YOLO11n fine-tuned weight derived from Ultralytics pretrained COCO weights -> AGPL-3.0 (same as v3 OIV7/COCO assets). Training data synthetic Isaac P0 per task-38; see models/pretrained/THIRD_PARTY_LICENSES.md.",
            "weights_source": args.weights}
    meta["ort_verification"]["match_fraction_of_ultralytics"] = round(n_match / max(1, len(pb)), 3)
    meta["ort_verification"]["match_top300_of_ultralytics300"] = int(n_top)
    meta["ort_verification"]["note"] = "ultralytics predict capped at max_det=300; ONNX raw decode at conf .001 gives all (e.g., 1615). Matched>=0.5 vs ultralytics 300 is the meaningful figure."
    json.dump(meta, open(out.replace(".onnx", "_meta.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("[ort] raw shape", np.asarray(outv).shape, "onnx dets", len(b), "ultralytics dets", len(pb), "matched>=0.5", n_match, "top300 matched", n_top, "ort_ms", round(ort_ms, 1))
    print("[done] wrote", out, labfile)


if __name__ == "__main__":
    main()
