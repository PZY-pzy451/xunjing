#!/usr/bin/env python3
"""Evaluate a saved checkpoint (best.pt) on val/test at train size + full 640x480; write metrics.json + predictions.
Independent of training-loop completion (so an OOM later in training does not lose evaluation)."""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SRC, "src")); sys.path.insert(0, os.path.join(SRC, "scripts"))
import train_seg as T  # noqa: E402
from models import build_model  # noqa: E402
from dataset import WarehouseSegDataset, load_labels, load_split  # noqa: E402

NUM_CLASSES = 7


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--data-root", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--threads", type=int, default=8)
    args = ap.parse_args()
    if args.threads > 0:
        torch.set_num_threads(args.threads)
    os.makedirs(args.out_dir, exist_ok=True)
    ck = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    arch = ck["arch"]; base = ck["base"]; size = tuple(ck["size"]); class_names = ck.get("class_names")
    net = build_model(arch, NUM_CLASSES, base=base, pretrained=False); net.load_state_dict(ck["state_dict"]); net.eval()
    labels = load_labels(args.data_root); split = load_split(args.data_root)
    if not class_names:
        class_names = [labels[c]["en"] for c in range(NUM_CLASSES)]
    ds_tr = WarehouseSegDataset(args.data_root, "train", size=size, augment=False, seed=0)
    ds_va = WarehouseSegDataset(args.data_root, "val", size=size, augment=False, seed=1)
    ds_te = WarehouseSegDataset(args.data_root, "test", size=size, augment=False, seed=2)
    dl_va = DataLoader(ds_va, batch_size=8, shuffle=False, num_workers=0)
    dl_te = DataLoader(ds_te, batch_size=8, shuffle=False, num_workers=0)
    t0 = time.time()
    conf_va, _ = T.eval_set(net, dl_va, size); val_resized = T.metrics_from_conf(conf_va, class_names)
    conf_te, _ = T.eval_set(net, dl_te, size); test_resized = T.metrics_from_conf(conf_te, class_names)
    conf_full, per_frame, preds, probs = T.evaluate_full(net, args.data_root, ds_te.ids, size, orig_wh=(640, 480), save_probs=True)
    test_full = T.metrics_from_conf(conf_full, class_names)
    conf_val_full, per_frame_val, _, _ = T.evaluate_full(net, args.data_root, ds_va.ids, size, orig_wh=(640, 480), save_probs=False)
    val_full = T.metrics_from_conf(conf_val_full, class_names)
    np.savez_compressed(os.path.join(args.out_dir, "test_predictions.npz"), **{f"pred_{k}": v for k, v in preds.items()}, **{f"prob_{k}": v for k, v in probs.items()}, frames=np.array(ds_te.ids, dtype=np.int32))
    # train counts
    cnt = np.zeros(NUM_CLASSES, dtype=np.int64)
    for i in ds_tr.ids:
        from dataset import find_mask, load_mask
        p = find_mask(args.data_root, "train", i)
        if p:
            cnt += np.bincount(load_mask(p).reshape(-1), minlength=NUM_CLASSES)[:NUM_CLASSES]
    t_lat = []
    with torch.no_grad():
        for _ in range(12):
            x = torch.randn(1, 3, size[1], size[0]); tt = time.time(); net(x); t_lat.append((time.time() - tt) * 1000)
    lat = {"mean_ms": float(np.mean(t_lat)), "median_ms": float(np.median(t_lat)), "min_ms": float(np.min(t_lat)), "max_ms": float(np.max(t_lat)), "threads": torch.get_num_threads()}
    hist = {}
    hp = os.path.join(args.out_dir, "history.json")
    if os.path.exists(hp):
        hist = json.load(open(hp, encoding="utf-8"))
    hist_p = {"history": hist.get("history", []), "best_epoch": ck.get("best_epoch"), "best_val_miou": ck.get("best_val_miou")}
    metrics = {
        "schema": "xunjing.warehouse_semantic.metrics/1", "task": "task-39", "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "data_root": args.data_root, "data_source": "isaac_semantic/data (task-38; mask_source=prim_path_bbox_geometry_z_buffer_fallback, NOT RL annotator)", "arch": arch, "base": base,
        "params": sum(p.numel() for p in net.parameters()), "model_fp32_mb": round(sum(p.numel() for p in net.parameters()) * 4 / 1e6, 2),
        "train_size_wh": list(size), "eval_size": "full 640x480 (logits bilinear upsampled) + train size",
        "split": {"train": ds_tr.ids, "val": ds_va.ids, "test": ds_te.ids, "split_source": "isaac_semantic/data/split.json (temporal 70/15/15)"},
        "class_names": class_names, "class_pixel_counts_train_fullres": {class_names[c]: int(cnt[c]) for c in range(NUM_CLASSES)},
        "hyperparams": ck.get("args", {}), "best_epoch": ck.get("best_epoch"), "best_val_miou_resized": ck.get("best_val_miou"),
        "val_resized": val_resized, "val_full": val_full, "test_resized": test_resized, "test_full": test_full,
        "test_per_frame_full": per_frame, "test_inference_torch_cpu_ms": lat, "eval_seconds": round(time.time() - t0, 1),
        "history_summary": hist_p,
        "notes": ["Small synthetic single-scene dataset (Isaac Sim P0 straight aisle, 100 frames); masks = task-38 geometric z-buffer fallback (not RL annotator, not real sensor annotations); temporal split 70/15/15 (later frames held out, same scene) => optimistic vs real warehouse.",
                  "Pixel semantic segmentation metrics (mIoU over classes present in GT); ignored pixels=255 (~0.14% invalid depth band). No instance mAP for this semantic seg model; see zeroshot baseline and derived-instance note."],
    }
    json.dump(metrics, open(os.path.join(args.out_dir, "metrics.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[eval_ckpt] best_epoch={ck.get('best_epoch')} test_full mIoU={test_full['miou_present']:.4f} acc={test_full['pixel_accuracy']:.4f} | resized mIoU={test_resized['miou_present']:.4f} | val_full mIoU={val_full['miou_present']:.4f}")
    print("[eval_ckpt] per-class IoU:", {k: (round(v["iou"], 4) if v["iou"] is not None else None) for k, v in test_full["per_class"].items()})
    print(f"[eval_ckpt] torch CPU {lat['mean_ms']:.1f} ms/img ({size[0]}x{size[1]}, {torch.get_num_threads()} threads)")


if __name__ == "__main__":
    main()
