#!/usr/bin/env python3
"""Fine-tune YOLOv8n/YOLO11n detection on Isaac P0 warehouse YOLO-det labels (task-44).
Usage: python train_yolo.py --model models/pretrained/yolov8n.pt --data data_7c.yaml --imgsz 416 --epochs 30 --batch 8 --name y8n_7c_416
CPU only; workers=0; saves ultralytics run under results/runs/<name>, then runs held-out test val and writes metrics json.
"""
import argparse, json, os, shutil, sys, time
from ultralytics import YOLO

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=os.path.join(SRC, "models", "pretrained", "yolov8n.pt"))
    ap.add_argument("--data", default=os.path.join(SRC, "data_home24.yaml"))
    ap.add_argument("--imgsz", type=int, default=416)
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--workers", type=int, default=0)
    ap.add_argument("--name", default="yolov8n_home24_480")
    ap.add_argument("--project", default=os.path.join(SRC, "results", "runs"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--patience", type=int, default=60)
    ap.add_argument("--probe", action="store_true", help="1 epoch probe only")
    ap.add_argument("--test-again", action="store_true", help="only run test val on existing weights")
    ap.add_argument("--weights", default="", help="weights path for --test-again")
    args = ap.parse_args()
    os.makedirs(args.project, exist_ok=True)
    if args.test_again:
        w = args.weights or os.path.join(args.project, args.name, "weights", "best.pt")
        model = YOLO(w)
        run_test(model, args, w)
        return
    epochs = 1 if args.probe else args.epochs
    model = YOLO(args.model)
    t0 = time.time()
    train_kw = dict(data=args.data, epochs=epochs, imgsz=args.imgsz, batch=args.batch, device="cpu", workers=args.workers,
                    project=args.project, name=args.name, exist_ok=True, seed=args.seed, deterministic=True,
                    plots=False, cache=False, patience=args.patience, verbose=True, save=True, cos_lr=True)
    if args.probe:
        train_kw["val"] = True
    res = model.train(**train_kw)
    dt = time.time() - t0
    print(f"[train] done in {dt:.1f}s; run dir {args.project}/{args.name}")
    # locate best weights
    best = os.path.join(args.project, args.name, "weights", "best.pt")
    last = os.path.join(args.project, args.name, "weights", "last.pt")
    w = best if os.path.exists(best) else last
    payload = {"model": args.model, "data": args.data, "imgsz": args.imgsz, "epochs": epochs, "batch": args.batch, "seed": args.seed,
               "workers": args.workers, "device": "cpu", "train_seconds": round(dt, 1), "weights": w, "run_dir": f"{args.project}/{args.name}"}
    # save train results.csv path / final metrics
    csv = os.path.join(args.project, args.name, "results.csv")
    if os.path.exists(csv):
        payload["results_csv"] = csv
    with open(os.path.join(SRC, "results", f"train_{args.name}.json"), "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=1)
    run_test(model, args, w)


def run_test(model, args, weights):
    """Run ultralytics held-out test val; save metrics + per-class AP; also test at imgsz 416/640 optional."""
    run_dir = os.path.dirname(os.path.dirname(weights)) if weights and os.path.basename(weights).endswith(".pt") else os.path.join(args.project, args.name)
    out_dir = os.path.join(run_dir, "test_val")
    os.makedirs(out_dir, exist_ok=True)
    model = YOLO(weights)
    r = model.val(data=args.data, split="test", imgsz=args.imgsz, batch=args.batch, device="cpu", workers=0, project=out_dir, name="test", exist_ok=True, plots=False, verbose=True, save_json=False, conf=0.001, iou=0.7)
    box = r.box
    names = r.names if hasattr(r, "names") else None
    out = {"schema": "xunjing.warehouse_det.yolo_test/1", "weights": weights, "imgsz": args.imgsz, "split": "test",
           "map50": float(box.map50), "map50_95": float(box.map), "mp": float(box.mp) if hasattr(box, "mp") else None, "mr": float(box.mr) if hasattr(box, "mr") else None,
           "per_class": {}}
    try:
        ap50 = getattr(box, "ap50", None); ap = getattr(box, "ap", None); p = getattr(box, "p", None); rr = getattr(box, "r", None)
        if names is not None and ap50 is not None:
            for i, nm in names.items() if isinstance(names, dict) else enumerate(names):
                out["per_class"][str(nm)] = {"ap50": float(ap50[i]), "ap50_95": float(ap[i]) if ap is not None else None,
                                            "p": float(p[i]) if p is not None else None, "r": float(rr[i]) if rr is not None else None}
    except Exception as e:
        out["per_class_error"] = str(e)
    out["speed_ms"] = {k: float(v) for k, v in getattr(r, "speed", {}).items()} if hasattr(r, "speed") else None
    try:
        out["maps"] = {str(k): float(v) for k, v in box.maps.items()} if hasattr(box, "maps") else None
    except Exception:
        pass
    out["run_dir"] = run_dir
    with open(os.path.join(out_dir, "test_metrics.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    with open(os.path.join(SRC, "results", f"test_{args.name}.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print("[test] mAP50=%.4f mAP50-95=%.4f P=%.4f R=%.4f" % (out["map50"], out["map50_95"], out["mp"] or -1, out["mr"] or -1))
    print("[test] per-class:", {k: round(v["ap50"], 4) for k, v in out["per_class"].items()})


if __name__ == "__main__":
    main()
