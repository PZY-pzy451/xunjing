#!/usr/bin/env python3
"""Extract a deterministic clean held-out COCO val2017 subset (first N sorted images)
and its annotations path for evaluation. The full val2017.zip stays in .cache only.

Usage: python scripts/prepare_coco_val_mini.py --n 256
"""
import argparse, json, os, shutil, zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, ".cache", "coco_val")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=256)
    args = ap.parse_args()
    zip_path = os.path.join(CACHE, "val2017.zip")
    out_dir = os.path.join(CACHE, "val2017")
    os.makedirs(out_dir, exist_ok=True)
    with zipfile.ZipFile(zip_path) as z:
        names = sorted(n for n in z.namelist() if n.lower().endswith(".jpg"))
        pick = names[: args.n]
        picked = {os.path.basename(n) for n in pick}
        for n in pick:
            dst = os.path.join(out_dir, os.path.basename(n))
            if not os.path.exists(dst):
                with z.open(n) as src, open(dst, "wb") as f:
                    shutil.copyfileobj(src, f)
    # Keep the subset deterministic even if someone previously extracted all 5000 images.
    for fn in os.listdir(out_dir):
        if fn not in picked:
            os.remove(os.path.join(out_dir, fn))
    # annotation file
    ann = os.path.join(CACHE, "annotations", "instances_val2017.json")
    nested = os.path.join(CACHE, "annotations", "annotations", "instances_val2017.json")
    if not os.path.exists(ann) and os.path.exists(nested):
        shutil.move(nested, ann)
    if not os.path.exists(ann):
        with zipfile.ZipFile(os.path.join(CACHE, "annotations_trainval2017.zip")) as z:
            with z.open("annotations/instances_val2017.json") as src, open(ann, "wb") as f:
                shutil.copyfileobj(src, f)
    files = sorted(fn for fn in os.listdir(out_dir) if fn in picked)
    with open(os.path.join(ROOT, "results", "cocoval_mini_images.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(files) + "\n")
    print(f"val2017 mini: {len(files)} images in {out_dir}; annotations at {ann}")


if __name__ == "__main__":
    main()