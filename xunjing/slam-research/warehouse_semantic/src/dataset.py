"""Dataset / augmentation utilities for Isaac Sim warehouse semantic masks (task-38 format).

Expected data layout (isaac_semantic/):
  data/images/cam0/000000.png ... 000099.png      RGB 640x480
  masks/semantic/cam0/000000.png ...              uint8 class ids 0..C-1
  labels.json                                    classes [{id,en,zh,color,rgb}]
  split.json                                     {"train":[..],"val":[..],"test":[..]} (ints or paths)
"""
import json
import os
import re
import random

import numpy as np
from PIL import Image, ImageEnhance

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def _ids_from_split(vals):
    out = []
    for v in vals:
        if isinstance(v, int):
            out.append(v)
        elif isinstance(v, str):
            m = re.search(r"(\d+)", os.path.basename(v))
            if m:
                out.append(int(m.group(1)))
        elif isinstance(v, dict):
            for k in ("frame", "index", "id", "frame_id"):
                if k in v:
                    out.append(int(v[k])); break
    return sorted(set(out))


def load_split(data_root):
    p = os.path.join(data_root, "split.json")
    if not os.path.exists(p):
        p = os.path.join(data_root, "data", "split.json")
    sp = json.load(open(p, encoding="utf-8"))
    s = {}
    for k in ("train", "val", "test"):
        if k in sp:
            s[k] = _ids_from_split(sp[k])
    if "train" not in s:  # fallback deterministic 70/15/15
        all_ids = sorted(int(os.path.splitext(f)[0]) for f in os.listdir(os.path.join(data_root, "data", "images", "cam0")) if f.endswith(".png"))
        s = {"train": all_ids[:70], "val": all_ids[70:85], "test": all_ids[85:]}
    return s


def load_labels(data_root):
    p = os.path.join(data_root, "labels.json")
    if not os.path.exists(p):
        p = os.path.join(data_root, "data", "labels.json")
    d = json.load(open(p, encoding="utf-8"))
    arr = d.get("classes") if isinstance(d, dict) else d
    if arr is None and isinstance(d, dict) and "labels" in d:
        arr = d["labels"]
    out = {}
    for c in arr:
        cid = int(c["id"])
        en = c.get("en") or c.get("name") or str(cid)
        out[cid] = {"id": cid, "en": en, "zh": c.get("zh", en),
                    "color": c.get("color", c.get("hex")), "rgb": c.get("rgb")}
    return out


def find_mask(data_root, split_name, idx):
    """Return semantic mask path; supports masks/semantic/cam0 or masks/semantic."""
    for sub in (os.path.join("masks", "semantic", "cam0"), os.path.join("masks", "semantic"),
                os.path.join("data", "masks", "semantic", "cam0"), os.path.join("data", "masks", "semantic")):
        for ext in (".png", ".npy"):
            p = os.path.join(data_root, sub, f"{idx:06d}{ext}")
            if os.path.exists(p):
                return p
    return None


def find_image(data_root, idx):
    for sub in (os.path.join("data", "images", "cam0"), os.path.join("images", "cam0"), "cam0"):
        for ext in (".png", ".jpg"):
            p = os.path.join(data_root, sub, f"{idx:06d}{ext}")
            if os.path.exists(p):
                return p
    raise FileNotFoundError(f"image {idx} not found under {data_root}")


def load_mask(path):
    if path.endswith(".npy"):
        m = np.load(path)
    else:
        m = np.array(Image.open(path))
    if m.ndim == 3:
        m = m[:, :, 0]
    if m.dtype != np.uint8:
        m = m.astype(np.int64)
    return m


class WarehouseSegDataset:
    def __init__(self, data_root, split="train", size=(384, 288), augment=False, seed=0, max_items=None):
        self.root = data_root
        self.size = (int(size[0]), int(size[1]))  # (W,H)
        self.augment = augment
        self.rng = random.Random(seed)
        self.np_rng = np.random.RandomState(seed)
        sp = load_split(data_root)
        self.ids = sp[split]
        if max_items:
            self.ids = self.ids[:max_items]
        self.samples = []
        for i in self.ids:
            ip = find_image(data_root, i); mp = find_mask(data_root, split, i)
            if mp is None:
                raise FileNotFoundError(f"mask missing for {split} frame {i} under {data_root}")
            self.samples.append((i, ip, mp))
        self.classes = load_labels(data_root)

    def __len__(self):
        return len(self.samples)

    def _crop_scale(self, img, mask):
        W, H = img.size
        s = self.rng.uniform(0.82, 1.0)
        cw, ch = max(32, int(W * s)), max(32, int(H * s))
        x0 = self.rng.randint(0, W - cw); y0 = self.rng.randint(0, H - ch)
        img = img.crop((x0, y0, x0 + cw, y0 + ch))
        mask = mask[y0:y0 + ch, x0:x0 + cw]
        return img, mask

    def _color_jitter(self, img):
        f = self.rng.uniform(0.82, 1.18)
        img = ImageEnhance.Brightness(img).enhance(f)
        f = self.rng.uniform(0.82, 1.18)
        img = ImageEnhance.Contrast(img).enhance(f)
        f = self.rng.uniform(0.85, 1.15)
        img = ImageEnhance.Color(img).enhance(f)
        return img

    def __getitem__(self, k):
        idx, ip, mp = self.samples[k]
        img = Image.open(ip).convert("RGB")
        mask = load_mask(mp)
        if img.size != (mask.shape[1], mask.shape[0]):
            img = img.resize((mask.shape[1], mask.shape[0]), Image.BILINEAR)
        if self.augment:
            img, mask = self._crop_scale(img, mask)
            if self.rng.random() < 0.5:
                img = img.transpose(Image.FLIP_LEFT_RIGHT); mask = np.ascontiguousarray(mask[:, ::-1])
            img = self._color_jitter(img)
            # tiny Gaussian noise (on PIL image before normalize)
            arr = np.asarray(img, dtype=np.float32)
            if self.rng.random() < 0.5:
                arr = arr + self.np_rng.normal(0, 2.0, arr.shape).astype(np.float32)
            img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))
        img = img.resize(self.size, Image.BILINEAR)
        mask_img = Image.fromarray(mask.astype(np.uint8) if mask.dtype != np.uint8 else mask, mode="L").resize(self.size, Image.NEAREST)
        m = np.array(mask_img, dtype=np.int64)
        arr = np.asarray(img, dtype=np.float32) / 255.0
        arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
        x = arr.transpose(2, 0, 1).astype(np.float32)
        return idx, x, m


def preprocess_image(img, size):
    """PIL RGB -> normalized NCHW float32 (for inference; same as validation transform)."""
    im = img.convert("RGB").resize((int(size[0]), int(size[1])), Image.BILINEAR)
    arr = np.asarray(im, dtype=np.float32) / 255.0
    arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
    return arr.transpose(2, 0, 1).astype(np.float32)


def class_pixel_counts(data_root, ids, num_classes=7):
    cnt = np.zeros(num_classes, dtype=np.int64)
    for i in ids:
        mp = find_mask(data_root, "train", i)
        if mp is None:
            continue
        m = load_mask(mp)
        cnt += np.bincount(m.reshape(-1).astype(np.int64), minlength=num_classes)[:num_classes]
    return cnt
