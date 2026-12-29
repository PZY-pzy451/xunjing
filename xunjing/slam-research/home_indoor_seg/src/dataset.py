"""Dataset / augmentation utilities for real COCO val2017 home-indoor 24+background semantic GT (task-50).

Layout (home_indoor_seg/):
  dataset/images/{train,val,test}/<coco_file>.jpg   (copied from home_indoor_det dataset; read-only there)
  dataset/masks/{train,val,test}/<stem>.png          uint8: 0..23 target classes, 24 background, 255 ignore
  split.json   {"splits": {"train":[...filenames], "val":[...], "test":[...]}}
  labels.json  25 classes: 0..23 target, 24 background; ignore=255
"""
import json
import os
import random

import numpy as np
from PIL import Image, ImageEnhance

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def load_split(data_root):
    sp = json.load(open(os.path.join(data_root, "split.json"), encoding="utf-8"))
    out = {}
    for k in ("train", "val", "test"):
        out[k] = list(sp.get("splits", sp).get(k, []))
    return out


def load_labels(data_root):
    d = json.load(open(os.path.join(data_root, "labels.json"), encoding="utf-8"))
    arr = d["classes"]
    return {int(c["id"]): {"id": int(c["id"]), "en": c.get("en") or c.get("name"), "zh": c.get("zh", c.get("en")), "color": c.get("color"), "coco_id": c.get("coco_id")} for c in arr}


def find_image(data_root, split_name, fn):
    p = os.path.join(data_root, "dataset", "images", split_name, fn)
    if not os.path.exists(p):
        raise FileNotFoundError(p)
    return p


def find_mask(data_root, split_name, fn):
    p = os.path.join(data_root, "dataset", "masks", split_name, os.path.splitext(fn)[0] + ".png")
    if not os.path.exists(p):
        raise FileNotFoundError(p)
    return p


def load_mask(path):
    m = np.array(Image.open(path))
    if m.ndim == 3:
        m = m[:, :, 0]
    return m.astype(np.uint8) if m.dtype == np.uint8 else m.astype(np.int64)


class HomeSegDataset:
    def __init__(self, data_root, split="train", size=(320, 240), augment=False, seed=0, max_items=None):
        self.root = data_root
        self.size = (int(size[0]), int(size[1]))
        self.augment = augment
        self.rng = random.Random(seed)
        self.np_rng = np.random.RandomState(seed)
        sp = load_split(data_root)
        self.files = sp[split]
        if max_items:
            self.files = self.files[:max_items]
        self.samples = []
        for fn in self.files:
            ip = find_image(data_root, split, fn); mp = find_mask(data_root, split, fn)
            self.samples.append((fn, ip, mp))
        self.classes = load_labels(data_root)

    def __len__(self):
        return len(self.samples)

    def _crop_scale(self, img, mask):
        W, H = img.size
        s = self.rng.uniform(0.82, 1.0)
        cw, ch = max(32, int(W * s)), max(32, int(H * s))
        x0 = self.rng.randint(0, W - cw); y0 = self.rng.randint(0, H - ch)
        return img.crop((x0, y0, x0 + cw, y0 + ch)), mask[y0:y0 + ch, x0:x0 + cw]

    def _color_jitter(self, img):
        f = self.rng.uniform(0.82, 1.18); img = ImageEnhance.Brightness(img).enhance(f)
        f = self.rng.uniform(0.82, 1.18); img = ImageEnhance.Contrast(img).enhance(f)
        f = self.rng.uniform(0.85, 1.15); img = ImageEnhance.Color(img).enhance(f)
        return img

    def __getitem__(self, k):
        fn, ip, mp = self.samples[k]
        img = Image.open(ip).convert("RGB")
        mask = load_mask(mp)
        if img.size != (mask.shape[1], mask.shape[0]):
            img = img.resize((mask.shape[1], mask.shape[0]), Image.BILINEAR)
        if self.augment:
            img, mask = self._crop_scale(img, mask)
            if self.rng.random() < 0.5:
                img = img.transpose(Image.FLIP_LEFT_RIGHT); mask = np.ascontiguousarray(mask[:, ::-1])
            img = self._color_jitter(img)
            arr = np.asarray(img, dtype=np.float32)
            if self.rng.random() < 0.5:
                arr = arr + self.np_rng.normal(0, 2.0, arr.shape).astype(np.float32)
            img = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))
        img = img.resize(self.size, Image.BILINEAR)
        mask_img = Image.fromarray(mask.astype(np.uint8), mode="L").resize(self.size, Image.NEAREST)
        m = np.array(mask_img, dtype=np.int64)
        arr = np.asarray(img, dtype=np.float32) / 255.0
        arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
        x = arr.transpose(2, 0, 1).astype(np.float32)
        return fn, x, m


def preprocess_image(img, size):
    im = img.convert("RGB").resize((int(size[0]), int(size[1])), Image.BILINEAR)
    arr = np.asarray(im, dtype=np.float32) / 255.0
    arr = (arr - IMAGENET_MEAN) / IMAGENET_STD
    return arr.transpose(2, 0, 1).astype(np.float32)
