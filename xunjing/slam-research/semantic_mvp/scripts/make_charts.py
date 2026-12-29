#!/usr/bin/env python3
"""Make charts for the report from results/benchmark.json (real measurements only)."""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FIG = os.path.join(ROOT, "results", "figures")
os.makedirs(FIG, exist_ok=True)

with open(os.path.join(ROOT, "results", "benchmark.json"), encoding="utf-8") as f:
    b = json.load(f)

sizes = ["320", "416", "640"]
colors = {"320": "#2ca02c", "416": "#1f77b4", "640": "#ff7f0e"}


def latency(size, thr):
    return b["latency"][size][f"threads_{thr}"]["aggregate"]


# 1. latency + FPS grouped bars
fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
x = np.arange(len(sizes))
w = 0.36
for i, thr in enumerate([1, 2]):
    means = [latency(s, thr)["latency_ms"]["mean"] for s in sizes]
    p95 = [latency(s, thr)["latency_ms"]["p95"] for s in sizes]
    bars = axes[0].bar(x + (i - 0.5) * w, means, w, yerr=[np.array(p95) - np.array(means)],
                       capsize=4, label=f"{thr} thread(s)", color=["#4c78a8", "#f58518"][i], alpha=0.9)
    for bar, m in zip(bars, means):
        axes[0].text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 2.5, f"{m:.1f} ms", ha="center", fontsize=9)
    fps = [1000.0 / m for m in means]
    bars2 = axes[1].bar(x + (i - 0.5) * w, fps, w, label=f"{thr} thread(s)", color=["#4c78a8", "#f58518"][i], alpha=0.9)
    for bar, fv in zip(bars2, fps):
        axes[1].text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 1.0, f"{fv:.1f}", ha="center", fontsize=9)
axes[0].set_xticks(x, [f"YOLOv8n-{s}" for s in sizes])
axes[0].set_ylabel("mean detect() latency (ms), error bar = p95")
axes[0].set_title("Latency: 60 iters x 2 images, warmup excluded")
axes[1].set_xticks(x, [f"YOLOv8n-{s}" for s in sizes])
axes[1].set_ylabel("FPS = 1000 / mean latency")
axes[1].set_title("Throughput (single detect stream, CPU)")
for ax in axes:
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=8)
    ax.set_ylim(0, ax.get_ylim()[1] * 1.15)
fig.suptitle("Host: WSL2 Ubuntu 20.04, 2 logical CPUs (1 core x2 threads), Intel i9-14900KF, OpenCV 4.10.0 DNN CPU", fontsize=10)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "latency_fps.png"), dpi=150)
plt.close(fig)

# 2. accuracy bars
fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
for ax, ds, title in [(axes[0], "coco128", "COCO128 (128 img, train2017 subset, seen in pretraining)"),
                      (axes[1], "coco_val2017_mini256", "COCO val2017 mini256 (clean held-out)")]:
    m50 = [b["accuracy"][ds][s]["map50"] for s in sizes]
    m5095 = [b["accuracy"][ds][s]["map50_95"] for s in sizes]
    xx = np.arange(len(sizes))
    bars = ax.bar(xx - 0.18, m50, 0.36, label="mAP@0.5", color="#4c78a8")
    bars2 = ax.bar(xx + 0.18, m5095, 0.36, label="mAP@0.5:0.95", color="#9ecae9")
    for barset in [bars, bars2]:
        for bar in barset:
            ax.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.01, f"{bar.get_height():.3f}",
                    ha="center", fontsize=8)
    ax.set_xticks(xx, [f"YOLOv8n-{s}" for s in sizes])
    ax.set_ylim(0, 0.8)
    ax.set_ylabel("AP (our COCO-style evaluator, C++ detections)")
    ax.set_title(title, fontsize=10)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "accuracy_map.png"), dpi=150)
plt.close(fig)

# 3. tradeoff
fig, ax = plt.subplots(figsize=(6.8, 4.6))
for s in sizes:
    ms = latency(s, 1)["latency_ms"]["mean"]
    acc = b["accuracy"]["coco_val2017_mini256"][s]["map50"]
    ax.scatter(ms, acc, s=120, color=colors[s], zorder=3, edgecolor="black")
    ax.annotate(f"  {s}px\n  {ms:.1f} ms, mAP50={acc:.3f}\n  {1000/ms:.1f} FPS", (ms, acc), fontsize=9, va="bottom")
ax.set_xlabel("mean detect() latency, 1 thread (ms, WSL2 2 vCPU)")
ax.set_ylabel("mAP@0.5 on clean COCO val2017 mini256")
ax.set_title("Accuracy vs latency trade-off (YOLOv8n, OpenCV 4.10 DNN CPU)")
ax.grid(alpha=0.3)
ax.set_xlim(0, 110)
ax.set_ylim(0.40, 0.62)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "tradeoff.png"), dpi=150)
plt.close(fig)

# 4. indoor classes AP50 at 640 vs 320 (val mini clean)
with open(os.path.join(ROOT, "labels_coco80_zh.json"), encoding="utf-8") as f:
    labels = json.load(f)["labels"]
indoor = [l for l in labels if l["indoor_common"]]
with open(os.path.join(ROOT, "results", "cocoval256_metrics_640.json"), encoding="utf-8") as f:
    m640 = json.load(f)["per_class"]
with open(os.path.join(ROOT, "results", "cocoval256_metrics_320.json"), encoding="utf-8") as f:
    m320 = json.load(f)["per_class"]
rows = []
for l in indoor:
    en = l["en"]
    if en in m640:
        rows.append((en, l["zh"], m640[en]["gt"], m640[en]["ap50"], m320.get(en, {}).get("ap50", 0.0)))
rows.sort(key=lambda r: -r[3])
fig, ax = plt.subplots(figsize=(11, 5.2))
xx = np.arange(len(rows))
w = 0.4
ax.bar(xx - w / 2, [r[3] for r in rows], w, label="640", color="#ff7f0e")
ax.bar(xx + w / 2, [r[4] for r in rows], w, label="320", color="#2ca02c")
ax.set_xticks(xx, [f"{r[0]}\n(n={r[2]})" for r in rows], rotation=55, ha="right", fontsize=7.5)
ax.set_ylabel("AP@0.5 (clean val2017 mini256)")
ax.set_title("Indoor / warehouse-relevant COCO classes: AP@0.5 at 640 vs 320 (classes present in the 256-image subset)")
ax.legend()
ax.grid(axis="y", alpha=0.25)
fig.tight_layout()
fig.savefig(os.path.join(FIG, "indoor_ap50.png"), dpi=150)
plt.close(fig)
print("wrote figures to", FIG)
for fn in sorted(os.listdir(FIG)):
    print(" ", fn)
