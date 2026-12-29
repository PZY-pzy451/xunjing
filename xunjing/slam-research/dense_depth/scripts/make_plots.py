#!/usr/bin/env python3
"""Plots + contact sheets for dense_depth (no cv2 required; matplotlib/PIL/numpy)."""
import json
import os
from collections import Counter

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAP_JSON = r"D:\视觉仓储\xunjing\android\artifacts\v3.1.0-hybrid-detector\device-run\mono_maps\map_20261228_102517\map.json"
REPLAY_JSON = r"D:\视觉仓储\xunjing\android\app\src\main\assets\mono\replay_euroc_mh01\replay.json"
SRC_DIR = r"D:\视觉仓储\xunjing\android\app\src\main\assets\mono\replay_euroc_mh01"
FONT = r"C:\Windows\Fonts\msyh.ttc"
OUT = os.path.join(ROOT, "results", "samples")
os.makedirs(OUT, exist_ok=True)


def font(sz):
    try:
        return ImageFont.truetype(FONT, sz)
    except Exception:
        return ImageFont.load_default()


def project(pts, Rwc, twc, K, D, W, H):
    p = (pts - twc[None, :]) @ Rwc
    z = p[:, 2]
    good = z > 1e-4
    x = p[:, 0] / np.where(good, z, 1.0)
    y = p[:, 1] / np.where(good, z, 1.0)
    k1, k2, p1, p2 = D[:4]
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 * r2
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    u = K[0, 0] * xd + K[0, 2]
    v = K[1, 1] * yd + K[1, 2]
    return u, v, z, good & (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1)


def sample(img, u, v):
    x0 = np.floor(u).astype(int); y0 = np.floor(v).astype(int)
    x1 = np.clip(x0 + 1, 0, img.shape[1] - 1); y1 = np.clip(y0 + 1, 0, img.shape[0] - 1)
    x0 = np.clip(x0, 0, img.shape[1] - 1); y0 = np.clip(y0, 0, img.shape[0] - 1)
    wx = u - np.floor(u); wy = v - np.floor(v)
    return (img[y0, x0] * (1 - wx) * (1 - wy) + img[y0, x1] * wx * (1 - wy) + img[y1, x0] * (1 - wx) * wy + img[y1, x1] * wx * wy)


def scatter_panels():
    mp = json.load(open(MAP_JSON, encoding="utf-8")); rp = json.load(open(REPLAY_JSON, encoding="utf-8"))
    K = np.array(mp["calibration"]["K"]); D = np.array(mp["calibration"]["D"]); pts = np.array([p["xyz"] for p in mp["map_points"]])
    frames = {t["frame"]: t for t in mp["trajectory"]}; W, H = rp["width"], rp["height"]
    ddir = os.path.join(ROOT, "out", "euroc120", "midas_v21_small_256")
    S = json.load(open(os.path.join(ROOT, "results", "vo_consistency", "midas_v21_small_256", "vo_consistency.json"), encoding="utf-8"))
    recs = {r["frame"]: r for r in S["frames"]}
    picks = [8, 40, 80, 119]
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 8.2))
    for ax, fr in zip(axes.ravel(), picks):
        zr = np.load(os.path.join(ddir, "depth_rel", f"frame_{fr:03d}.npy")).astype(np.float64)
        raw = np.load(os.path.join(ddir, "raw", f"frame_{fr:03d}.npy")).astype(np.float64)
        t = frames[fr]; u, v, zc, inside = project(pts, np.array(t["Rwc"]).reshape(3, 3), np.array(t["twc"]), K, D, W, H)
        idx = np.where(inside)[0]
        zrs = sample(zr, u[idx], v[idx]); zvo = zc[idx]
        m = np.isfinite(zrs) & (zrs > 0) & (zvo > 0) & (zrs < np.percentile(zrs[np.isfinite(zrs) & (zrs > 0)], 99.5))
        rec = recs[fr]; b = rec["best"]; form = rec["best_form"]
        # inliers per best fit
        if form in ("affine_depth", "pure_scale"):
            pred = b["s"] * zrs + b.get("t", 0.0)
        else:
            disp = sample(raw, u[idx] / W * 255.0, v[idx] / H * 255.0)
            den = disp - b["b"]; pred = np.where(den > 1e-6, b["a"] / np.maximum(den, 1e-6), np.nan)
        inl = np.abs((pred - zvo) / np.maximum(zvo, 1e-9)) < 0.25
        ax.scatter(zrs[m & ~inl], zvo[m & ~inl], s=5, alpha=0.25, color="#9aa7b8", label="outlier")
        ax.scatter(zrs[m & inl], zvo[m & inl], s=7, alpha=0.55, color="#4c78a8", label="inlier")
        xs = np.linspace(0, np.percentile(zrs[m], 98), 200)
        if form in ("affine_depth", "pure_scale"):
            ax.plot(xs, b["s"] * xs + b.get("t", 0.0), color="#e45756", lw=1.6)
        else:
            r = 1.0 / np.maximum(xs, 1e-12); den = r - b["b"]; ys = np.where(den > 1e-6, b["a"] / np.maximum(den, 1e-6), np.nan)
            ax.plot(xs, ys, color="#e45756", lw=1.6)
        ax.set_title(f"EuRoC frame {fr} — {form}: inliers {b['inliers']}/{rec['visible']} ({b['inlier_ratio']*100:.0f}%), med|rel err| {b['median_abs_rel_err']*100:.1f}%, r={b['pearson']:.3f}", fontsize=8)
        ax.set_xlabel("MiDaS relative depth z_rel = 1/disp (arbitrary per-frame scale)", fontsize=8)
        ax.set_ylabel("VO sparse map-point depth z_vo (relative unit)", fontsize=8)
        ax.grid(alpha=0.25); ax.tick_params(labelsize=7)
        lim = np.percentile(zvo[m], 99)
        ax.set_ylim(0, lim * 1.1)
    fig.suptitle("MiDaS v2.1 small depth vs VO sparse points — per-frame robust scale alignment (VO only; no GT)", fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "depth_vs_vo_scatter.png"), dpi=135); plt.close(fig)

    # per-frame scale plot (MiDaS + DA keyframes)
    fig, axes = plt.subplots(2, 1, figsize=(11, 5.6), sharex=False)
    ax = axes[0]
    chosen = [r for r in S["frames"] if r.get("ok")]
    colors = {"pure_scale": "#4c78a8", "affine_depth": "#f58518", "inverse_depth": "#54a24b"}
    for form in ["pure_scale", "affine_depth", "inverse_depth"]:
        rr = [r for r in chosen if r["best_form"] == form]
        ax.plot([r["frame"] for r in rr], [r["s_eff"] for r in rr], "o", ms=3, color=colors[form], label=f"{form} ({len(rr)} frames)")
    ax.set_yscale("log"); ax.set_ylabel("effective scale s_eff = median(z_vo)/median(z_rel)"); ax.set_xlabel("frame")
    ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=7, ncol=3)
    sc = S["per_frame_scale"]
    ax.set_title(f"MiDaS / EuRoC120: per-frame scale s_eff p10={sc['s_p10']:.0f}, median={sc['s_median']:.0f}, p90={sc['s_p90']:.0f} (p90/p10={sc['s_p90_over_p10']:.2f}x, CV={sc['s_cv']:.2f}) -> per-frame alignment required", fontsize=9)
    ax = axes[1]
    D = json.load(open(os.path.join(ROOT, "results", "vo_consistency", "dav2_small_static518_key4", "vo_consistency.json"), encoding="utf-8"))
    dd = [r for r in D["frames"] if r.get("ok")]
    for form in ["pure_scale", "affine_depth", "inverse_depth"]:
        rr = [r for r in dd if r["best_form"] == form]
        ax.plot([r["frame"] for r in rr], [r["s_eff"] for r in rr], "s", ms=4, color=colors[form], label=f"{form} ({len(rr)})")
    ax.set_yscale("log"); ax.set_ylabel("s_eff"); ax.set_xlabel("frame")
    sc2 = D["per_frame_scale"]; ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=7, ncol=3)
    ax.set_title(f"Depth Anything V2 Small / 30 keyframes: s_eff p10={sc2['s_p10']:.1f}, median={sc2['s_median']:.1f}, p90={sc2['s_p90']:.1f} (p90/p10={sc2['s_p90_over_p10']:.2f}x, CV={sc2['s_cv']:.2f})", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "scale_per_frame.png"), dpi=135); plt.close(fig)

    # model comparison bar chart on the same 28 keyframes
    dafr = {r["frame"] for r in D["frames"] if r.get("ok")}
    def col(S, frset):
        fs = [r for r in S["frames"] if r.get("ok") and r["frame"] in frset]
        out = {}
        for form in ["pure_scale", "inverse_depth"]:
            v = [r["best"] for r in fs if r["best_form"] == form]
            if v:
                out[form] = (float(np.median([x["median_abs_rel_err"] for x in v])), float(np.median([x["pearson"] for x in v])))
        v = [r["best"] for r in fs]
        out["best_any"] = (float(np.median([x["median_abs_rel_err"] for x in v])), float(np.median([x["pearson"] for x in v])), float(np.median([x["inlier_ratio"] for x in v])), float(np.median([x["inliers"] for x in v])))
        return out
    cm = col(S, dafr); cd = col(D, dafr)
    labels = ["MiDaS best-form\n(28 keyframes)", "DA V2 best-form\n(28 keyframes)", "MiDaS pure-scale", "DA V2 pure-scale", "MiDaS inverse-depth", "DA V2 inverse-depth"]
    errs = [cm["best_any"][0], cd["best_any"][0], cm.get("pure_scale", (0,))[0], cd.get("pure_scale", (0,))[0], cm.get("inverse_depth", (0,))[0], cd.get("inverse_depth", (0,))[0]]
    pears = [cm["best_any"][1], cd["best_any"][1], cm.get("pure_scale", (0, 0))[1], cd.get("pure_scale", (0, 0))[1], cm.get("inverse_depth", (0, 0))[1], cd.get("inverse_depth", (0, 0))[1]]
    fig, ax = plt.subplots(figsize=(10, 3.4)); x = np.arange(len(labels)); w = 0.36
    ax.bar(x - w / 2, errs, w, color="#e45756", label="median |rel err| (inliers, lower better)")
    ax.bar(x + w / 2, pears, w, color="#4c78a8", label="median Pearson r (higher better)")
    ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=7); ax.set_ylim(0, 1.08); ax.grid(axis="y", alpha=0.25); ax.legend(fontsize=7)
    ax.set_title("Same 28 EuRoC keyframes: MiDaS v2.1 small vs Depth Anything V2 Small (VO-only consistency)", fontsize=9)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "midas_vs_dav2_keyframes.png"), dpi=135); plt.close(fig)
    print("wrote scatter, scale, model-compare plots")


def with_caption(img, text, w=470, h=300):
    im = Image.open(img).convert("RGB").resize((w, h), Image.LANCZOS)
    c = Image.new("RGB", (w, h + 28), (11, 17, 24)); c.paste(im, (0, 28))
    d = ImageDraw.Draw(c); d.text((8, 5), text, font=font(15), fill=(238, 242, 248))
    return c


def contacts():
    # 1) MiDaS EuRoC contact: gray src + depth png
    frames = [0, 30, 60, 90, 119]
    ddir = os.path.join(ROOT, "out", "euroc120", "midas_v21_small_256")
    rows = []
    for fr in frames:
        g = with_caption(os.path.join(ddir, "depth_png", f"frame_{fr:03d}_gray_src.png"), f"EuRoC MH01 frame_{fr:03d} (752x480 grayscale)")
        d = with_caption(os.path.join(ddir, "depth_png", f"frame_{fr:03d}.png"), f"MiDaS v2.1 small 256 -> depth_rel=1/disp (bright=close; relative, arbitrary scale)")
        row = Image.new("RGB", (g.width + d.width + 6, g.height), (11, 17, 24)); row.paste(g, (0, 0)); row.paste(d, (g.width + 6, 0)); rows.append(row)
    sheet = Image.new("RGB", (rows[0].width, rows[0].height * len(rows) + 40), (11, 17, 24))
    dr = ImageDraw.Draw(sheet); dr.text((10, 8), "EuRoC MH01 (real 752x480 grayscale, first 120 frames) — dense MiDaS v2.1 small depth, 100% pixels valid (no holes); host OpenCV 4.10 DNN 1T ~80 ms/frame", font=font(17), fill=(240, 244, 250))
    for i, r in enumerate(rows): sheet.paste(r, (0, 40 + i * r.height))
    sheet.save(os.path.join(OUT, "euroc_midas_contact.jpg"), quality=90)

    # 2) MiDaS vs DA V2 on 4 keyframes (gray, MiDaS, DA)
    dframes = [8, 32, 64, 96]
    dd = os.path.join(ROOT, "out", "euroc_key4", "dav2_small_static518")
    rows = []
    for fr in dframes:
        g = with_caption(os.path.join(ddir, "depth_png", f"frame_{fr:03d}_gray_src.png"), f"EuRoC frame {fr:03d} — source (gray)", w=390, h=249)
        m = with_caption(os.path.join(ddir, "depth_png", f"frame_{fr:03d}.png"), "MiDaS v2.1 small 256 — depth map", w=390, h=249)
        a = with_caption(os.path.join(dd, "depth_png", f"frame_{fr:03d}.png"), "Depth Anything V2 Small 518 (static ONNX) — depth map", w=390, h=249)
        row = Image.new("RGB", (g.width + m.width + a.width + 12, g.height), (11, 17, 24)); row.paste(g, (0, 0)); row.paste(m, (g.width + 6, 0)); row.paste(a, (g.width + m.width + 12, 0)); rows.append(row)
    sheet = Image.new("RGB", (rows[0].width, rows[0].height * len(rows) + 38), (11, 17, 24))
    ImageDraw.Draw(sheet).text((10, 8), "EuRoC keyframes every 4th frame — MiDaS v2.1 small (80 ms/frame, 256 input) vs Depth Anything V2 Small (1.1–1.6 s/frame, 518 input); both INVERSE depth (bright=close); relative scale", font=font(16), fill=(240, 244, 250))
    for i, r in enumerate(rows): sheet.paste(r, (0, 38 + i * r.height))
    sheet.save(os.path.join(OUT, "euroc_midas_vs_dav2.jpg"), quality=90)

    # 3) Isaac RGB contact
    idir = os.path.join(ROOT, "out", "isaac_key", "midas_v21_small_256")
    if os.path.isdir(idir):
        fs = sorted([f for f in os.listdir(os.path.join(idir, "depth_png")) if not f.endswith("_gray_src.png")])
        rows = []
        for f in fs[:6]:
            stem = f[:-4]
            g = with_caption(os.path.join(idir, "depth_png", stem + "_gray_src.png"), f"Isaac warehouse RGB {stem}", w=380, h=214)
            d = with_caption(os.path.join(idir, "depth_png", f), f"MiDaS depth (relative inverse; bright=close)", w=380, h=214)
            row = Image.new("RGB", (g.width + d.width + 6, g.height), (11, 17, 24)); row.paste(g, (0, 0)); row.paste(d, (g.width + 6, 0)); rows.append(row)
        sheet = Image.new("RGB", (rows[0].width, rows[0].height * len(rows) + 36), (11, 17, 24))
        ImageDraw.Draw(sheet).text((10, 8), "Isaac Sim warehouse_smoke_01 RGB keyframes (colour-path validation; no GT used) — MiDaS v2.1 small, 100% valid pixels", font=font(16), fill=(240, 244, 250))
        for i, r in enumerate(rows): sheet.paste(r, (0, 36 + i * r.height))
        sheet.save(os.path.join(OUT, "isaac_midas_contact.jpg"), quality=90)
    print("wrote contact sheets")


def aligned_depth_vis():
    """Side-by-side raw z_rel vs aligned_vo for one frame (frame 60) + VO points overlay."""
    fr = 60
    ddir = os.path.join(ROOT, "out", "euroc120", "midas_v21_small_256")
    zrel = np.load(os.path.join(ddir, "depth_rel", f"frame_{fr:03d}.npy"))
    al = np.load(os.path.join(ddir, "aligned_vo", f"frame_{fr:03d}.npy"))
    import matplotlib.cm as cm
    def norm(a):
        lo, hi = np.percentile(a, 2), np.percentile(a, 98)
        return np.clip((a - lo) / max(hi - lo, 1e-9), 0, 1)
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    im0 = axes[0].imshow(norm(1.0 / zrel), cmap="inferno"); axes[0].set_title(f"raw inverse-depth disp (frame {fr}) — arbitrary per-frame scale", fontsize=9)
    im1 = axes[1].imshow(norm(al), cmap="inferno"); axes[1].set_title(f"VO-aligned depth aligned_vo (frame {fr}) — VO relative_unit; median {np.median(al):.1f}", fontsize=9)
    for ax in axes: ax.axis("off")
    fig.colorbar(im0, ax=axes[0], fraction=0.03, pad=0.01); fig.colorbar(im1, ax=axes[1], fraction=0.03, pad=0.01)
    fig.suptitle("MiDaS depth: raw (per-frame arbitrary scale) vs per-frame VO-aligned depth used for TSDF (relative VO units, not metric)", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "aligned_vs_raw_frame060.png"), dpi=130); plt.close(fig)


if __name__ == "__main__":
    scatter_panels()
    contacts()
    aligned_depth_vis()
