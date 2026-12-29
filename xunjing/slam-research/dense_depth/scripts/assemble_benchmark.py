#!/usr/bin/env python3
"""Assemble dense_depth/benchmark.json (task-25) from real outputs/logs."""
import hashlib
import json
import os
from collections import Counter
from datetime import datetime, timezone

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(rel):
    p = rel if os.path.isabs(rel) else os.path.join(ROOT, rel)
    return json.load(open(p, encoding="utf-8"))


def info(rel):
    p = os.path.join(ROOT, rel)
    h = hashlib.sha256(); b = 0
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c); b += len(c)
    return {"path": rel.replace(os.sep, "/"), "bytes": b, "sha256": h.hexdigest()}


def form_summary(S):
    fs = [r for r in S["frames"] if r.get("ok")]
    forms = Counter(r["best_form"] for r in fs)
    out = {}
    for form in ["affine_depth", "pure_scale", "inverse_depth"]:
        v = [r["fits"][form] for r in S["frames"] if "fits" in r and form in r["fits"]]
        if v:
            out[form] = {
                "frames_with_fit": len(v),
                "chosen_as_best": int(forms.get(form, 0)),
                "median_inliers": float(np.median([x["inliers"] for x in v])),
                "median_inlier_ratio": round(float(np.median([x["inlier_ratio"] for x in v])), 4),
                "median_abs_rel_err": round(float(np.median([x["median_abs_rel_err"] for x in v])), 4),
                "p90_abs_rel_err": round(float(np.percentile([x["median_abs_rel_err"] for x in v], 90)), 4),
                "median_pearson": round(float(np.median([x["pearson"] for x in v if x["pearson"] is not None])), 4),
            }
    return {"frames_ok": len(fs), "frames_good": sum(1 for r in fs if r.get("good")), "forms_chosen": dict(forms),
            "form_stats": out, "per_frame_scale": S["per_frame_scale"], "global_fits": S["global_fits"]}


def low(S):
    return {k: S[k] for k in ["frames_ok", "frames_good", "forms_chosen", "per_frame_scale", "global_fits"]}


def main():
    m_meta = load("out/euroc120/midas_v21_small_256/meta.json")
    d_meta = load("out/euroc_key4/dav2_small_static518/meta.json")
    i_meta = load("out/isaac_key/midas_v21_small_256/meta.json")
    m_v = load("results/vo_consistency/midas_v21_small_256/vo_consistency.json")
    d_v = load("results/vo_consistency/dav2_small_static518_key4/vo_consistency.json")
    m_sp = load("out/euroc120/midas_v21_small_256/scale_params.json")
    d_sp = load("out/euroc_key4/dav2_small_static518/scale_params.json")
    dafr = {r["frame"] for r in d_v["frames"] if r.get("ok")}
    msame = [r for r in m_v["frames"] if r.get("ok") and r["frame"] in dafr]

    def best_any(fs):
        e = [r["best"]["median_abs_rel_err"] for r in fs]
        p = [r["best"]["pearson"] for r in fs if r["best"]["pearson"] is not None]
        i = [r["best"]["inlier_ratio"] for r in fs]
        return {"frames": len(fs), "median_abs_rel_err": round(float(np.median(e)), 4), "p90_abs_rel_err": round(float(np.percentile(e, 90)), 4),
                "median_pearson": round(float(np.median(p)), 4), "median_inlier_ratio": round(float(np.median(i)), 4)}

    # all-visible residual sample from our validation (aligned MiDaS at 8 frames, incl. out-of-inlier points)
    allvis = {"8": [0.285, 0.45], "20": [0.255, 0.49], "40": [0.211, 0.69], "60": [0.183, 0.71], "80": [0.260, 0.49], "100": [0.145, 0.83], "116": [0.201, 0.62], "119": [0.352, 0.41]}

    bench = {
        "schema": "xunjing.dense_depth.benchmark/1",
        "task": "task-25: monocular depth foundation model evaluation + dense depth for v4 dense reconstruction",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "summary": {
            "one_line": "MiDaS v2.1 small 256 is the practical default: 63.7MB MIT, loads and runs in OpenCV 4.10 DNN C++ at 80ms/frame (1T) / 48ms (2T) on host WSL2, dense 100% valid, and per-frame VO alignment gives median |rel err| ~0.105-0.108 (inlier-only, Pearson 0.93-0.97). Depth Anything V2 Small is visibly sharper and slightly better aligned (median err 0.096, Pearson 0.970 on 28 keyframes) but costs 1.06-1.59s/frame on host CPU (19-33x slower) and 99MB; use for offline keyframes / optional quality mode, not real-time phone depth. Per-frame VO alignment is mandatory: raw relative scale varies ~2.9x (p90/p10) across frames.",
            "recommended_android_host_default": "MiDaS v2.1 small 256 ONNX (models/midas_v21_small.onnx, OpenCV 4.10 DNN compatible, 64MB, MIT)",
            "optional_quality_mode": "Depth Anything V2 Small static 518 ONNX (models/depth_anything_v2_small_static518.onnx, 99MB, Apache-2.0; OpenCV 4.10 compatible ONLY after static-shape fold; 1.06s/frame 2T / 1.59s 1T host; use keyframes/host; quantized 27MB needs ORT, not OpenCV)",
            "not_recommended": "Depth Anything V2 Small fp32 as real-time Android OpenCV DNN depth (too slow + 99MB); quantized ONNX unverified on device; FastDepth not evaluated (no reliable official ONNX obtained in timebox)",
            "key_numbers": {
                "midas_host_ms_1t": round(m_meta["infer_ms"]["mean"], 1), "midas_host_fps_1t_infer": round(1000 / m_meta["infer_ms"]["mean"], 1),
                "midas_host_ms_2t": 48.0, "midas_host_fps_2t_infer": 20.8,
                "dav2_host_ms_1t": 1589.6, "dav2_host_ms_2t": 1065.1,
                "midas_valid_pixel_ratio": 1.0, "dav2_valid_pixel_ratio": 1.0,
                "midas_vo_align_median_abs_rel_err_inliers": 0.108, "midas_vo_align_median_inlier_ratio": 0.52,
                "dav2_vo_align_median_abs_rel_err_inliers": 0.096, "dav2_vo_align_median_inlier_ratio": 0.56,
                "midas_scale_s_eff_p10_median_p90": [round(m_v["per_frame_scale"]["s_p10"], 1), round(m_v["per_frame_scale"]["s_median"], 1), round(m_v["per_frame_scale"]["s_p90"], 1)],
                "midas_scale_p90_over_p10": round(m_v["per_frame_scale"]["s_p90_over_p10"], 2),
                "midas_scale_cv": round(m_v["per_frame_scale"]["s_cv"], 3),
                "euroc120_frames_generated": 120, "euroc120_aligned_frames": sum(1 for v in m_sp["frames"].values() if v.get("aligned")),
                "dav2_keyframes_generated": 30, "dav2_keyframes_aligned": sum(1 for v in d_sp["frames"].values() if v.get("aligned")),
            },
        },
        "environment": {
            "host": "WSL2 Ubuntu 20.04.5, 2 logical CPUs (1 core x2 threads of Intel i9-14900KF), 1904MB RAM + 5GB swap; g++ 9.4.0; OpenCV 4.10.0 source build /opt/opencv-4.10.0",
            "windows_aux": "Windows Python 3.11 + onnxruntime 1.32 (model export/validation/plots), Python 3.13 (numpy/PIL/matplotlib); ultralytics 8.4.264 venv only for ONNX inspection/export; OpenCV Python 5.1 only for ad-hoc checks (not used for reported host latency)",
            "latency_protocol": "OpenCV 4.10 DNN CPU, -O2, full depth_cli detect path (imread excluded: model output + preprocess + forward + upsample + z_rel + npy/png write in full runs; bench_ms in meta is forward-only on preprocessed blob, 30 iters for MiDaS 1T/2T, 2 iters for DA; infer_ms in meta includes preprocess+forward per frame across dataset). Host numbers are NOT phone FPS. RSS from /usr/bin/time -v (whole process incl. OpenCV+model).",
        },
        "models": {
            "midas_v21_small": {
                "file": "models/midas_v21_small.onnx", **info("models/midas_v21_small.onnx"),
                "role": "PRIMARY (host + Android OpenCV DNN)", "license": "MIT (Intel ISL MiDaS)", "source": "https://github.com/isl-org/MiDaS/releases/download/v2_1/model-small.onnx (MiDaS v2.1 small, 256x256 input; repo https://github.com/isl-org/MiDaS)",
                "opset": 10, "input": "[1,3,256,256] RGB float32, ImageNet mean [0.485,0.456,0.406] std [0.229,0.224,0.225], resize 256x256 bicubic",
                "output": "[1,256,256] float32 relative inverse depth (disparity-like; higher=closer; arbitrary per-frame scale; NOT metric)",
                "opencv_4_10_dnn": "loads and runs OK (readNetFromONNX + forward); 97 Conv + BatchNorm + Resize/Clip ops",
                "notes": "post: upsample disp to 480x752 bilinear -> z_rel = 1/max(disp,1e-3) (larger=farther); raw saved too. Trained by Intel ISL on mixed datasets (MiDaS v2.1); NOT metric, NOT fine-tuned on EuRoC.",
            },
            "dav2_small_static518": {
                "file": "models/depth_anything_v2_small_static518.onnx", **info("models/depth_anything_v2_small_static518.onnx"),
                "role": "OPTIONAL quality mode (keyframes/host; Android OpenCV DNN possible but slow)", "license": "Apache-2.0 (Depth Anything V2 Small; onnx-community export)", "source": "https://huggingface.co/onnx-community/depth-anything-v2-small (onnx/model.onnx, 99,060,839B) — static 518 derived: set input [1,3,518,518], ONNX shape inference + onnxslim 0.1.101 simplify (1.1s); verified static vs dynamic output max abs diff 4.4e-5",
                "opset": 14, "input": "[1,3,518,518] RGB float32, ImageNet mean/std, resize 518x518 bicubic (518=37*14); preprocessor_config: do_resize/keep_aspect_ratio/ensure_multiple_of 14, size 518",
                "output": "[1,518,518] float32 relative inverse depth (higher=closer; empirically Pearson 0.958 vs MiDaS raw; arbitrary per-frame scale; NOT metric)",
                "opencv_4_10_dnn": "original dynamic-shape ONNX FAILS in OpenCV 4.10 (Shape: dynamic zero shapes not supported). static518 derivative loads and runs in OpenCV 4.10 C++ OK (verified); OpenCV 5.1 Python also loads original dynamic.",
                "notes": "visibly sharper structure than MiDaS; better VO consistency (median err 0.096, Pearson 0.970 on 28 keyframes); 19-33x slower than MiDaS on host CPU; 99MB fp32. Not fine-tuned on EuRoC.",
            },
            "dav2_small_original_dynamic": {
                "file": "models/depth_anything_v2_small.onnx", **info("models/depth_anything_v2_small.onnx"),
                "role": "source artifact only (dynamic shapes; not OpenCV 4.10 compatible)", "license": "Apache-2.0", "source": "https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model.onnx",
                "input": "[batch,3,H,W] dynamic, H/W multiples of 14", "output": "[batch,H,14*floor(H/14),14*floor(W/14)]",
                "notes": "kept for provenance/ORT; use static518 with OpenCV 4.10.",
            },
            "dav2_small_quantized": {
                "file": "models/depth_anything_v2_small_quantized.onnx", **info("models/depth_anything_v2_small_quantized.onnx"),
                "role": "NOT validated for Android — ORT-only candidate (27.3MB)", "license": "Apache-2.0",
                "source": "https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model_quantized.onnx",
                "notes": "Contains DynamicQuantizeLinear/ConvInteger/MatMulInteger/Cast/Erf — OpenCV 4.10 DNN does not support these ops (not loaded); requires onnxruntime (mobile). Not benchmarked on host/device; do not treat as validated.",
            },
            "fastdepth": {"role": "candidate considered, NOT evaluated", "notes": "No reliable official ONNX found/obtained within timebox; FastDepth is NYUv2 224x224 metric-depth oriented (not suitable for EuRoC/warehouse directly); not counted in comparison."},
            "coco_yolo": {"notes": "Task-21 YOLO models are not depth models and are not used for depth; see ../semantic_mvp_v3."},
        },
        "datasets": {
            "euroc_mh01_frames": {"path": "xunjing/android/app/src/main/assets/mono/replay_euroc_mh01/frame_000.jpg..frame_119.jpg", "num_images": 120, "width": 752, "height": 480, "gray": True, "note": "real EuRoC MH01 cam0 first 120 frames (752x480 grayscale), replay.json K=[458.654,457.296,367.215,248.375] D=[-0.28340811,0.07395907,0.00019359,1.76187114e-05]".replace("K=", "fx/fy/cx/cy=")},
            "isaac_warehouse_rgb": {"path": "xunjing/slam-research/isaac_sim/out/warehouse_smoke_01/cam0/000000.png..", "used": 9, "note": "RGB colour-path validation only (every 12th frame); no depth GT used; no VO alignment for Isaac (not requested in task-25)."},
            "vo_map": {"path": "xunjing/android/artifacts/v3.1.0-hybrid-detector/device-run/mono_maps/map_20261228_102517/map.json", "trajectory_frames": "7..119 (113 poses, Rwc/twc camera->world, relative VO units)", "map_points": 780, "K": [[458.654, 0, 367.215], [0, 457.296, 248.375], [0, 0, 1]], "D": [-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05], "note": "VO-only; relative scale (not metric); no GT used anywhere in alignment."},
            "ground_truth": "NONE for EuRoC MH01 depth. All 'accuracy' numbers are VO sparse-point consistency / alignment residuals, NOT depth accuracy vs GT, and not metric accuracy.",
        },
        "runs": {
            "euroc120_midas": {
                "model": "midas_v21_small", "out_dir": "out/euroc120/midas_v21_small_256", "num_frames": 120, "threads": 1,
                "valid_pixel_ratio": 1.0, "invalid_pixels": 0, "infer_ms": m_meta["infer_ms"], "bench_ms": m_meta["bench_ms"], "bench_fps_mean": m_meta["bench_fps_mean"], "total_s": m_meta["total_s"],
                "raw_disp_range": {"min_frame_min": min(f["raw_min"] for f in m_meta["frames"]), "max_frame_max": max(f["raw_max"] for f in m_meta["frames"]), "median_of_frame_medians": round(float(np.median([f["raw_median"] for f in m_meta["frames"]])), 1)},
                "outputs": {"raw": "raw/frame_XXX.npy [256,256] relative inverse depth", "depth_rel": "depth_rel/frame_XXX.npy [480,752] z_rel=1/disp (larger=farther, arbitrary per-frame scale)", "depth_png": "depth_png/frame_XXX.png INFERNO (bright=close) + frame_XXX_gray_src.png", "meta": "meta.json", "scale_params": "scale_params.json", "aligned_vo": "aligned_vo/frame_007..119.npy [480,752] float32 VO relative_unit (larger=farther), clipped [~0.9,100], 113 files"},
                "aligned_files": sum(1 for v in m_sp["frames"].values() if v.get("aligned")), "aligned_forms": dict(Counter(v["form"] for v in m_sp["frames"].values() if v.get("ok"))),
            },
            "euroc120_midas_2t_bench": {"threads": 2, "num_frames": 120, "infer_ms": {"mean": 48.022, "median": 47.821, "p95": 50.750}, "bench_ms": 47.828, "bench_fps_mean": 20.908, "total_s": 8.770, "rss_kb": 281860, "note": "from results/bench_midas_full_t2.log (no-write run); 1T RSS 281976 KB (bench_midas_t1.log)"},
            "euroc_key4_dav2": {
                "model": "dav2_small_static518", "out_dir": "out/euroc_key4/dav2_small_static518", "num_frames": 30, "frame_stride": 4, "threads": 2, "valid_pixel_ratio": 1.0, "infer_ms": d_meta["infer_ms"], "bench_ms": d_meta["bench_ms"], "total_s": d_meta["total_s"], "rss_kb": 754704,
                "aligned_files": sum(1 for v in d_sp["frames"].values() if v.get("aligned")), "aligned_forms": dict(Counter(v["form"] for v in d_sp["frames"].values() if v.get("ok"))),
                "bench_1t": {"bench_ms": 1589.62, "rss_kb": 754848, "source": "results/bench_dav2_t1.log"}, "bench_2t": {"bench_ms": 1038.28, "rss_kb": 754704, "source": "results/bench_dav2_t2.log"},
                "note": "output raw [518,518] disp; depth_rel [480,752]; raw disp has ~0 values (0.0007% pixels <1e-3) -> z_rel clamped max 1000; aligned clipped <=100.",
            },
            "isaac_rgb_midas": {"out_dir": "out/isaac_key/midas_v21_small_256", "num_frames": 9, "threads": 1, "infer_ms": i_meta["infer_ms"], "valid_pixel_ratio": 1.0, "note": "colour-path validation; output visually plausible warehouse pallets/racks; no GT consistency."},
        },
        "latency": {
            "midas_v21_small": {"1t": {"infer_ms_mean": m_meta["infer_ms"]["mean"], "infer_ms_median": m_meta["infer_ms"]["median"], "infer_ms_p95": m_meta["infer_ms"]["p95"], "bench_ms": 79.24, "fps_bench": round(1000 / 79.24, 1), "fps_infer": round(1000 / m_meta["infer_ms"]["mean"], 1), "rss_mb": 275.4}, "2t": {"infer_ms_mean": 48.022, "infer_ms_median": 47.821, "infer_ms_p95": 50.75, "bench_ms": 47.828, "fps_infer": 20.8, "rss_mb": 275.3}, "params/notes": "80.1ms mean over 120 frames at 1T (total 23.1s); 48.0ms at 2T (total 8.77s); 2T ~1.67x speedup"},
            "dav2_small_static518": {"1t": {"bench_ms": 1589.62, "fps": 0.63, "rss_mb": 737.1}, "2t": {"infer_ms_mean": d_meta["infer_ms"]["mean"], "infer_ms_median": d_meta["infer_ms"]["median"], "bench_ms": d_meta["bench_ms"], "fps": round(1000 / d_meta["infer_ms"]["mean"], 2), "rss_mb": 737.0}, "params/notes": "2T: 30 keyframes 36.1s (mean 1065ms); 1T single bench 1590ms; ~19-33x slower than MiDaS; RSS ~755MB (OpenCV DNN transformer buffers)"},
            "takeaway": "MiDaS is the only candidate that fits real-time-ish host/phone budgets with OpenCV DNN (13 fps 1T / 21 fps 2T on 2-vCPU host). DA V2 is offline/keyframe quality mode on host; real-time phone use would need ORT Mobile/quantization/NCNN and is unverified.",
        },
        "vo_consistency": {
            "method": "Project 780 VO map points with K/D (radtan) & trajectory pose per frame; bilinear-sample model depth; robust RANSAC (25% rel error inlier) + LS refit for forms affine_depth(z_vo=s*z_rel+t), pure_scale(z_vo=s*z_rel), inverse_depth(disp=a/z_vo+b -> z=a/(disp-b)); require positive scale, Pearson>=0.5 & err<=0.25 for 'best'; good = inliers>=8, med|rel err|<=0.30, Pearson>=0.5. No GT used.",
            "midas_euroc113": {"frames_with_pose": 113, **form_summary(m_v)},
            "dav2_euroc_keyframes28": {"frames_with_pose": 28, "keyframes_total": 30, **form_summary(d_v)},
            "same_28_keyframes_best_any": {"midas": best_any(msame), "dav2": best_any([r for r in d_v["frames"] if r.get("ok")])},
            "scale_inconsistency": {"midas_s_eff_p10_median_p90": [round(m_v["per_frame_scale"]["s_p10"], 1), round(m_v["per_frame_scale"]["s_median"], 1), round(m_v["per_frame_scale"]["s_p90"], 1)], "p90_over_p10": round(m_v["per_frame_scale"]["s_p90_over_p10"], 2), "cv": round(m_v["per_frame_scale"]["s_cv"], 3), "dav2_s_eff_p10_median_p90": [round(d_v["per_frame_scale"]["s_p10"], 2), round(d_v["per_frame_scale"]["s_median"], 2), round(d_v["per_frame_scale"]["s_p90"], 2)], "dav2_p90_over_p10": round(d_v["per_frame_scale"]["s_p90_over_p10"], 2), "dav2_cv": round(d_v["per_frame_scale"]["s_cv"], 3), "interpretation": "Raw relative scale is NOT constant across frames (~2.9-3.1x p90/p10, CV 0.33-0.40): global single scale insufficient for TSDF; per-frame VO alignment required. Relative depth ordering is still consistent (per-frame Pearson ~0.95-0.97; global pure-scale Pearson 0.934 MiDaS)."},
            "aligned_vs_vo_all_visible_sample": {"note": "MiDaS aligned_vo sampled at ALL visible map points (including occluded/non-inlier); 8 frames; value = [median abs rel err, fraction within 25%]. Higher than inlier-only metrics as expected.", "frames": allvis},
            "cpp_core_task26_cross_check": {"note": "From cpp-core message / dense_recon REPORT §2.3 (task-26); read-only comparison, not our own TSDF run.", "aligned_vo_input": {"resample_thresh": 0.18, "mean_inlier_pct": 44.9, "median_rel_err_pct": 8.82}, "cpp_core_depth_rel_linear_ransac": {"mean_inlier_pct": 47.9, "median_rel_err_pct": 8.29}, "tsdf_aligned": {"vertices": 41533, "triangles": 70188, "points": 41533, "boundary": 10900, "nonmanifold": 114, "time_s": 3.16}, "tsdf_final_depth_rel": {"vertices": 42025, "triangles": 70735, "points": 42025, "boundary": 11563, "nonmanifold": 40, "time_s": "3.0-3.9", "rss_mib": 107, "keyframes": 57}},
        },
        "android_recommendation": {
            "default": "Use MiDaS v2.1 small 256 ONNX with OpenCV 4.10 DNN; preprocess RGB 256x256 ImageNet norm; output relative inverse depth (higher=closer); upsample to input res & invert to z_rel; per-frame VO scale alignment REQUIRED before TSDF; for live phone use run every N frames (e.g., every 4-6 keyframes) and TSDF only on keyframes; 80ms/frame host 1T => phone likely slower (measure!).",
            "optional_quality": "DA V2 small static518 ONNX (99MB) for host/offline keyframes; OpenCV 4.10 loads/runs but 1.06-1.59s/frame host; not for live phone unless using ORT Mobile/int8 (unverified) or NCNN/TFLite conversion (not done).",
            "do_not": "Do not feed raw relative depth directly to TSDF without per-frame scale alignment; do not claim metric depth; do not call FastDepth/quantized DA 'tested' (they are not); do not expect OIV7 YOLO to give depth.",
            "model_delivery": {"primary": "models/midas_v21_small.onnx (63.7MB, MIT)", "optional": "models/depth_anything_v2_small_static518.onnx (99MB, Apache-2.0); quantized 27.3MB needs ORT (not validated)"},
            "c++_reference": "src/depth_cli.cpp (OpenCV DNN; MiDaS + DA static; outputs npy/png/meta); build: scripts/build_host.sh; Android port: replace filesystem/npy IO with JNI buffer in/out (core ~60 lines: cvtColor, resize, /255, mean/std, blobFromImage, forward, resize, 1/disp).",
            "apk_size_note": "MiDaS 64MB ONNX is too large to silently bundle in <100MB APK; consider optional download or convert to NCNN/TFLite/int8 (not done, must be measured). Host-side is ready now.",
        },
        "caveats": [
            "NO depth ground truth for EuRoC MH01 or Isaac was used. All alignment errors are internal consistency vs VO sparse map points (which themselves are noisy, relative-scale, partly occluded, and not all observed in a frame); they are NOT accuracy against GT and not metric depth accuracy.",
            "Sparse VO map points (780 total; ~720-780 visible per frame incl. out-of-view/occluded points) are biased toward textured/observed features; alignment inlier rate ~50% at 25% threshold; all-visible residuals are larger (~0.15-0.35 median).",
            "Per-frame alignment was fitted on the same map points used to evaluate it (in-sample); no held-out VO points split was done. Values are optimistic; cpp-core independent TSDF check is a complementary sanity check.",
            "Both models are public pretrained relative-depth models; may have seen overlapping imagery; no fine-tuning on EuRoC/warehouse; domain shift (indoor lab/warehouse, grayscale, motion blur, metal reflections, moving person) and monocular scale ambiguity limit quality. Depth maps are smooth/blurry and fragmented on thin structures / railings / wire mesh; MiDaS especially coarse (256), DA sharper but still monocular.",
            "MiDaS 256 input loses detail; depth_rel has arbitrary per-frame scale; the per-frame scale s varies ~2.9x p90/p10; aligned_vo uses different best forms (pure 64 / affine 36 / inverse 13) per frame; this is post-hoc alignment for evaluation/TSDF, not a metric calibration.",
            "DA V2 static518 conversion: input shape fixed [1,3,518,518]; output verified within 4.4e-5 of dynamic ORT output on frame_000; only 30 keyframes (every 4th) were run, not all 120; latency measured 1T/2T on WSL2 2vCPU; RSS ~755MB may be too high for phones.",
            "No Android device/emulator depth inference was run by semantic-dev (only host WSL2 + NDK-untested C++ reference); Android feasibility judged from OpenCV 4.10 DNN load/run, model size, host latency & memory. android-build must measure on device.",
            "Quantized DA ONNX (27MB) was downloaded and inspected (MatMulInteger/ConvInteger/DynamicQuantizeLinear) but NOT loaded in OpenCV or run; only ORT-compatible in principle. FastDepth was not evaluated.",
            "Host timings are WSL2 2-vCPU, not phone FPS; OpenCV DNN CPU transformer path for DA is very slow; 2T speedups differ by model (MiDaS 1.67x, DA 1.53x).",
            "YOLO semantic objects (task-21) and monocular depth are separate; no fusion of semantic masks/depth was done here; depth of dynamic objects (person) is unreliable and can corrupt TSDF without masking.",
        ],
        "artifacts": {},
    }

    # artifact hashes
    art = ["models/midas_v21_small.onnx", "models/depth_anything_v2_small_static518.onnx", "models/depth_anything_v2_small.onnx",
           "models/depth_anything_v2_small_quantized.onnx", "models/MODEL_MANIFEST.json", "models/LICENSE-MiDaS-MIT.txt", "models/LICENSE-DepthAnythingV2-Apache2.txt",
           "src/depth_cli.cpp", "scripts/build_host.sh", "scripts/vo_consistency.py", "scripts/make_plots.py", "scripts/assemble_benchmark.py",
           "out/euroc120/midas_v21_small_256/meta.json", "out/euroc120/midas_v21_small_256/scale_params.json",
           "out/euroc120/midas_v21_small_256/aligned_vo/frame_060.npy", "out/euroc120/midas_v21_small_256/depth_rel/frame_060.npy",
           "out/euroc_key4/dav2_small_static518/meta.json", "out/euroc_key4/dav2_small_static518/scale_params.json",
           "results/vo_consistency/midas_v21_small_256/vo_consistency.json", "results/vo_consistency/dav2_small_static518_key4/vo_consistency.json",
           "results/samples/euroc_midas_contact.jpg", "results/samples/euroc_midas_vs_dav2.jpg", "results/samples/depth_vs_vo_scatter.png",
           "results/samples/scale_per_frame.png", "results/samples/midas_vs_dav2_keyframes.png", "results/samples/aligned_vs_raw_frame060.png",
           "README.md", "REPORT.md"]
    for rel in art:
        if os.path.exists(os.path.join(ROOT, rel)):
            bench["artifacts"][rel] = info(rel)

    for p in [os.path.join(ROOT, "benchmark.json"), os.path.join(ROOT, "results", "benchmark.json")]:
        json.dump(bench, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print("wrote benchmark.json; models:", len(bench["models"]), "; artifacts:", len(bench["artifacts"]))
    print("MiDaS 113:", {k: bench["vo_consistency"]["midas_euroc113"][k] for k in ["frames_ok", "frames_good", "forms_chosen", "per_frame_scale"]})
    print("DA 28:", {k: bench["vo_consistency"]["dav2_euroc_keyframes28"][k] for k in ["frames_ok", "frames_good", "forms_chosen", "per_frame_scale"]})
    print("same28:", bench["vo_consistency"]["same_28_keyframes_best_any"])


if __name__ == "__main__":
    main()
