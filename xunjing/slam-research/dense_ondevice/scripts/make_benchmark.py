#!/usr/bin/env python3
"""Collect task-29 host/NDK measurements into benchmark.json + SHA256SUMS."""
import hashlib
import json
import os
import platform
import re
import subprocess
from datetime import datetime, timezone

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def run(cmd):
    try:
        return subprocess.check_output(cmd, stderr=subprocess.STDOUT, timeout=10).decode("utf-8", "ignore").strip()
    except Exception as e:
        return "unavailable: %s" % e


def time_from_log(path):
    try:
        t = open(path, encoding="utf-8", errors="ignore").read()
        m = re.search(r"ELAPSED=([0-9.]+) s MAXRSS=(\d+) KB", t)
        if m:
            return {"elapsed_s": float(m.group(1)), "maxrss_kb": int(m.group(2)),
                    "maxrss_mib": round(int(m.group(2)) / 1024.0, 1)}
    except Exception:
        pass
    return {}


def write_sums(outdir):
    lines = []
    for base, _, files in os.walk(outdir):
        for fn in sorted(files):
            p = os.path.join(base, fn)
            rel = os.path.relpath(p, outdir).replace(os.sep, "/")
            if rel == "SHA256SUMS.txt":
                continue
            lines.append("%s  %s" % (sha(p), rel))
    open(os.path.join(outdir, "SHA256SUMS.txt"), "w", encoding="utf-8").write("\n".join(lines) + "\n")
    return {l.split("  ", 1)[1]: l.split("  ", 1)[0] for l in lines}


def main():
    meta128 = json.load(open(os.path.join(ROOT, "out", "dense_meta.json"), encoding="utf-8"))
    meta160 = json.load(open(os.path.join(ROOT, "out_max160", "dense_meta.json"), encoding="utf-8"))
    sums128 = write_sums(os.path.join(ROOT, "out"))
    sums160 = write_sums(os.path.join(ROOT, "out_max160"))
    tests = {}
    tp = os.path.join(ROOT, "build", "host_test_results.json")
    if os.path.exists(tp):
        t = json.load(open(tp, encoding="utf-8"))
        tests = {"pass": t.get("pass"), "fail": t.get("fail"), "total": len(t.get("checks", []))}
    model = "/mnt/d/视觉仓储/xunjing/slam-research/dense_depth/models/midas_v21_small.onnx"
    bundle = "/mnt/d/视觉仓储/xunjing/android/artifacts/v4.0.0-dense-recon/device-run/mono_maps/map_20261228_115803"

    def runblock(meta, tlog, outdir):
        return {
            "max_dim": max(meta["grid"]["nx"], meta["grid"]["ny"], meta["grid"]["nz"]),
            "result": {k: meta[k] for k in ["id", "vertices", "triangles", "points", "keyframes", "keyframes_used",
                                            "voxel_size_units", "truncation_units", "bounds_min", "bounds_max"]},
            "grid": [meta["grid"]["nx"], meta["grid"]["ny"], meta["grid"]["nz"]],
            "counts": meta["counts"],
            "tsdf_stats": meta["tsdf_stats"],
            "manifold": meta["manifold"],
            "timings_ms": meta["timings_ms"],
            "memory_estimate_mb": meta["memory_estimate_mb"]["volume_arrays"],
            "rss": time_from_log(tlog),
            "depth_alignment": meta["depth_alignment"]["summary"],
            "output_dir": outdir,
            "file_sizes_bytes": {fn: os.path.getsize(os.path.join(ROOT, outdir, fn))
                                 for fn in ["dense.xmesh", "dense_mesh.ply", "dense_points.ply", "dense_meta.json"]},
        }

    ndk = {}
    for abi in ["x86_64", "arm64-v8a"]:
        p = os.path.join(ROOT, "prebuilt", abi, "libdense_ondevice.so")
        ndk[abi] = {"path": p, "bytes": os.path.getsize(p), "sha256": sha(p)}
    ndk["needed"] = ["libopencv_java4.so", "libc++_shared.so", "libm.so", "libdl.so", "libc.so"]
    ndk["soname"] = "libdense_ondevice.so"
    ndk["jni_symbols"] = {
        "Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct": True,
        "Java_com_xunjing_slam_OnDeviceDense_nativeVersion": True,
        "java_class_expected": "com.xunjing.slam.OnDeviceDense",
        "java_signature": "nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim); nativeVersion()",
        "evidence": "build/ndk_build.log",
    }
    be = {
        "schema": "xunjing.dense_ondevice.benchmark.v1",
        "created_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "host": {
            "platform": platform.platform(),
            "gxx": run(["g++", "--version"]).splitlines()[0] if run(["g++", "--version"]) else "unknown",
            "opencv_host": "4.10.0 at /opt/opencv-4.10.0 (core/imgcodecs/imgproc/dnn)",
            "python": platform.python_version(),
            "note": "single host WSL2, 2 vCPU; host timings include MiDaS DNN CPU inference; NOT Android performance",
        },
        "input": {"dataset_dir": bundle, "keyframes": 37, "map_points": 780, "image": "752x480 grayscale EuRoC MH01",
                  "poses": "per-keyframe Rwc/twc/K/D from dense_keyframes.json; map.json map_points[].xyz",
                  "model": {"path": model, "bytes": os.path.getsize(model) if os.path.exists(model) else None,
                            "sha256": sha(model) if os.path.exists(model) else None,
                            "name": "MiDaS v2.1 small 256 ONNX", "input_size": 256,
                            "preprocess": "BGR->RGB, INTER_CUBIC 256x256, /255, ImageNet mean/std, NCHW; output raw inverse depth -> upsample -> z_rel=1/max(disp,1e-3)",
                            "runtime": "OpenCV 4.10 DNN CPU 1 thread, one frame at a time"}},
        "host_runs": {
            "maxDim128_recommended": runblock(meta128, os.path.join(ROOT, "build", "host_real_128.log"), "out"),
            "maxDim160": runblock(meta160, os.path.join(ROOT, "build", "host_real_160.log"), "out_max160"),
        },
        "comparison_task26_57kf_host_offline": {
            "keyframes": 57, "vertices": 42025, "triangles": 70735, "points": 42025,
            "host_ms": 3867, "rss_mib": 107.4,
            "note": "task26 used 57 keyframes, Python undistortion + global linear alignment + 160 grid; task29 is a different on-device-path run with 37 keyframes, raw radtan projection, per-frame linear RANSAC and maxDim 128/160. Counts lower with fewer keyframes; not the same asset. No GT; quality comparison only qualitative.",
        },
        "v4_real_asset_reference": {"vertices": 42025, "triangles": 70735, "note": "host v4.0 asset (task26); NOT replaced by this on-device result"},
        "vs_sparse": {"sparse_vo_map_points": 780, "vertices_128": meta128["vertices"], "triangles_128": meta128["triangles"],
                      "vertex_ratio_128": meta128["vertices"] / 780.0, "triangle_ratio_128": meta128["triangles"] / 780.0},
        "tests": tests,
        "repeatability": "same-config repeat run produced identical sha256 for dense.xmesh, dense_mesh.ply, dense_points.ply (see build/host_tests.log)",
        "ndk": ndk,
        "out_128_sha256": sums128,
        "out_160_sha256": sums160,
        "honest_limits": [
            "all lengths are VO relative_unit, not metres; no GT depth / no metric accuracy claim",
            "on-device MiDaS relative depth aligned per-frame by RANSAC; params unstable across frames (see depth_alignment.json)",
            "real 37KF mesh is fragmented/noisy (boundary 6567, nonmanifold 30 at 128); not watertight",
            "host RSS ~288-299 MiB includes OpenCV DNN net; Android device memory/fps not measured by cpp-core (task31 owns)",
            "arm64-v8a .so compiled and ELF/symbol checked only; not run on physical arm64 device",
            "no preview from native engine; out/preview PNGs are host painter's-algorithm renders for evidence only",
        ],
    }
    # Measured by android-build (task-31) on x86_64 AVDs; not measured by cpp-core.
    afp = os.path.join(ROOT, "build", "android_feedback_task31.json")
    if os.path.exists(afp):
        be["android_task31_measured_by_android_build"] = json.load(open(afp, encoding="utf-8"))
    json.dump(be, open(os.path.join(ROOT, "benchmark.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    print("[benchmark] wrote benchmark.json; out SHA entries:", len(sums128), "out160:", len(sums160))


if __name__ == "__main__":
    main()
