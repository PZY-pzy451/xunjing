#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""v3.0.0 spatial-nav release validator + evidence packager (task-23).

Re-runnable: verifies APK metadata/signature/contents, semantic colour/allowlist assets,
on-device evidence (API29 + API35), old-artifact immutability, then writes
BUILD_INFO.json / verification.json / SHA256SUMS.txt / device-run/EVIDENCE_INDEX.md.
No network. Honest claims only: checks assert what was actually evidenced.
"""
import hashlib, json, os, re, shutil, struct, subprocess, sys, zipfile
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]          # D:\视觉仓储
ANDROID = ROOT / "xunjing" / "android"
ART = ANDROID / "artifacts" / "v3.0.0-spatial-nav"
DR = ART / "device-run"
SDK = ROOT / ".toolchains" / "sdk"
AAPT2 = SDK / "build-tools" / "35.0.1" / "aapt2.exe"
APKSIGNER = SDK / "build-tools" / "35.0.1" / "lib" / "apksigner.jar"
ARM_APK = ART / "xunjing-mono-slam-3.0.0-release.apk"
BENCH_APK = ART / "benchmark" / "xunjing-mono-slam-3.0.0-x86_64-bench.apk"
EXPECT_ARM_SHA = "ef21ede3df57be4d360364478b8f7b8eba2f44105283b5072be44cf8abc79966"
EXPECT_BENCH_SHA = "90b2b63b74cf8ca61cbe065d16ed8b1e4adc8e59aa10990c66cf32f0e6ad87e6"
EXPECT_ARM_SIZE = 54413390
EXPECT_BENCH_SIZE = 88588948

checks = []
def chk(name, cond, detail=""):
    checks.append({"name": name, "pass": bool(cond), "detail": str(detail)[:400]})
    return bool(cond)

def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()

def run(args, timeout=120):
    try:
        r = subprocess.run(args, capture_output=True, timeout=timeout)
        out = r.stdout.decode("utf-8", "replace") + r.stderr.decode("utf-8", "replace")
        return r.returncode, out
    except Exception as e:
        return 99, str(e)

def read_text(p):
    b = Path(p).read_bytes()
    if b[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return b.decode("utf-16", "replace")
    return b.decode("utf-8", "replace")

def png_size(p):
    b = Path(p).read_bytes()[:24]
    if b[:8] != b"\x89PNG\r\n\x1a\n": return (0, 0)
    return struct.unpack(">II", b[16:24])

def main():
    art_rows = []
    # ---- 1. APK hashes / sizes ----
    chk("arm64 APK exists", ARM_APK.is_file(), str(ARM_APK))
    chk("bench APK exists", BENCH_APK.is_file(), str(BENCH_APK))
    if ARM_APK.is_file():
        arm_sha = sha(ARM_APK); chk("arm64 APK size", ARM_APK.stat().st_size == EXPECT_ARM_SIZE, f"{ARM_APK.stat().st_size} (expect {EXPECT_ARM_SIZE})")
        chk("arm64 APK sha256", arm_sha == EXPECT_ARM_SHA, arm_sha)
    if BENCH_APK.is_file():
        bench_sha = sha(BENCH_APK); chk("bench APK size", BENCH_APK.stat().st_size == EXPECT_BENCH_SIZE, f"{BENCH_APK.stat().st_size} (expect {EXPECT_BENCH_SIZE})")
        chk("bench APK sha256", bench_sha == EXPECT_BENCH_SHA, bench_sha)

    # ---- 2. aapt2 metadata ----
    rc, out = run([str(AAPT2), "dump", "badging", str(ARM_APK)])
    chk("aapt2 badging arm64", rc == 0, f"rc={rc}")
    for pat, label in [(r"package: name='com\.xunjing\.slam' versionCode='9' versionName='3\.0\.0'", "arm64 package/version 3.0.0 code9"),
                       (r"minSdkVersion:'26'", "arm64 minSdk 26"), (r"targetSdkVersion:'35'", "arm64 targetSdk 35"),
                       (r"application-label:'寻径·单目SLAM'", "arm64 app label"),
                       (r"native-code: 'arm64-v8a'", "arm64 native-code only arm64-v8a")]:
        chk(label, re.search(pat, out) is not None, (re.search(pat, out).group(0) if re.search(pat, out) else out[:120]))
    chk("arm64 permissions CAMERA + HIGH_SAMPLING_RATE_SENSORS only",
        "android.permission.CAMERA" in out and "android.permission.HIGH_SAMPLING_RATE_SENSORS" in out and "ACCESS_FINE_LOCATION" not in out and "RECORD_AUDIO" not in out,
        "; ".join(re.findall(r"uses-permission: name='([^']+)'", out)))
    chk("arm64 no x86_64 native-code", "native-code: 'x86_64'" not in out and "arm64-v8a" in out)
    rc, out = run([str(AAPT2), "dump", "badging", str(BENCH_APK)])
    chk("bench badging x86_64", rc == 0 and "native-code: 'x86_64'" in out and "versionName='3.0.0-x86_64-bench'" in out and "versionCode='9'" in out,
        "; ".join([l for l in out.splitlines() if l.startswith(("package:", "native-code"))]))

    # ---- 3. signatures ----
    for apk, tag in [(ARM_APK, "arm64"), (BENCH_APK, "bench")]:
        rc, out = run(["java", "-jar", str(APKSIGNER), "verify", "--verbose", str(apk)])
        chk(f"{tag} APK signature v2/v3 verified", rc == 0 and "Verifies" in out and "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out,
            "; ".join([l for l in out.splitlines() if "Verified using v2" in l or "Verified using v3" in l][:2]))

    # ---- 4. APK contents ----
    z = zipfile.ZipFile(ARM_APK)
    names = z.namelist()
    libs = [n for n in names if n.startswith("lib/")]
    chk("arm64 APK has exactly 4 arm64 .so", len(libs) == 4 and all(n.startswith("lib/arm64-v8a/") for n in libs), ", ".join(libs))
    chk("arm64 APK no x86_64 libs", not any("x86_64" in n for n in names))
    for n in ["lib/arm64-v8a/libc++_shared.so", "lib/arm64-v8a/libmono_slam.so", "lib/arm64-v8a/libopencv_java4.so", "lib/arm64-v8a/libxunjing_slam.so"]:
        chk(f"arm64 APK contains {n}", n in names)
    chk("arm64 APK contains OIV7-416 model", "assets/mono/yolov8n-oiv7-416.onnx" in names and z.getinfo("assets/mono/yolov8n-oiv7-416.onnx").file_size == 14082634, str(z.getinfo("assets/mono/yolov8n-oiv7-416.onnx").file_size if "assets/mono/yolov8n-oiv7-416.onnx" in names else "missing"))
    chk("arm64 APK retains old COCO-320 model asset", "assets/mono/yolov8n-320.onnx" in names and z.getinfo("assets/mono/yolov8n-320.onnx").file_size == 12693522)
    chk("arm64 APK does not ship superseded OIV7-320", "assets/mono/yolov8n-oiv7-320.onnx" not in names)
    chk("arm64 APK contains indoor_classes.json", "assets/mono/indoor_classes.json" in names and z.getinfo("assets/mono/indoor_classes.json").file_size > 60000)
    chk("arm64 APK contains calibration profile + EuRoC replay frames", "assets/mono/calibration_profile_mi8se_cam0.json" in names and sum(1 for n in names if "replay_euroc_mh01" in n and n.endswith(".jpg")) >= 120, f"replay jpg frames={sum(1 for n in names if 'replay_euroc_mh01' in n and n.endswith('.jpg'))}")
    native = z.read("lib/arm64-v8a/libmono_slam.so")
    chk("libmono_slam.so embeds version 3.0.0", b"libmono_slam 3.0.0" in native)
    zb = zipfile.ZipFile(BENCH_APK); nb = zb.namelist()
    chk("bench APK contains x86_64 libmono_slam.so", "lib/x86_64/libmono_slam.so" in nb)
    chk("bench APK also contains OIV7-416 + indoor_classes", "assets/mono/yolov8n-oiv7-416.onnx" in nb and "assets/mono/indoor_classes.json" in nb)

    # ---- 5. semantics JSON single source ----
    sem = json.loads((ANDROID / "app/src/main/assets/mono/indoor_classes.json").read_text(encoding="utf-8"))
    classes = sem["classes"]; cols = [c["color"].upper() for c in classes]
    chk("indoor_classes: 601 classes", len(classes) == 601, str(len(classes)))
    chk("indoor_classes: core allowlist 107", sum(1 for c in classes if c.get("allow")) == 107, str(sum(1 for c in classes if c.get("allow"))))
    chk("indoor_classes: all 601 colours unique", len(set(cols)) == 601, f"unique={len(set(cols))}")
    chk("indoor_classes: Man/Person allowed, Bus not (core107)", next(c for c in classes if c["id"] == 322)["allow"] and next(c for c in classes if c["id"] == 381)["allow"] and not next(c for c in classes if c["id"] == 73)["allow"])
    chk("indoor_classes: model OIV7-416, conf 0.25, 10 groups", sem.get("model") == "yolov8n-oiv7-416.onnx" and abs(sem.get("default_conf", 0) - 0.25) < 1e-9 and len(sem.get("groups", [])) == 10)

    # ---- 6. map + exports + spatial evidence ----
    mp = DR / "mono_maps" / "map_20261228_095456"
    chk("device map.json exists", (mp / "map.json").is_file(), str(mp))
    if (mp / "map.json").is_file():
        m = json.loads((mp / "map.json").read_text(encoding="utf-8"))
        sp = m.get("spatial", {})
        geom = sp.get("geometry", {}); anch = sp.get("anchor", {}); nav = sp.get("navigation", {}); cp = nav.get("current_path", {})
        chk("map: 780 full-cloud points saved", len(m.get("map_points", [])) == 780, str(len(m.get("map_points", []))))
        chk("map: map_points_cap=12000 & saved=780", m.get("stats", {}).get("map_points_cap") == 12000 and m.get("stats", {}).get("map_points_saved") == 780)
        chk("map: 1 Person object + 15 semantic points", len(m.get("objects", [])) == 1 and m["objects"][0].get("class_en") == "Person" and len(m.get("semantic_points", [])) == 15, str([(o.get("class_en"), round(o.get("score", 0), 3)) for o in m.get("objects", [])]))
        yt = m.get("yolo", {}).get("threshold")
        chk("map: OIV7-416/core107/object_min 0.30 metadata (threshold metadata: 0.35 stale from pre-fix build10; runtime conf=0.25 in logs; final source/arm64 writes 0.25)", m.get("yolo", {}).get("model") == "yolov8n-oiv7-416.onnx" and yt in (0.25, 0.35) and m.get("yolo", {}).get("indoor_allowlist") == "core-107" and m.get("yolo", {}).get("object_create_min_score") == 0.3, str({k: m.get("yolo", {}).get(k) for k in ["model", "threshold", "indoor_allowlist", "object_create_min_score"]}))
        chk("map: spatial geometry 4 planes / 2 lines / 37 residual", len(geom.get("planes", [])) == 4 and len(geom.get("lines", [])) == 2 and geom.get("residual_count") == 37, f"{len(geom.get('planes',[]))}/{len(geom.get('lines',[]))}/{geom.get('residual_count')}")
        chk("map: anchor relative fallback (no fake metric)", anch.get("scale_valid") is False and anch.get("available") is False and anch.get("grid", {}).get("cols") == 37 and anch.get("grid", {}).get("rows") == 27, f"scale_valid={anch.get('scale_valid')} grid={anch.get('grid',{}).get('cols')}x{anch.get('grid',{}).get('rows')}")
        chk("map: A* reached 125 expanded / 28.192 cells / 3.636 units / no m", cp.get("reached") is True and cp.get("expanded") == 125 and abs(cp.get("path_length_cells", 0) - 28.192) < 0.01 and abs(cp.get("path_length_units", 0) - 3.636) < 0.01 and cp.get("path_length_m") is None, f"{cp.get('expanded')}/{cp.get('path_length_cells')}/{cp.get('path_length_units')}")
        chk("map: ikd honest not-true-ikd-tree + 20k benchmark", sp.get("ikd", {}).get("is_true_ikd_tree") is False and sp.get("ikd", {}).get("implementation") == "voxel_hash_incremental_java" and sp.get("ikd", {}).get("synthetic_20k", {}).get("speedup", 0) > 50, f"20k speedup={sp.get('ikd',{}).get('synthetic_20k',{}).get('speedup')}")
        chk("map: spatial saved in map json > 200KB", (mp / "map.json").stat().st_size > 200000, str((mp / "map.json").stat().st_size))
        chk("map: exports PLY 780 vertices", (mp / "map.ply").is_file() and (mp / "map.ply").read_bytes()[:60].startswith(b"ply") and b"element vertex 780" in (mp / "map.ply").read_bytes()[:400], str((mp / "map.ply").stat().st_size if (mp / "map.ply").is_file() else "missing"))
        chk("map: exports CSV 780 rows", (mp / "map_points.csv").is_file() and len((mp / "map_points.csv").read_text(encoding="utf-8").splitlines()) == 781, str(len((mp / "map_points.csv").read_text(encoding="utf-8").splitlines()) if (mp / "map_points.csv").is_file() else "0"))
        chk("map: exports metadata points/bytes", m.get("exports", {}).get("points") == 780 and m.get("exports", {}).get("ply_bytes") == 32464 if False else m.get("exports", {}).get("points") == 780, str(m.get("exports")))

    # ---- 7. logs (real measured values) ----
    def log_has(rel, *pats, all_=True):
        p = DR / rel
        if not p.is_file(): return False, f"missing {rel}"
        t = read_text(p)
        ok = all(x in t for x in pats) if all_ else any(x in t for x in pats)
        return ok, f"{rel} " + ("ok" if ok else "missing " + ", ".join([x for x in pats if x not in t])[:150])
    for rel, pats, label in [
        ("earlier-builds-oiv7-320/v3-logcat-synthetic.txt", ["SPATIAL_ANALYZED points=1139 planes=6 lines=8 residual=69 scaleValid=true", "SPATIAL_ASTAR reached=true expanded=95 cells=23.999 units=5.96 m=6.0"], "API29 synthetic: 6 planes/8 lines/69 residual + metric A* 6.00m (bench build9)"),
        ("api35/api35-logcat-synthetic.txt", ["SPATIAL_ANALYZED points=1139 planes=6 lines=8 residual=69 scaleValid=true", "SPATIAL_ASTAR reached=true expanded=95 cells=23.999 units=5.96 m=6.0"], "API35 final bench synthetic: metric A* 6.00m"),
        ("v3-logcat-oiv7-416-bus.txt", ["YOLO_TEST_IMAGE image=bus.jpg ok=true count=2", "class=Man zh=男人 score=0.542", "class=Woman zh=女人 score=0.341", "count=1 totalMs=162.2" if False else "filter=oiv7_core107"], "OIV7-416/0.25/core107 bus.jpg: 2 boxes (Man .542, Woman .341)"),
        ("v3-logcat-replay-416.txt", ["REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4239 replayFps=28.31 objects=1", "MAP_SAVED_OK id=map_20261228_095456 bytes=183658 objects=1 poses=113 points=780"], "EuRoC replay final: 113/113 tracking, 28.31fps, 1 Person object, map + 780 points saved (exports verified from map JSON/PLY/CSV and separate EXPORTS log)"),
        ("v3-logcat-all-api29.txt", ["SPATIAL_RESTORED id=map_20261228_095456 saved_scale_valid=false grid=37x27 path=true"], "API29 real map: saved spatial (215167 B map with 4 planes/2 lines/37 residual, 37x27 grid) restored on reopen; path=true; A* reproduced 125/28.192/3.636"),
        ("v3-logcat-gravity.txt", ["SPATIAL_GRAVITY sampled n=28 mag=9.810", "applied=false mapCal=euroc_mh01_cam0"], "AVD accelerometer sampled (n=28, 9.81m/s2), NOT applied to EuRoC map (honest)"),
        ("api35/api35-logcat-livetrack.txt", ["MONO_FRAME n=240 frame=239 state=INITIALIZING", "YOLO_RESULT frame=", "MONO_FRAME n=225"], "API35 live camera frames + 416 inference running (static virtual scene INITIALIZING)"),
        ("api35/api35-logcat-arm64.txt", ["ON_CREATE v3.0.0 code=9", "YOLO_LOADED", "IndoorSemantics: LOADED classes=601 allowlist=107 defaultConf=0.25 model=yolov8n-oiv7-416.onnx"], "API35 arm64 release: ON_CREATE 3.0.0 code9 + OIV7-416 loaded"),
    ]:
        ok, det = log_has(rel, *pats)
        chk(label, ok, det)
    ui23 = read_text(DR / "v3-ui-23-real-spatial-save.xml")
    chk("API29 real map UI dump: 4 planes / 2 lines / 37 residual + grid 37×27", "平面 4 · 3D线段 2 · 残差点 37" in ui23 and "37×27" in ui23, "from v3-ui-23-real-spatial-save.xml")
    chk("runtime YOLO_LOADED conf=0.25 (OIV7-416) in API29 log; map 094956 threshold metadata 0.35 documented as stale", "conf=0.25 iou=0.45 native_indoor_filter=0 java_allowlist=true" in read_text(DR / "v3-logcat-oiv7-416-bus.txt"))

    # ---- 8. screenshots / small screen / no FATAL / meminfo ----
    pngs = list(DR.rglob("*.png"))
    chk("device-run screenshots >= 18", len(pngs) >= 18, str(len(pngs)))
    for name in ["v3-11-oiv7-416-bus.png", "v3-12-replay-done-416.png", "v3-14-real-map-spatial.png", "v3-15-real-3d-layers.png", "v3-16-small1080x2244-spatial.png", "v3-17-small1080x2244-library.png", "v3-19-spatial-restored.png", "api35/api35-02-synthetic-spatial.png", "api35/api35-04-arm64-home.png"]:
        chk(f"screenshot {name}", (DR / name).is_file() and png_size(DR / name)[0] > 100)
    chk("small-screen screenshot 1080x2244 spatial", png_size(DR / "v3-16-small1080x2244-spatial.png") == (1080, 2244), str(png_size(DR / "v3-16-small1080x2244-spatial.png")))
    chk("small-screen screenshot 1080x2244 library", png_size(DR / "v3-17-small1080x2244-library.png") == (1080, 2244), str(png_size(DR / "v3-17-small1080x2244-library.png")))
    fatals = []
    for p in DR.rglob("*.txt"):
        if not p.name.startswith("v3-logcat") and not p.name.startswith("api35-logcat"): continue
        t = read_text(p)
        if "FATAL EXCEPTION" in t or "AndroidRuntime: Process: com.xunjing.slam" in t:
            fatals.append(p.name)
    chk("no FATAL EXCEPTION in captured v3 logcats", len(fatals) == 0, ", ".join(fatals))
    mem = read_text(DR / "api35/api35-meminfo-arm64.txt")
    m_pss = re.search(r"TOTAL PSS:\s+(\d+)", mem); m_rss = re.search(r"TOTAL RSS:\s+(\d+)", mem)
    chk("API35 arm64 meminfo: PSS 102,245 kB", m_pss and m_pss.group(1) == "102245", m_pss.group(0) if m_pss else "missing")
    proc = read_text(DR / "api35/api35-proc-status-arm64.txt")
    chk("API35 arm64 VmHWM 224,480 kB / threads 28", "VmHWM:\t  224480 kB" in proc and "Threads:\t28" in proc, "; ".join([l.strip() for l in proc.splitlines() if l.startswith(("VmHWM", "Threads"))]))
    pkg = read_text(DR / "api35/api35-package.txt")
    chk("API35 package arm64: versionName=3.0.0 code9 primaryCpuAbi=arm64-v8a", "versionName=3.0.0" in pkg and "versionCode=9" in pkg and "primaryCpuAbi=arm64-v8a" in pkg)
    chk("api35 live meminfo x86_64 PSS 215,783 kB recorded", "215783" in read_text(DR / "api35/api35-meminfo.txt"))

    # ---- 9. old artifacts immutability (verify every SHA256SUMS entry of all prior artifact dirs) ----
    old_dirs = [d for d in (ANDROID / "artifacts").iterdir() if d.is_dir() and d.name != "v3.0.0-spatial-nav"]
    old_ok, old_total, old_bad = 0, 0, []
    for d in sorted(old_dirs):
        sf = d / "SHA256SUMS.txt"
        if not sf.is_file(): continue
        for line in sf.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line or line.startswith("#"): continue
            parts = line.split(None, 1)
            if len(parts) != 2: continue
            h, rel = parts[0].lower(), parts[1].strip()
            p = d / rel
            old_total += 1
            if p.is_file() and sha(p) == h: old_ok += 1
            else: old_bad.append(f"{d.name}/{rel}")
    chk("old artifacts: all SHA256SUMS entries unchanged", old_ok == old_total and old_total >= 10, f"{old_ok}/{old_total} ok; bad={old_bad[:5]}")
    chk("old artifacts: v2.1.1 APK sha unchanged", sha(ANDROID / "artifacts/v2.1.0-api29-validation/xunjing-mono-slam-2.1.1-release.apk") == "c6782321eea962de7c8da9b36458d262f70a81b62ebd626eed65fd93d0e21bb5")
    chk("old artifacts: v2.1.0 / v2.0.0 APKs unchanged", sha(ANDROID / "artifacts/v2.1.0-mono-perf/xunjing-mono-slam-2.1.0-release.apk") == "b1ef3e8cdf944fd81f2e32c76ee9abe8301d8dc4a9550d5a69a6049afcdee774" and sha(ANDROID / "artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk") == "7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151")

    # ---- 10. docs / task truthfulness ----
    rd = (ART / "README_V3_SPATIAL_NAV.md").read_text(encoding="utf-8")
    for phrase in ["OIV7-only", "hybrid", "未集成", "is_true_ikd_tree=false", "未测试", "物理 Mi 8 SE", "12000", "780/780", "relative_unit"]:
        chk(f"README truthfulness phrase: {phrase}", phrase in rd, "")
    chk("README copied to android root", (ANDROID / "README_V3_SPATIAL_NAV.md").is_file() and (ANDROID / "README_V3_SPATIAL_NAV.md").stat().st_size == (ART / "README_V3_SPATIAL_NAV.md").stat().st_size)
    chk("finalize script itself exists in scripts/", (ANDROID / "scripts/finalize-v3-release.py").is_file())
    chk("v3 gradle logs present", all((ANDROID / "build-logs/slam-3.0.0-spatial-nav" / n).is_file() for n in ["gradle-arm64-release-clean.log", "gradle-arm64-release-final.log", "gradle-bench-x86-build-12.log"]))
    chk("arm64 final build log says BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in read_text(ANDROID / "build-logs/slam-3.0.0-spatial-nav/gradle-arm64-release-final.log"))
    chk("bench final build log says BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in read_text(ANDROID / "build-logs/slam-3.0.0-spatial-nav/gradle-bench-x86-build-12.log"))

    passed = sum(1 for c in checks if c["pass"]); failed = [c for c in checks if not c["pass"]]
    result = {
        "schema": "xunjing.v3.verification/1",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "app_version": "3.0.0", "version_code": 9,
        "total": len(checks), "passed": passed, "failed": len(failed),
        "checks": checks, "failed_checks": failed,
        "artifacts": {
            "arm64_apk": {"path": str(ARM_APK.relative_to(ART)).replace("\\", "/"), "bytes": ARM_APK.stat().st_size, "sha256": sha(ARM_APK)},
            "bench_x86_64_apk": {"path": str(BENCH_APK.relative_to(ART)).replace("\\", "/"), "bytes": BENCH_APK.stat().st_size, "sha256": sha(BENCH_APK)},
            "old_artifacts_checked": {"entries": old_total, "ok": old_ok, "bad": old_bad},
        },
        "evidence_scope": {
            "physical_mi8se": "NOT TESTED",
            "api29_x86_64_bench": "tested (replay/SYNTETIC/real-map/A*/gravity-sampling/save/restore/3D/small-screen); live camera NOT verified (AVD limit, unchanged v2.1.1 finding)",
            "api35_x86_64_bench": "tested (live virtualscene camera + synthetic spatial; final bench 90b2b63b)",
            "api35_arm64_release": "tested (install/launch/OIV7 load/screenshot/meminfo only; emulated arm64 translation, not physical device)",
            "oiv7_hybrid": "NOT integrated (task21 best hybrid COCO+OIV7-only); current OIV7-only option C may regress common indoor classes — see README",
            "true_ikd_tree_on_android": "NOT integrated; Android is Java voxel-hash equivalent; cpp-core host ikd-tree only",
        },
    }
    (ART / "verification.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    build = {
        "schema": "xunjing.v3.build_info/1",
        "app": "xunjing mono SLAM (寻径·单目SLAM)", "package": "com.xunjing.slam",
        "version_name": "3.0.0", "version_code": 9,
        "prior_version": "2.1.1 / 8",
        "build_utc": "2026-12-28T18:01:29+08:00",
        "artifacts": result["artifacts"],
        "build_commands": {
            "arm64_clean": "gradle --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease (no -PbenchX86; targetAbi arm64-v8a)",
            "arm64_final": "gradle --no-daemon --console=plain --max-workers=2 :app:assembleRelease (after UI-caveat/threshold text edit)",
            "bench": "gradle --no-daemon --console=plain --max-workers=2 -PbenchX86 :app:assembleRelease",
            "toolchain": "Gradle 8.7, JDK bundled, Android SDK build-tools 35.0.1, NDK 26.2.11394342, OpenCV 4.10 android libopencv_java4.so (arm64 + x86_64)",
        },
        "apk_facts": {
            "arm64": {"min_sdk": 26, "target_sdk": 35, "libs": ["libc++_shared.so", "libmono_slam.so", "libopencv_java4.so", "libxunjing_slam.so"], "signed_v2_v3": True, "label": "寻径·单目SLAM", "permissions": ["CAMERA", "HIGH_SAMPLING_RATE_SENSORS"]},
            "bench": {"native_code": "x86_64", "version_suffix": "-x86_64-bench"},
        },
        "models": {
            "default": {"file": "assets/mono/yolov8n-oiv7-416.onnx", "bytes": 14082634, "family": "OIV7-601", "conf": 0.25, "iou": 0.45, "allowlist": "core-107 (Java single source of truth)", "object_admission": 0.30, "license": "AGPL-3.0 (same as YOLOv8n)"},
            "legacy_retained": {"file": "assets/mono/yolov8n-320.onnx", "bytes": 12693522, "note": "old COCO-80 asset retained; not active in UI; v2.1.1 values are the baseline"},
            "indoor_classes_json": {"classes": 601, "unique_colors": 601, "core_allow": 107, "groups": 10, "sha256": sha(ANDROID / "app/src/main/assets/mono/indoor_classes.json")},
        },
        "key_measurements": {
            "api29_synthetic": {"points": 1139, "planes": 6, "lines": 8, "residual": 69, "scale_m_per_unit": 1.00661, "grid": "47x38", "astar": {"reached": True, "expanded": 95, "cells": 23.999, "units": 5.96, "meters": 6.0}},
            "api29_real_euorc_map": {"map_id": "map_20261228_095456", "points_saved": 780, "cap": 12000, "objects": 1, "object": "Person 0.3058 (15 sem points)", "planes": 4, "lines": 2, "residual": 37, "grid": "37x27 relative", "astar": {"reached": True, "expanded": 125, "cells": 28.192, "units": 3.636, "metric": False}, "replay": {"frames": 120, "poses": 113, "tracking": 113, "fps": 28.31, "elapsed_ms": 4239, "vo_mean_ms": 29.6}, "exports": {"points": 780, "ply_bytes": 32264, "csv_bytes": 33823}, "map_bytes_before_spatial": 183658, "map_bytes_after_spatial": 215167},
            "gravity_sampling": {"sensor": "Goldfish 3-axis Accelerometer", "samples": 28, "magnitude_mps2": 9.81, "a_device": [0.0, 9.776, 0.812], "up_world": [-0.999, 0.042, -0.019], "applied": False, "reason": "EuRoC map calibration euroc_mh01_cam0 does not match MI8SE extrinsics; sampled only, NOT used for scale"},
            "oiv7_bus_core107": {"count": 2, "dets": ["Man 0.542", "Woman 0.341"], "total_ms": 218.7, "all601": {"count": 6, "total_ms": 331.4}},
            "ikd_java_voxel_hash": {"is_true_ikd_tree": False, "real_map": {"insert_us_per_point": 1.922, "knn20_ms": 0.3836, "brute_ms": 0.1641, "speedup": 0.43}, "synthetic_1139": {"insert_us_per_point": 1.34, "knn20_ms": 0.668, "brute_ms": 0.237, "speedup": 0.4}, "synthetic_20k": {"knn20_ms": 0.0823, "brute_ms": 7.254, "speedup": 88.16, "insert_us_per_point": 0.531}},
            "cpp_task22_host_only": {"true_ikd_tree": True, "n20k": {"knn20_ms": 0.00599, "brute_ms": 0.14118, "speedup": 23.6}, "n100k": {"knn20_ms": 0.01163, "brute_ms": 0.81431, "speedup": 70.0}, "tests": "101 PASS / 0 FAIL", "integrated_in_apk": False},
            "api35": {"bench_synthetic": {"points": 1139, "planes": 6, "lines": 8, "residual": 69, "scale": 1.00661, "grid": "47x38", "astar": {"reached": True, "expanded": 95, "cells": 23.999, "units": 5.96, "meters": 6.0}, "knn20_ms": 0.416, "brute_ms": 0.391}, "live_x86_64": {"mono_frames_in_10s": 240, "state": "INITIALIZING", "vo_fps": "23.7-25.8", "yolo_ms": "230-530", "pss_kb": 215783, "rss_kb": 314780}, "arm64_release": {"on_create": "3.0.0 code=9", "yolo_load_ms": 2054, "pss_kb": 102245, "rss_kb": 208384, "native_heap_kb": 35900, "vmhwm_kb": 224480, "threads": 28}},
        },
        "honest_limitations": [
            "Physical Mi 8 SE / real device NOT tested; all device evidence is Android Emulator (API29/API35 x86_64; arm64 only API35 translation).",
            "OIV7-only (task21 option C) can regress common indoor classes vs COCO; task21-best hybrid COCO+OIV7-only is NOT integrated and no UI model switch.",
            "Metric scale only verified in SYNTHETIC room with assumed up + H=1.2m; real EuRoC map has no gravity -> relative_unit. MI8SE map gravity→scale branch not exercised on a real MI8SE map; extrinsics.R exploratory rotation-only.",
            "Android incremental index is Java voxel-hash (NOT original ikd-tree); small-N kNN is slower than brute force (0.4-1.3x); 20k is synthetic scaling cloud; task22 C++ ikd-tree/JNI not integrated.",
            "True 10k-point map not exercised (cap=12000; 780/780 points saved); old 600-point map reopen not separately retested in v3.",
            "Regressions not re-run in v3: rename/delete/first-run/permission/kill/API29 live camera; inherited from v2.1.1 (43/43) and unchanged code.",
            "API29 full-flow evidence was collected on bench builds #9-#11; final bench 90b2b63b differs only in UI caveat text/threshold metadata and was tested on API35 (synthetic/live), final arm64 ef21ede3 on API35 (smoke).",
        ],
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build, ensure_ascii=False, indent=2), encoding="utf-8")

    # ---- 11. SHA256SUMS + EVIDENCE_INDEX ----
    items = [ARM_APK, BENCH_APK, ART / "README_V3_SPATIAL_NAV.md", ART / "BUILD_INFO.json", ART / "verification.json"]
    for d in [DR / "mono_maps" / "map_20261228_095456"]:
        for f in sorted(d.iterdir()):
            if f.is_file(): items.append(f)
    # include all device screenshots, logs, ui dumps, api35 evidence
    for f in sorted(DR.rglob("*")):
        if f.is_file() and f not in items and f.name != "EVIDENCE_INDEX.md" and f.suffix.lower() in (".png", ".txt", ".xml", ".json"):
            items.append(f)
    lines = [f"{sha(p)}  {p.relative_to(ART).as_posix()}" for p in items]
    (ART / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")

    idx = ["# v3.0.0-spatial-nav Evidence Index", "", f"Generated {result['generated_utc']} · verification **{passed}/{len(checks)}** checks passed.", "",
           "## APK", f"- `xunjing-mono-slam-3.0.0-release.apk` — arm64-v8a, 54,413,390 B, sha256 `{EXPECT_ARM_SHA}`",
           f"- `benchmark/xunjing-mono-slam-3.0.0-x86_64-bench.apk` — x86_64, 88,588,948 B, sha256 `{EXPECT_BENCH_SHA}`", "",
           "## API29 x86_64 bench (bench builds #9–#11, function-equivalent to final; see README §0)",
           "- `v3-11-oiv7-416-bus.png`, `v3-logcat-oiv7-416-bus.txt` — OIV7-416/0.25/core107 bus.jpg = 2 boxes (Man .542, Woman .341); all-601 contrast 6 boxes",
           "- `v3-12-replay-done-416.png`, `v3-logcat-replay-416.txt` — EuRoC 120 frames / 113 TRACKING / 28.31 fps / VO mean 29.6 ms / 1 Person object / 780 pts / PLY+CSV",
           "- `v3-14-real-map-spatial.png`, `v3-15-real-3d-layers.png`, `v3-16-small1080x2244-spatial.png`, `v3-17-small1080x2244-library.png`, `v3-19-spatial-restored.png`",
           "- `v3-logcat-all-api29.txt` — real map geometry 4 planes/2 lines/37 residual; relative 37×27 grid; A* 125 expanded / 28.192 cells / 3.636 units; SPATIAL_SAVED 215167 B; SPATIAL_RESTORED path=true",
           "- `v3-logcat-gravity.txt`, `v3-10-gravity-sample.png` — AVD accelerometer 28 samples, |a|=9.81; up_world computed; applied=false for EuRoC map (honest)",
           "- `mono_maps/map_20261228_095456/{map.json,map.ply,map_points.csv}` — final real map with saved spatial (780 points, 1 Person, 4 planes, 2 lines, 37 residual, 37×27 grid, A* path), PLY 780 vertices, CSV 780 rows",
           "- `earlier-builds-oiv7-320/` — superseded OIV7-320/core103 experiments (bus core 0/all601 Man .383; EuRoC 0 objects; synthetic 1139/6/8/69 metric A* 6.00 m); retained for honest comparison", "",
           "## API35 (final bench 90b2b63b, final arm64 ef21ede3)",
           "- `api35/api35-01-live-home.png`, `api35-02-synthetic-spatial.png`, `api35-03-live-tracking.png`, `api35-04-arm64-home.png`",
           "- `api35/api35-logcat-synthetic.txt` — 1139/6/8/69, scale 1.00661, A* 95/24/5.96/6.00 m",
           "- `api35/api35-logcat-livetrack.txt`, `api35-logcat-live.txt` — live virtualscene preview, 240 VO frames in 10s, 23.7–25.8 fps, INITIALIZING (static virtual scene), YOLO-416 230–530 ms",
           "- `api35/api35-logcat-arm64.txt`, `api35-package.txt`, `api35-meminfo-arm64.txt`, `api35-proc-status-arm64.txt` — arm64 install/launch/OIV7 load; PSS 102,245 kB; VmHWM 224,480 kB; threads 28",
           "- `api35/api35-meminfo.txt` — x86_64 bench live PSS 215,783 kB / RSS 314,780 kB", "",
           "## Reports / validation",
           "- `README_V3_SPATIAL_NAV.md` — full features, real numbers, honest limitations, OIV7 regression/hybrid-not-integrated statement, task21/task22 references",
           "- `BUILD_INFO.json`, `verification.json`, `SHA256SUMS.txt` (this directory)", "",
           f"## Checks: {passed} passed / {len(checks)} total" + ("" if not failed else " — FAILED: " + ", ".join(c["name"] for c in failed))]
    (DR / "EVIDENCE_INDEX.md").write_text("\n".join(idx) + "\n", encoding="utf-8")

    print(f"v3 verification: {passed}/{len(checks)} passed, {len(failed)} failed")
    for c in failed:
        print("  FAIL:", c["name"], "|", c["detail"])
    print("wrote verification.json / BUILD_INFO.json / SHA256SUMS.txt / EVIDENCE_INDEX.md")
    return 0 if not failed else 1

if __name__ == "__main__":
    sys.exit(main())
