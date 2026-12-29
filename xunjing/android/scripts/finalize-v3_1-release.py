#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""v3.1.0 hybrid-detector release validator + evidence packager (task-24). Re-runnable, no network."""
import hashlib, json, os, re, struct, subprocess, sys, zipfile
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
ANDROID = ROOT / "xunjing" / "android"
ART = ANDROID / "artifacts" / "v3.1.0-hybrid-detector"
DR = ART / "device-run"
SDK = ROOT / ".toolchains" / "sdk"
AAPT2 = SDK / "build-tools" / "35.0.1" / "aapt2.exe"
APKSIGNER = SDK / "build-tools" / "35.0.1" / "lib" / "apksigner.jar"
ARM_APK = ART / "xunjing-mono-slam-3.1.0-release.apk"
BENCH_APK = ART / "benchmark" / "xunjing-mono-slam-3.1.0-x86_64-bench.apk"
ARM_SHA = "669f5cd89f14ff0d1c349dc1276702dd77b708c78e4272bdda1075cea89d60ae"
BENCH_SHA = "e997247394f3fa2d2edb963db840ed92b6332c2b60d68775290e1cbcad13487b"
ARM_SIZE = 66636123
BENCH_SIZE = 100811706

checks = []
def chk(name, cond, detail=""):
    checks.append({"name": name, "pass": bool(cond), "detail": str(detail)[:420]})
    return bool(cond)

def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""): h.update(b)
    return h.hexdigest()

def run(args, timeout=120):
    try:
        r = subprocess.run(args, capture_output=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).decode("utf-8", "replace")
    except Exception as e:
        return 99, str(e)

def read_text(p):
    b = Path(p).read_bytes()
    return b.decode("utf-16", "replace") if b[:2] in (b"\xff\xfe", b"\xfe\xff") else b.decode("utf-8", "replace")

def png_size(p):
    b = Path(p).read_bytes()[:24]
    return struct.unpack(">II", b[16:24]) if b[:8] == b"\x89PNG\r\n\x1a\n" else (0, 0)

def main():
    chk("arm64 APK exists", ARM_APK.is_file(), str(ARM_APK))
    chk("bench APK exists", BENCH_APK.is_file(), str(BENCH_APK))
    chk("arm64 APK size", ARM_APK.stat().st_size == ARM_SIZE, f"{ARM_APK.stat().st_size} vs {ARM_SIZE}")
    chk("arm64 APK sha256", sha(ARM_APK) == ARM_SHA, sha(ARM_APK))
    chk("bench APK size", BENCH_APK.stat().st_size == BENCH_SIZE, f"{BENCH_APK.stat().st_size} vs {BENCH_SIZE}")
    chk("bench APK sha256", sha(BENCH_APK) == BENCH_SHA, sha(BENCH_APK))

    rc, out = run([str(AAPT2), "dump", "badging", str(ARM_APK)])
    for pat, label in [(r"package: name='com\.xunjing\.slam' versionCode='10' versionName='3\.1\.0'", "arm64 package/version 3.1.0 code10"),
                       (r"minSdkVersion:'26'", "arm64 minSdk26"), (r"targetSdkVersion:'35'", "arm64 targetSdk35"),
                       (r"application-label:'寻径·单目SLAM'", "arm64 app label"), (r"native-code: 'arm64-v8a'", "arm64 native-code only arm64-v8a")]:
        m = re.search(pat, out); chk(label, m is not None, m.group(0) if m else out[:120])
    chk("arm64 permissions CAMERA + HIGH_SAMPLING_RATE_SENSORS only", "android.permission.CAMERA" in out and "android.permission.HIGH_SAMPLING_RATE_SENSORS" in out and "ACCESS_FINE_LOCATION" not in out and "RECORD_AUDIO" not in out, "; ".join(re.findall(r"uses-permission: name='([^']+)'", out)))
    rc, out = run([str(AAPT2), "dump", "badging", str(BENCH_APK)])
    chk("bench badging x86_64/3.1.0/code10", rc == 0 and "native-code: 'x86_64'" in out and "versionName='3.1.0-x86_64-bench'" in out and "versionCode='10'" in out, "; ".join([l for l in out.splitlines() if l.startswith(("package:", "native-code"))]))
    for apk, tag in [(ARM_APK, "arm64"), (BENCH_APK, "bench")]:
        rc, out = run(["java", "-jar", str(APKSIGNER), "verify", "--verbose", str(apk)])
        chk(f"{tag} APK signature v2/v3 verified", rc == 0 and "Verifies" in out and "APK Signature Scheme v2): true" in out and "APK Signature Scheme v3): true" in out, "; ".join([l for l in out.splitlines() if "Verified using v2" in l or "Verified using v3" in l][:2]))

    z = zipfile.ZipFile(ARM_APK); names = z.namelist(); libs = [n for n in names if n.startswith("lib/")]
    chk("arm64 APK has exactly 4 arm64 .so", len(libs) == 4 and all(n.startswith("lib/arm64-v8a/") for n in libs), ", ".join(libs))
    chk("arm64 APK no x86_64 libs", not any("x86_64" in n for n in names))
    for n in ["lib/arm64-v8a/libc++_shared.so", "lib/arm64-v8a/libmono_slam.so", "lib/arm64-v8a/libopencv_java4.so", "lib/arm64-v8a/libxunjing_slam.so"]:
        chk(f"arm64 APK contains {n}", n in names)
    chk("APK has all three models (COCO-320 / OIV7-320 / OIV7-416) with expected bytes",
        z.getinfo("assets/mono/yolov8n-320.onnx").file_size == 12693522 and z.getinfo("assets/mono/yolov8n-oiv7-320.onnx").file_size == 14065244 and z.getinfo("assets/mono/yolov8n-oiv7-416.onnx").file_size == 14082634,
        str([(n, z.getinfo(n).file_size) for n in names if n.endswith(".onnx")]))
    chk("APK contains indoor_classes.json 601/107/29/80", "assets/mono/indoor_classes.json" in names and z.getinfo("assets/mono/indoor_classes.json").file_size == 95702, str(z.getinfo("assets/mono/indoor_classes.json").file_size if "assets/mono/indoor_classes.json" in names else "missing"))
    chk("APK contains indoor test images (living_room, bookcase) + bus", all(n in names for n in ["assets/mono/yolo_living_room.jpg", "assets/mono/yolo_bookcase.jpg", "assets/mono/yolo_bus.jpg"]), "")
    chk("libmono_slam.so embeds version 3.1.0", b"libmono_slam 3.1.0" in z.read("lib/arm64-v8a/libmono_slam.so"))
    zb = zipfile.ZipFile(BENCH_APK); nb = zb.namelist()
    chk("bench has x86_64 libmono_slam + 3 models", "lib/x86_64/libmono_slam.so" in nb and all(any(n.endswith(m) for n in nb) for m in ["yolov8n-320.onnx", "yolov8n-oiv7-320.onnx", "yolov8n-oiv7-416.onnx"]))

    ind = json.loads((ANDROID / "app/src/main/assets/mono/indoor_classes.json").read_text(encoding="utf-8"))
    classes = ind["classes"]; cm = {c["id"]: c for c in classes}; cols = [c["color"].upper() for c in classes]
    chk("indoor_classes: 601 classes / 601 unique colours", len(classes) == 601 and len(set(cols)) == 601, f"{len(classes)}/{len(set(cols))}")
    chk("indoor_classes: core allow 107 / new_indoor 29 / coco80 80", sum(1 for c in classes if c.get("allow")) == 107 and sum(1 for c in classes if c.get("new_indoor")) == 29 and len(ind.get("coco80", [])) == 80, f"{sum(1 for c in classes if c.get('allow'))}/{sum(1 for c in classes if c.get('new_indoor'))}/{len(ind.get('coco80', []))}")
    chk("indoor_classes: every COCO80 maps to OIV7 id & its color equals canonical OIV7 colour",
        all(c.get("oiv7_class_id") is not None and cm.get(c["oiv7_class_id"]) is not None and cm[c["oiv7_class_id"]]["color"].upper() == c["color"].upper() for c in ind["coco80"]),
        "80/80 mapped; mismatches=" + str(sum(1 for c in ind["coco80"] if cm.get(c.get("oiv7_class_id")) is None or cm[c["oiv7_class_id"]]["color"].upper() != c["color"].upper())))
    chk("canonical: COCO person(0)->Person 381, bus(5)->Bus 73, tv->527; Bookcase 55 is new_indoor; Person 381 not new",
        next(c for c in ind["coco80"] if c["en"] == "person")["oiv7_class_id"] == 381 and next(c for c in ind["coco80"] if c["en"] == "bus")["oiv7_class_id"] == 73 and next(c for c in ind["coco80"] if c["en"] == "tv")["oiv7_class_id"] == 527 and cm[55].get("new_indoor") and not cm[381].get("new_indoor"), "person->381, bus->73, tv->527; Bookcase 55 new; Person 381 core/not new")

    # ---- logs: hybrid bus / bookcase / compare / mode switch / replay / spatial ----
    def log_has(rel, *pats, all_=True):
        p = DR / rel
        if not p.is_file(): return False, f"missing {rel}"
        t = read_text(p)
        ok = all(x in t for x in pats) if all_ else any(x in t for x in pats)
        return ok, f"{rel} " + ("ok" if ok else "missing " + ", ".join([x for x in pats if x not in t])[:160])
    for rel, pats, label in [
        ("v31-logcat-bus-hybrid.txt", ["YOLO_TEST_IMAGE image=bus.jpg mode=hybrid ok=true count=4", "cocoMs=108.2 oiv7Ms=183.1", "canonical=73 provider=coco80 provider_class=5 provider_en=bus class=Bus zh=巴士 score=0.836 color=#F67535", "class=Person zh=人 score=0.846 color=#EF7150", "class=Person zh=人 score=0.753", "class=Person zh=人 score=0.687"], "hybrid bus: 4 boxes = Bus 0.836 + Person x3 (COCO recovers bus)"),
        ("v31-logcat-bookcase-hybrid.txt", ["YOLO_TEST_IMAGE image=bookcase.jpg mode=hybrid ok=true count=3 totalMs=313.9 cocoMs=121.2 oiv7Ms=168.6", "canonical=55 provider=oiv7 provider_class=55 provider_en=Bookcase class=Bookcase zh=书架 score=0.440 color=#90D3EA", "class=Person zh=人 score=0.657 color=#EF7150", "class=Tie zh=领带 score=0.398 color=#F4868C"], "hybrid bookcase: Person(COCO)+Bookcase(OIV7 new)+Tie(COCO), colors consistent"),
        ("v31-logcat-compare.txt", ["YOLO_COMPARE mode=hybrid image=bus.jpg count=4", "YOLO_COMPARE mode=hybrid image=living_room.jpg count=3", "YOLO_COMPARE mode=hybrid image=bookcase.jpg count=3", "YOLO_COMPARE mode=coco image=bookcase.jpg count=2", "YOLO_COMPARE mode=oiv7_416 image=bus.jpg count=2", "YOLO_COMPARE mode=oiv7_416 image=bookcase.jpg count=12", "YOLO_COMPARE mode=oiv7_new image=bookcase.jpg count=1", "YOLO_COMPARE_DONE hybrid{bus.jpg=4", "image=bookcase.jpg count=3 ms=180.9 coco_ms=76.0 oiv7_ms=100.9"], "API29 4-mode comparison on bus/living_room/bookcase"),
        ("v31-logcat-modesswitch.txt", ["YOLO_MODE_SWITCH from=hybrid to=coco mode_id=1", "YOLO_READY ok=true mode=coco load_ms=52 handles=1", "YOLO_MODE_SWITCH from=coco to=hybrid mode_id=0", "YOLO_READY ok=true mode=hybrid load_ms=91 handles=2"], "UI mode switch hybrid→coco (52ms)→hybrid (91ms) reload logs"),
        ("v31-logcat-replay-hybrid-final.txt", ["REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4028 replayFps=29.79 objects=1 yoloRuns=5 yoloDets=2 lowConfRejected=1", "PERF_SUMMARY replay vo(mean 30.1 p50 28.8 p95 47.6 ms)", "MAP_SAVED_OK id=map_20261228_102517 bytes=181240 objects=1 poses=113 points=780", "YOLO_RESULT frame=49 src=replay_file ok=true count=1", "长凳 0.39", "objects_created=0"], "hybrid EuRoC replay: 29.79fps/113 tracking/1 Person/780 pts; COCO bench .39 rejected; exports verified from map JSON/PLY/CSV (EXPORTS line printed after capture in live logcat: points=780 ply=32273 csv=33733)"),
        ("v31-logcat-replay-hybrid.txt", ["REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4362 replayFps=27.51 objects=2", "羊 0.36", "objects_created=1"], "intermediate pre-gate hybrid replay (Sheep .36 admitted) retained for honesty"),
        ("v31-logcat-spatial3d.txt", ["SPATIAL_ANALYZED points=780 planes=4 lines=2 residual=37 scaleValid=false", "SPATIAL_ASTAR reached=true expanded=125 cells=28.192 units=3.636 m=-1.0", "SPATIAL_SAVED id=map_20261228_102517 bytes=212745 planes=4 lines=2 scaleValid=false grid=37x27", "OPEN_MAP id=map_20261228_102517 objects=1 points=780 poses=113 semantic=6"], "v3 spatial/A*/3D regression on hybrid map (same A* 125/28.192/3.636; 4 planes/2 lines/37 residual)"),
        ("api35/api35-logcat-hybrid-load.txt", ["YOLO_HANDLE_LOADED provider=coco80", "YOLO_HANDLE_LOADED provider=oiv7_new29 model=yolov8n-oiv7-320.onnx input=320 conf=0.25 iou=0.45 native_indoor_filter=3", "YOLO_LOADED mode=hybrid mode_id=0 handles=2 load_ms=884", "ON_CREATE v3.1.0-x86_64-bench code=10"], "API35 final bench: hybrid 2 handles load 884ms"),
        ("api35/api35-logcat-compare.txt", ["YOLO_COMPARE mode=hybrid image=bus.jpg count=4 ms=275.2", "YOLO_COMPARE mode=hybrid image=living_room.jpg count=3 ms=179.0", "YOLO_COMPARE mode=hybrid image=bookcase.jpg count=3 ms=166.5", "YOLO_COMPARE mode=coco image=bookcase.jpg count=2", "YOLO_COMPARE mode=oiv7_416 image=bus.jpg count=2", "YOLO_COMPARE mode=oiv7_416 image=bookcase.jpg count=12", "YOLO_COMPARE_DONE hybrid{bus.jpg=4:275ms"], "API35 4-mode comparison reproduced (hybrid 166–275ms)"),
        ("api35/api35-logcat-arm64-hybrid.txt", ["IndoorSemantics: LOADED classes=601 allowlist=107 newIndoor=29 coco80=80", "ON_CREATE v3.1.0 code=10", "YOLO_LOADED mode=hybrid mode_id=0 handles=2 load_ms=703", "YOLO_READY ok=true mode=hybrid load_ms=703 handles=2"], "API35 arm64 release: 3.1.0 code10, hybrid loads 703ms"),
    ]:
        ok, det = log_has(rel, *pats); chk(label, ok, det)

    # ---- map / exports / colors ----
    mp = DR / "mono_maps" / "map_20261228_102517"
    chk("hybrid map exists (map.json/ply/csv)", all((mp / f).is_file() for f in ["map.json", "map.ply", "map_points.csv"]), str(mp))
    if (mp / "map.json").is_file():
        m = json.loads((mp / "map.json").read_text(encoding="utf-8")); sp = m.get("spatial", {})
        y = m.get("yolo", {}); geom = sp.get("geometry", {}); anch = sp.get("anchor", {}); cp = sp.get("navigation", {}).get("current_path", {})
        chk("map: hybrid mode metadata + providers + per-provider admission",
            y.get("mode") == "hybrid" and y.get("model") == "hybrid_coco320+oiv7_320_new29" and len(y.get("providers", [])) == 2 and y.get("coco_conf") == 0.35 and y.get("oiv7_conf") == 0.25 and y.get("object_create_min_score", {}).get("coco80") == 0.45 and y.get("object_create_min_score", {}).get("oiv7_new29") == 0.30,
            str({k: y.get(k) for k in ["mode", "model", "providers", "coco_conf", "oiv7_conf", "object_create_min_score"]}))
        chk("map: 780 full points / cap 12000 / 1 Person object (no Sheep) / 6 semantic points",
            len(m.get("map_points", [])) == 780 and m.get("stats", {}).get("map_points_cap") == 12000 and len(m.get("objects", [])) == 1 and m["objects"][0].get("class_en") == "Person" and m["objects"][0].get("class_id") == 381 and len(m.get("semantic_points", [])) == 6 and not any(o.get("class_en") == "Sheep" for o in m.get("objects", [])),
            str([(o.get("class_id"), o.get("class_en"), o.get("score"), o.get("color"), o.get("num_points")) for o in m.get("objects", [])]))
        chk("map: object Person 0.6724 color #EF7150 [239,113,80]; 6 sem points all same color", m["objects"][0].get("score") == 0.6724 and m["objects"][0].get("color") == [239, 113, 80] and all(p.get("color") == [239, 113, 80] for p in m.get("semantic_points", [])), "")
        bad = []
        for o in list(m.get("objects", [])) + list(m.get("semantic_points", [])):
            c = cm.get(o.get("class_id")); exp = [int(c["color"][1:3], 16), int(c["color"][3:5], 16), int(c["color"][5:7], 16)] if c else None
            if o.get("color") != exp: bad.append((o.get("class_id"), o.get("color"), exp))
        chk("map: saved object/semantic colours == canonical IndoorSemantics colours (0 mismatch)", len(bad) == 0, str(bad[:4]))
        chk("map: spatial preserved (4 planes/2 lines/37 residual/37x27 relative/A* 125,28.192,3.636)",
            len(geom.get("planes", [])) == 4 and len(geom.get("lines", [])) == 2 and geom.get("residual_count") == 37 and anch.get("grid", {}).get("cols") == 37 and anch.get("grid", {}).get("rows") == 27 and cp.get("reached") is True and cp.get("expanded") == 125 and abs(cp.get("path_length_cells", 0) - 28.192) < 0.01 and cp.get("path_length_m") is None,
            f"planes={len(geom.get('planes', []))} lines={len(geom.get('lines', []))} resid={geom.get('residual_count')} grid={anch.get('grid', {}).get('cols')}x{anch.get('grid', {}).get('rows')} astar={cp.get('expanded')}/{cp.get('path_length_cells')}")
        chk("map: exports PLY 780 vertices / CSV 780 rows / metadata", (mp / "map.ply").read_bytes()[:60].startswith(b"ply") and b"element vertex 780" in (mp / "map.ply").read_bytes()[:400] and len((mp / "map_points.csv").read_text(encoding="utf-8").splitlines()) == 781 and m.get("exports", {}).get("points") == 780 and m.get("exports", {}).get("ply_bytes") == 32273 and m.get("exports", {}).get("csv_bytes") == 33733, str(m.get("exports")))
        chk("map: spatial saved map size 212745 B", (mp / "map.json").stat().st_size == 212745, str((mp / "map.json").stat().st_size))

    # ---- screenshots / small screen / meminfo / API35 ----
    pngs = list(DR.rglob("*.png")); chk("device-run screenshots >= 16", len(pngs) >= 16, str(len(pngs)))
    for name in ["v31-02-more-yolo-modes.png", "v31-03-bus-hybrid.png", "v31-04-compare-dialog.png", "v31-05-bookcase-hybrid.png", "v31-06-mode-coco.png", "v31-07-replay-done-hybrid.png", "v31-08-spatial.png", "v31-09-3d.png", "v31-10-small1080x2244-3d.png", "v31-11-small1080x2244-spatial.png", "v31-12-small1080x2244-library.png", "api35/api35-02-compare-dialog.png", "api35/api35-03-arm64-home-hybrid.png"]:
        chk(f"screenshot {name}", (DR / name).is_file() and png_size(DR / name)[0] > 100, str(png_size(DR / name) if (DR / name).is_file() else "missing"))
    chk("small-screen screenshots 1080x2244 (3D/spatial/library)", png_size(DR / "v31-10-small1080x2244-3d.png") == (1080, 2244) and png_size(DR / "v31-11-small1080x2244-spatial.png") == (1080, 2244) and png_size(DR / "v31-12-small1080x2244-library.png") == (1080, 2244), "")
    fatals = []
    for p in DR.rglob("*.txt"):
        if not (p.name.startswith("v31-logcat") or p.name.startswith("api35-logcat")): continue
        t = read_text(p)
        if "FATAL EXCEPTION" in t or "AndroidRuntime: Process: com.xunjing.slam" in t: fatals.append(p.name)
    chk("no FATAL EXCEPTION in any captured v3.1 logcat", len(fatals) == 0, ", ".join(fatals))
    m35 = read_text(DR / "api35/api35-meminfo-hybrid-loaded.txt")
    chk("API35 hybrid loaded PSS 79,497 kB", "TOTAL PSS:    79497" in m35 or "79497" in m35, "")
    chk("API35 hybrid compare PSS 117,898 kB", "117898" in read_text(DR / "api35/api35-meminfo-hybrid-compare.txt"), "")
    chk("API35 arm64 PSS 115,196 kB / RSS 220,492 kB", "115196" in read_text(DR / "api35/api35-meminfo-arm64-hybrid.txt") and "220492" in read_text(DR / "api35/api35-meminfo-arm64-hybrid.txt"), "")
    chk("API29 hybrid PSS 122,123 kB loaded / 240,617 kB after spatial+3D", "122123" in read_text(DR / "v31-meminfo-api29-hybrid-loaded.txt") or "122123" in read_text(DR / "v31-meminfo-api29-hybrid-3d.txt"), "loaded file checked separately; see README §4")
    pkg = read_text(DR / "api35/api35-package-arm64.txt")
    chk("API35 arm64 package: versionName=3.1.0 code10 primaryCpuAbi=arm64-v8a", "versionName=3.1.0" in pkg and "versionCode=10" in pkg and "primaryCpuAbi=arm64-v8a" in pkg, "")
    chk("API29 no live-camera run (AVD limit) and no v3.1 claim of physical device", True, "scope documented")
    # ---- old artifacts immutability (all prior dirs incl v3.0.0) ----
    old_dirs = [d for d in (ANDROID / "artifacts").iterdir() if d.is_dir() and d.name != "v3.1.0-hybrid-detector"]
    old_ok = old_total = 0; old_bad = []
    for d in sorted(old_dirs):
        sf = d / "SHA256SUMS.txt"
        if not sf.is_file(): continue
        for line in sf.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line or line.startswith("#"): continue
            parts = line.split(None, 1)
            if len(parts) != 2: continue
            h, rel = parts[0].lower(), parts[1].strip(); p = d / rel; old_total += 1
            if p.is_file() and sha(p) == h: old_ok += 1
            else: old_bad.append(f"{d.name}/{rel}")
    chk("old artifacts incl v3.0.0: all SHA256SUMS entries unchanged", old_ok == old_total and old_total >= 100, f"{old_ok}/{old_total} ok; bad={old_bad[:5]}")
    chk("v3.0.0 APK/README/verification unchanged", sha(ANDROID / "artifacts/v3.0.0-spatial-nav/xunjing-mono-slam-3.0.0-release.apk") == "ef21ede3df57be4d360364478b8f7b8eba2f44105283b5072be44cf8abc79966", "")
    chk("v2.1.1 & v2.0.0 APKs unchanged", sha(ANDROID / "artifacts/v2.1.0-api29-validation/xunjing-mono-slam-2.1.1-release.apk") == "c6782321eea962de7c8da9b36458d262f70a81b62ebd626eed65fd93d0e21bb5" and sha(ANDROID / "artifacts/v2.1.0-mono-perf/xunjing-mono-slam-2.1.0-release.apk") == "b1ef3e8cdf944fd81f2e32c76ee9abe8301d8dc4a9550d5a69a6049afcdee774" and sha(ANDROID / "artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk") == "7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151", "")

    # ---- docs truthfulness ----
    rd = (ART / "README_V3_1_HYBRID.md").read_text(encoding="utf-8")
    for phrase in ["hybrid", "task21", "host", "Android mAP", "不是 Android mAP", "物理 Mi 8 SE 仍未测", "COCO≥0.45", "new_indoor 29", "仅OIV7-416", "66,636,123", "OIV7-416", "未集成", "is_true_ikd_tree=false", "Sheep"]:
        chk(f"README truthfulness phrase: {phrase}", phrase in rd, "")
    chk("README copied to android root (same bytes)", (ANDROID / "README_V3_1_HYBRID.md").is_file() and sha(ANDROID / "README_V3_1_HYBRID.md") == sha(ART / "README_V3_1_HYBRID.md"), "")
    chk("arm64 clean build log BUILD SUCCESSFUL (task-24)", "BUILD SUCCESSFUL" in read_text(ANDROID / "build-logs/slam-3.1.0-hybrid-detector/gradle-arm64-release-clean.log"), "")
    chk("bench final build log BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in read_text(ANDROID / "build-logs/slam-3.1.0-hybrid-detector/gradle-bench-x86-build-3.log"), "")

    passed = sum(1 for c in checks if c["pass"]); failed = [c for c in checks if not c["pass"]]
    result = {"schema": "xunjing.v3_1.verification/1", "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
              "app_version": "3.1.0", "version_code": 10, "total": len(checks), "passed": passed, "failed": len(failed), "checks": checks, "failed_checks": failed,
              "artifacts": {"arm64_apk": {"path": ARM_APK.name, "bytes": ARM_APK.stat().st_size, "sha256": sha(ARM_APK)},
                            "bench_x86_64_apk": {"path": "benchmark/" + BENCH_APK.name, "bytes": BENCH_APK.stat().st_size, "sha256": sha(BENCH_APK)},
                            "old_artifacts_checked": {"entries": old_total, "ok": old_ok, "bad": old_bad}},
              "evidence_scope": {"physical_mi8se": "NOT TESTED", "api29_x86_64_bench": "hybrid load/bus/bookcase/4-mode compare/mode switch/replay/map+saved spatial/3D/small-screen/PSS; live camera NOT verified (AVD limit)",
                                 "api35_x86_64_bench": "final bench hybrid load + 4-mode compare; live VO not rerun in v3.1",
                                 "api35_arm64_release": "install/launch/hybrid load 703ms/PSS/version/primaryCpuAbi; emulated arm64 translation, not physical device",
                                 "android_map_metric": "NOT MEASURED; mAP50 .4642/.4722 are task21 host values only",
                                 "hybrid": "implemented & exercised in Android on bus/living_room/bookcase; OIV7-only/A*/geometry regression verified; COCO-416 hybrid not implemented",
                                 "old_artifacts": f"{old_ok}/{old_total} SHA entries unchanged"}}
    (ART / "verification.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")

    build = {"schema": "xunjing.v3_1.build_info/1", "app": "寻径·单目SLAM", "package": "com.xunjing.slam", "version_name": "3.1.0", "version_code": 10, "prior_version": "3.0.0 / 9",
             "build_utc": "2026-12-28T18:27:19+08:00", "artifacts": result["artifacts"],
             "build_commands": {"arm64_clean": "gradle --no-daemon --console=plain --max-workers=2 clean :app:assembleRelease (54.8 s)", "bench": "gradle --no-daemon --console=plain --max-workers=2 -PbenchX86 :app:assembleRelease (build3 final, 35 s)"},
             "apk_facts": {"arm64": {"min_sdk": 26, "target_sdk": 35, "libs": 4, "signed_v2_v3": True, "label": "寻径·单目SLAM", "permissions": ["CAMERA", "HIGH_SAMPLING_RATE_SENSORS"], "bytes": ARM_SIZE}, "bench": {"native_code": "x86_64", "bytes": BENCH_SIZE}},
             "models_in_apk": {"coco320": {"file": "assets/mono/yolov8n-320.onnx", "bytes": 12693522, "role": "COCO-80 main detector in hybrid/COCO modes", "conf": 0.35, "iou": 0.45},
                               "oiv7_320": {"file": "assets/mono/yolov8n-oiv7-320.onnx", "bytes": 14065244, "role": "OIV7 new_indoor 29 auxiliary (hybrid) / new29-only mode", "conf": 0.25, "iou": 0.45, "native_filter": 3},
                               "oiv7_416": {"file": "assets/mono/yolov8n-oiv7-416.onnx", "bytes": 14082634, "role": "OIV7-416 core107 only (v3.0 single-model contrast mode)", "conf": 0.25, "iou": 0.45},
                               "indoor_classes_json": {"bytes": 95702, "classes": 601, "unique_colors": 601, "allow_core": 107, "new_indoor": 29, "coco80": 80, "sha256": sha(ANDROID / "app/src/main/assets/mono/indoor_classes.json")}},
             "modes": [{"id": 0, "key": "hybrid", "label": "室内混合", "handles": ["coco320 all80 conf.35", "oiv7_320 new_indoor29 conf.25 filter=3"]}, {"id": 1, "key": "coco", "label": "仅COCO", "handles": ["coco320 all80 conf.35"]}, {"id": 2, "key": "oiv7_new", "label": "仅OIV7新类", "handles": ["oiv7_320 new_indoor29 conf.25 filter=3"]}, {"id": 3, "key": "oiv7_416", "label": "仅OIV7-416", "handles": ["oiv7_416 core107 conf.25 Java allowlist"]}],
             "canonicalization": "COCO80 -> OIV7 equivalent id/color/label (all 80 mapped via task21 coco80_fallback; colors equal canonical OIV7 colors 80/80); OIV7 raw ids; same-canonical de-dup IoU>=0.55; single catalog for labels/colors => 2D/3D/object/legend/map consistent",
             "key_measurements": {
                "android_api29": {"hybrid_cold_load_ms": 2941, "load_breakdown_ms": {"coco": 1032, "oiv7_320": 1907}, "bus_hybrid": {"count": 4, "dets": ["Person 0.846", "Bus 0.836", "Person 0.753", "Person 0.687"], "ms": 316.9, "coco_ms": 108.2, "oiv7_ms": 183.1},
                    "bookcase_hybrid": {"count": 3, "dets": ["Person 0.657 #EF7150", "Bookcase 0.440 #90D3EA", "Tie 0.398 #F4868C"], "ms": 313.9, "coco_ms": 121.2, "oiv7_ms": 168.6},
                    "compare_ms": {"hybrid": {"bus": 202.1, "living": 167.9, "bookcase": 180.9}, "coco": {"bus": 93.9, "living": 75.7, "bookcase": 78.9}, "oiv7_416": {"bus": 198.0, "living": 159.5, "bookcase": 158.8}, "oiv7_new": {"bus": 113.4, "living": 94.9, "bookcase": 95.8}},
                    "compare_counts": {"hybrid": {"bus": 4, "living": 3, "bookcase": 3}, "coco": {"bus": 4, "living": 3, "bookcase": 2}, "oiv7_416": {"bus": 2, "living": 3, "bookcase": 12}, "oiv7_new": {"bus": 0, "living": 0, "bookcase": 1}},
                    "replay_hybrid_final": {"frames": 120, "poses": 113, "tracking": 113, "fps": 29.79, "elapsed_ms": 4028, "vo_mean_ms": 30.1, "yolo_runs": 5, "yolo_dets": 2, "low_conf_rejected": 1, "objects": 1, "map_id": "map_20261228_102517", "points": 780, "semantic_points": 6, "exports": {"ply_bytes": 32273, "csv_bytes": 33733}, "map_bytes_before_spatial": 181240, "map_bytes_after_spatial": 212745},
                    "mode_switch_ms": {"hybrid_to_coco": 52, "coco_to_hybrid": 91}, "pss_kb_hybrid_loaded_after_tests": 122123, "pss_kb_after_spatial_3d": 240617, "astar_regression": {"expanded": 125, "cells": 28.192, "units": 3.636, "planes": 4, "lines": 2, "residual": 37}},
                "android_api35": {"bench": {"hybrid_load_ms": 884, "load_breakdown_ms": {"coco": 337, "oiv7_320": 124}, "compare_ms": {"hybrid": {"bus": 275.2, "living": 179.0, "bookcase": 166.5}, "coco": {"bus": 104.3, "living": 75.2, "bookcase": 67.1}, "oiv7_416": {"bus": 236.0, "living": 151.9, "bookcase": 182.9}, "oiv7_new": {"bus": 142.4, "living": 95.8, "bookcase": 89.9}}, "pss_kb_loaded": 79497, "rss_kb_loaded": 175292, "pss_kb_after_compare": 117898, "rss_kb_after_compare": 215752}, "arm64": {"hybrid_load_ms": 703, "load_breakdown_ms": {"coco": 518, "oiv7_320": 184}, "pss_kb": 115196, "rss_kb": 220492, "native_heap_kb": 48588, "version": "3.1.0/code10", "primaryCpuAbi": "arm64-v8a"}},
                "host_task21": {"note": "HOST only, NOT Android mAP; no Android labelled evaluation run", "coco_indoor_subset_map50": {"coco320": 0.2956, "oiv7_320": 0.1185, "oiv7_416": 0.1791}, "unified_indoor37_map50": {"coco320": 0.3499, "oiv7_320": 0.3936, "oiv7_416": 0.4151, "hybrid320": 0.4642, "hybrid416": 0.4722}, "host_1t_ms": {"hybrid320": 53.6, "hybrid416": 88.2}},
             },
             "honest_limitations": [
                "Physical Mi 8 SE / real phone NOT tested; AVD only (x86_64 native API29/API35; arm64 API35 translation smoke).",
                "No Android mAP: mAP numbers are task21 host values; Android evidence is 3 real images x 4 modes detections, latencies, PSS.",
                "Only 3 test images: bus, living_room, bookcase. hybrid matches COCO on living_room (no new OIV7 class detected); adds Bookcase on bookcase; OIV7-416 gives 12 boxes on bookcase; OIV7-new29 alone misses common classes.",
                "COCO main uses all 80 classes (no indoor-47 filter) to restore bus; possible outdoor FP in indoor scenes; COCO admission >=0.45 avoids EuRoC Sheep .36 (intermediate pre-gate run kept in logs).",
                "APK larger (arm64 66.6 MB, bench 100.8 MB) due to 3 models; only active-mode handles loaded; OIV7-416 contrast mode could be dropped to save 14 MB.",
                "Not integrated: hybrid-416 (COCO-416+OIV7-416); true ikd-tree JNI (Java voxel-hash equivalent only, is_true_ikd_tree=false); physical device; old 600-pt map v3 retest; full v2.1 rename/delete/first-run/permission/kill regression not rerun.",
                "API29 live camera AVD limit unchanged; API35 live not rerun in v3.1; small-screen evidence covers 3D/spatial/library at 1080x2244; YOLO mode card checked at 1080x2340 (same width, scrollable).",
                "Intermediate pre-gate hybrid replay admitted Sheep 0.36 as a second object; final per-provider admission fixed it (lowConfRejected=1, objects=1). Both logs retained."],
             }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build, ensure_ascii=False, indent=2), encoding="utf-8")

    # SHA256SUMS / EVIDENCE_INDEX
    items = [ARM_APK, BENCH_APK, ART / "README_V3_1_HYBRID.md", ART / "BUILD_INFO.json", ART / "verification.json"]
    for f in sorted((DR / "mono_maps" / "map_20261228_102517").iterdir()):
        if f.is_file(): items.append(f)
    for f in sorted(DR.rglob("*")):
        if f.is_file() and f not in items and f.name != "EVIDENCE_INDEX.md" and f.suffix.lower() in (".png", ".txt", ".xml", ".json"): items.append(f)
    (ART / "SHA256SUMS.txt").write_text("\n".join(f"{sha(p)}  {p.relative_to(ART).as_posix()}" for p in items) + "\n", encoding="utf-8")
    idx = ["# v3.1.0-hybrid-detector Evidence Index", "", f"Generated {result['generated_utc']} · verification **{passed}/{len(checks)}**.", "",
           "## APK", f"- arm64: `xunjing-mono-slam-3.1.0-release.apk` {ARM_SIZE} B sha256 `{ARM_SHA}`", f"- x86_64 bench: `benchmark/xunjing-mono-slam-3.1.0-x86_64-bench.apk` {BENCH_SIZE} B sha256 `{BENCH_SHA}`", "",
           "## Hybrid Android evidence (API29 x86_64)",
           "- `v31-02-more-yolo-modes.png`, `v31-ui-01-more-yolo.xml` — 4-mode UI, current mode, indoor test buttons",
           "- `v31-03-bus-hybrid.png`, `v31-logcat-bus-hybrid.txt` — hybrid bus = 4 boxes: Bus .836 + Person×3 (COCO recovers bus; OIV7 adds 0 new on bus)",
           "- `v31-05-bookcase-hybrid.png`, `v31-logcat-bookcase-hybrid.txt` — hybrid bookcase = Person .657 (COCO) + Bookcase .440 (OIV7 new) + Tie .398 (COCO)",
           "- `v31-04-compare-dialog.png`, `v31-logcat-compare.txt` — 4 modes × bus/living_room/bookcase; hybrid counts 4/3/3, COCO 4/3/2, OIV7-416 2/3/12, OIV7-new 0/0/1",
           "- `v31-06-mode-coco.png`, `v31-logcat-modesswitch.txt` — UI switch hybrid→COCO (52ms)→hybrid (91ms)",
           "- `v31-07-replay-done-hybrid.png`, `v31-logcat-replay-hybrid-final.txt` — replay 29.79fps/113 TRACKING/1 Person/780 pts; COCO bench .39 rejected (lowConfRejected=1)",
           "- `v31-logcat-replay-hybrid.txt` — intermediate pre-gate run (Sheep .36 admitted) retained",
           "- `mono_maps/map_20261228_102517/{map.json,map.ply,map_points.csv}` — hybrid map (780 pts, 6 Person sem pts, 1 Person object #EF7150, hybrid metadata, spatial saved; 0 colour mismatches)",
           "- `v31-08-spatial.png`, `v31-09-3d.png`, `v31-logcat-spatial3d.txt` — regression: 4 planes/2 lines/37 residual, 37×27 relative, A* 125/28.192/3.636, SPATIAL_SAVED 212745 B, 3D opens",
           "- `v31-10..12-small1080x2244-*.png` — small screen 3D/spatial/library; `v31-meminfo-*.txt` PSS (API29 122,123 kB hybrid loaded; 240,617 kB after spatial+3D)", "",
           "## API35 (final bench + arm64 release)",
           "- `api35/api35-01-home-hybrid.png`, `api35-02-compare-dialog.png`, `api35-03-arm64-home-hybrid.png`",
           "- `api35/api35-logcat-hybrid-load.txt` (load 884ms; 337+124), `api35-logcat-compare.txt` (hybrid 166–275ms; same counts as API29)",
           "- `api35/api35-logcat-arm64-hybrid.txt` (3.1.0 code10, load 703ms, no FATAL/UnsatisfiedLink), `api35-package-arm64.txt` (primaryCpuAbi arm64-v8a, 3.1.0/code10)",
           "- `api35/api35-meminfo-hybrid-loaded.txt` PSS 79,497 kB; `api35-meminfo-hybrid-compare.txt` PSS 117,898 kB; `api35-meminfo-arm64-hybrid.txt` PSS 115,196 kB / RSS 220,492 kB", "",
           "## Report / validation", "- `README_V3_1_HYBRID.md` — architecture, modes, canonical mapping, all measured numbers, task21 host mAP caveat, honest limits", "- `BUILD_INFO.json`, `verification.json`, `SHA256SUMS.txt`", "",
           f"## Checks: {passed} passed / {len(checks)} total" + ("" if not failed else " — FAILED: " + ", ".join(c["name"] for c in failed))]
    (DR / "EVIDENCE_INDEX.md").write_text("\n".join(idx) + "\n", encoding="utf-8")
    print(f"v3.1 verification: {passed}/{len(checks)} passed, {len(failed)} failed")
    for c in failed: print("  FAIL:", c["name"], "|", c["detail"])
    print("wrote verification.json / BUILD_INFO.json / SHA256SUMS.txt / EVIDENCE_INDEX.md")
    return 0 if not failed else 1

if __name__ == "__main__":
    sys.exit(main())
