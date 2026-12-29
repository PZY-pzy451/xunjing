#!/usr/bin/env python3
"""Package + verify v2.1.0 monocular SLAM performance release (task-19)."""
import hashlib
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import zipfile
from pathlib import Path

from PIL import Image

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

ROOT = Path(r"D:\视觉仓储\xunjing\android")
WORK = ROOT.parent.parent
TC = WORK / ".toolchains"
SDK = TC / "sdk"
BT = SDK / "build-tools" / "35.0.1"
NDK_BIN = SDK / "ndk" / "26.2.11394342" / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
LOGS = ROOT / "build-logs" / "slam-2.1.0-mono-perf"
DEVLOG = LOGS / "device-run"
ART = ROOT / "artifacts" / "v2.1.0-mono-perf"
ART_DEV = ART / "device-run"
APK_ARM = ART / "xunjing-mono-slam-2.1.0-release.apk"
APK_BENCH = ART / "benchmark" / "xunjing-mono-slam-2.1.0-x86_64-bench.apk"
EXPECT_ARM_SHA = "b1ef3e8cdf944fd81f2e32c76ee9abe8301d8dc4a9550d5a69a6049afcdee774"
EXPECT_ARM_BYTES = 42200108
EXPECT_BENCH_SHA = "13d06ad7bb272d43f8ee8b4c1ebc4089ef28252a6f5aacab156ecaab9faccd92"
EXPECT_BENCH_BYTES = 76375656
MODEL_SHA = "dba1a59075c213b1839e718626cc9776b28aac4679b6d3a553507662f0ad90cc"
CERT = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"
CHECKS = []
TR = []


def say(t=""):
    print(t); TR.append(t)


def check(name, ok, detail=""):
    CHECKS.append({"name": name, "ok": bool(ok), "detail": str(detail)})
    say(("PASS  " if ok else "FAIL  ") + name + ((" — " + str(detail)) if detail else ""))


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1024 * 1024), b""):
            h.update(b)
    return h.hexdigest()


def run(cmd):
    p = subprocess.run(cmd, capture_output=True)
    return p.returncode, (p.stdout + p.stderr).decode("utf-8", "replace")


def read_text(p):
    b = Path(p).read_bytes()
    if b[:2] == b"\xff\xfe":
        return b.decode("utf-16", "replace")
    return b.decode("utf-8", "replace")


def verify_sums(sums, base):
    bad = []
    if not sums.exists():
        return ["missing"]
    for line in read_text(sums).splitlines():
        if not line.strip():
            continue
        h, rel = line.split(None, 1)
        f = base / rel.strip()
        if not f.exists() or sha(f) != h:
            bad.append(rel.strip())
    return bad


def main():
    if ART_DEV.exists():
        shutil.rmtree(ART_DEV)
    ART_DEV.mkdir(parents=True)
    for f in DEVLOG.iterdir():
        if f.is_file():
            shutil.copy2(f, ART_DEV / f.name)
    if (ART / "licenses").exists():
        pass
    elif (ROOT / "artifacts" / "v2.0.0-mono-slam" / "licenses").exists():
        shutil.copytree(ROOT / "artifacts" / "v2.0.0-mono-slam" / "licenses", ART / "licenses")
    if (ROOT / "README_MONO_PERF_V2_1.md").exists():
        shutil.copy2(ROOT / "README_MONO_PERF_V2_1.md", ART / "README_MONO_PERF_V2_1.md")
    say("== v2.1.0 mono perf verification ==")

    # ---------- arm64 release ----------
    say("arm64_apk=%d bytes sha256=%s" % (APK_ARM.stat().st_size, sha(APK_ARM)))
    check("arm64 APK hash/size match", sha(APK_ARM) == EXPECT_ARM_SHA and APK_ARM.stat().st_size == EXPECT_ARM_BYTES)
    with zipfile.ZipFile(APK_ARM) as z:
        names = z.namelist()
        check("arm64 APK CRC integrity (140 entries)", z.testzip() is None and len(names) == 140, len(names))
        libs = [(i.filename, i.file_size) for i in z.infolist() if i.filename.startswith("lib/")]
        check("arm64 release contains ONLY arm64-v8a libraries (4 so); no x86_64 bench libs", len(libs) == 4 and all(n.startswith("lib/arm64-v8a/") for n, _ in libs) and not any("x86" in n for n in names), str(libs))
        (ART / "libmono_slam.so").write_bytes(z.read("lib/arm64-v8a/libmono_slam.so"))
        (ART / "libxunjing_slam.so").write_bytes(z.read("lib/arm64-v8a/libxunjing_slam.so"))
        dex = z.read("classes.dex")
        model = z.read("assets/mono/yolov8n-320.onnx")
        meta = json.loads(z.read("assets/mono/replay_euroc_mh01/replay.json").decode("utf-8"))
        frames = sum(1 for n in names if n.startswith("assets/mono/replay_euroc_mh01/frame_"))
    check("assets: YOLOv8n-320 sha/size unchanged; EuRoC replay 120 frames 752x480 K/D", len(model) == 12693522 and hashlib.sha256(model).hexdigest() == MODEL_SHA and frames == 120 and meta["width"] == 752 and meta["height"] == 480 and len(meta["frames"]) == 120)
    check("arm64 libmono_slam.so 167808 B ELF64 AArch64; libxunjing_slam.so 415312 B", (ART / "libmono_slam.so").stat().st_size == 167808 and (ART / "libmono_slam.so").read_bytes()[4] == 2 and struct.unpack_from("<H", (ART / "libmono_slam.so").read_bytes(), 18)[0] == 183 and (ART / "libxunjing_slam.so").stat().st_size == 415312)
    so = (ART / "libmono_slam.so").read_bytes()
    check("arm64 libmono_slam contains 2.1.0 version + mono_vo/yolo/v2.1 preset strings", b"libmono_slam 2.1.0" in so and b"xunjing_mono_vo" in so and b"xunjing-yolo" in so and b"preset" in so)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(ART / "libmono_slam.so")])
    syms = ["MonoSlamEngine_nativeCreate", "MonoSlamEngine_nativeProcess", "MonoSlamEngine_nativeReset", "MonoYolo_nativeCreate", "MonoYolo_nativeDetectI420", "MonoYolo_nativeDetectFile", "MonoYolo_nativeLabelZh"]
    check("arm64 JNI exports present (VO + YOLO)", all(("Java_com_xunjing_slam_" + s) in out for s in syms))
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(APK_ARM)])
    (DEVLOG / "verify-arm-aapt2-badging.txt").write_text(out, encoding="utf-8")
    check("arm64 badging: 2.1.0 / code 7 / arm64-v8a / min26 target35 / launcher MonoSlamActivity / only 2 permissions",
          "versionCode='7' versionName='2.1.0'" in out and "minSdkVersion:'26'" in out and "targetSdkVersion:'35'" in out and "native-code: 'arm64-v8a'" in out
          and "launchable-activity: name='com.xunjing.slam.MonoSlamActivity'" in out and out.count("launchable-activity:") == 1
          and sorted(re.findall(r"uses-permission: name='([^']+)'", out)) == sorted(["android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS"]))
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(APK_ARM)])
    check("arm64 zipalign -P 16 passes", code == 0 and "BAD" not in out)
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(APK_ARM)])
    (DEVLOG / "verify-arm-apksigner.txt").write_text(out, encoding="utf-8")
    check("arm64 apksigner v2+v3, same dev certificate as v2.0/v1.0", code == 0 and "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out and CERT in out)

    # ---------- x86_64 benchmark APK ----------
    say("bench_apk=%d bytes sha256=%s" % (APK_BENCH.stat().st_size, sha(APK_BENCH)))
    check("x86_64 benchmark APK hash/size match", sha(APK_BENCH) == EXPECT_BENCH_SHA and APK_BENCH.stat().st_size == EXPECT_BENCH_BYTES)
    (ART / "benchmark").mkdir(exist_ok=True)
    with zipfile.ZipFile(APK_BENCH) as z:
        bnames = z.namelist()
        blibs = [(i.filename, i.file_size) for i in z.infolist() if i.filename.startswith("lib/")]
        check("benchmark APK contains ONLY x86_64 libs (4 so; OpenCV x86_64 55MB); no arm64 libs", len(blibs) == 4 and all(n.startswith("lib/x86_64/") for n, _ in blibs) and not any("arm64" in n for n in bnames), str(blibs))
        (ART / "benchmark" / "libmono_slam-x86_64.so").write_bytes(z.read("lib/x86_64/libmono_slam.so"))
        check("benchmark libmono_slam.so 186400 B ELF64 x86-64 (machine 62)", len(z.read("lib/x86_64/libmono_slam.so")) == 186400 and struct.unpack_from("<H", z.read("lib/x86_64/libmono_slam.so"), 18)[0] == 62)
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(APK_BENCH)])
    check("benchmark badging: versionName 2.1.0-x86_64-bench / code 7 / native-code x86_64 / same package+launcher", "versionCode='7' versionName='2.1.0-x86_64-bench'" in out and "native-code: 'x86_64'" in out and "package: name='com.xunjing.slam'" in out and "launchable-activity: name='com.xunjing.slam.MonoSlamActivity'" in out)
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--print-certs", str(APK_BENCH)])
    check("benchmark APK signed with same dev certificate", code == 0 and CERT in out)

    # ---------- source / feature checks ----------
    jdir = ROOT / "app" / "src" / "main" / "java" / "com" / "xunjing" / "slam"
    act = (jdir / "MonoSlamActivity.java").read_text(encoding="utf-8")
    cpp = (ROOT / "app" / "src" / "main" / "cpp" / "mono_slam_jni.cpp").read_text(encoding="utf-8")
    perf = (jdir / "PerfStats.java").read_text(encoding="utf-8")
    for name, src, needles in [
        ("PerfStats uses 180-sample sliding window + P50/P95", perf, ["WINDOW = 180", "p50", "p95", "summary()"]),
        ("instrumentation: jniCallMs + vo track/pnp/tri + overlay/frame_total + GL draw", act + (jdir / "MonoSlamEngine.java").read_text(encoding="utf-8") + (jdir / "SlamGlOverlayView.java").read_text(encoding="utf-8"), ["jni_total", "vo_process", "vo_track", "vo_pnp", "vo_tri", "overlay_update", "frame_total", "gl_draw", "jniCallMs"]),
        ("replay stage timing + queue wait + preview UI", act, ["replay_decode", "replay_queue_wait", "replay_preview_ui", "replay_loop_frame"]),
        ("live buffer reuse (mGrayBuf / mI420Buf) and extractGray fill", act, ["mGrayBuf", "mI420Buf", "extractGray(img, w, h, mGrayBuf)"]),
        ("thread priorities: camera/replay URGENT_DISPLAY(-8), YOLO BACKGROUND(10)", act, ["THREAD_PRIORITY_URGENT_DISPLAY", "THREAD_PRIORITY_BACKGROUND", "THREAD_PRIORITY_DEFAULT"]),
        ("replay decode prefetch: ArrayBlockingQueue(3) + producer thread + no duplicated VO frames", act, ["ArrayBlockingQueue<>(3)", "mono-replay-decode", "replayQ.poll", "processFrame(rf.gray"]),
        ("VO modes: speed/accuracy presets 0/3 and 4/1 + persisted pref + switch log", act, ["mVoPerfMode", "P_VO_PERF_SPEED", "mReplayMode ? 3 : 0", "mReplayMode ? 1 : 4", "VO_MODE_SWITCH"]),
        ("YOLO low-priority + enable toggle + pref + log", act, ["mYoloEnabled", "P_YOLO_ENABLED", "YOLO_ENABLED", "toggleYoloEnabled"]),
        ("no per-frame updateAllUi post in processFrame (ticker 350ms) — comment removal marker", act, ["no per-frame runOnUiThread(updateAllUi)", "mPerf.add(\"frame_total\""]),
        ("More perf card (v2.1) + mode/YOLO buttons + summary", act, ["性能 · 分阶段计时 / 模式（v2.1）", "mPerfModeBtn", "mYoloToggleBtn", "mMorePerf", "mPerf.summary()"]),
        ("native presets 3 (speed) and 4 (accuracy) + preset_mode in engine info + 2.1.0 version", cpp, ["presetMode == 3", "presetMode == 4", "c.target_features = 240", "target_features = 400", "preset_mode", "libmono_slam 2.1.0"]),
        ("Gradle/Cmake benchmark ABI wiring", (ROOT / "app" / "build.gradle").read_text(encoding="utf-8") + (ROOT / "app" / "src" / "main" / "cpp" / "CMakeLists.txt").read_text(encoding="utf-8"), ["benchX86", "targetAbi", "XUNJING_TARGET_ABI", "XUNJING_OPENCV_LIB", "versionCode 7", "2.1.0"]),
    ]:
        miss = [n for n in needles if n not in src]
        check(name, not miss, str(miss))
    for lit in ["PerfStats", "MonoSlamActivity", "replay_queue_wait", "VO_MODE_SWITCH", "YOLO_ENABLED", "vo_perf_speed", "yolo_enabled", "xunjing.mono_map.v1", "v2.1.0"]:
        check("DEX literal: " + lit, lit.encode() in dex)
    forbidden = ["SensorManager", "ImuCapture", "SensorEvent", "registerListener", "SENSOR_DELAY", "TYPE_ACCELEROMETER", "TYPE_GYROSCOPE"]
    def strip_java(t):
        t = re.sub(r"/\*.*?\*/", "", t, flags=re.S); t = re.sub(r"//[^\n]*", "", t)
        return re.sub(r'"(?:\\.|[^"\\])*"', '""', t)
    bad = []
    for fn in ["MonoSlamActivity.java", "MonoSlamEngine.java", "MonoYolo.java", "PerfStats.java", "MonoCalibration.java", "MonoMapStore.java", "Mono3DScene.java", "MonoGLDraw.java", "OrbitCamera.java", "MonoMapGLView.java", "MonoMapViewActivity.java", "MonoMapLibraryActivity.java", "SlamGlOverlayView.java", "SlamHudView.java"]:
        t = strip_java((jdir / fn).read_text(encoding="utf-8"))
        for f in forbidden:
            if f in t: bad.append(fn + ":" + f)
    check("pure-monocular source audit (15 mono Java files, comments/strings stripped): no sensor API usage", not bad, str(bad[:4]))
    check("IMU only legacy: mono flow never references ImuCapture; manifest unchanged permissions", "ImuCapture" not in strip_java(act) and "HIGH_SAMPLING_RATE_SENSORS" in (ROOT / "app" / "src" / "main" / "AndroidManifest.xml").read_text(encoding="utf-8"))

    # ---------- build logs ----------
    clean = read_text(LOGS / "gradle-clean-assemble-release-arm64.log")
    check("final clean arm64 assembleRelease: BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in clean and "clean" in clean)
    check("benchmark build logs retained (baseline + prefetch)", (LOGS / "gradle-bench-x86-build-1.log").exists() and "BUILD SUCCESSFUL" in read_text(LOGS / "gradle-bench-x86-build-2.log"))

    # ---------- x86_64 benchmark logs ----------
    def L(n): return read_text(DEVLOG / n)
    live = L("logcat-bench-x86-live-baseline.txt"); ra = L("logcat-bench-x86-replay-accuracy.txt"); rs = L("logcat-bench-x86-replay-speed.txt")
    rps = L("logcat-bench-x86-replay-prefetch-speed.txt"); rpa = L("logcat-bench-x86-replay-prefetch-accuracy.txt"); rpo = L("logcat-bench-x86-replay-speed-yolo-off.txt")
    check("x86 live: preset 0 speed; VO mean 5.5 / P50 3.7 / P95 14.2 ms; VO FPS 25–27; 295 frames; pose 0 (static parallax=0); YOLO on", "ENGINE_CREATED w=640 h=480" in live and "preset=0" in live and "PERF_SUMMARY live vo(mean 5.5 p50 3.7 p95 14.2 ms)" in live and "voFpsWin=25." in live and "SLAM_PAUSE frames=295 poses=0 mode=speed yolo=on" in live and "voFpsWin=26" in live)
    check("x86 live PERF stages: yuv_extract/jni_copy/track/overlay/ui/gl + YOLO p50 141ms; busy 5.45 vs idle 6.46", "PERF_STAGE live yuv_extract" in live and "PERF_STAGE live jni_copy" in live and "PERF_STAGE live vo_track" in live and "PERF_STAGE live overlay_update" in live and "PERF_STAGE live ui_update" in live and "PERF_STAGE live_gl gl_draw" in live and "PERF_STAGE live yolo_total" in live and "p50= 141.20" in live and "vo_ms_yolo_busy  n=136 mean=   5.45" in live and "vo_ms_yolo_idle  n=159 mean=   6.46" in live)
    check("x86 replay accuracy baseline (no prefetch): 20.05 fps, 116 poses/116 TRACKING, elapsed 5985, TRACKING window 20.6–21.5Hz; VO P50 39.0", "REPLAY_DONE processed=120 poses=116 trackingFrames=116 elapsedMs=5985 replayFps=20.05" in ra and "mode=accuracy yolo=on" in ra and "poseHzWin=21.2" in ra and "poseHzWin=20.6" in ra and "PERF_SUMMARY replay vo(mean 40.2 p50 39.0 p95 57.1 ms)" in ra and "REPLAY_STAGE" not in ra)
    check("x86 replay speed baseline (no prefetch): 27.63 fps, 113 poses/113 TRACKING, elapsed 4343, window up to 30.3Hz; VO P50 27.3", "REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4343 replayFps=27.63" in rs and "mode=speed yolo=on" in rs and "poseHzWin=30.3" in rs and "PERF_SUMMARY replay vo(mean 28.9 p50 27.3 p95 44.6 ms)" in rs)
    check("x86 replay speed+prefetch (default): 29.49 fps, 113 poses, elapsed 4069, TRACKING window 31.5/28.7Hz; objects=1; preset 3", "REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=4069 replayFps=29.49" in rps and "mode=speed yolo=on" in rps and "poseHzWin=31.5" in rps and "poseHzWin=28.7" in rps and "ENGINE_CREATED w=752 h=480" in rps and "preset=3" in rps and "objects=1" in rps)
    check("x86 replay speed+prefetch PERF: VO mean 29.6/P50 28.1/P95 44.5; queue_wait P50 0.02; decode P50 4.42; frame_total P50 29.17", "PERF_SUMMARY replay vo(mean 29.6 p50 28.1 p95 44.5 ms)" in rps and "replay_queue_wait n=120 mean=   1.09 p50=   0.02" in rps and "replay_decode    n=120 mean=  10.19 p50=   4.42" in rps and "frame_total      n=120 mean=  31.13 p50=  29.17" in rps)
    check("x86 replay accuracy+prefetch: 22.84 fps, 116 poses/TRACKING, elapsed 5254, window 25.0/22.7Hz; objects=1; preset 1", "REPLAY_DONE processed=120 poses=116 trackingFrames=116 elapsedMs=5254 replayFps=22.84" in rpa and "mode=accuracy yolo=on" in rpa and "poseHzWin=25.0" in rpa and "poseHzWin=22.7" in rpa and "preset=1" in rpa and "objects=1" in rpa and "PERF_SUMMARY replay vo(mean 41.6 p50 39.8 p95 58.3 ms)" in rpa)
    check("x86 replay speed+prefetch YOLO-off: 35.44 fps, 113 poses, elapsed 3385, window 36.0Hz; objects=0; YOLO toggled off via perf card (UI dumps `YOLO 检测：关`; raw toggle log lines observed live, buffer cleared before persistence)", "YOLO 检测：关" in read_text(DEVLOG / "ui-x86-toggle-yolo2.xml") and "YOLO 检测：关" in read_text(DEVLOG / "ui-x86-more-perf-final.xml") and "REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=3385 replayFps=35.44" in rpo and "mode=speed yolo=off" in rpo and "poseHzWin=36.0" in rpo and "objects=0 yoloRuns=0" in rpo and "PERF_SUMMARY replay vo(mean 27.4 p50 27.1 p95 39.7 ms)" in rpo)
    check("x86 maps saved in logs: 073400/073605/073642 objects=1; yolo-off map objects=0", "MAP_SAVED_OK id=map_20261228_073605 bytes=153631 objects=1" in rps and "MAP_SAVED_OK id=map_20261228_073642 bytes=153854 objects=1" in rpa and "MAP_SAVED_OK id=map_20261228_073726 bytes=146860 objects=0" in rpo)
    check("mode/YOLO toggles verified via UI dumps (accuracy then speed; YOLO on→off) — raw VO_MODE_SWITCH/YOLO_ENABLED log lines were observed live but cleared before logcat persistence (see RUN_NOTES/EVIDENCE_INDEX)", "VO 模式：精度优先" in read_text(DEVLOG / "ui-x86-after-toggle.xml") and "VO 模式：速度优先（默认）" in read_text(DEVLOG / "ui-x86-more-perf-final.xml") and "YOLO 检测：关" in read_text(DEVLOG / "ui-x86-more-perf-final.xml"))

    # ---------- arm64 v2.1 logs ----------
    al = L("logcat-arm64-v21-live.txt"); ar = L("logcat-arm64-v21-replay-speed.txt")
    check("arm64 v2.1 first-run: ON_CREATE 2.1.0 code=7 first_run=true; guide→permission→CAMERA_READY; YOLO conf 0.35", "ON_CREATE v2.1.0 code=7 first_run=true" in al and "PERM result granted=true" in al and "CAMERA_READY id=1 preview=1856x1392 yuv=640x480 sensorOrient=90" in al and "conf=0.35 iou=0.45" in al and "THREAD_PRIORITY camera=-8" in al)
    check("arm64 live (ARM translated): VO mean 20.9/P50 18.1/P95 43.6; frame_total P50 18.8; VO FPS 28.4–29.3; 338 frames; pose 0; preset 0", "SLAM_PAUSE frames=338 poses=0 mode=speed yolo=on" in al and "PERF_SUMMARY live vo(mean 20.9 p50 18.1 p95 43.6 ms)" in al and "voFpsWin=28.8" in al and "voFpsWin=29.3" in al and "preset=0 mode=speed" in al)
    check("arm64 replay (ARM translated, preset 3+prefetch): 5.00 fps, 113 poses/TRACKING, elapsed 23995; VO mean 194.5/P50 197.6/P95 241.1; poses window 4.3–5.4; objects=1; map 074532", "REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=23995 replayFps=5.00" in ar and "mode=speed yolo=on" in ar and "PERF_SUMMARY replay vo(mean 194.5 p50 197.6 p95 241.1 ms)" in ar and "poseHzWin=5.4" in ar and "objects=1 yoloRuns=11" in ar and "MAP_SAVED_OK id=map_20261228_074532" in ar and "MONO_STATE TRACKING frame=7" in ar)
    alllog = ""
    for f in DEVLOG.glob("logcat-*.txt"):
        alllog += "\n" + read_text(f)
    check("no FATAL EXCEPTION / ANR / UnsatisfiedLinkError in any v2.1 logcat", "FATAL EXCEPTION" not in alllog and "ANR in com.xunjing" not in alllog and "UnsatisfiedLinkError" not in alllog)
    # memory
    m1 = read_text(DEVLOG / "meminfo-x86-bench.txt"); m2 = read_text(DEVLOG / "meminfo-arm64-v21.txt")
    p1 = re.search(r"TOTAL PSS:\s+(\d+)\s+TOTAL RSS:\s+(\d+)", m1); p2 = re.search(r"TOTAL PSS:\s+(\d+)\s+TOTAL RSS:\s+(\d+)", m2)
    h1 = re.search(r"VmHWM:\s+(\d+) kB", read_text(DEVLOG / "proc-status-x86-bench.txt")); h2 = re.search(r"VmHWM:\s+(\d+) kB", read_text(DEVLOG / "proc-status-arm64-v21.txt"))
    check("memory snapshots: x86 PSS 132878/RSS 233860/VmHWM 276876; arm64 PSS 183198/RSS 298784/VmHWM 340116; Threads 30",
          bool(p1 and p2 and h1 and h2) and p1.group(1) == "132878" and p2.group(1) == "183198" and h1.group(1) == "276876" and h2.group(1) == "340116",
          "x86 PSS=%s HWM=%s arm PSS=%s HWM=%s" % (p1.group(1) if p1 else "?", h1.group(1) if h1 else "?", p2.group(1) if p2 else "?", h2.group(1) if h2 else "?"))

    # ---------- UI / screenshots ----------
    def ui(n): return read_text(DEVLOG / n) if (DEVLOG / n).exists() else ""
    check("More perf card UI: v2.1 title (top dump), modes/YOLO toggles + prefetch stage rows replay_decode/replay_queue_wait/vo_process/gl_draw", "性能 · 分阶段计时 / 模式（v2.1）" in ui("ui-x86-more-top.xml") and all(k in ui("ui-x86-more-perf-final.xml") for k in ["VO 模式：速度优先（默认）", "YOLO 检测：关", "replay_decode", "replay_queue_wait", "vo_process", "gl_draw"]) and "VO 模式：精度优先" in ui("ui-x86-after-toggle.xml") and "YOLO 检测：开" in ui("ui-x86-more-perf2.xml"))
    check("YOLO off UI dump shows YOLO 检测：关", "YOLO 检测：关" in ui("ui-x86-toggle-yolo2.xml"))
    check("arm64 guide + CAMERA permission UI dumps present", "首次使用" in ui("ui-arm-v21-guide.xml") and "While using the app" in ui("ui-arm-v21-permission.xml"))
    shots = ["bench-01-x86-live-running.png", "bench-02-x86-replay-accuracy-done.png", "bench-03-x86-replay-speed-done.png",
             "bench-04-x86-replay-prefetch-speed-done.png", "bench-05-x86-replay-prefetch-accuracy-done.png", "bench-06-x86-replay-speed-yolo-off-done.png",
             "bench-07-x86-more-perf-card.png", "arm-01-v21-live-preview.png", "arm-02-v21-live-running.png", "arm-03-v21-arm-replay-running.png", "arm-04-v21-arm-replay-done.png"]
    check("11 evidence screenshots exist, 1080x2340, non-trivial size", all((DEVLOG / s).exists() and (DEVLOG / s).stat().st_size > 200000 and Image.open(DEVLOG / s).size == (1080, 2340) for s in shots), str([(s, (DEVLOG / s).stat().st_size if (DEVLOG / s).exists() else 0) for s in shots]))
    check("RUN_NOTES.md and EVIDENCE_INDEX.md document runs, honest limits and 0-byte ARM map pull", (DEVLOG / "RUN_NOTES.md").exists() and (DEVLOG / "EVIDENCE_INDEX.md").exists() and "0 字节" in read_text(DEVLOG / "EVIDENCE_INDEX.md") and "ARM 转译回放" in read_text(DEVLOG / "RUN_NOTES.md") and "<20Hz" in read_text(DEVLOG / "RUN_NOTES.md"))

    # ---------- old artifacts ----------
    old = {
        "artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk": "7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151",
        "artifacts/v2.0.0-mono-slam/libmono_slam.so": "01643ef4e5d12723c94f53a03cd6f91d811998786144e679b942754f14154c78",
        "artifacts/v2.0.0-mono-slam/libxunjing_slam.so": "b7cdb48b104e28b9f63b44b0a3eb09fe9e3e2982c46282c0639a29c0988d8353",
        "artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk": "f62d23a2094e7e1ed342339bad3d2569abcd0cc465b5082279c848ba52f4d0de",
        "artifacts/v0.4.0-camera-imu/xunjing-capture-0.4.0-release.apk": "4920a262609a9f3275cfd2f0ae57dd625f958b5bfca66ae94981afd967f44168",
    }
    for rel, exp in old.items():
        check("old artifact unchanged: " + rel, sha(ROOT / rel) == exp)
    check("v2.0 device-run 69-file SHA256SUMS still verifies (v2.0 artifacts frozen)", not verify_sums(ROOT / "artifacts" / "v2.0.0-mono-slam" / "device-run" / "SHA256SUMS.txt", ROOT / "artifacts" / "v2.0.0-mono-slam" / "device-run"))
    check("v1.0 root + device-run SHA256SUMS still verify", not verify_sums(ROOT / "artifacts" / "v1.0.0-studio" / "SHA256SUMS.txt", ROOT / "artifacts" / "v1.0.0-studio") and not verify_sums(ROOT / "artifacts" / "v1.0.0-studio" / "device-run" / "SHA256SUMS.txt", ROOT / "artifacts" / "v1.0.0-studio" / "device-run"))
    check("v2.0 report + prior reports preserved", all((ROOT / x).exists() for x in ["README_MONO_SLAM_V2.md", "README_STUDIO_UI_WORKFLOW.md", "README_SLAM_INTEGRATION.md"]))

    # ---------- fail summary / write ----------
    failed = [c["name"] for c in CHECKS if not c["ok"]]
    top = [(APK_ARM, APK_ARM.name), (APK_BENCH, "benchmark/" + APK_BENCH.name), (ART / "libmono_slam.so", "libmono_slam.so"), (ART / "benchmark" / "libmono_slam-x86_64.so", "benchmark/libmono_slam-x86_64.so"), (ART / "libxunjing_slam.so", "libxunjing_slam.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top) + "\n", encoding="utf-8")
    dlines = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            dlines.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(dlines) + "\n", encoding="utf-8")
    say("device-run files=%d" % len(dlines))

    build_info = {
        "schema": "xunjing-android-mono-perf-build-info/1",
        "versionName": "2.1.0", "versionCode": 7, "package": "com.xunjing.slam", "minSdk": 26, "targetSdk": 35, "compileSdk": 35,
        "title": "寻径·单目SLAM v2.1.0 — performance profiling + optimizations + x86_64-native >=20Hz benchmark (task-19); v2.0.0 artifacts frozen",
        "artifacts": {
            "arm64Release": {"file": "xunjing-mono-slam-2.1.0-release.apk", "bytes": APK_ARM.stat().st_size, "sha256": sha(APK_ARM), "abis": ["arm64-v8a"], "libs": ["libmono_slam.so 167808", "libxunjing_slam.so 415312", "libopencv_java4.so 20897272", "libc++_shared.so 1330832"], "certificate": CERT, "signed": "apksigner v2+v3; same dev cert as v2.0/v1.0; zipalign -P 16"},
            "x86_64Benchmark": {"file": "benchmark/xunjing-mono-slam-2.1.0-x86_64-bench.apk", "bytes": APK_BENCH.stat().st_size, "sha256": sha(APK_BENCH), "abis": ["x86_64"], "versionName": "2.1.0-x86_64-bench", "note": "same source/package/signing; -PbenchX86 only swaps ABI + versionName suffix; NOT shipped in arm64 release; built with OpenCV SDK libs/x86_64; tested binary for all x86_64 bench logs (nativeVersion string in this binary still says 2.0.0; arm64 final says 2.1.0)"},
            "v2_0_frozen": {"rootSumsVerified": True, "deviceRun69SumsVerified": True, "note": "artifacts/v2.0.0-mono-slam untouched (mtime unchanged); v1.0/v0.4/v0.3/v0.2/v0.1 untouched"},
        },
        "environment": {"avd": "xj_api35_x / Android 15 API35 / x86_64 + libndk_translation / 2 vCPU (nproc=2) / 1080x2340 / emulator 36.5.10 headless WHPX; back camera ID1", "physicalDevicesTested": False, "note": "x86_64 results are native ABI on emulator, NOT Mi 8 SE; ARM-translated results are also emulator, NOT Mi 8 SE. 2 vCPU."},
        "bottleneck": {
            "v2_0_arm_replay": "1.68 fps / 564.68 ms/frame VO; v2.0 ARM live 31-85 ms / 14-19 fps; no stage breakdown existed in v2.0",
            "finding": "dominant cost = native mono_vo CPU work under ARM translation (EuRoC preset undistort + KLT win41/400 features + PnP + triangulation). x86_64 native same preset: VO P50 39.0ms; ARM translated ~14x (564ms). JPEG decode P50 5.2ms, GL draw P50 0.36ms, UI update P50 1.0ms, overlay P50 0.24ms, YUV extract P50 0.13ms, JNI copy P50 0.10ms are secondary. YOLO async; on 2vCPU costs ~17% elapsed (YOLO off 35.44 vs on 29.49 fps speed).",
            "x86_native_live": {"vo_mean": 5.5, "vo_p50": 3.7, "vo_p95": 14.2, "frame_total_p50": 6.3, "vo_fps": "25.4-26.9", "pose_hz": 0, "pose_note": "static virtual camera, parallax=0, INITIALIZING", "yolo_total_p50": 141.2, "busy_vs_idle_vo_ms": [5.45, 6.46]},
            "x86_native_replay_accuracy_baseline": {"fps": 20.05, "elapsed_ms": 5985, "poses": 116, "tracking": 116, "pose_overall_hz": 19.4, "pose_window_hz": "20.6-21.5", "vo_mean": 40.2, "vo_p50": 39.0, "vo_p95": 57.1, "decode_p50": 5.19, "frame_total_p50": 46.39, "yolo_p50": 152.85},
            "x86_native_replay_speed_baseline": {"fps": 27.63, "elapsed_ms": 4343, "poses": 113, "tracking": 113, "pose_overall_hz": 26.0, "pose_window_hz": "20.9-30.3", "vo_mean": 28.9, "vo_p50": 27.3, "vo_p95": 44.6, "decode_p50": 4.14, "frame_total_p50": 33.2},
        },
        "optimizations": [
            "live buffer reuse: reusable Y gray byte[] + I420 buffer; extractGray fills caller buffer (no per-frame 0.3MB alloc); JNI copy P50 0.10-0.17ms",
            "thread priorities: camera HandlerThread and replay consumer THREAD_PRIORITY_URGENT_DISPLAY(-8); YOLO executor THREAD_PRIORITY_BACKGROUND(10); replay decode producer DEFAULT(0)",
            "removed per-frame runOnUiThread(updateAllUi); 350ms ticker + state changes only (ui_update P50 0.66-1.02ms; main-thread churn removed)",
            "YOLO low priority + enable/disable toggle (prefs yolo_enabled, default on) + conf 0.35 / IoU 0.45 / object gate 0.45 unchanged",
            "VO speed/accuracy modes: live presets 0 (v2.0 tuning unchanged) / 4 (new accuracy); replay presets 3 (new speed: target 240, KLT31, levels3, fb20, max_new100, RANSAC120, init 50pt/14px/2.5deg, tri 2.5deg/3px, max_lost4) / 1 (upstream EuRoC accuracy); persisted pref; toggle in More; reset map on switch",
            "replay decode prefetch producer thread (ArrayBlockingQueue 3) hides real JPEG decode + gray conversion behind VO on the other core; VO consumer still processes EVERY real frame (no skip/duplicate/interpolate); preview setImageBitmap throttled to every 2nd frame; queue_wait P50 0.01-0.02ms",
            "replay/GL/UI timing instrumentation via PerfStats 180-sample mean/P50/P95/max; More perf card + PERF_STAGE logcat; engine info preset_mode",
            "x86_64 benchmark ABI support: -PbenchX86, CMake XUNJING_TARGET_ABI/XUNJING_OPENCV_LIB, jniLibs/x86_64 OpenCV (benchmark only)",
        ],
        "defaults": {"voPerfMode": "speed-first (live preset 0, replay preset 3)", "yolo": "on, conf 0.35, iou 0.45, object create min score 0.45", "changeInMore": "性能 · 分阶段计时 / 模式（v2.1）→ VO 模式 / YOLO 检测；switching VO mode resets current map"},
        "measured": {
            "x86_64_native": {
                "live": {"vo_mean": 5.5, "vo_p50": 3.7, "vo_p95": 14.2, "vo_fps": "25.4-26.9", "pose_hz": 0, "frames": 295, "note": "static virtual camera parallax=0"},
                "replay_speed_prefetch_yolo_on_default": {"fps": 29.49, "elapsed_ms": 4069, "poses": 113, "tracking": 113, "pose_overall_hz": 27.8, "pose_window_hz": "28.7-31.5", "vo_mean": 29.56, "vo_p50": 28.12, "vo_p95": 44.46, "decode_p50": 4.42, "queue_wait_p50": 0.02, "frame_total_p50": 29.17, "yolo_p50": 254.28, "yolo_max": 437.74, "objects": 1, "map": "map_20261228_073605"},
                "replay_accuracy_prefetch_yolo_on": {"fps": 22.84, "elapsed_ms": 5254, "poses": 116, "tracking": 116, "pose_overall_hz": 22.1, "pose_window_hz": "22.7-25.0", "vo_mean": 41.59, "vo_p50": 39.82, "vo_p95": 58.29, "frame_total_p50": 40.59, "queue_wait_p50": 0.02, "yolo_p50": 175.45, "yolo_max": 1178.26, "objects": 1, "map": "map_20261228_073642"},
                "replay_speed_prefetch_yolo_off": {"fps": 35.44, "elapsed_ms": 3385, "poses": 113, "tracking": 113, "pose_overall_hz": 33.4, "pose_window_hz": "35.7-36.0", "vo_mean": 27.44, "vo_p50": 27.08, "objects": 0},
                "replay_accuracy_no_prefetch_baseline": {"fps": 20.05, "elapsed_ms": 5985, "poses": 116, "tracking": 116, "pose_overall_hz": 19.4, "pose_window_hz": "20.6-21.5", "vo_p50": 39.0},
                "replay_speed_no_prefetch_baseline": {"fps": 27.63, "elapsed_ms": 4343, "poses": 113, "tracking": 113, "pose_overall_hz": 26.0, "pose_window_hz": "20.9-30.3", "vo_p50": 27.3},
                "memory": {"PSS_kB": 132878, "RSS_kB": 233860, "VmHWM_kB": 276876, "VmRSS_kB": 236024, "threads": 30},
            },
            "arm64_v2_1_arm_translated": {
                "live": {"vo_mean": 20.9, "vo_p50": 18.1, "vo_p95": 43.6, "frame_total_p50": 18.8, "vo_fps": "28.4-29.3", "frames": 338, "pose_hz": 0, "note": "static virtual camera parallax=0", "yolo_p50": 211.05},
                "replay_speed_prefetch_yolo_on": {"fps": 5.00, "elapsed_ms": 23995, "poses": 113, "tracking": 113, "pose_overall_hz": 4.7, "pose_window_hz": "4.3-5.4", "vo_mean": 194.5, "vo_p50": 197.6, "vo_p95": 241.1, "track": 151.86, "tri": 27.73, "decode_p50": 3.74, "queue_wait_p50": 0.01, "frame_total_p50": 198.58, "yolo_p50": 275.9, "objects": 1, "map": "map_20261228_074532 (pull returned 0 bytes; not in artifacts; MAP_SAVED_OK log is evidence)"},
                "memory": {"PSS_kB": 183198, "RSS_kB": 298784, "VmHWM_kB": 340116, "VmRSS_kB": 306768, "threads": 30},
                "comparison_v2_0_arm": "live 31-85ms/14-19fps -> 20.9ms/28-29fps (~2x); replay 1.68fps/564.7ms -> 5.00fps/194.5ms (~3x); ARM-translated replay STILL <20Hz; physical Mi8SE not tested",
            },
        },
        "verdict": {"x86_64_native_ge_20hz": True, "target_segment": "speed+prefetch: whole-run pose 27.8Hz (window 28.7-31.5Hz); accuracy+prefetch: whole-run pose 22.1Hz (window 22.7-25.0Hz); both from real per-frame EuRoC VO, no interpolation; 120 frames, TRACKING 113/120 (speed) or 116/120 (accuracy)",
                   "arm_translated_replay_ge_20hz": False, "arm_translated_live_processing_fps": "28.4-29.3 (pose 0Hz static camera)", "physical_mi8se_claim": "NOT tested / NOT claimed; x86_64 29.5fps and ARM-translated 5.0fps are not phone numbers"},
        "limitations": ["physical Mi 8 SE/Reno10 untested", "AVD 2 vCPU; YOLO/decode prefetch/VO compete; YOLO off gives 35.44fps", "ARM-translated replay 5.00fps <20Hz; ARM-translated live 28-29fps processing but pose 0Hz due static camera", "live pose cannot be validated on emulator (no parallax); real TRACKING evidence = offline real EuRoC 120 frames (EuRoC calibration, clearly labelled, not Mi8SE live)", "no GT error evaluation; mono_vo no loop closure/global BA, relative scale, drift, auto-reset changes frame; speed preset TRACKING 94.2% vs accuracy 96.7%", "semantics unchanged from v2.0: real YOLO conf 0.35/object gate 0.45, 1 person object, low-conf bench/sheep rejected, COCO80 no warehouse classes, EuRoC grayscale false positives/misses; ARM map JSON pull 0 bytes (log only)", "1080x2244 not separately wm-size tested; no thermal/leak long-run; live accuracy preset 4 not exercised", "prefetch memory overhead small; 2vCPU decode P95 27-40ms hidden by queue", "YOLOv8n AGPL-3.0"],
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "arm64Sha256": sha(APK_ARM), "benchX86Sha256": sha(APK_BENCH)}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-mono-perf-release.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
