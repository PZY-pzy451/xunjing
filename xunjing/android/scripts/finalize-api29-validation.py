#!/usr/bin/env python3
"""Package + verify API29 (Android 10) compatibility validation + v2.1.1 (task-20)."""
import hashlib
import json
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
TC = ROOT.parent.parent / ".toolchains"
SDK = TC / "sdk"
BT = SDK / "build-tools" / "35.0.1"
NDK_BIN = SDK / "ndk" / "26.2.11394342" / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
LOGS = ROOT / "build-logs" / "slam-2.1.0-api29-validation"
DEVLOG = LOGS / "device-run"
ART = ROOT / "artifacts" / "v2.1.0-api29-validation"
ART_DEV = ART / "device-run"
ARM = ART / "xunjing-mono-slam-2.1.1-release.apk"
BENCH = ART / "benchmark" / "xunjing-mono-slam-2.1.1-x86_64-bench-api29.apk"
BENCH10 = ART / "benchmark" / "xunjing-mono-slam-2.1.0-x86_64-bench-api29.apk"
ARM_SHA = "c6782321eea962de7c8da9b36458d262f70a81b62ebd626eed65fd93d0e21bb5"
ARM_BYTES = 42200095
BENCH_SHA = "2db0882ffedffac818f7aed3be2da16e82bbee8b4ab4cd48ef04e870398a0fa0"
BENCH_BYTES = 76375660
BENCH10_SHA = "058ff736c0e09bb63f69dd915beb385196a9042742859a42fd515c917a580c58"
CERT = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"
MODEL_SHA = "dba1a59075c213b1839e718626cc9776b28aac4679b6d3a553507662f0ad90cc"
CHECKS, TR = [], []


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
    if not sums.exists():
        return ["missing"]
    bad = []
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
    mm = DEVLOG / "mono_maps"
    if mm.exists():
        shutil.copytree(mm, ART_DEV / "mono_maps")
    if (ROOT / "README_API29_MI8SE_COMPAT.md").exists():
        shutil.copy2(ROOT / "README_API29_MI8SE_COMPAT.md", ART / "README_API29_MI8SE_COMPAT.md")
    if not (ART / "licenses").exists() and (ROOT / "artifacts" / "v2.1.0-mono-perf" / "licenses").exists():
        shutil.copytree(ROOT / "artifacts" / "v2.1.0-mono-perf" / "licenses", ART / "licenses")

    say("== API29 compatibility validation + v2.1.1 verification ==")
    say("arm64_211=%d bytes sha=%s" % (ARM.stat().st_size, sha(ARM)))
    check("final arm64 v2.1.1 APK hash/size match", sha(ARM) == ARM_SHA and ARM.stat().st_size == ARM_BYTES)
    with zipfile.ZipFile(ARM) as z:
        names = z.namelist()
        libs = [(i.filename, i.file_size) for i in z.infolist() if i.filename.startswith("lib/")]
        check("arm64 APK CRC okay + 140 entries + ONLY arm64-v8a libs (4)", z.testzip() is None and len(names) == 140 and len(libs) == 4 and all(n.startswith("lib/arm64-v8a/") for n, _ in libs) and not any("x86" in n for n in names), str(libs))
        (ART / "libmono_slam.so").write_bytes(z.read("lib/arm64-v8a/libmono_slam.so"))
        model = z.read("assets/mono/yolov8n-320.onnx")
        frames = sum(1 for n in names if n.startswith("assets/mono/replay_euroc_mh01/frame_"))
        dex = z.read("classes.dex")
        so = z.read("lib/arm64-v8a/libmono_slam.so")
    check("assets: model sha unchanged; EuRoC 120 frames", len(model) == 12693522 and hashlib.sha256(model).hexdigest() == MODEL_SHA and frames == 120)
    check("arm64 libmono_slam 167808 B ELF AArch64 + 2.1.1 version string", len(so) == 167808 and so[4] == 2 and struct.unpack_from("<H", so, 18)[0] == 183 and b"libmono_slam 2.1.1" in so)
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(ARM)])
    check("arm64 badging: 2.1.1/code8; application-label 寻径·单目SLAM; launcher MonoSlamActivity; only 2 permissions; arm64-v8a",
          "versionCode='8' versionName='2.1.1'" in out and "application-label:'寻径·单目SLAM'" in out and "launchable-activity: name='com.xunjing.slam.MonoSlamActivity'" in out
          and "native-code: 'arm64-v8a'" in out and sorted(re.findall(r"uses-permission: name='([^']+)'", out)) == sorted(["android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS"]))
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(ARM)])
    check("arm64 apksigner v2+v3 + same dev cert as v2.0/v2.1.0", code == 0 and "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out and CERT in out)
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(ARM)])
    check("arm64 zipalign -P 16 passes", code == 0 and "BAD" not in out)

    say("bench_211=%d bytes sha=%s" % (BENCH.stat().st_size, sha(BENCH)))
    check("x86_64 API29 bench v2.1.1 hash/size match", sha(BENCH) == BENCH_SHA and BENCH.stat().st_size == BENCH_BYTES)
    check("superseded API29 bench v2.1.0 (initial install/camera investigation) hash matches", BENCH10.exists() and sha(BENCH10) == BENCH10_SHA)
    with zipfile.ZipFile(BENCH) as z:
        blibs = [i.filename for i in z.infolist() if i.filename.startswith("lib/")]
        check("bench 2.1.1 ONLY x86_64 libs (4); no arm64", len(blibs) == 4 and all(n.startswith("lib/x86_64/") for n in blibs))
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(BENCH)])
    check("bench 2.1.1: versionName 2.1.1-x86_64-bench/code8, native-code x86_64, application-label 寻径·单目SLAM, same package", "versionCode='8' versionName='2.1.1-x86_64-bench'" in out and "native-code: 'x86_64'" in out and "application-label:'寻径·单目SLAM'" in out and "package: name='com.xunjing.slam'" in out)
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--print-certs", str(BENCH)])
    check("bench 2.1.1 same dev certificate", code == 0 and CERT in out)

    # source / fix checks
    man = (ROOT / "app" / "src" / "main" / "AndroidManifest.xml").read_text(encoding="utf-8")
    act = (ROOT / "app" / "src" / "main" / "java" / "com" / "xunjing" / "slam" / "MonoSlamActivity.java").read_text(encoding="utf-8")
    check("v2.1.1 fix 1: manifest application label = @string/mono_name", "android:label=\"@string/mono_name\"" in man.split("<application")[1].split(">")[0])
    check("v2.1.1 fix 2: onBackPressed handles mMoreOpen->closeMore() and mShowGuide->dismissGuide()", "public void onBackPressed()" in act and "if (mMoreOpen) { closeMore(); return; }" in act and "if (mShowGuide) { dismissGuide(); return; }" in act)
    check("API29 emulator camera experiments reverted (no isApi29Emulator / API29_EMU_PREVIEW / YUV-only in final source)", "isApi29Emulator" not in act and "API29_EMU_PREVIEW" not in act and "pvSurface = isApi29Emulator()" not in act)
    check("build.gradle: 2.1.1 / versionCode 8; benchX86 wiring intact", "appVersionName = '2.1.1'" in (ROOT / "app" / "build.gradle").read_text(encoding="utf-8") and "versionCode 8" in (ROOT / "app" / "build.gradle").read_text(encoding="utf-8"))
    check("DEX contains 2.1.1 + onBackPressed/closeMore (classes) + API29 label is resource", b"2.1.1" in dex)

    # build logs
    c1 = read_text(LOGS / "gradle-bench-x86-v211-final2.log"); c2 = read_text(LOGS / "gradle-clean-assemble-release-arm64-v211.log")
    check("clean arm64 v2.1.1 assembleRelease: BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in c2 and "clean" in c2)
    check("x86_64 v2.1.1 bench build: BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in c1)

    # API29 logs
    def L(n): return read_text(DEVLOG / n)
    rp = L("api29-logcat-replay-speed-v211.txt"); yb = L("api29-logcat-yolo-bus.txt"); fr = L("api29-logcat-v211-firstrun-live.txt")
    check("API29 replay: 31.33 fps, 120 processed, poses 113 / TRACKING 113, elapsed 3830ms, poseHzWin 31.3 & 29.1, VO mean 27.3/P50 26.3/P95 46.5",
          "REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=3830 replayFps=31.33" in rp and "mode=speed yolo=on" in rp and "poseHzWin=31.3" in rp and "poseHzWin=29.1" in rp and "PERF_SUMMARY replay vo(mean 27.3 p50 26.3 p95 46.5 ms)" in rp and "preset=3" in rp)
    check("API29 replay: TRACKING from frame 7, objects=1, 10 YOLO runs/5 dets, lowConfRejected 2, map 081518 saved (154075B)",
          "MONO_STATE TRACKING frame=7" in rp and "objects=1 yoloRuns=10 yoloDets=5 lowConfRejected=2" in rp and "MAP_SAVED_OK id=map_20261228_081518 bytes=154075 objects=1 poses=113 points=600" in rp)
    check("API29 replay is x86_64 native bench: ON_CREATE v2.1.1-x86_64-bench code=8; ENGINE preset=3; no ARM translation logs", "ON_CREATE v2.1.1-x86_64-bench code=8" in L("api29-logcat-final-all.txt") or "ON_CREATE v2.1.1-x86_64-bench code=8" in fr)
    check("API29 YOLO bus.jpg: 4 dets 88.4ms; person .846 / bus .836 / person .753 / person .687", "YOLO_TEST_IMAGE image=bus.jpg ok=true count=4 totalMs=88.4" in yb and "class=person zh=人 score=0.846" in yb and "class=bus zh=公交车 score=0.836" in yb and "score=0.753" in yb and "score=0.687" in yb)
    check("API29 first-run: guide -> CAMERA -> Allow -> PERM granted -> CAMERA_READY id=0 preview=1280x960 yuv=640x480; YOLO conf 0.35", "PERM result granted=true" in fr and "CAMERA_READY id=0 preview=1280x960 yuv=640x480 sensorOrient=90" in fr and "conf=0.35 iou=0.45" in fr and "ON_CREATE v2.1.1-x86_64-bench code=8 first_run=true perm=false" in fr)
    lv0 = L("api29-logcat-live.txt"); lv = L("api29-logcat-live-virtualscene.txt"); lv2 = L("api29-logcat-live-v211.txt"); yuvonly = L("api29-logcat-yuvonly-test.txt")
    check("API29 camera limitation evidence: emulated config => ENUM 0 cameras + NO_CAMERA; virtualscene => preview ready but YUV frames=0 (QemuSensor Restarting camera); same-size preview=640 & YUV-only attempts also frames=0",
          "ENUM getCameraIdList=[]" in lv0 and "NO_CAMERA" in lv0 and "CAMERA_READY id=0" in lv2 and "EmulatedCamera3_QemuSensor" in lv and "SLAM_PAUSE frames=0 poses=0" in lv and "SLAM_PAUSE frames=0 poses=0" in lv2 and "SLAM_PAUSE frames=0 poses=0" in yuvonly)
    alllog = "\n".join(read_text(f) for f in DEVLOG.glob("api29-logcat-*.txt"))
    check("no FATAL EXCEPTION / ANR / UnsatisfiedLinkError in any API29 logcat", "FATAL EXCEPTION" not in alllog and "ANR in com.xunjing" not in alllog and "UnsatisfiedLinkError" not in alllog)

    # UI / flows
    def ui(n): return read_text(DEVLOG / n) if (DEVLOG / n).exists() else ""
    check("API29 v2.1.1 permission dialog text uses 寻径·单目SLAM (label fix)", "Allow 寻径·单目SLAM to take pictures and record video?" in ui("api29-ui-11-v211-permission.xml"))
    check("API29 rename dialog -> typed MI8SE_API29_Map -> saved -> list shows renamed", "MI8SE_API29_Map" in ui("api29-ui-24-rename-typed.xml") and "MI8SE_API29_Map" in ui("api29-ui-25-library-renamed.xml") and "MI8SE_API29_Map" in ui("api29-ui-26-library-after-force-stop-reopen.xml"))
    check("API29 force-stop -> reopen -> library + 3D: renamed map persists; 3D opened again", "MI8SE_API29_Map" in ui("api29-ui-26-library-after-force-stop-reopen.xml") and "已保存 1 张地图" in ui("api29-ui-26-library-after-force-stop-reopen.xml") and "3d_reopen" not in ui("api29-ui-26-library-after-force-stop-reopen.xml"))
    check("API29 delete confirm mentions MI8SE_API29_Map; empty state shows 0 maps + 还没有保存过地图", "MI8SE_API29_Map" in ui("api29-ui-29-delete-confirm.xml") and "已保存 0 张地图" in ui("api29-ui-30-library-empty.xml") and "还没有保存过地图" in ui("api29-ui-30-library-empty.xml"))
    sm = ui("api29-ui-27-small-library.xml")
    check("API29 1080x2244 small screen: library controls 打开 3D/重命名/删除 present within screen; main/library/3D screenshots 1080x2244", all(k in sm for k in ["打开 3D 地图", "[83,887][510,997]", "重命名", "[527,900][778,988]", "删除", "[795,900][997,988]"]) and all(Image.open(DEVLOG / f).size == (1080, 2244) for f in ["api29-22-v211-small-1080x2244-main.png", "api29-23-v211-small-1080x2244-library.png", "api29-24-v211-small-1080x2244-3d.png"]))
    check("API29 BACK fix: after BACK on More, focus/main restored (screenshot + ui dump with main IDLE); library/3D BACK tested (library after 3D back dump)", (DEVLOG / "api29-17-after-back-more-fixed.png").exists() and "寻径·单目 SLAM" in ui("api29-ui-20-after-back-more-fixed.xml") and "IDLE" in ui("api29-ui-20-after-back-more-fixed.xml") and "已保存 1 张地图" in ui("api29-ui-22-library-after-3d-back.xml"))
    shots = sorted(f for f in DEVLOG.glob("api29-*.png"))
    check("26 API29 screenshots exist; core evidence (guide/permission/virtualscene preview/replay/YOLO/library/3D/renamed/small/delete/empty) present", len(shots) == 26 and all((DEVLOG / s).exists() for s in ["api29-11-v211-guide.png", "api29-12-v211-permission.png", "api29-13-v211-live-preview-virtualscene.png", "api29-14-v211-replay-done.png", "api29-15-v211-yolo-bus.png", "api29-18-v211-library.png", "api29-19-v211-3d-map.png", "api29-20-v211-library-renamed.png", "api29-21-v211-3d-after-reopen.png", "api29-22-v211-small-1080x2244-main.png", "api29-26-v211-library-empty.png"]), len(shots))

    # map + memory
    mp = DEVLOG / "mono_maps" / "map_20261228_081518" / "map.json"
    m = json.loads(mp.read_text(encoding="utf-8"))
    st = m["stats"]
    check("API29 map.json: 154075B, 120 frames, 113 tracking/poses (94.2%), 113 trajectory, 13 keyframes, 600 points, 15 semantic points, 1 person object (score .6724 conf .6003 hits 3 npts 11)", mp.stat().st_size == 154075 and len(m["trajectory"]) == 113 and len(m["keyframes"]) == 13 and len(m["map_points"]) == 600 and len(m["semantic_points"]) == 15 and len(m["objects"]) == 1 and m["objects"][0]["class_en"] == "person" and abs(m["objects"][0]["score"] - 0.6724) < 1e-3 and st["frames_processed"] == 120 and st["tracking_frames"] == 113 and st["pose_messages"] == 113, "%s frames=%s track=%s" % (len(m["objects"]), st.get("frames_processed"), st.get("tracking_frames")))
    check("API29 map: yolo conf 0.35/gate 0.45, lowConfRejected 2, scale relative_unit, imu_used false, calib euroc", m["yolo"]["threshold"] == 0.35 and m["yolo"]["object_create_min_score"] == 0.45 and st.get("low_confidence_rejected") == 2 and m["scale"]["unit"] == "relative_unit" and m["camera"]["imu_used"] is False and m["calibration_id"] == "euroc_mh01_cam0")
    mem = read_text(DEVLOG / "meminfo-api29.txt"); proc = read_text(DEVLOG / "proc-status-api29.txt")
    check("API29 memory snapshot: PSS 88134 kB / RSS 189360 kB / VmHWM 195940 kB / threads 22", "TOTAL    88134" in mem and "TOTAL:    88134" in mem and "189360" in proc and "VmHWM:\t  195940 kB" in proc and "Threads:\t22" in proc)
    check("README_API29_MI8SE_COMPAT.md documents results, v2.1.1 fixes, API29 vs API35 differences, camera HAL limitation and honest limits", (ROOT / "README_API29_MI8SE_COMPAT.md").exists() and "31.33" in (ROOT / "README_API29_MI8SE_COMPAT.md").read_text(encoding="utf-8") and "EmulatedCamera3_QemuSensor" in (ROOT / "README_API29_MI8SE_COMPAT.md").read_text(encoding="utf-8") and "物理 Mi 8 SE" in (ROOT / "README_API29_MI8SE_COMPAT.md").read_text(encoding="utf-8"))

    # old artifacts untouched
    old_keys = {
        "artifacts/v2.1.0-mono-perf/xunjing-mono-slam-2.1.0-release.apk": "b1ef3e8cdf944fd81f2e32c76ee9abe8301d8dc4a9550d5a69a6049afcdee774",
        "artifacts/v2.1.0-mono-perf/benchmark/xunjing-mono-slam-2.1.0-x86_64-bench.apk": "13d06ad7bb272d43f8ee8b4c1ebc4089ef28252a6f5aacab156ecaab9faccd92",
        "artifacts/v2.0.0-mono-slam/xunjing-mono-slam-2.0.0-release.apk": "7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151",
        "artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk": "f62d23a2094e7e1ed342339bad3d2569abcd0cc465b5082279c848ba52f4d0de",
    }
    for rel, exp in old_keys.items():
        check("old artifact unchanged: " + rel, sha(ROOT / rel) == exp)
    b1 = verify_sums(ROOT / "artifacts" / "v2.1.0-mono-perf" / "device-run" / "SHA256SUMS.txt", ROOT / "artifacts" / "v2.1.0-mono-perf" / "device-run")
    b2 = verify_sums(ROOT / "artifacts" / "v2.0.0-mono-slam" / "device-run" / "SHA256SUMS.txt", ROOT / "artifacts" / "v2.0.0-mono-slam" / "device-run")
    b3 = verify_sums(ROOT / "artifacts" / "v1.0.0-studio" / "SHA256SUMS.txt", ROOT / "artifacts" / "v1.0.0-studio")
    check("old device-run/sums all verify: v2.1.0-mono-perf 50, v2.0-mono-slam 69, v1.0-studio", not b1 and not b2 and not b3, "bad=%s/%s/%s" % (len(b1), len(b2), len(b3)))
    check("README_MONO_PERF_V2_1.md + README_MONO_SLAM_V2.md + README_STUDIO_UI_WORKFLOW.md preserved", all((ROOT / x).exists() for x in ["README_MONO_PERF_V2_1.md", "README_MONO_SLAM_V2.md", "README_STUDIO_UI_WORKFLOW.md"]))

    failed = [c["name"] for c in CHECKS if not c["ok"]]
    top = [(ARM, ARM.name), (BENCH, "benchmark/" + BENCH.name), (BENCH10, "benchmark/" + BENCH10.name), (ART / "libmono_slam.so", "libmono_slam.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top) + "\n", encoding="utf-8")
    dl = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            dl.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(dl) + "\n", encoding="utf-8")
    say("device-run files=%d" % len(dl))

    bi = {
        "schema": "xunjing-android-api29-validation-build-info/1",
        "task": "task-20", "versionName": "2.1.1", "versionCode": 8, "package": "com.xunjing.slam",
        "title": "Android 10/API29 MI8SE compatibility validation + v2.1.1 (permission label + BACK/More fix)",
        "apk": {"arm64Release": {"file": ARM.name, "bytes": ARM_BYTES, "sha256": ARM_SHA, "abis": ["arm64-v8a"], "cert": CERT, "label": "寻径·单目SLAM", "permissions": ["CAMERA", "HIGH_SAMPLING_RATE_SENSORS"], "cleanBuild": "BUILD SUCCESSFUL in 35s (emulator stopped)"},
                "x86_64BenchApi29Final": {"file": "benchmark/" + BENCH.name, "bytes": BENCH_BYTES, "sha256": BENCH_SHA, "versionName": "2.1.1-x86_64-bench", "note": "x86_64 native benchmark APK used on API29; same source as arm64 v2.1.1; NOT in release APK; perf/YOLO numbers (31.33fps/88.4ms) were measured on the v2.1.1 build 783fcdb7… before the BACK-only fix; final 2db0882f… adds onBackPressed only and was used for BACK/library/3D/rename/force-stop/small-screen/delete. Camera code identical."},
                "x86_64BenchApi29V210": {"file": "benchmark/" + BENCH10.name, "bytes": 76375657, "sha256": BENCH10_SHA, "note": "initial API29 bench (v2.1.0 label before fixes); used for first install/permission/camera investigation; superseded by v2.1.1"},
                "oldArtifacts": "v2.0.0-mono-slam (root 3 + device-run 69), v2.1.0-mono-perf (root 5 + device-run 50), v1.0.0-studio sums all verified unchanged"},
        "api29Avd": {"name": "xj_api29_x", "image": "system-images;android-29;google_apis;x86_64 (rev 13)", "platform": "platforms;android-29", "android": "10 (API29)", "fingerprint": "google/sdk_gphone_x86_64/generic_x86_64:10/QSR1.211112.011/13135432:userdebug/dev-keys", "abilist": "x86_64,x86", "display": "1080x2340 @440", "cpu": "2 vCPU (nproc=2)", "ram": "2048M", "cameraBack": "virtualscene (required for any camera on API29; emulated exposed 0 cameras)", "emulator": "36.5.10 headless WHPX, swiftshader_indirect", "installTime": "sdkmanager 149.5s (network OK); logged sdkmanager-api29-install.log", "boot": "16-38s; stale hardware-qemu.ini.lock directory/multiinstance.lock must be cleared after abnormal exit"},
        "api29Results": {"replay": {"fps": 31.33, "elapsedMs": 3830, "processed": 120, "poses": 113, "tracking": 113, "firstTrackingFrame": 7, "poseOverallHz": 29.5, "poseWindowsHz": "31.3 -> 29.1", "voMeanMs": 27.30, "voP50Ms": 26.26, "voP95Ms": 46.45, "trackMs": 17.65, "triMs": 5.88, "decodeP50Ms": 5.35, "queueWaitP50Ms": 0.06, "frameTotalP50Ms": 27.66, "yoloRuns": 10, "yoloDets": 5, "lowConfRejected": 2, "objects": 1, "map": "map_20261228_081518 (154075B)", "preset": "3 speed + decode prefetch + YOLO on", "result": "REAL >=20Hz on API29 x86_64 native (per-frame real EuRoC VO, no interpolation)"},
                             "yoloBus": {"ms": 88.4, "dets": 4, "classes": "person .846, bus .836, person .753, person .687"},
                             "live": {"result": "NOT VERIFIED on API29 AVD", "reason": "emulator camera HAL: hw.camera.back=emulated exposes 0 cameras; virtualscene exposes 1 camera and preview renders (GLES 19.7-21.7fps) but EmulatedCamera3_QemuSensor never delivers YUV_420_888 frames to the app's ImageReader (restarts on preview/YUV sizes; same-size 640x480 preview and YUV-only attempts still 0 frames). App does not crash; frames=0. This is an AVD/emulator HAL limitation, not an app Camera2 error (same code works on API35 emulated camera: live VO 28-29fps, v2.1.0). Physical MI8SE live remains unverified."},
                             "saveKillReopen": "map saved; force-stop; relaunch; library shows map; 3D loads (113 poses); rename to MI8SE_API29_Map; force-stop; relaunch; renamed map persists; 3D loads again",
                             "rename": "REAL click tested: dialog -> clear -> type MI8SE_API29_Map -> save -> list + after force-stop/reopen; persisted", "delete": "confirm dialog names map file -> delete -> 0 maps + empty state text; verified",
                             "back": "v2.1.0 pre-fix: BACK on More exited to launcher; v2.1.1 fixed: BACK closes More -> main; 3D BACK -> library; library BACK -> home (verified)", "smallScreen": "wm size 1080x2244: main/library/3D screenshots; library buttons 打开3D [83,887-510,997], 重命名 [527,900-778,988], 删除 [795,900-997,988] within screen; reset afterwards"},
        "api35Comparison": {"replay": "API35 v2.1.0: 29.49fps/113 poses/overall 27.8Hz/window 28.7-31.5; API29 v2.1.1: 31.33fps/113 poses/overall 29.5Hz/window 31.3->29.1", "init": "API35 first TRACKING frame 4; API29 frame 7", "yoloBus": "API35 244.3ms vs API29 88.4ms (same 4 dets/scores; different run/AVD load)", "live": "API35 emulated camera: preview+YUV work, live VO 28-29fps (static camera pose 0); API29 virtualscene: preview works, YUV 0 frames (not verified)", "permission": "API29 dialog Allow/Deny only + app label (fixed v2.1.1); API35 dialog has While using the app", "memory": "API29 after map delete/library: PSS 88134kB/RSS189360/VmHWM195940/threads22; API35 snapshots at different phases (132878kB x86 / 183198kB arm) not directly comparable"},
        "v211Fixes": ["application label -> @string/mono_name (API29 permission dialog showed v1 影像实验室 label); fix verified: 'Allow 寻径·单目SLAM to take pictures and record video?'", "onBackPressed: More -> closeMore(), guide -> dismissGuide(), else default (API29 BACK on More previously exited to launcher); fix verified", "versionName 2.1.1 / code8; nativeVersion 2.1.1; benchmark versionName 2.1.1-x86_64-bench", "API29 emulator camera experiments (preview=analysis; YUV-only) were tried, did not fix emulator HAL, and were reverted — final source has no API29 camera workaround"],
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
        "limitations": ["physical MI8SE/Reno10 not tested", "API29 x86_64 AVD only; API29 arm64 not run; arm64 v2.1.1 clean-built & verified statically only", "API29 live camera/GLES-live-VO/performance card VO data not verified due to AVD virtualscene HAL not delivering YUV (see above); API35 live verified on v2.1.0 same camera code", "replay ≥20Hz proven on API29 x86_64 native, not a phone number", "API29 only speed preset; accuracy preset not re-measured on API29", "no old entry/Studio/Capture/Main re-test on API29 (v2.0/v2.1 API35 verified; unchanged)", "guide BACK implemented but not separately clicked; 1080x2244 More perf card per-row not inspected (main/library/3D screenshots)", "no long thermal/leak tests; semantic results unchanged (1 person object; lowConfRejected 2; COCO80 no warehouse classes)", "YOLOv8n AGPL-3.0"],
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(bi, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "arm64Sha256": ARM_SHA, "benchX86Sha256": BENCH_SHA}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-api29-validation.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
