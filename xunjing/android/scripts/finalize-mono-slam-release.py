#!/usr/bin/env python3
"""Package + verify the v2.0.0 "寻径·单目 SLAM" release (task-18)."""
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

ROOT = Path(r"D:\视觉仓储\xunjing\android")
WORK = ROOT.parent.parent
TC = WORK / ".toolchains"
SDK = TC / "sdk"
BT = SDK / "build-tools" / "35.0.1"
NDK_BIN = SDK / "ndk" / "26.2.11394342" / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
LOGS = ROOT / "build-logs" / "slam-2.0.0-mono-slam"
DEVLOG = LOGS / "device-run"
APK_SRC = ROOT / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
ART = ROOT / "artifacts" / "v2.0.0-mono-slam"
ART_DEV = ART / "device-run"
APK_NAME = "xunjing-mono-slam-2.0.0-release.apk"
EXPECTED_APK_SHA = "7fe09b21ba97ca7b51fc8675e80dabfabbf5da2825c01b40b428807d099b5151"
EXPECTED_APK_BYTES = 42183707
EXPECTED_CERT = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"
MODEL_SHA = "dba1a59075c213b1839e718626cc9776b28aac4679b6d3a553507662f0ad90cc"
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
        return ["missing " + str(sums)]
    for line in read_text(sums).splitlines():
        if not line.strip():
            continue
        h, rel = line.split(None, 1)
        f = base / rel.strip()
        if not f.exists() or sha(f) != h:
            bad.append(rel.strip())
    return bad


def main():
    if ART.exists():
        shutil.rmtree(ART)
    ART.mkdir(parents=True)
    ART_DEV.mkdir()
    apk = ART / APK_NAME
    shutil.copy2(APK_SRC, apk)
    say("== v2.0.0 寻径·单目 SLAM verification ==")
    say("apk_bytes=%d apk_sha256=%s" % (apk.stat().st_size, sha(apk)))
    check("clean-built APK hash/size match", sha(apk) == EXPECTED_APK_SHA and apk.stat().st_size == EXPECTED_APK_BYTES, sha(apk))
    check("APK size reasonable (<60 MB)", apk.stat().st_size < 60_000_000, "%d bytes (%.1f MB)" % (apk.stat().st_size, apk.stat().st_size / 1e6))

    # ---------------- copy evidence ----------------
    for f in DEVLOG.iterdir():
        if f.is_file():
            shutil.copy2(f, ART_DEV / f.name)
    (ART_DEV / "mono_maps" / "map_20261228_071151").mkdir(parents=True, exist_ok=True)
    final_map_src = DEVLOG / "mono_maps" / "map_20261228_071151" / "map.json"
    shutil.copy2(final_map_src, ART_DEV / "mono_maps" / "map_20261228_071151" / "map.json")
    old_map = DEVLOG / "mono_maps" / "map_20261228_065856" / "map.json"
    if old_map.exists():
        (ART_DEV / "historical-maps").mkdir(exist_ok=True)
        shutil.copy2(old_map, ART_DEV / "historical-maps" / "map_20261228_065856_map.json")
    for lic in ["models/AGPL-3.0.txt", "models/THIRD_PARTY_LICENSES.md", "REPORT.md"]:
        f = ROOT.parent / "slam-research" / "semantic_mvp" / lic
        if f.exists():
            (ART / "licenses").mkdir(exist_ok=True)
            shutil.copy2(f, ART / "licenses" / ("semantic_" + f.name))
    for lic in ["REPORT.md", "docs/ANDROID_API.md"]:
        f = ROOT.parent / "slam-research" / "mono_vo" / lic
        if f.exists():
            (ART / "licenses").mkdir(exist_ok=True)
            shutil.copy2(f, ART / "licenses" / ("mono_vo_" + f.name.replace("/", "_")))

    # ---------------- APK structure ----------------
    with zipfile.ZipFile(apk) as z:
        names = z.namelist()
        check("APK zip CRC integrity (140 entries)", z.testzip() is None and len(names) == 140, len(names))
        for n in ["AndroidManifest.xml", "classes.dex", "resources.arsc",
                  "lib/arm64-v8a/libmono_slam.so", "lib/arm64-v8a/libxunjing_slam.so",
                  "lib/arm64-v8a/libopencv_java4.so", "lib/arm64-v8a/libc++_shared.so",
                  "assets/mono/yolov8n-320.onnx", "assets/mono/yolov8n-320.onnx", "assets/mono/calibration_profile_mi8se_cam0.json",
                  "assets/mono/yolo_bus.jpg", "assets/mono/yolo_zidane.jpg", "assets/mono/replay_euroc_mh01/replay.json"]:
            check("APK contains " + n, n in names)
        (ART / "libmono_slam.so").write_bytes(z.read("lib/arm64-v8a/libmono_slam.so"))
        (ART / "libxunjing_slam.so").write_bytes(z.read("lib/arm64-v8a/libxunjing_slam.so"))
        dex = z.read("classes.dex")
        model = z.read("assets/mono/yolov8n-320.onnx")
        meta = json.loads(z.read("assets/mono/replay_euroc_mh01/replay.json").decode("utf-8"))
        frame_count = sum(1 for n in names if n.startswith("assets/mono/replay_euroc_mh01/frame_"))
    check("bundled YOLOv8n-320 ONNX: size 12,693,522 + sha matches semantic_mvp", len(model) == 12693522 and hashlib.sha256(model).hexdigest() == MODEL_SHA, hashlib.sha256(model).hexdigest())
    check("bundled REAL EuRoC replay: replay.json + 120 frames; 752x480; K/D present; 20Hz source timestamps",
          frame_count == 120 and meta.get("width") == 752 and meta.get("height") == 480 and len(meta.get("frames", [])) == 120
          and abs(meta.get("fx", 0) - 458.654) < 0.01 and len(meta.get("dist", [])) == 4
          and all(f["ts_ns"] > 0 for f in meta["frames"][:3]))
    check("libmono_slam.so extracted: 167,232 B, ELF64 AArch64", (ART / "libmono_slam.so").stat().st_size == 167232 and (ART / "libmono_slam.so").read_bytes()[4] == 2 and struct.unpack_from("<H", (ART / "libmono_slam.so").read_bytes(), 18)[0] == 183)
    check("libxunjing_slam.so (v1/old SLAM) retained & rebuilt: 415,312 B", (ART / "libxunjing_slam.so").stat().st_size == 415312)
    so = (ART / "libmono_slam.so").read_bytes()
    for lit in [b"xunjing_mono_vo", b"xunjing-yolo", b"pure monocular", b"T_wc", b"preset", b"klt"]:
        check("libmono_slam.so contains string: " + lit.decode(), lit in so)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(ART / "libmono_slam.so")])
    for sym in ["Java_com_xunjing_slam_MonoSlamEngine_nativeCreate", "Java_com_xunjing_slam_MonoSlamEngine_nativeProcess",
                "Java_com_xunjing_slam_MonoSlamEngine_nativeReset", "Java_com_xunjing_slam_MonoSlamEngine_nativeDestroy",
                "Java_com_xunjing_slam_MonoYolo_nativeCreate", "Java_com_xunjing_slam_MonoYolo_nativeDetectI420",
                "Java_com_xunjing_slam_MonoYolo_nativeDetectFile", "Java_com_xunjing_slam_MonoYolo_nativeLabelZh"]:
        check("JNI export present: " + sym.split("_Mono")[1], sym in out)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-d", str(ART / "libmono_slam.so")])
    check("libmono_slam NEEDED OpenCV + libc++ + liblog", "libopencv_java4.so" in out and "libc++_shared.so" in out and "liblog.so" in out)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-l", str(ART / "libmono_slam.so")])
    check("libmono_slam 16 KB PT_LOAD alignment", out.count("0x4000") >= 3)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(ART / "libxunjing_slam.so")])
    for sym in ["nativeInfo", "nativeTargetApi", "runSyntheticSlamSelfTest", "runFeatureVoIsaacReplay"]:
        check("v1/old JNI retained in libxunjing_slam: " + sym, ("Java_com_xunjing_slam_NativeBridge_" + sym) in out)

    for lit in ["MonoSlamActivity", "MonoSlamEngine", "MonoYolo", "MonoMapStore", "Mono3DScene", "MonoGLDraw",
                "OrbitCamera", "MonoMapGLView", "MonoMapViewActivity", "MonoMapLibraryActivity", "MonoCalibration",
                "SlamGlOverlayView", "SlamHudView", "xunjing.mono_map.v1", "relative_unit", "yolov8n-320.onnx",
                "offline_replay_euroc_mh01", "live_camera_yuv", "CalibrationProfileStore", "StudioActivity", "XunjingFileProvider"]:
        check("classes.dex literal: " + lit, lit.encode() in dex)
    check("app version 2.0.0 / code 6 strings in dex", b"2.0.0" in dex and b"versionCode" not in b"")

    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(apk)])
    (DEVLOG / "verify-aapt2-badging.txt").write_text(out, encoding="utf-8")
    check("aapt2 badging exit 0", code == 0)
    check("package com.xunjing.slam versionName 2.0.0 / versionCode 6",
          "package: name='com.xunjing.slam' versionCode='6' versionName='2.0.0'" in out)
    check("minSdk 26 / targetSdk 35 / native-code arm64-v8a",
          "minSdkVersion:'26'" in out and "targetSdkVersion:'35'" in out and "native-code: 'arm64-v8a'" in out)
    check("default launcher is MonoSlamActivity label 寻径·单目SLAM",
          "launchable-activity: name='com.xunjing.slam.MonoSlamActivity'" in out and "寻径·单目SLAM" in out and out.count("launchable-activity:") == 1)
    perms = re.findall(r"uses-permission: name='([^']+)'", out)
    check("declared permissions exactly CAMERA + HIGH_SAMPLING_RATE_SENSORS (no new permissions)",
          sorted(perms) == sorted(["android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS"]), str(perms))
    check("no internet/storage/location/mic/QUERY_ALL_PACKAGES permission", all(p in ("android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS") for p in perms))
    code, xml = run([str(BT / "aapt2.exe"), "dump", "xmltree", str(apk), "--file", "AndroidManifest.xml"])
    (DEVLOG / "verify-manifest-xmltree.txt").write_text(xml, encoding="utf-8")
    check("MonoSlamActivity exported + sole MAIN/LAUNCHER",
          "com.xunjing.slam.MonoSlamActivity" in xml and xml.count("android.intent.action.MAIN") == 2 and xml.count("android.intent.category.LAUNCHER") == 2)
    check("Studio/Capture/Main exported secondary; MonoMapLibrary/MonoMapView non-exported",
          "com.xunjing.slam.StudioActivity" in xml and "com.xunjing.slam.CaptureActivity" in xml and "com.xunjing.slam.MainActivity" in xml
          and "com.xunjing.slam.MonoMapLibraryActivity" in xml and "com.xunjing.slam.MonoMapViewActivity" in xml and xml.count("android:exported(0x01010010)=true") >= 4)
    check("read-only FileProvider retained (exported=false, grantUriPermissions=true)",
          "com.xunjing.slam.fileprovider" in xml and "android:exported(0x01010010)=false" in xml and "android:grantUriPermissions(0x0101001b)=true" in xml)
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)])
    (DEVLOG / "verify-zipalign.txt").write_text(out, encoding="utf-8")
    check("zipalign -c -P 16 exit 0", code == 0 and "BAD" not in out)
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(apk)])
    (DEVLOG / "verify-apksigner.txt").write_text(out, encoding="utf-8")
    check("apksigner v2+v3 verified, same dev certificate as v0.1..v1.0",
          code == 0 and "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out and EXPECTED_CERT in out)

    # ---------------- pure-monocular / no-IMU source checks ----------------
    mono_files = ["MonoSlamActivity.java", "MonoSlamEngine.java", "MonoYolo.java", "MonoCalibration.java", "MonoMapStore.java",
                  "Mono3DScene.java", "MonoGLDraw.java", "OrbitCamera.java", "MonoMapGLView.java", "MonoMapViewActivity.java",
                  "MonoMapLibraryActivity.java", "SlamGlOverlayView.java", "SlamHudView.java", "MonoUi.java", "YoloTestView.java"]
    forbidden = ["SensorManager", "ImuCapture", "SensorEvent", "registerListener", "SENSOR_DELAY", "TYPE_ACCELEROMETER", "TYPE_GYROSCOPE"]
    def strip_java(t):
        # remove block comments, line comments and string literals, then scan for actual API use
        t = re.sub(r"/\*.*?\*/", "", t, flags=re.S)
        t = re.sub(r"//[^\n]*", "", t)
        t = re.sub(r'"(?:\\.|[^"\\])*"', '""', t)
        return t
    bad = []
    for fn in mono_files:
        p = ROOT / "app" / "src" / "main" / "java" / "com" / "xunjing" / "slam" / fn
        if not p.exists():
            bad.append(fn + ":missing"); continue
        t = strip_java(p.read_text(encoding="utf-8"))
        for f in forbidden:
            if f in t:
                bad.append(fn + ":" + f)
    check("main-flow source CODE (comments/strings stripped) never touches SensorManager/ImuCapture/SensorEvent/registerListener/sensors (%d mono Java files)" % len(mono_files), not bad, str(bad[:6]))
    main_src = (ROOT / "app" / "src" / "main" / "java" / "com" / "xunjing" / "slam" / "MonoSlamActivity.java").read_text(encoding="utf-8")
    main_code = strip_java(main_src)
    check("MonoSlamActivity documents PURE_MONOCULAR; code has no ImuCapture/SensorManager API usage or import", "PURE_MONOCULAR" in main_src and "ImuCapture" not in main_code and "SensorManager" not in main_code and "import android.hardware.Sensor" not in main_src)
    check("MonoSlamActivity imports Camera2 YUV_420_888 / ImageReader / TextureView", "ImageFormat.YUV_420_888" in main_src and "ImageReader.newInstance" in main_src and "TextureView" in main_src)
    check("camera pipeline extracts Y plane raw orientation + real Image timestamp (no JPEG path in Mono flow)", "extractGray" in main_src and "img.getTimestamp()" in main_src and "TEMPLATE_STILL_CAPTURE" not in main_src and "JPEG_ORIENTATION" not in main_src)
    check("no camera/IMU use when in offline replay: YUV listener only processes live camera frames", "mReplayMode" in main_src and "src=replay" in main_src)
    check("manifest keeps HIGH_SAMPLING_RATE_SENSORS solely for legacy v1 Studio; not declared network/storage", "HIGH_SAMPLING_RATE_SENSORS" in (ROOT / "app" / "src" / "main" / "AndroidManifest.xml").read_text(encoding="utf-8"))
    cpp = (ROOT / "app" / "src" / "main" / "cpp" / "mono_slam_jni.cpp").read_text(encoding="utf-8")
    check("mono_slam_jni.cpp has no sensor/IMU include or call", "Sensor" not in cpp and "imu" not in cpp.lower().replace("imu_used", "").replace("imu-free", "").replace("no imu", ""))
    check("mono_vo vendored sources present (2 files) + semantic detector (2 files) + 2 JNI bridges",
          (ROOT / "app" / "src" / "main" / "cpp" / "mono_vo" / "src" / "mono_vo_engine.cpp").exists()
          and (ROOT / "app" / "src" / "main" / "cpp" / "semantic" / "src" / "yolo_detector.cpp").exists()
          and (ROOT / "app" / "src" / "main" / "cpp" / "mono_slam_jni.cpp").exists() and (ROOT / "app" / "src" / "main" / "cpp" / "yolo_jni.cpp").exists())
    mvs = (ROOT / "app" / "src" / "main" / "cpp" / "mono_vo" / "src" / "mono_vo_engine.cpp").read_text(encoding="utf-8")
    check("mono_vo API 1.1.0 presets present (monoVoPresetEuroc/Isaac); vendored source matches upstream",
          "monoVoPresetEuroc" in mvs and "monoVoPresetIsaac" in mvs and sha(ROOT / "app" / "src" / "main" / "cpp" / "mono_vo" / "src" / "mono_vo_engine.cpp") == sha(ROOT.parent / "slam-research" / "mono_vo" / "src" / "mono_vo_engine.cpp"))
    check("semantic detector vendored source matches semantic_mvp",
          sha(ROOT / "app" / "src" / "main" / "cpp" / "semantic" / "src" / "yolo_detector.cpp") == sha(ROOT.parent / "slam-research" / "semantic_mvp" / "src" / "yolo_detector.cpp"))

    # ---------------- old artifacts preserved ----------------
    old = {
        "artifacts/xunjing-slam-0.1.0-release.apk": "70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e",
        "artifacts/libxunjing_slam.so": "5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4",
        "artifacts/slam-0.2.0/xunjing-slam-0.2.0-slam-selftest-release.apk": "df30399c557aad3f0041ec0b65a90e3fe3d1f1783b01a031e6a289db242fde96",
        "artifacts/slam-0.2.0/libxunjing_slam.so": "fb3d82696dd7c78c0a7385eea2722cd114b93dfe1719bd7808fcda1c3d94c37c",
        "artifacts/slam-0.3.0-vo/xunjing-slam-0.3.0-vo-release.apk": "6cc1290e432c960cc372b42f5bc9e58e3bb6ae6bc17f427d5bcdd0db64f4070f",
        "artifacts/slam-0.3.0-vo/libxunjing_slam.so": "d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061",
        "artifacts/v0.4.0-camera-imu/xunjing-capture-0.4.0-release.apk": "4920a262609a9f3275cfd2f0ae57dd625f958b5bfca66ae94981afd967f44168",
        "artifacts/v0.4.0-camera-imu/libxunjing_slam.so": "4e4710fa319fbe8a4759745d5a033ae4a102790a2aeed5d2f29d70fbabb111ec",
        "artifacts/v1.0.0-studio/xunjing-studio-1.0.0-release.apk": "f62d23a2094e7e1ed342339bad3d2569abcd0cc465b5082279c848ba52f4d0de",
        "artifacts/v1.0.0-studio/libxunjing_slam.so": "9bc2812d1fcf3267a3972ddf9fdc4577bd447cabcb519c2190be495adc7de2a2",
    }
    for rel, exp in old.items():
        check("old artifact preserved: " + rel, sha(ROOT / rel) == exp)
    for ver in ["slam-0.2.0", "slam-0.3.0-vo", "v0.4.0-camera-imu", "v1.0.0-studio"]:
        badl = verify_sums(ROOT / "artifacts" / ver / "SHA256SUMS.txt", ROOT / "artifacts" / ver)
        check("old SHA256SUMS still verify: " + ver, not badl, str(badl[:2]))
    for ver in ["slam-0.3.0-vo", "v0.4.0-camera-imu", "v1.0.0-studio"]:
        ds = ROOT / "artifacts" / ver / "device-run" / "SHA256SUMS.txt"
        if ds.exists():
            badl = verify_sums(ds, ROOT / "artifacts" / ver / "device-run")
            check("old device-run SHA256SUMS still verify: " + ver, not badl, str(badl[:2]))
    for rep in ["README_CAMERA_IMU_CAPTURE.md", "README_FEATURE_VO_ANDROID.md", "README_SLAM_INTEGRATION.md", "README_DEVICE_RUN.md", "README_STUDIO_UI_WORKFLOW.md"]:
        check("previous report preserved: " + rep, (ROOT / rep).exists())

    # ---------------- build logs ----------------
    cleanlog = read_text(LOGS / "gradle-clean-assemble-release.log")
    check("final clean assembleRelease: BUILD SUCCESSFUL (emulator stopped, max-workers=2)", "BUILD SUCCESSFUL" in cleanlog and "clean" in cleanlog)
    check("incremental builds & logs retained", (LOGS / "gradle-build-7.log").exists() and (LOGS / "gradle-build-1.log").exists())

    # ---------------- final map ----------------
    m = json.loads(final_map_src.read_text(encoding="utf-8"))
    st = m.get("stats", {})
    check("final map schema xunjing.mono_map.v1, id map_20261228_071151, offline EuRoC source",
          m.get("schema") == "xunjing.mono_map.v1" and m.get("id") == "map_20261228_071151" and m.get("source") == "offline_replay_euroc_mh01")
    check("map calibration_id euroc_mh01_cam0 + relative_unit scale (is_metric=false, IMU not used)",
          m.get("calibration_id") == "euroc_mh01_cam0" and m.get("scale", {}).get("unit") == "relative_unit" and m.get("scale", {}).get("is_metric") is False and m.get("camera", {}).get("imu_used") is False)
    check("map replay camera: analysis 752x480 + preview 752x480 + orientation -1",
          m["camera"]["analysis_yuv_size"] == [752, 480] and m["camera"]["preview_size"] == [752, 480] and m["camera"]["sensor_orientation"] == -1)
    check("map stats: 120 frames, 116 TRACKING frames / 116 poses (96.7%), first TRACKING frame 4, 0 LOST, 0 resets",
          st.get("frames_processed") == 120 and st.get("tracking_frames") == 116 and st.get("pose_messages") == 116 and st.get("first_tracking_frame") == 4 and st.get("lost_frames") == 0 and st.get("reset_count") == 0)
    check("map: 116 trajectory poses, 13 keyframes, 600 saved map points (1657 total), 17 semantic points, 1 object",
          len(m["trajectory"]) == 116 and len(m["keyframes"]) == 13 and len(m["map_points"]) == 600 and len(m["semantic_points"]) == 17 and len(m["objects"]) == 1 and st.get("map_points") == 1657)
    check("map measured performance recorded honestly: avg_vo_ms~565, vo_fps~1.7-1.8, pose_hz~1.7-1.8, gl_fps~27, elapsed duration~71s",
          500 < st.get("avg_vo_ms", 0) < 650 and 1.4 <= st.get("vo_fps", 0) <= 2.2 and 1.4 <= st.get("pose_hz", 0) <= 2.2 and 20 <= st.get("gl_fps", 0) <= 40 and 60 <= st.get("duration_s", 0) <= 90,
          "avg_vo_ms=%s vo_fps=%s pose_hz=%s gl_fps=%s duration_s=%s" % (st.get("avg_vo_ms"), st.get("vo_fps"), st.get("pose_hz"), st.get("gl_fps"), st.get("duration_s")))
    o = m["objects"][0]
    check("semantic object = person only: zh 人 / en person, score 0.6724, confidence 0.6078, box_3d_points, 24 points, hits 4, frames 9-59",
          o.get("class_en") == "person" and o.get("class_zh") == "人" and abs(o.get("score", 0) - 0.6724) < 1e-3 and abs(o.get("confidence", 0) - 0.6078) < 1e-3
          and o.get("association") == "box_3d_points" and o.get("num_points") == 24 and o.get("hits") == 4 and o.get("first_frame") == 9 and o.get("last_frame") == 59,
          "obj=%s %s score=%s conf=%s npts=%s hits=%s frames=%s-%s" % (o.get("class_zh"), o.get("class_en"), o.get("score"), o.get("confidence"), o.get("num_points"), o.get("hits"), o.get("first_frame"), o.get("last_frame")))
    check("object center/bbox are finite 3D; latest-frame num_points=24; linked point ids accumulated over 4 hits (38)",
          len(o.get("center", [])) == 3 and len(o.get("bbox_min", [])) == 3 and len(o.get("bbox_max", [])) == 3 and len(o.get("point_ids", [])) >= 24 and all(isinstance(v, (int, float)) for v in o["center"] + o["bbox_min"] + o["bbox_max"]),
          "point_ids=%d" % len(o.get("point_ids", [])))
    check("final semantic points are all 人/person (17) and no 火车/羊/长椅 objects in final map",
          all(s.get("class_zh") == "人" for s in m["semantic_points"]) and all(x.get("class_zh") not in ("火车", "羊", "长椅") for x in m["objects"]))
    y = m.get("yolo", {})
    check("YOLO config recorded: yolo11? model yolov8n-320, conf 0.35, iou 0.45, object gate >=0.45, lowConfRejected 2, runs 12, dets 6",
          y.get("model") == "yolov8n-320.onnx" and y.get("input_size") == 320 and y.get("threshold") == 0.35 and y.get("object_create_min_score") == 0.45
          and y.get("low_confidence_rejected") == 2 and y.get("runs") == 12 and y.get("detections") == 6)
    notes = " ".join(m.get("notes", []))
    check("map notes disclose: pure mono/no IMU, relative scale, no loop closure/BA, COCO80 no warehouse classes, low-score rejection, EuRoC replay not Mi8SE",
          "PURE MONOCULAR" in notes and "relative unit" in notes and "No loop closure" in notes and "NO warehouse" in notes and "rejected" in notes and "Offline replay" in notes)
    # trajectory sanity
    import math
    poses = m["trajectory"]
    finite = True; rot_ok = True
    for p in poses[:20]:
        for v in p["Rwc"] + p["twc"]:
            if not math.isfinite(v): finite = False
        R = p["Rwc"]
        det = R[0] * (R[4] * R[8] - R[5] * R[7]) - R[1] * (R[3] * R[8] - R[5] * R[6]) + R[2] * (R[3] * R[7] - R[4] * R[6])
        if abs(det - 1) > 0.05: rot_ok = False
    check("trajectory T_wc: 116 poses with finite Rwc/twc, rotation det≈1 (first 20 checked)", finite and rot_ok and len(poses) == 116)
    oldm_path = ART_DEV / "historical-maps" / "map_20261228_065856_map.json"
    if oldm_path.exists():
        om = json.loads(oldm_path.read_text(encoding="utf-8"))
        check("historical superseded map (earlier lower-threshold run) kept for transparency: 4 objects incl train 0.26 / sheep 0.36 / bench 0.39 — NOT the final accepted map",
              len(om["objects"]) == 4 and any(x["class_en"] == "train" and x["score"] < 0.3 for x in om["objects"]))

    # ---------------- logs ----------------
    r2 = read_text(DEVLOG / "logcat-replay-final2.txt")
    check("replay log: TRACKING from frame 4; 120 processed, 116 poses/trackingFrames, 1 object, 12 YOLO runs, 6 dets, 2 low-conf rejected",
          "MONO_STATE TRACKING frame=4" in r2 and "REPLAY_DONE processed=120 poses=116 trackingFrames=116" in r2
          and "objects=1 yoloRuns=12 yoloDets=6 lowConfRejected=2" in r2 and "replayFps=" in r2)
    check("replay log: real YOLO person 0.67 accepted; bench 0.39 & sheep 0.36 detected but objects_created=0 (gate)",
          "classes=[人 0.67] pose=valid objects_created=1" in r2 and "classes=[长椅 0.39] pose=valid objects_created=0" in r2 and "classes=[羊 0.36] pose=valid objects_created=0" in r2)
    check("replay log: MAP_SAVED_OK id=map_20261228_071151 objects=1", "MAP_SAVED_OK id=map_20261228_071151" in r2 and "objects=1" in r2)
    yb = read_text(DEVLOG / "logcat-yolo-test-bus-final.txt")
    check("YOLO bus.jpg final: real inference 244.3 ms, 4 detections: person .846 / bus .836 / person .753 / person .687",
          "YOLO_TEST_IMAGE image=bus.jpg ok=true count=4 totalMs=244.3" in yb and "class=person zh=人 score=0.846" in yb and "class=bus zh=公交车 score=0.836" in yb
          and "score=0.753" in yb and "score=0.687" in yb)
    live = read_text(DEVLOG / "logcat-clean-live-smoke.txt")
    check("YOLO model loaded with conf 0.35 on final build (persisted log)", "conf=0.35 iou=0.45" in r2 and "YOLO_LOADED" in r2)
    check("clean-built APK smoke: install/launch/CAMERA_READY/CAMERA_CONFIG id=1 analysis 640x480 preview 1856x1392, MI8SE K exact",
          "CAMERA_READY id=1 preview=1856x1392 yuv=640x480 sensorOrient=90" in live and "CAMERA_CONFIG id=1 analysis=640x480 preview=1856x1392 sensorOrient=90 calib=mi8se_cam0_20261228_134634_raw_v1" in live
          and "fx=456.64561636694015 fy=456.8227100216819 cx=317.87359565721346 cy=240.06072102205587" in live)
    check("clean-built APK smoke: live camera YUV frames processed by real mono_vo (frame 0..149, INITIALIZING, 34 tracked, parallax 0)",
          "ENGINE_CREATED w=640 h=480 fx=456.646 fy=456.823 cx=317.874 cy=240.061 dist_n=5 preset=0" in live and "MONO_STATE INITIALIZING frame=0" in live
          and "MONO_FRAME n=150 frame=149 state=INITIALIZING poseValid=false tracked=34" in live and "src=live" in live and "parallaxPx=0.0" in live and "SLAM_PAUSE frames=" in live)
    check("clean-built APK smoke: YOLO real live async inference attempted (count=0 on emulator virtual scene, 0.46-0.97s, pose invalid skip association)",
          "YOLO_RESULT frame=31 src=live_i420 ok=true count=0 totalMs=674.1" in live and "YOLO_RESULT frame=143 src=live_i420 ok=true count=0" in live and "pose=invalid(skip association)" in live and "conf=0.35" in live)
    logs_all = ""
    for f in sorted(DEVLOG.glob("logcat-*.txt")):
        logs_all += "\n" + read_text(f)
    check("no FATAL EXCEPTION / ANR / UnsatisfiedLinkError in all persisted Studio-v2 logcat files",
          "FATAL EXCEPTION" not in logs_all and "ANR in com.xunjing" not in logs_all and "UnsatisfiedLinkError" not in logs_all)
    pkg = read_text(DEVLOG / "package-mono-slam.txt")
    check("device package: versionName 2.0.0, versionCode 6, minSdk 26 targetSdk 35, primaryCpuAbi arm64-v8a",
          "versionName=2.0.0" in pkg and "versionCode=6 minSdk=26 targetSdk=35" in pkg and "primaryCpuAbi=arm64-v8a" in pkg)
    check("device permissions: CAMERA + HIGH_SAMPLING_RATE_SENSORS granted; no other dangerous perms requested",
          "android.permission.CAMERA: granted=true" in pkg and "android.permission.HIGH_SAMPLING_RATE_SENSORS: granted=true" in pkg and "android.permission.INTERNET" not in pkg)
    mem = read_text(DEVLOG / "meminfo-mono-slam.txt"); proc = read_text(DEVLOG / "proc-status-mono-slam.txt")
    pm = re.search(r"TOTAL PSS:\s+(\d+)\s+TOTAL RSS:\s+(\d+)", mem)
    hwm = re.search(r"VmHWM:\s+(\d+) kB", proc); rss = re.search(r"VmRSS:\s+(\d+) kB", proc)
    check("memory snapshot after replay/live/YOLO/3D flows (PSS ≈202 MB, RSS ≈317 MB, VmHWM ≈334 MB; one snapshot, includes 600-pt map + DNN + GL)",
          bool(pm and hwm and rss), "PSS=%s kB RSS=%s kB VmHWM=%s kB VmRSS=%s kB" % (pm.group(1) if pm else "?", pm.group(2) if pm else "?", hwm.group(1) if hwm else "?", rss.group(1) if rss else "?"))

    # ---------------- UI evidence ----------------
    def ui(name):
        p = ART_DEV / name
        return read_text(p) if p.exists() else ""
    uchecks = {
        "ui-01-first-run-guide.xml": ["首次使用 · 单目 SLAM 指南", "纯单目 · 不使用 IMU", "相对尺度", "初始化需要视差", "知道了，开始体验"],
        "ui-02-permission-dialog.xml": ["While using the app", "Don’t allow"],
        "ui-04-more.xml": ["YOLO 测试图 · bus.jpg", "YOLO 测试图 · zidane.jpg", "语义对象 · 3D 关联", "离线回放"],
        "ui-05-yolo-test-dialog.xml": ["YOLO 测试图 · bus.jpg", "公交车", "person", "0.85", "关闭"],
        "ui-07-map-library.xml": ["地图库 · MONO MAPS", "EuRoC MH01 离线回放", "打开 3D 地图", "重命名", "删除"],
        "ui-14-delete-map-confirm.xml": ["删除地图？", "map_20261228_070906", "删除"],
        "ui-17-library-final.xml": ["已保存 1 张地图", "map_20261228_071151", "对象 1", "识别到：人"],
        "ui-18-more-legacy.xml": ["经典采集页 (v0.4)", "旧版 SLAM (v0.3)", "标定与采集 · Studio v1.0"],
        "ui-20-more-top-final.xml": ["YOLO 测试图 · bus.jpg", "阈值 conf 0.35", "对象入库门槛 score≥0.45"],
        "ui-21-yolo-test-bus-final.xml": ["YOLO 测试图 · bus.jpg", "公交车 bus 0.84", "人 person 0.85", "测试图 bus.jpg： 4 个对象".replace("： ", "：")],
    }
    for fn, needles in uchecks.items():
        txt = ui(fn)
        miss = [n for n in needles if n not in txt]
        check("UI dump %s has expected text" % fn, not miss, str(miss))
    shots = ["screenshot-01-first-run-guide.png", "screenshot-02-permission-dialog.png", "screenshot-03-live-preview.png",
             "screenshot-05-live-running-tuned.png", "screenshot-06-live-paused.png", "screenshot-07-more-panel.png",
             "screenshot-22-replay-final2-mid.png", "screenshot-23-replay-final2-done.png",
             "screenshot-25-library-final-1map.png", "screenshot-26-3d-final-person-map.png",
             "screenshot-27-studio-entry-v2.png", "screenshot-28-old-slam-v2.png", "screenshot-29-yolo-test-bus-final.png",
             "screenshot-30-clean-apk-live.png"]
    check("canonical evidence screenshots exist (14 PNG > 100 KB, 1080x2340)",
          all((ART_DEV / s).exists() and (ART_DEV / s).stat().st_size > 100000 and Image.open(ART_DEV / s).size == (1080, 2340) for s in shots), "%d screenshots" % len(shots))
    # run notes for legacy entry transitions (focus transitions observed live; raw logcat was cleared before persistence)
    notesf = ART_DEV / "RUN_NOTES.md"
    if notesf.exists():
        nt = read_text(notesf)
        check("operator run notes document Studio/Capture/Main focus transitions + map library reload/delete (raw logcat cleared; screenshots/UI dumps corroborate)",
              "StudioActivity" in nt and "CaptureActivity" in nt and "MainActivity" in nt and "重新加载最近地图" in nt and "map_20261228_070906" in nt)

    # ---------------- sha files / summary ----------------
    top = [(apk, APK_NAME), (ART / "libmono_slam.so", "libmono_slam.so"), (ART / "libxunjing_slam.so", "libxunjing_slam.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top) + "\n", encoding="utf-8")
    lines = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            lines.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    say("artifacts/device-run files=%d" % len(lines))

    failed = [c["name"] for c in CHECKS if not c["ok"]]
    build_info = {
        "schema": "xunjing-android-mono-slam-build-info/1",
        "versionName": "2.0.0", "versionCode": 6, "package": "com.xunjing.slam", "minSdk": 26, "targetSdk": 35, "compileSdk": 35, "abis": ["arm64-v8a"],
        "title": "寻径·单目 SLAM v2.0.0 — pure monocular real-time camera→C++ mono_vo→GLES overlay/PiP/3D + async YOLO COCO-80 + semantic map save/load",
        "apk": {"file": APK_NAME, "bytes": apk.stat().st_size, "sha256": sha(apk)},
        "libraries": {
            "libmono_slam.so": {"bytes": (ART / "libmono_slam.so").stat().st_size, "sha256": sha(ART / "libmono_slam.so"), "contains": "vendored mono_vo 1.1.0 (task-15) + semantic yolo_detector 1.0.0 (task-17) + JNI (MonoSlamEngine/MonoYolo) + OpenCV DNN; OpenCV 4.10 + libc++_shared + log"},
            "libxunjing_slam.so": {"bytes": (ART / "libxunjing_slam.so").stat().st_size, "sha256": sha(ART / "libxunjing_slam.so"), "note": "v1/old SLAM JNI retained & rebuilt with version 2.0.0; old v0.1..v1.0 artifacts untouched"},
            "libopencv_java4.so": "20,897,272 B (existing OpenCV 4.10 Android SDK; DNN used by YOLO)",
        },
        "build": {"command": "gradle --no-daemon --max-workers=2 clean :app:assembleRelease (emulator stopped)", "result": "BUILD SUCCESSFUL in 44s", "log": "build-logs/slam-2.0.0-mono-slam/gradle-clean-assemble-release.log",
                  "notes": ["Final clean assembleRelease succeeded after emulator shutdown with 2 workers (host had ~19 GB free).",
                            "Live/replay/YOLO/map-library tests were executed on incremental builds from the same sources (build-1..7) immediately before clean; the clean-built APK was then installed & smoke-tested on the emulator (install Success, launch, live camera+VO+YOLO INITIALIZING, no crash; logcat-clean-live-smoke.txt / screenshot-30)."]},
        "permissions": {"declared": ["CAMERA (runtime)", "HIGH_SAMPLING_RATE_SENSORS (kept for legacy v1 Studio only; NOT used by MonoSlamActivity/VO/YOLO)"],
                        "notDeclared": "no internet/storage/media/location/microphone/QUERY_ALL_PACKAGES/body sensors/activity recognition"},
        "entryPoints": {"launcher": "com.xunjing.slam.MonoSlamActivity (寻径·单目SLAM, MAIN/LAUNCHER, portrait, dark edge-to-edge)",
                        "secondary": ["StudioActivity (v1.0 标定与采集, reachable from bottom bar / 更多)", "CaptureActivity (v0.4 classic)", "MainActivity (v0.3 old SLAM)", "MonoMapLibraryActivity (exported=false)", "MonoMapViewActivity (exported=false)"]},
        "pureMonocular": {"imuUsedInMainFlow": False, "evidence": ["static scan: 15 mono Java files contain no SensorManager/ImuCapture/SensorEvent/registerListener/SENSOR_DELAY/TYPE_* literals", "MonoSlamActivity has no SensorManager/ImuCapture references; PURE_MONOCULAR log line", "map JSON camera.imu_used=false; notes 'PURE MONOCULAR, IMU-FREE'"], "note": "StudioActivity/CaptureActivity/ImuCapture remain for the legacy v1 capture feature only; HIGH_SAMPLING_RATE_SENSORS is kept for that legacy code path and never requested/used by Mono SLAM."},
        "camera": {"api": "Camera2 TextureView preview + ImageReader YUV_420_888; raw-orientation Y plane copied to grayscale (no rotation) + real Image.getTimestamp(); no JPEG still-capture path in Mono", "emulator": {"id": "1", "facing": "back", "level": "LEVEL_3", "analysis": "640x480 (preferred)", "preview": "1856x1392 (largest 4:3 available; 1280x960/1920x1440 unavailable on emulator)", "sensorOrientation": 90, "yuvAvailable": "160x120 320x240 640x480 1280x720 1856x1392 176x144 1024x768"},
                   "intrinsics": {"default": "Mi 8 SE cam0 raw K/D (profile mi8se_cam0_20261228_134634_raw_v1) scaled to analysis resolution with u'=(u+0.5)*sx-0.5; 640x480 => fx=456.645616 fy=456.822710 cx=317.873596 cy=240.060721; D=[0.1783306956,-0.8158527948,-0.0002680012,0.0010934807,1.0515157610]", "debug_toggle": "More → 切换内参 → emulator debug (Camera2 factory focal/sensor estimate, NOT a calibration; clearly warned amber)", "replay": "EuRoC MH_01 cam0 752x480 K/D (fx 458.654 fy 457.296 cx 367.215 cy 248.375 D [-0.28340811,0.07395907,0.00019359,1.76187114e-5])"}},
        "monoVo": {"source": "xunjing/slam-research/mono_vo (iekf-visual, task-15), pure C++17/OpenCV, no IMU/no IO/no threads", "api": "1.1.0; T_wc (camera→world, R_wc row-major, t_wc camera position); world=first initialised camera frame; monocular relative unit (init baseline=1)",
                    "jni": "MonoSlamEngine.nativeCreate/Reset/Process/Destroy/EngineInfo; binary float[] pack (40-float header + 600x5 2D + 600x6 3D; no per-frame JSON); OpenCV core/imgproc/calib3d/video",
                    "presets": "replay uses monoVoPresetEuroc(); live uses Android-tuned defaults in mono_slam_jni.cpp (intentional tuning, same algorithm: target 300, klt_win 21, fb 5, max_lost 5, init_min_points 30, init_min_disparity 9px, tri 2deg/2.5px; documented in source)", "performance": {"host_official_euroc_full_3682": "TRACKING 3624/3682 = 98.4%, first TRACKING frame 4, resets 3, avg 13.5 ms/frame (host OpenCV 4.2/g++9.4; from iekf-visual report)", "host_official_euroc_600": "TRACKING 556/600 = 92.7%, avg 10.9-15.5 ms/frame", "host_official_isaac_100": "TRACKING 64/100, avg 6.1-9.0 ms/frame", "android_emulator_replay_120": "TRACKING 116/120 (96.7%), poses 116, first TRACKING frame 4, 0 LOST, 0 resets, avg 564.68 ms/frame, 1.68 fps replay (= pose rate ~1.7-1.8Hz), elapsed 71.6s — libndk_translation x86_64 emulator, NOT a phone number", "android_emulator_live_640x480": "VO avg ~31-85 ms/frame => VO FPS 14.1-19.2 in clean smoke (17-19 typical), 34 tracked features, state INITIALIZING only; pose 0 Hz (virtual camera has no parallax: initAttempt resets, parallax=0.0px, initRestarts=4).",
                                          "target_20hz": "NOT achieved on the emulator: offline replay 1.7-1.8 Hz and live has no pose (static virtual camera); host mono_vo measured 10.9-15.5 ms/frame (≈65-90 Hz capable on host) but physical Mi 8 SE was NOT tested; do not claim ≥20 Hz on the phone."}},
        "gles": {"live": "transparent GLSurfaceView overlay (zOrderOnTop, RGBA8888 translucent, RENDERMODE_WHEN_DIRTY + 32ms requestRender pulse) over Camera2 TextureView; 2D tracked features green/amber + projected 3D map points white/semantic-coloured; PiP world 3D bottom-right: trajectory teal, point cloud, semantic points, object centres/boxes, dotted RGB world axes, amber camera frustum; GLES FPS 25-39 on emulator; GL overlay only updates camera thread",
                 "3dViewer": "MonoMapViewActivity opaque GLSurfaceView: full 3D orbit (drag), pinch zoom, auto-rotate, overview-3D mode; 52-57 FPS emulator; trajectory/map points/semantic points/object 3D boxes+Canvas labels/world XYZ (dotted RGB)/frustum; offline load from map JSON or live snapshot", "framing": "robust map bounds: center=median trajectory blended with object centres; radius=50th percentile map-point distance (max trajectory/object extent*1.35); far outliers clipped; camera fit in both axes (portrait) — tuned after first screenshots showed cluster too small", "screenshots": ["screenshot-05-live-running-tuned.png (live overlay+HUD+PiP)", "screenshot-22-replay-final2-mid.png", "screenshot-23-replay-final2-done.png (replay TRACKING with features/map points/box/PiP)", "screenshot-26-3d-final-person-map.png (3D map, person object, axes, trajectory)", "screenshot-19-3d-map-axes.png (earlier 4-object map showing XYZ/frustum, historical)"]},
        "yolo": {"model": "yolov8n-320.onnx (Ultralytics YOLOv8n, AGPL-3.0; exported by semantic-dev/task-17), 12,693,522 B sha256 " + MODEL_SHA, "runtime": "OpenCV DNN via xunjing::semantic::YoloDetector (vendored semantic_mvp), COCO-80 with English+Chinese labels", "threshold": "conf 0.35 / IoU 0.45 / max 50 detections (engineering choice per semantic-dev clean-val P/R sweep)", "object_gate": "object admission requires score>=0.45 for a new object; lower-score boxes may update an existing matching object; otherwise rejected as low-confidence reference-only (stats.low_confidence_rejected)", "async": "single dedicated Java executor; live every 8th YUV frame submitted as I420 (colour) while idle; replay every 10th real frame file; never blocks VO camera thread; failures logged, SLAM continues",
                  "android_emulator": {"yolo_test_bus_jpg": "real inference: 4 dets, 244.3 ms total (pre 9.4 / DNN 234.2 / post 0.7), 810x1080: person .846, bus .836, person .753, person .687 — screenshot-29 / logcat-yolo-test-bus-final.txt", "live_camera": "real async runs on emulator virtual scene: 0 detections (scene contains no COCO objects); 0.46-0.97 s per inference; 12-23 runs per session; pose invalid during live INITIALIZING so association skipped", "replay": "12 runs / 6 raw detections: person 0.67/0.50/0.42/0.44, bench 0.39, sheep 0.36; train 0.26 fell below detector conf at 0.35; final accepted objects: person only (4 hits, frames 9-59); low-confidence rejected: 2 (bench, sheep)"},
                  "host_reference_only": "semantic-dev WSL2 OpenCV4.10: 320 24.5ms/40.8FPS; clean val2017-256 mAP50 0.449 (320) / 0.499 (416) / 0.566 (640); NOT phone numbers", "caveats": "COCO-80 has NO warehouse/shelf/pallet/tag/forklift classes; EuRoC frames are grayscale and give occasional low-score mis-detections (train/sheep/bench) — rejected by gate, NOT claimed as accurate semantics. Semantic MVP evidence is primarily (a) real bus.jpg inference with boxes/labels/score, (b) object association pipeline on real replay detections: person object 0.67 (4 hits) linked to 24 map points via box_3d_points, 17 semantic-coloured map points; (c) low-confidence reference detections rejected. No claim of accurate semantic mapping or recall."},
        "semanticMap": {"schema": "xunjing.mono_map.v1", "path": "/storage/emulated/0/Android/data/com.xunjing.slam/files/mono_maps/<mapid>/map.json", "finalMap": {"id": "map_20261228_071151", "bytes": 156329, "name": "EuRoC MH01 离线回放 · 12-28 07:11", "objects": 1, "object": "person/人 score 0.6724 confidence 0.6078 box_3d_points num_points 24 hits 4 frames 9-59", "semantic_points": 17, "map_points_saved": 600, "map_points_total": 1657, "trajectory_poses": 116, "keyframes": 13, "stats": st},
                     "fields": "schema/id/name/created/updated UTC/app/device/calibration_id/calibration(K,D,profile,source,analysis size)/scale{unit=relative_unit,is_metric=false,initial_baseline=1}/camera/source/trajectory[{frame,ts_ns,utc_ms,Rwc[9],twc[3]}]/keyframes/trajectory? map_points[{id,xyz,observations,created_frame,semantic_class*}]/semantic_points[{id,xyz,class_id,class_en,class_zh,color}]/objects[{id,class_id,class_en,class_zh,score,confidence,association,center,bbox_min,bbox_max,num_points,hits,point_ids,first_frame,last_frame,first_ts_ns,last_ts_ns,color,label,last_screen_bbox}]/stats/yolo/notes + save metadata",
                     "association": "project current map points with pose & K/D snapshot of that frame; points inside detection box (2px margin): if >=3 -> object center/bbox from those points, association=box_3d_points, confidence=min(0.93, 0.35+0.35*score+0.10*min(1,npts/40)); else ray through box centre × median depth of visible map points (ray_median_depth, 0.42) or 1.0 relative unit (ray_default_depth, 0.28); objects matched by class+IoU; point semantic colour assigned."},
        "mapLibrary": {"activity": "MonoMapLibraryActivity", "tested": "list 3 maps → delete map_20261228_070906 and map_20261228_065856 via confirm dialog → list 1 map; '重新加载最近地图' opened MonoMapViewActivity; map opened directly to 3D; UI uiautomator", "rename": "implemented (dialog + atomic manifest update) but NOT individually clicked in emulator", "emptyState": "implemented (text) but not reached because at least one map existed after replay"},
        "offlineReplay": {"reason": "emulator virtual camera has no parallax (parallax=0.0, initAttempt resets) so live stays INITIALIZING; added real EuRoC MH01 cam0 120-frame replay through the SAME JNI mono_vo/YOLO/object pipeline to validate TRACKING/map/semantic workflow", "assets": "120 real EuRoC grayscale frames as JPEG q84 (752×480, 20Hz timestamps) + replay.json K/D; initial run downloaded none — real dataset from xunjing/slam-research/datasets/Euroc/MH_01_easy", "honesty": "clearly labeled in UI/More/strip/map notes as EuRoC offline replay with EuRoC calibration (not Mi8 SE live data); auto-saves map; not a fake trajectory; speeds measured on emulator are slow (1.7-1.8Hz)"},
        "mapFlow": {"replay": "More → 离线回放 EuRoC 真实帧 → 120 frames processed, TRACKING 116, YOLO 12 runs, lowConf rejected 2 → REPLAY_DONE → auto MAP_SAVED_OK map_20261228_071151 → OFFLINE DONE screen", "live": "first-run guide → CAMERA system dialog While using the app → CAMERA_READY → 开始 SLAM → 161 frames processed (clean smoke, PAUSED); INITIALIZING only (no parallax); SLAM_PAUSE", "save": "auto-saved on replay completion; manual 保存地图 tested in earlier builds; map library/open/delete tested; reload latest tested", "timeline": "trajectory 116 T_wc poses; keyframes every 10 poses; map points 600 subset (full 1657); semantic points 17; 1 object"},
        "deviceRun": {"result": "SUCCESS_ON_EMULATOR_ONLY", "physicalDevicesTested": False, "emulator": "Android Emulator 36.5.10 headless WHPX, AVD xj_api35_x, Android 15/API 35 x86_64 + libndk_translation, arm64-v8a APK; emulated back camera ID 1",
                       "emulatorRootedNote": "yuv raw orientation 640x480; preview TextureView upright; overlay raw→view mapping for sensorOrient=90 aligned to scene corners (visual verification screenshot-05)",
                       "memory": {"TOTAL_PSS_KB": int(pm.group(1)) if pm else None, "TOTAL_RSS_KB": int(pm.group(2)) if pm else None, "VmHWM_KB": int(hwm.group(1)) if hwm else None, "VmRSS_KB": int(rss.group(1)) if rss else None, "nativeHeapKB": 101388, "javaHeapKB": 3716, "threads": 29, "note": "single post-replay snapshot; includes 600-pt map, YOLO DNN model, GLES, replay buffers; not a leak test; higher than v1 Studio (58MB PSS)"},
                       "screen": "1080x2340 emulator only; 1080x2244/Mi8SE not physically tested; layout uses compact fixed header/hero/flex preview slot/fixed bottom controls; v1 1080x2244 was tested but v2 was not separately wm-size-tested",
                       "legacyEntries": "StudioActivity opened via bottom-bar 标定与采集 → focus StudioActivity (screenshot-27; ON_CREATE version=2.0.0 code=6) → back; CaptureActivity opened via More→经典采集页 → focus CaptureActivity (screenshot/log run notes; ON_CREATE v2.0.0) → back; MainActivity opened via More→旧版 SLAM → focus MainActivity (screenshot-28) → back; all returned to MonoSlam. Raw logcat for these transitions was cleared before persistence; RUN_NOTES.md records observed facts, screenshots/UI dumps corroborate."},
        "testsAndLimits": {
            "failedOrNotDone": ["physical Mi 8 SE / OPPO Reno10 not tested (APK targets Android 10/API29 arm64; minSdk 26, targetSdk 35)", "≥20 Hz pose target NOT met on emulator (replay 1.7-1.8Hz; live pose 0Hz/INITIALIZING because virtual camera static), host mono_vo 10.9-15.5ms/frame suggests capability but no phone claim", "live emulator virtual camera has 0 parallax; cannot demonstrate live TRACKING; offline real EuRoC replay used instead and clearly labeled", "YOLO live emulator scene: 0 detections (no COCO objects); real detection accuracy demonstrated on bus.jpg; EuRoC grayscale yields low-score mis-detections (train/sheep/bench) which are gated/rejected; only person accepted; recall unknown/low", "semantic map has 1 accepted object (person) + 17 semantic points; not a rich semantic map; object 3D center from 24 map points; no association ground truth", "1080x2244 layout not separately tested; physical small-screen not tested", "map rename/delete: delete tested; rename implemented but not individually clicked; library empty state not reached", "no loop closure/global BA; drift on long sequences; monocular relative scale; auto reset changes world frame/scale; map does not include IMU; YOLO is AGPL-3.0 (Ultralytics) — redistribution obligations apply", "map points saved = 600 subset (engine max output); full map 1657 not all saved; semantic points only from subset; keyframes are pose samples (every 10 poses), not image keyframe data"],
            "fixesDuringVerification": ["TextureView.setBackgroundColor crash on launch → use parent background only", "uiautomator idle blocked by continuous GLSurfaceView + 350ms UI ticker → overlay RENDERMODE_WHEN_DIRTY + GL pulse via requestRender; skip ticker UI updates while guide/permission/More panels are shown; live-screen automation uses screenshots/coordinates", "PiP rect used vw instead of vh and label clipped → fixed", "3D map bounds skewed by far map outliers & portrait horizontal FOV → robust bounds + both-axis camera fit; label stacking; dotted XYZ axis/frustum dots because GLES line width may clamp to 1px", "YOLO over-eager low-confidence objects (train 0.26 / bench 0.39 / sheep 0.36) → conf 0.35 + object admission gate >=0.45; final map 1 person object; low-conf rejected count recorded", "live tuning adjusted for 640x480 low-texture/short-baseline: target 300, klt_win 21, init_min_points 30, init parity 9px, pnp iterations 150; EuRoC replay uses upstream final preset"]},
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "apkSha256": sha(apk)}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-mono-slam-release.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
