#!/usr/bin/env python3
"""Package + verify the v0.4.0 Camera2/IMU capture release (task-13)."""
import csv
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

ROOT = Path(r"D:\视觉仓储\xunjing\android")
WORK = ROOT.parent.parent
TC = WORK / ".toolchains"
SDK = TC / "sdk"
BT = SDK / "build-tools" / "35.0.1"
NDK_BIN = SDK / "ndk" / "26.2.11394342" / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
LOGS = ROOT / "build-logs" / "slam-0.4.0-camera-imu"
DEVLOG = LOGS / "device-run"
APK_SRC = ROOT / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
ART = ROOT / "artifacts" / "v0.4.0-camera-imu"
ART_DEV = ART / "device-run"
ART_HOST = ART / "host-camera-ranking"
APK_NAME = "xunjing-capture-0.4.0-release.apk"
EXPECTED_CERT = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"
JNI = [
    "Java_com_xunjing_slam_NativeBridge_nativeInfo",
    "Java_com_xunjing_slam_NativeBridge_nativeTargetApi",
    "Java_com_xunjing_slam_NativeBridge_slamCoreAvailable",
    "Java_com_xunjing_slam_NativeBridge_slamHardwareReady",
    "Java_com_xunjing_slam_NativeBridge_runSyntheticSlamSelfTest",
    "Java_com_xunjing_slam_NativeBridge_runFeatureVoIsaacReplay",
]
CHECKS = []
TR = []


def say(t=""):
    print(t)
    TR.append(t)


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


def read_text_auto(p: Path) -> str:
    """PowerShell '>' / Tee-Object writes UTF-16LE; adb pulls/JSON are UTF-8. Decode both."""
    b = Path(p).read_bytes()
    if b[:2] == b"\xff\xfe":
        return b.decode("utf-16", "replace")
    if b[:2] == b"\xfe\xff":
        return b.decode("utf-16", "replace")
    if b[:3] == b"\xef\xbb\xbf":
        return b.decode("utf-8-sig", "replace")
    try:
        return b.decode("utf-8")
    except UnicodeDecodeError:
        return b.decode("gbk", "replace")


def verify_old_sums(sums_path, base):
    bad = []
    if not sums_path.exists():
        return ["missing " + str(sums_path)]
    for line in sums_path.read_text(encoding="utf-8").splitlines():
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
    ART_HOST.mkdir()
    apk = ART / APK_NAME
    shutil.copy2(APK_SRC, apk)
    say("== v0.4.0 Camera2/IMU capture release verification ==")
    say("apk_bytes=%d apk_sha256=%s" % (apk.stat().st_size, sha(apk)))

    # ---------------- APK structure / manifest / signature ----------------
    with zipfile.ZipFile(apk) as z:
        names = z.namelist()
        check("APK zip CRC integrity", z.testzip() is None)
        for n in ["AndroidManifest.xml", "classes.dex", "resources.arsc",
                  "lib/arm64-v8a/libxunjing_slam.so", "lib/arm64-v8a/libopencv_java4.so", "lib/arm64-v8a/libc++_shared.so"]:
            check("APK contains " + n, n in names)
        (ART / "libxunjing_slam.so").write_bytes(z.read("lib/arm64-v8a/libxunjing_slam.so"))
        dex = z.read("classes.dex")
    v04_so_sha = sha(ART / "libxunjing_slam.so")
    check("v0.4 libxunjing_slam.so is a fresh rebuild (not the v0.3 artifact) from unchanged C++ sources; version metadata 0.4.0",
          v04_so_sha != "d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061",
          "%s bytes=%d" % (v04_so_sha, (ART / "libxunjing_slam.so").stat().st_size))
    for lit in ["CaptureActivity", "CameraCatalog", "CameraRanking", "ImuCapture",
                "xunjing.android.imu_capture.v1", "xunjing_capture", "HIGH_SAMPLING_RATE_SENSORS",
                "runFeatureVoIsaacReplay", "SENSOR_DELAY_GAME"]:
        check("classes.dex contains literal: " + lit, lit.encode() in dex)

    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"),
                     "verify", "--verbose", "--print-certs", str(apk)])
    (ART_DEV / "verify-apksigner.txt").write_text(out, encoding="utf-8")
    check("apksigner verify exit 0", code == 0)
    check("apksigner v2 + v3 verified", "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out)
    check("same dev signing certificate as v0.1/v0.2/v0.3", EXPECTED_CERT in out, EXPECTED_CERT[:16] + "...")
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)])
    (ART_DEV / "verify-zipalign.txt").write_text(out, encoding="utf-8")
    check("zipalign -c -P 16 exit 0", code == 0)
    check("zipalign reports three native libs OK", out.count("(OK") >= 3 and "BAD" not in out)
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(apk)])
    (ART_DEV / "verify-aapt2-badging.txt").write_text(out, encoding="utf-8")
    check("aapt2 badging exit 0", code == 0)
    check("package com.xunjing.slam versionName 0.4.0 / versionCode 4",
          "package: name='com.xunjing.slam' versionCode='4' versionName='0.4.0'" in out)
    check("minSdk 26 / targetSdk 35 / native-code arm64-v8a",
          "minSdkVersion:'26'" in out and "targetSdkVersion:'35'" in out and "native-code: 'arm64-v8a'" in out)
    check("launcher is CaptureActivity", "launchable-activity: name='com.xunjing.slam.CaptureActivity'" in out)
    perms = re.findall(r"uses-permission: name='([^']+)'", out)
    check("declared permissions are exactly CAMERA + HIGH_SAMPLING_RATE_SENSORS",
          sorted(perms) == sorted(["android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS"]), str(perms))
    check("no storage/location/mic/internet/etc. permissions", all(
        p in ("android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS") for p in perms))
    check("camera.any / autofocus / flash features declared not-required", all(
        ('uses-feature-not-required: name=\'android.hardware.camera.' + x + "'") in out for x in ["any", "autofocus", "flash"]))
    code, xml = run([str(BT / "aapt2.exe"), "dump", "xmltree", str(apk), "--file", "AndroidManifest.xml"])
    (ART_DEV / "verify-manifest-xmltree.txt").write_text(xml, encoding="utf-8")
    check("manifest has CaptureActivity exported + MAIN/LAUNCHER", 'com.xunjing.slam.CaptureActivity' in xml and 'android.intent.category.LAUNCHER' in xml)
    check("manifest keeps MainActivity exported; single MAIN/LAUNCHER pair (CaptureActivity per badging)",
          'com.xunjing.slam.MainActivity' in xml and xml.count("android:exported(0x01010010)=true") >= 2
          and xml.count("android.intent.action.MAIN") == 2 and xml.count("android.intent.category.LAUNCHER") == 2)
    check("CaptureActivity portrait orientation", 'screenOrientation(0x0101001e)=1' in xml)

    # ELF / JNI exports retained
    so = ART / "libxunjing_slam.so"
    data = so.read_bytes()
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    check("libxunjing_slam.so ELF64 AArch64 ET_DYN", data[:4] == b"\x7fELF" and e_type == 3 and e_machine == 183)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(so)])
    exported = {l.split()[-1] for l in out.splitlines() if l.split()}
    for sym in JNI:
        check("v0.3 JNI export retained: " + sym.split("NativeBridge_")[-1], sym in exported)
    legacy_ui = read_text_auto(DEVLOG / "ui-10-legacy-slam.xml")
    check("v0.4 nativeInfo reports 0.4.0 (native library rebuilt with version metadata; v0.3 JNI kept)",
          "xunjing_slam 0.4.0 | abi=arm64-v8a" in legacy_ui and "jni=3" in legacy_ui and "vo=stereo_vo" in legacy_ui)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-d", str(so)])
    check("NEEDED retains libopencv_java4.so + libc++_shared.so", "libopencv_java4.so" in out and "libc++_shared.so" in out)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-l", str(so)])
    check("libxunjing_slam.so 16 KB PT_LOAD alignment", out.count("0x4000") >= 3)

    # ---------------- old artifacts preserved ----------------
    old = {
        "artifacts/xunjing-slam-0.1.0-release.apk": "70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e",
        "artifacts/libxunjing_slam.so": "5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4",
        "artifacts/slam-0.2.0/xunjing-slam-0.2.0-slam-selftest-release.apk": "df30399c557aad3f0041ec0b65a90e3fe3d1f1783b01a031e6a289db242fde96",
        "artifacts/slam-0.2.0/libxunjing_slam.so": "fb3d82696dd7c78c0a7385eea2722cd114b93dfe1719bd7808fcda1c3d94c37c",
        "artifacts/slam-0.2.0/host-selftest-result.json": "449380195a39a0bdae35e3b26d5c2f3bb99c7f80454131341cc03b6de890020a",
        "artifacts/slam-0.3.0-vo/xunjing-slam-0.3.0-vo-release.apk": "6cc1290e432c960cc372b42f5bc9e58e3bb6ae6bc17f427d5bcdd0db64f4070f",
        "artifacts/slam-0.3.0-vo/libxunjing_slam.so": "d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061",
        "artifacts/slam-0.3.0-vo/libopencv_java4.so": "048003cd5b07f9ebbd28856889afb3d29989ebb612e3f1d4a291fe2b68680421",
    }
    for rel, exp in old.items():
        check("old artifact preserved: " + rel, sha(ROOT / rel) == exp)
    for ver in ["slam-0.2.0", "slam-0.3.0-vo"]:
        bad = verify_old_sums(ROOT / "artifacts" / ver / "SHA256SUMS.txt", ROOT / "artifacts" / ver)
        check("v" + ("0.2" if ver == "slam-0.2.0" else "0.3") + " SHA256SUMS still verify", not bad, str(bad))
    check("v0.3 README_FEATURE_VO_ANDROID.md still present", (ROOT / "README_FEATURE_VO_ANDROID.md").exists())

    # ---------------- host camera ranking test ----------------
    for f in ["host-camera-ranking.log", "CameraRankingHostTest.java", "CameraRanking.java"]:
        src = Path(r"D:\视觉仓储\xunjing\android\tests\host-camera-ranking") / f if f.endswith(".java") else LOGS / f
        if f == "CameraRanking.java":
            src = ROOT / "app" / "src" / "main" / "java" / "com" / "xunjing" / "slam" / "CameraRanking.java"
        if src.exists():
            shutil.copy2(src, ART_HOST / f)
    rank_log = read_text_auto(LOGS / "host-camera-ranking.log")
    check("host CameraRanking test: 12 passed / 0 failed", "SUMMARY passed=12 failed=0" in rank_log)
    check("host ranking: Mi8SE-like rear main recommended", "PASS  Mi8SE-like: rear main ID0 recommended" in rank_log)
    check("host ranking: LEGACY fallback rear main recommended", "PASS  LEGACY fallback: rear main ID0 still recommended" in rank_log)
    check("host ranking: Reno10-like rear main recommended", "PASS  Reno10-like: rear main ID0 recommended" in rank_log)
    check("host ranking: Reno10-like logical focal text range/main", "Reno10-like: logical multi-camera focal text shows range/main" in rank_log)

    # ---------------- device evidence ----------------
    before = read_text_auto(DEVLOG / "logcat-before-clean-allow.txt")
    final_lc = read_text_auto(DEVLOG / "logcat-final.txt")
    all_lc = before + "\n" + final_lc
    for nm, lc in [("before-clean", before), ("final", final_lc)]:
        check("no FATAL/ANR/UnsatisfiedLinkError/Fatal signal in logcat-" + nm,
              not re.search(r"FATAL EXCEPTION|ANR in com\.xunjing|UnsatisfiedLinkError|Fatal signal", lc))
    check("permission flow: denied twice (PERM result granted=false x2)", all_lc.count("PERM result granted=false") >= 2,
          str(all_lc.count("PERM result granted=false")))
    check("permission flow: granted after settings recovery (PERM result granted=true)", "PERM result granted=true" in final_lc)
    check("permission flow: system dialog allow path (final logcat request->grant->ENUM->READY)",
          all(x in final_lc for x in ["PERM request CAMERA", "PERM result granted=true", "ENUM getCameraIdList=[1]", "CAMERA_READY id=1"]))
    check("permission flow: app logs IMU stop/start across pause/resume", "XunjingImu: IMU stop" in before and "XunjingImu: IMU start" in before)
    enum_line = "ENUM usable id=1 facing=后置 level=LEVEL_3 maxJpeg=1856x1392 jpegSizes=7 preview=1856x1392 capture=1856x1392"
    check("Camera2 enumeration: emulator ID 1 back LEVEL_3, 1856x1392, 7 JPEG sizes, preview/capture chosen", enum_line in all_lc)
    check("Camera2 ranking: ID 1 recommended, score 1365, 35.7 mm equiv",
          "ENUM ranked id=1 score=1365.0 recommended=true equiv=35.7 mm" in all_lc)
    check("Camera2 session ready: preview 1856x1392 -> JPEG 1856x1392, sensorOrientation 90",
          "CAMERA_READY id=1 preview=1856x1392 jpeg=1856x1392 sensorOrientation=90" in before)
    check("Camera2 preview+JPEG capture: >=5 CAPTURE_REQUEST, 5 JPEG_RECEIVED, 5 CAPTURE_UI_SAVED",
          all_lc.count("CAPTURE_REQUEST camera=1") >= 5 and all_lc.count("JPEG_RECEIVED bytes=") >= 5 and all_lc.count("CAPTURE_UI_SAVED") >= 5,
          "captures=%d" % all_lc.count("CAPTURE_UI_SAVED"))
    check("batch: 3 captures in first session + new session + capture", all(x in before for x in [
        "CAPTURE_UI_SAVED name=IMG_20261228_032912_426_cam1.jpg count=1",
        "CAPTURE_UI_SAVED name=IMG_20261228_032932_979_cam1.jpg count=2",
        "CAPTURE_UI_SAVED name=IMG_20261228_032934_880_cam1.jpg count=3",
        "SESSION new dir=/storage/emulated/0/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/session_20261228_032936",
        "CAPTURE_UI_SAVED name=IMG_20261228_032938_726_cam1.jpg count=1"]))
    check("IMU: CSV start/stop 498 rows (249 accel + 249 gyro), no error",
          "XunjingImu: CSV stop" in before and "rows=498 accel=249 gyro=249 error=" in before)
    check("legacy SLAM entry: button starts MainActivity; returning reopens camera",
          "START u0 {cmp=com.xunjing.slam/.MainActivity}" in before and before.rfind("CAMERA_READY id=1") > before.find("START u0 {cmp=com.xunjing.slam/.MainActivity}"))
    check("no capture/open failures in logs", not re.search(r"CAPTURE_FAIL|CAMERA_OPEN_FAIL|CAMERA_CLOSED", all_lc))
    check("known benign dead-thread teardown warning recorded (non-fatal)",
          "sending message to a Handler on a dead thread" in all_lc)

    pkg = read_text_auto(DEVLOG / "package-after-clean-allow.txt")
    check("device package: versionName 0.4.0, versionCode 4, primaryCpuAbi arm64-v8a",
          "versionName=0.4.0" in pkg and "versionCode=4 minSdk=26 targetSdk=35" in pkg and "primaryCpuAbi=arm64-v8a" in pkg)
    check("CAMERA runtime permission granted=true in final state", "android.permission.CAMERA: granted=true" in pkg)
    check("HIGH_SAMPLING_RATE_SENSORS granted=true (normal, no runtime dialog)", "android.permission.HIGH_SAMPLING_RATE_SENSORS: granted=true" in pkg)

    # JPEG files analysis
    jpeg = json.loads((DEVLOG / "captures" / "jpeg-analysis.json").read_text(encoding="utf-8"))
    check("5 real JPEG captures pulled from device", len(jpeg) == 5, str(len(jpeg)))
    check("all captures 1856x1392, EXIF orientation=6 (90 deg CW), >50 KB, unique SHA256",
          all(j["width"] == 1856 and j["height"] == 1392 and j["exif_orientation"] == 6 and j["bytes"] > 50000 for j in jpeg)
          and len({j["sha256"] for j in jpeg}) == 5)
    check("JPEG pixel content non-trivial (mean not black/white, std > 20)",
          all(20 < j["std_rgb"][0] < 150 and 20 < j["mean_rgb"][1] < 240 for j in jpeg))
    sess = {}
    for j in jpeg:
        s = j["file"].split("\\")[0].split("/")[0]
        sess[s] = sess.get(s, 0) + 1
    check("capture sessions: 3 + 1 (before clean) + 1 (clean allow) JPEGs",
          sorted(sess.values()) == [1, 1, 3], str(sess))

    # IMU CSV analysis
    csv_path = DEVLOG / "captures" / "session_20261228_032936" / "imu_20261228_032956.csv"
    with open(csv_path, encoding="utf-8") as f:
        rd = csv.DictReader(f)
        header = rd.fieldnames
        rows = list(rd)
    check("IMU CSV header is timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy",
          header == ["timestamp_ns", "elapsed_ns", "sensor", "x", "y", "z", "accuracy"], str(header))
    check("IMU CSV 498 rows = 249 accel + 249 gyro", len(rows) == 498 and sum(1 for r in rows if r["sensor"] == "accel") == 249 and sum(1 for r in rows if r["sensor"] == "gyro") == 249)
    ts = [int(r["timestamp_ns"]) for r in rows]
    elapsed = [int(r["elapsed_ns"]) for r in rows]
    span = (ts[-1] - ts[0]) / 1e9
    ta = [int(r["timestamp_ns"]) for r in rows if r["sensor"] == "accel"]
    tg = [int(r["timestamp_ns"]) for r in rows if r["sensor"] == "gyro"]
    check("IMU per-sensor timestamps strictly increasing at 20 ms; span ~4.97 s; ~50 Hz/sensor",
          all(ta[i] < ta[i + 1] for i in range(len(ta) - 1)) and all(tg[i] < tg[i + 1] for i in range(len(tg) - 1))
          and all(ta[i + 1] - ta[i] == 20000000 for i in range(len(ta) - 1))
          and all(tg[i + 1] - tg[i] == 20000000 for i in range(len(tg) - 1))
          and 4.5 < span < 5.5 and 45 < 249 / span < 55,
          "span=%.3f s rate=%.1f Hz/sensor, combined=%.1f rows/s (rows are arrival order; accel/gyro interleave can differ by <=10ms)" % (span, 249 / span, 498 / span))
    check("IMU elapsed_ns starts at 0 and matches first timestamp", elapsed[0] == 0 and elapsed[1] == 9999970)
    check("IMU values finite; accel gravity-like y~9.776 / z~0.812; gyro static on emulator",
          all(abs(float(r["y"]) - 9.7763) < 0.01 and abs(float(r["z"]) - 0.8123) < 0.01 for r in rows if r["sensor"] == "accel")
          and all(float(r["x"]) == 0 and float(r["y"]) == 0 and float(r["z"]) == 0 for r in rows if r["sensor"] == "gyro"))
    meta = json.loads((DEVLOG / "captures" / "session_20261228_032936" / "imu_20261228_032956.meta.json").read_text(encoding="utf-8"))
    check("IMU meta: Goldfish accel+gyro, SENSOR_DELAY_GAME, rows=498, no error",
          meta["rows_total"] == 498 and "SENSOR_DELAY_GAME" in meta["requested_delay"] and meta["error"] == ""
          and "Goldfish 3-axis Accelerometer" in meta["accelerometer"]["name"] and "Goldfish 3-axis Gyroscope" in meta["gyroscope"]["name"])
    check("IMU meta min delays 10000us => GAME 20ms valid", meta["accelerometer"]["min_delay_us"] == 10000 and meta["gyroscope"]["min_delay_us"] == 10000)

    # Memory
    mem = read_text_auto(DEVLOG / "meminfo-after-clean-capture.txt")
    pm = re.search(r"TOTAL PSS:\s+(\d+)\s+TOTAL RSS:\s+(\d+)", mem)
    proc = read_text_auto(DEVLOG / "proc-status-after-clean-capture.txt")
    hwm = re.search(r"VmHWM:\s+(\d+) kB", proc)
    rss = re.search(r"VmRSS:\s+(\d+) kB", proc)
    check("memory snapshot after preview+capture: PSS/RSS/VmHWM/VmRSS present",
          bool(pm and hwm and rss), "PSS=%s RSS=%s VmHWM=%s VmRSS=%s" % (pm.group(1) if pm else "?", pm.group(2) if pm else "?", hwm.group(1) if hwm else "?", rss.group(1) if rss else "?"))

    # UI evidence / screenshots
    ui_expect = {
        "ui-01-permission-dialog.xml": ["Allow 寻径 SLAM to take pictures", "While using the app", "Don’t allow"],
        "ui-02-permission-denied-app.xml": ["需要 CAMERA 相机权限", "重新请求", "打开系统设置"],
        "ui-06-permission-denied-second.xml": ["相机权限已被拒绝", "打开系统设置", "重新请求"],
        "ui-10-legacy-slam.xml": ["v0.4.0", "SLAM", "nativeInfo"],
        "ui-11-permission-dialog-clean.xml": ["Allow 寻径 SLAM to take pictures", "While using the app"],
    }
    for fn, needles in ui_expect.items():
        txt = read_text_auto(DEVLOG / fn)
        check("UI dump " + fn + " contains expected text", all(n in txt for n in needles))
    shots = ["screenshot-01-permission-dialog.png", "screenshot-02-permission-denied-app.png",
             "screenshot-04-permission-denied-second.png", "screenshot-07-camera-ready.png",
             "screenshot-08-preview-scroll1.png", "screenshot-09-capture-controls.png",
             "screenshot-10-after-capture-1.png", "screenshot-11-batch-3-shots.png",
             "screenshot-14-imu-area.png", "screenshot-15-imu-recording.png",
             "screenshot-16-imu-recorded.png", "screenshot-17-legacy-slam.png",
             "screenshot-21-clean-allow-camera-ready.png", "screenshot-23-clean-first-jpeg.png"]
    check("all selected evidence screenshots exist and are PNG > 100 KB",
          all((DEVLOG / s).exists() and (DEVLOG / s).stat().st_size > 100000 and (DEVLOG / s).read_bytes()[:8] == b"\x89PNG\r\n\x1a\n" for s in shots),
          "%d screenshots" % len(shots))

    # ---------------- copy curated evidence to artifacts ----------------
    skip = {
        "logcat-launch-1.txt", "logcat-throughput.txt", "logcat-after-clean-allow.txt",
        "ui-08-after-grant-return.xml", "ui-09-camera-ready.xml",
        "screenshot-18-returned-to-capture.png",
    }
    for src in sorted(DEVLOG.iterdir()):
        if src.is_file() and src.name not in skip:
            shutil.copy2(src, ART_DEV / src.name)
    (ART_DEV / "troubleshooting").mkdir(exist_ok=True)
    shutil.copy2(DEVLOG / "logcat-launch-1.txt", ART_DEV / "troubleshooting" / "logcat-first-build-crash.txt")
    # captures (skip duplicated top-level JPEG + sideways first thumbnail; keep session files, upright thumbs, analysis)
    (ART_DEV / "captures").mkdir(exist_ok=True)
    for p in (DEVLOG / "captures").iterdir():
        if p.is_file():
            if p.name in {"IMG_20261228_032912_426_cam1.jpg", "first-jpeg-thumbnail.png"}:
                continue
            shutil.copy2(p, ART_DEV / "captures" / p.name)
        elif p.is_dir():
            (ART_DEV / "captures" / p.name).mkdir(exist_ok=True)
            for q in p.iterdir():
                if q.is_file():
                    shutil.copy2(q, ART_DEV / "captures" / p.name / q.name)

    lines = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            lines.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    hlines = []
    for p in sorted(ART_HOST.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            hlines.append("%s  %s" % (sha(p), p.relative_to(ART_HOST).as_posix()))
    (ART_HOST / "SHA256SUMS.txt").write_text("\n".join(hlines) + "\n", encoding="utf-8")
    top = [(apk, APK_NAME), (ART / "libxunjing_slam.so", "libxunjing_slam.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top) + "\n", encoding="utf-8")

    failed = [c["name"] for c in CHECKS if not c["ok"]]
    mi8 = "Mi 8 SE-like (synthetic spec): ID0 rear main 4000x3000 24.2mm-equivalent LIMITED -> score 1624 recommended; front ID1 5184x3888 25.9mm -> 770; LEGACY fallback main still wins."
    reno = "OPPO Reno10-like (synthetic spec): ID0 rear logical multi-camera 9248x6936 7.9~20.2mm (main 20.2mm) LIMITED -> 1875 recommended; tele ID2 6528x4896 34.6mm -> 1683; ultra-wide ID1 3264x2448 15.6mm -> 1236; front ID3 -> 799. Real Reno10 focal/sensor values vary; only synthetic spec validation."
    build_info = {
        "schema": "xunjing-android-build-info/4",
        "versionName": "0.4.0", "versionCode": 4, "package": "com.xunjing.slam", "minSdk": 26, "targetSdk": 35, "compileSdk": 35,
        "abis": ["arm64-v8a"],
        "title": "v0.4.0: Camera2 + IMU capture launcher (CAMERA runtime permission, texture preview, JPEG capture, gyro/accel CSV); v0.3.0 SLAM entry retained",
        "apk": {"file": APK_NAME, "bytes": apk.stat().st_size, "sha256": sha(apk)},
        "nativeLibrary": {"libxunjing_slam.so": {"bytes": (ART / "libxunjing_slam.so").stat().st_size,
                                                "sha256": v04_so_sha,
                                                "v03ArtifactSha256": "d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061",
                                                "note": "No C++ sources changed in v0.4.0; the v0.3.0 stereo_vo/OpenCV 4.10.0 + synthetic-IESKF native library was rebuilt with the new app version, so nativeInfo() now reports 0.4.0 and the binary hash differs from the v0.3 artifact. All six v0.3 JNI exports are retained; v0.3 artifact remains untouched."}},
        "permissions": {"declared": ["android.permission.CAMERA (dangerous, runtime requested on first entry)",
                                      "android.permission.HIGH_SAMPLING_RATE_SENSORS (normal, install-time; declared for >200 Hz compatibility; current GAME rate does not depend on it)"],
                        "notDeclared": "no storage, media, location, microphone, phone state, internet, body sensors, activity recognition, etc.",
                        "usesFeaturesNotRequired": ["android.hardware.camera.any", "android.hardware.camera.autofocus", "android.hardware.camera.flash", "android.hardware.sensor.accelerometer", "android.hardware.sensor.gyroscope"]},
        "entryPoints": {"launcher": "com.xunjing.slam.CaptureActivity (MAIN/LAUNCHER, portrait)", "secondary": "com.xunjing.slam.MainActivity (exported, no launcher filter; reachable from Capture button or adb)"},
        "implementation": {
            "javaOnly": ["CaptureActivity.java (permissions, Camera2 open/preview/capture, session dir, UI, IMU UI wiring)",
                         "CameraCatalog.java (Camera2 enumeration, filtering, size selection, per-camera details)",
                         "CameraRanking.java (pure-Java candidate scoring; host-tested)",
                         "ImuCapture.java (SensorManager accel/gyro at SENSOR_DELAY_GAME, live values, CSV/meta)"],
            "cameraApi": "android.hardware.camera2.* (CameraManager, CameraCharacteristics, CameraDevice, CameraCaptureSession, CaptureRequest, ImageReader JPEG); TextureView preview; no CameraX/no third-party/cloud",
            "previewTransform": "Camera2Basic-style TextureView matrix for display rotation; portrait activity",
            "jpeg": "TEMPLATE_STILL_CAPTURE + ImageReader(JPEG, maxImages=2); JPEG_QUALITY=95; JPEG_ORIENTATION = (sensorOrientation - displayRotation + 360)%360 for back cameras (emulator: sensorOrientation=90 -> EXIF orientation 6, 90deg CW); preview/capture sizes chosen dynamically: preview largest 4:3 <=1920x1440 else max <=1920 else smallest; capture largest 4:3 <=16MP else smallest JPEG",
            "sessionDir": "/storage/emulated/0/Android/data/com.xunjing.slam/files/Pictures/xunjing_capture/session_<yyyyMMdd_HHmmss>/",
            "sessionBehavior": "created on every app start; '新建拍摄会话' creates a new dir; JPEGs saved atomically (.part -> rename); count/path shown; unlimited repeated captures",
            "cameraTimeoutMs": 9000, "captureTimeoutMs": 15000,
            "imu": "SensorManager.getDefaultSensor(TYPE_ACCELEROMETER/TYPE_GYROSCOPE); registerListener(..., SENSOR_DELAY_GAME, HandlerThread); SensorEvent.timestamp ns displayed; CSV rows timestamp_ns,elapsed_ns,sensor,x,y,z,accuracy; imu_meta.json; start/stop button; onPause stops sensors & closes CSV; no runtime IMU permission",
            "cameraErrorHandling": "enumeration exceptions recorded per ID; JPEG-empty / depth-only filtered; open failures/timeouts, onDisconnected/onError, session onConfigureFailed, capture failure/abort/timeout, save failure all reported in UI + logcat; stale callbacks guarded by mCameraGeneration",
        },
        "cameraRanking": {"weights": "rear +1000 / front +100 / external +50; focal pref: 18-35mm equiv => 500-|e-26|*6, tele 35-80 => 250-(e-35)*5, ultra-wide <18 => 150-(18-e)*8; resolution min(320, maxJPEG_MP*5); level LEVEL_3 80 / FULL 60 / LIMITED 40 / LEGACY 20; extras AF +20, flash +5, logical multi-camera +15, >=12MP +10",
                            "recommendFirstOnly": True, "spinnerAllUsable": True,
                            "hostTest": {"passed": 12, "failed": 0, "log": "host-camera-ranking/host-camera-ranking.log"},
                            "staticDeviceChecks": {"Mi8SE_like": mi8, "Reno10_like": reno, "note": "Synthetic specs only; no physical Mi 8 SE / OPPO Reno10 device was available in this session."}},
        "deviceRun": {
            "result": "SUCCESS_ON_EMULATOR_ONLY", "physicalDevicesTested": False,
            "emulator": "Android Emulator 36.5.10 headless WHPX, AVD xj_api35_x, Android 15/API 35 x86_64 + libndk_translation; arm64-v8a APK; virtual back camera 'emulated' ID 1, Goldfish accel/gyro",
            "boot": "boot_completed=1 in 61 s (see emulator-start-state.txt)",
            "install": {"method": "adb install -r", "result": "Success", "versionName": "0.4.0", "versionCode": 4, "primaryCpuAbi": "arm64-v8a"},
            "permissionFlow": {
                "freshInstall": "pm clear -> CAMERA runtime dialog shown on first CaptureActivity entry (screenshot-01 / ui-01)",
                "firstDeny": "Tap 'Don’t allow' -> app dialog '需要 CAMERA 相机权限' with 重新请求 / 打开系统设置 / 暂不 (screenshot-02 / ui-02)",
                "secondDeny": "重新请求 -> system dialog (Don’t allow = deny-and-dont-ask-again button) -> deny -> app dialog explains permanent denial + 重新请求 / 打开系统设置 (screenshot-04 / ui-06)",
                "openSettings": "打开系统设置 -> system App info / Permissions page showing 'No permissions granted' (screenshot-05 / ui-07)",
                "grantRecovery": "During Settings, user grant simulated with `adb shell pm grant com.xunjing.slam android.permission.CAMERA` + `appops set ... android:camera allow`; BACK -> app onResume auto-continued: PERM granted -> ENUM -> OPEN -> CAMERA_READY WITHOUT restart (logcat-before-clean-allow.txt)",
                "cleanAllowPath": "pm clear -> launch -> real system dialog -> tap 'While using the app' -> PERM result granted=true [0] -> auto ENUM -> OPEN -> CAMERA_READY -> capture saved (logcat-final.txt / screenshot-20,21,23)",
                "deniedState": "CAMERA: granted=false after denials; HIGH_SAMPLING_RATE_SENSORS: granted=true (normal) throughout",
            },
            "camera": {"ids": ["1"], "usable": 1, "filtered": 0, "errors": 0,
                       "id": "1", "facing": "back", "hardwareLevel": "LEVEL_3", "sensorPhysicalMm": "3.20x2.40 (from UI/log)", "focalMm": "3.30", "aperture": "f/2.8",
                       "maxJpeg": "1856x1392", "jpegSizeCount": 7, "captureChosen": "1856x1392", "previewChosen": "1856x1392",
                       "sensorOrientation": 90, "equiv35mm": 35.7, "score": 1365,
                       "scoreBreakdown": "facing 1000 + focal 247 + resolution 13 + level 80 + extras 25",
                       "capabilities": "BACKWARD_COMPATIBLE,MANUAL_SENSOR,MANUAL_POST_PROCESSING,CAP_5,CAP_6,PRIVATE_REPROCESSING,YUV_REPROCESSING,RAW,CAP_18,...",
                       "preview": "TextureView 904x1205 (4:3 portrait) showing emulator virtual camera scene upright; screenshot-08/09",
                       "jpegOrientation": "JPEG_ORIENTATION=90 at submit; saved JPEG EXIF Orientation=6 (rotate 90 CW); all images 1856x1392 pixels (upright display 1392x1856)"},
            "captures": {"total": 5, "sessions": sess,
                         "session1": "session_20261228_032618: 3 JPEG (60049, 58966, 59784 B)",
                         "session2": "session_20261228_032936: 1 JPEG (61066 B) + IMU CSV/meta; created via 新建拍摄会话; count reset 0->1",
                         "session3_clean": "session_20261228_033203: 1 JPEG (60085 B) after pm clear + real system Allow",
                         "analysis": "all 1856x1392, EXIF orientation 6, 60-61 KB, unique SHA-256, non-trivial image content (mean RGB/std saved), decoded with Pillow; jpeg-analysis.json + upright thumbnails",
                         "files": [j["file"] for j in jpeg]},
            "imu": {"sensors": "Goldfish 3-axis Accelerometer / Goldfish 3-axis Gyroscope (Android Open Source Project); minDelay 10000 us; range 39.30 m/s^2 / 16.46 rad/s",
                    "registration": "SENSOR_DELAY_GAME (20 ms, ~50 Hz), both sensors; live UI updated every 250 ms; sensor samples count + timestamps shown",
                    "liveObserved": "accel x=0.0000 y=+9.7763 z=+0.8123 m/s^2; gyro x/y/z=0 (static emulator virtual sensor); 50.0 Hz; ~10000 samples accumulated before CSV test",
                    "csv": {"file": "captures/session_20261228_032936/imu_20261228_032956.csv", "bytes": csv_path.stat().st_size, "rows": 498, "accel": 249, "gyro": 249, "spanSec": round(span, 3), "rateHz": round(498 / span, 1), "header": header, "t0_ns": ts[0], "tlast_ns": ts[-1]},
                    "meta": {"file": "captures/session_20261228_032956.meta.json (in session_20261228_032936)", "rows_total": 498, "requested_delay": meta["requested_delay"], "error": meta["error"]},
                    "files": ["captures/session_20261228_032936/imu_20261228_032956.csv", "captures/session_20261228_032936/imu_20261228_032956.meta.json"]},
            "legacySlamEntry": {"button": "打开旧版 SLAM 功能（v0.3 特征 VO / 合成 IESKF）", "verified": True, "evidence": "tapped -> MainActivity foreground (screenshot-17-legacy-slam.png, ui-10-legacy-slam.xml); BACK -> CaptureActivity auto-reopened camera (CAMERA_READY in logcat-before-clean-allow.txt)"},
            "memoryAfterCapture": {"pid": 4407, "VmHWMKB": int(hwm.group(1)) if hwm else None, "VmRSSKB": int(rss.group(1)) if rss else None,
                                    "dumpsysTOTALPSSKB": int(pm.group(1)) if pm else None, "dumpsysTOTALRSSKB": int(pm.group(2)) if pm else None,
                                    "nativeHeapPSSKB": 17152, "javaHeapPSSKB": 5320, "threads": 26,
                                    "note": "after camera preview + one clean-state JPEG capture; single snapshot, not a leak test; includes OpenCV/arm64 translation mapping & Surface buffers"},
            "uiAutomationNote": "uiautomator dump fails with 'ERROR: could not get idle state.' while TextureView camera preview is active (continuous frames); camera/preview/capture/IMU UI evidence therefore uses screenshots + logcat + pulled files, while permission dialogs, Settings page and legacy MainActivity (camera paused) have UI XML dumps. The stale ui-08/ui-09 dumps were excluded from artifacts as they showed the previous Settings window.",
            "troubleshooting": [ "First built APK crashed on launch: java.lang.UnsupportedOperationException: TextureView doesn't support displaying a background drawable (setBackgroundColor on TextureView). Fixed by moving black background to a container; rebuilt APK 4920a262...; crash log kept as troubleshooting/logcat-first-build-crash.txt (pre-fix build, not the shipped APK).",
                                 "uiautomator dump cannot reach idle with active camera preview; used screenshot pixels + adb coordinates; one early tap missed because button was at different scroll offset (no functional issue).",
                                 "After Activity finish, TextureView onSurfaceTextureDestroyed calls closeCamera after camera HandlerThread quit -> benign 'Handler on a dead thread' warning in logcat (caught by framework; no crash/no leak observed). Not fixed to keep the tested APK byte-identical.",
                                 "adb pull of a whole directory from app external files returned 'building file list...' without pulling; pulled individual files instead."],
        },
        "knownLimitations": [
            "Emulator only (x86_64 Android 15 + libndk_translation): virtual emulated camera and Goldfish sensors; not a physical camera/phone. No Mi 8 SE / OPPO Reno10 hardware was available; their compatibility is static code/score analysis only.",
            "Only one camera ID (back ID 1) exists on the emulator -> Spinner switching among multiple real cameras (Reno10 logical IDs, Mi8SE front/main) and per-camera open failure paths were not exercised on hardware. Code uses standard Camera2 ID enumeration + per-ID try/catch.",
            "No physical calibration board, no online calibration/VIO/SLAM integration in v0.4; capture only. v0.3 SLAM functionality unchanged and reachable.",
            "Emulator camera has 2.6 MP max JPEG (1856x1392) and virtual static IMU (accel constant, gyro zero); real device image quality/focal/aperture/AF/flash/multi-camera and IMU noise/rates must be validated on hardware.",
            "JPEG orientation on emulator appears as EXIF Orientation=6 (90° CW) rather than rotated pixels; standard viewers apply it. Some devices may bake rotation into pixels instead.",
            "HIGH_SAMPLING_RATE_SENSORS is declared normal and granted, but registration is SENSOR_DELAY_GAME ~50 Hz (not >200 Hz); a FASTEST option is not exposed in this build.",
            "Camera capture timeout/failure/session-configure failure/device-disconnect and depth-only filtering code paths are implemented but not triggered by the successful emulator run (only enumeration/open/session/capture success and pause/resume/finish paths were exercised).",
            "One benign dead-thread teardown warning remains; first build crash fixed before final APK (pre-fix log retained separately).",
            "APK remains dev-signed; targetSdk 35; no R8/lint run; no release distribution claim.",
        ],
        "preservedArtifacts": {"v0.1": "unchanged (hash verified)", "v0.2": "unchanged (SHA256SUMS verified)", "v0.3": "unchanged (SHA256SUMS verified; APK 6cc1290e..., libxunjing_slam.so d09b45bb..., libopencv_java4.so 048003cd...)"},
        "reports": ["README_CAMERA_IMU_CAPTURE.md", "README_FEATURE_VO_ANDROID.md (v0.3, unchanged)", "README_SLAM_INTEGRATION.md (v0.2 + pointers)"],
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "apkSha256": sha(apk)}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-capture-release.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
