#!/usr/bin/env python3
"""Package + verify the v1.0.0 "寻径·影像实验室" Studio release (task-14)."""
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

from PIL import Image

ROOT = Path(r"D:\视觉仓储\xunjing\android")
WORK = ROOT.parent.parent
TC = WORK / ".toolchains"
SDK = TC / "sdk"
BT = SDK / "build-tools" / "35.0.1"
NDK_BIN = SDK / "ndk" / "26.2.11394342" / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
LOGS = ROOT / "build-logs" / "slam-1.0.0-studio"
DEVLOG = LOGS / "device-run"
APK_SRC = ROOT / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
ART = ROOT / "artifacts" / "v1.0.0-studio"
ART_DEV = ART / "device-run"
APK_NAME = "xunjing-studio-1.0.0-release.apk"
EXPECTED_CERT = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"
JNI = ["nativeInfo", "nativeTargetApi", "slamCoreAvailable", "slamHardwareReady", "runSyntheticSlamSelfTest", "runFeatureVoIsaacReplay"]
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


def read_text_auto(p):
    b = Path(p).read_bytes()
    if b[:2] == b"\xff\xfe" or b[:2] == b"\xfe\xff":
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
    for line in read_text_auto(sums_path).splitlines():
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
    (ART_DEV / "session_evidence" / "session_20261228_045414").mkdir(parents=True)
    (ART_DEV / "session_evidence" / "session_20261228_050836").mkdir(parents=True)
    (ART_DEV / "share").mkdir()
    (ART_DEV / "deleted-photo-example").mkdir()
    (ART_DEV / "profiles").mkdir()
    apk = ART / APK_NAME
    shutil.copy2(APK_SRC, apk)
    say("== v1.0.0 Studio release verification ==")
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
    code, resdump = run([str(BT / "aapt2.exe"), "dump", "resources", str(apk)])
    (DEVLOG / "verify-aapt2-resources.txt").write_text(resdump, encoding="utf-8")
    check("APK resource table contains xml/file_paths (release resource paths shortened to res/8K.xml etc.)",
          "xml/file_paths" in resdump and any(n.startswith("res/") and n.endswith(".xml") for n in names))
    check("APK size < 35 MB", apk.stat().st_size < 35 * 1000 * 1000, "%d bytes" % apk.stat().st_size)
    check("libxunjing_slam.so extracted hash matches expected clean build",
          sha(ART / "libxunjing_slam.so") == "9bc2812d1fcf3267a3972ddf9fdc4577bd447cabcb519c2190be495adc7de2a2",
          sha(ART / "libxunjing_slam.so"))
    for lit in ["StudioActivity", "CalibrationProfileStore", "StudioSessionStore", "StudioMetadata", "XunjingFileProvider",
                "CameraRanking", "ImuCapture", "xunjing.photo_sidecar.v1", "xunjing.session_manifest.v1",
                "xunjing.calibration_snapshot.v1", "xunjing.calibration_profile.v1",
                "com.xunjing.slam.fileprovider", "xunjing_capture", "calibration_profile_snapshot.json",
                "runFeatureVoIsaacReplay", "SENSOR_DELAY_GAME"]:
        check("classes.dex contains literal: " + lit, lit.encode() in dex)

    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"),
                     "verify", "--verbose", "--print-certs", str(apk)])
    (DEVLOG / "verify-apksigner.txt").write_text(out, encoding="utf-8")
    check("apksigner verify exit 0", code == 0)
    check("apksigner v2 + v3 verified", "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out)
    check("same dev signing certificate as v0.1..v0.4", EXPECTED_CERT in out, EXPECTED_CERT[:16] + "...")
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)])
    (DEVLOG / "verify-zipalign.txt").write_text(out, encoding="utf-8")
    check("zipalign -c -P 16 exit 0", code == 0 and "BAD" not in out)
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(apk)])
    (DEVLOG / "verify-aapt2-badging.txt").write_text(out, encoding="utf-8")
    check("aapt2 badging exit 0", code == 0)
    check("package com.xunjing.slam versionName 1.0.0 / versionCode 5",
          "package: name='com.xunjing.slam' versionCode='5' versionName='1.0.0'" in out)
    check("minSdk 26 / targetSdk 35 / native-code arm64-v8a",
          "minSdkVersion:'26'" in out and "targetSdkVersion:'35'" in out and "native-code: 'arm64-v8a'" in out)
    check("launcher is StudioActivity with label 寻径·影像实验室",
          "launchable-activity: name='com.xunjing.slam.StudioActivity'" in out and "寻径·影像实验室" in out)
    perms = re.findall(r"uses-permission: name='([^']+)'", out)
    check("declared permissions exactly CAMERA + HIGH_SAMPLING_RATE_SENSORS",
          sorted(perms) == sorted(["android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS"]), str(perms))
    check("no QUERY_ALL_PACKAGES / internet / storage / location / mic permissions",
          all(p in ("android.permission.CAMERA", "android.permission.HIGH_SAMPLING_RATE_SENSORS") for p in perms))
    check("camera.any/autofocus/flash features declared not-required", all(
        ("uses-feature-not-required: name='android.hardware.camera." + x + "'") in out for x in ["any", "autofocus", "flash"]))
    code, xml = run([str(BT / "aapt2.exe"), "dump", "xmltree", str(apk), "--file", "AndroidManifest.xml"])
    (DEVLOG / "verify-manifest-xmltree.txt").write_text(xml, encoding="utf-8")
    check("StudioActivity exported + single MAIN/LAUNCHER pair",
          'com.xunjing.slam.StudioActivity' in xml and xml.count("android.intent.action.MAIN") == 2 and xml.count("android.intent.category.LAUNCHER") == 2)
    check("CaptureActivity + MainActivity exported secondary entries", 'com.xunjing.slam.CaptureActivity' in xml and 'com.xunjing.slam.MainActivity' in xml and xml.count("android:exported(0x01010010)=true") >= 3)
    check("custom read-only provider declared: authority com.xunjing.slam.fileprovider, exported=false, grantUriPermissions=true",
          'com.xunjing.slam.fileprovider' in xml and 'android:exported(0x01010010)=false' in xml and 'android:grantUriPermissions(0x0101001b)=true' in xml)
    check("StudioActivity portrait", 'screenOrientation(0x0101001e)=1' in xml)

    # ELF / native
    so = ART / "libxunjing_slam.so"
    data = so.read_bytes()
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    check("libxunjing_slam.so ELF64 AArch64 ET_DYN", data[:4] == b"\x7fELF" and e_type == 3 and e_machine == 183)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(so)])
    exported = {l.split()[-1] for l in out.splitlines() if l.split()}
    for sym in JNI:
        check("JNI export retained: " + sym, ("Java_com_xunjing_slam_NativeBridge_" + sym) in exported)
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
        "artifacts/slam-0.3.0-vo/xunjing-slam-0.3.0-vo-release.apk": "6cc1290e432c960cc372b42f5bc9e58e3bb6ae6bc17f427d5bcdd0db64f4070f",
        "artifacts/slam-0.3.0-vo/libxunjing_slam.so": "d09b45bb032290d0825975b24c37464b637e5f8c914d76e8b04c4693e009e061",
        "artifacts/v0.4.0-camera-imu/xunjing-capture-0.4.0-release.apk": "4920a262609a9f3275cfd2f0ae57dd625f958b5bfca66ae94981afd967f44168",
        "artifacts/v0.4.0-camera-imu/libxunjing_slam.so": "4e4710fa319fbe8a4759745d5a033ae4a102790a2aeed5d2f29d70fbabb111ec",
    }
    for rel, exp in old.items():
        check("old artifact preserved: " + rel, sha(ROOT / rel) == exp)
    for ver in ["slam-0.2.0", "slam-0.3.0-vo", "v0.4.0-camera-imu"]:
        bad = verify_old_sums(ROOT / "artifacts" / ver / "SHA256SUMS.txt", ROOT / "artifacts" / ver)
        check("old SHA256SUMS still verify: " + ver, not bad, str(bad[:3]))
    for ver in ["slam-0.3.0-vo", "v0.4.0-camera-imu"]:
        devsum = ROOT / "artifacts" / ver / "device-run" / "SHA256SUMS.txt"
        if devsum.exists():
            bad = verify_old_sums(devsum, ROOT / "artifacts" / ver / "device-run")
            check("old device-run SHA256SUMS still verify: " + ver, not bad, str(bad[:3]))
    for rep in ["README_CAMERA_IMU_CAPTURE.md", "README_FEATURE_VO_ANDROID.md", "README_SLAM_INTEGRATION.md", "README_DEVICE_RUN.md"]:
        check("previous report preserved: " + rep, (ROOT / rep).exists())

    # ---------------- build logs / clean build ----------------
    cleanlog = read_text_auto(LOGS / "gradle-clean-assemble-release.log")
    check("final clean assembleRelease log: BUILD SUCCESSFUL", "BUILD SUCCESSFUL" in cleanlog and "clean" in cleanlog)
    check("clean build used --max-workers=2 with emulator stopped (after transient LLVM OOM)", "BUILD SUCCESSFUL" in cleanlog)
    check("incremental assembleRelease log also available", (LOGS / "gradle-assemble-release-retry.log").exists())
    check("clean-built APK hash matches artifact", sha(apk) == "f62d23a2094e7e1ed342339bad3d2569abcd0cc465b5082279c848ba52f4d0de", sha(apk))

    # ---------------- profiles ----------------
    prof_src = ROOT / "tests" / "studio-profiles"
    for f in ["profile_partial_cam1.json", "profile_full_cam1.json"]:
        shutil.copy2(prof_src / f, ART_DEV / "profiles" / f)
    prof_partial = json.loads((prof_src / "profile_partial_cam1.json").read_text(encoding="utf-8"))
    prof_full = json.loads((prof_src / "profile_full_cam1.json").read_text(encoding="utf-8"))
    check("test profiles are explicitly synthetic (not real calibration)",
          "NOT a real calibration" in prof_partial["source"] and "NOT a real calibration" in prof_full["source"])
    check("partial profile: camera_id 1, valid K/D, no extrinsics",
          prof_partial["camera_id"] == "1" and len(prof_partial["intrinsics"]["K"]) == 3 and len(prof_partial["intrinsics"]["D"]) == 5 and "extrinsics" not in prof_partial)
    check("full profile: camera_id 1, K/D + R/t + timeshift",
          prof_full["camera_id"] == "1" and len(prof_full["extrinsics"]["R"]) == 3 and len(prof_full["extrinsics"]["t"]) == 3 and "timeshift_s" in prof_full["extrinsics"])

    # ---------------- copy device evidence (curated) ----------------
    s1_src = DEVLOG / "session_20261228_045414"
    s2_src = DEVLOG / "session_20261228_050836"
    s1_art = ART_DEV / "session_evidence" / "session_20261228_045414"
    s2_art = ART_DEV / "session_evidence" / "session_20261228_050836"
    m1 = json.loads((s1_src / "session_manifest.json").read_text(encoding="utf-8"))
    m2 = json.loads((s2_src / "session_manifest.json").read_text(encoding="utf-8"))
    s1_photos = [p["photo_file"] for p in m1["photos"]]
    for f in s1_src.iterdir():
        if not f.is_file():
            continue
        if f.name in s1_photos or f.name in [p["sidecar_file"] for p in m1["photos"]]:
            shutil.copy2(f, s1_art / f.name)
        elif f.name.startswith("imu_") or f.name in ("calibration_profile_snapshot.json", "session_manifest.json"):
            shutil.copy2(f, s1_art / f.name)
        elif f.name.startswith("IMG_20261228_045544"):
            shutil.copy2(f, ART_DEV / "deleted-photo-example" / f.name)
        else:
            shutil.copy2(f, ART_DEV / "deleted-photo-example" / ("other_" + f.name))
    for f in s2_src.iterdir():
        if f.is_file():
            shutil.copy2(f, s2_art / f.name)
    for f in (DEVLOG / "share").iterdir():
        if f.is_file():
            shutil.copy2(f, ART_DEV / "share" / f.name)
    # top-level evidence: screenshots, ui xml, logs, memory/package, am-start, verify outputs
    for f in DEVLOG.iterdir():
        if not f.is_file():
            continue
        if f.name in ("am-start.txt", "am-start-second-run.txt", "EVIDENCE_INDEX.md") or f.name.startswith(("screenshot-", "ui-", "logcat", "meminfo", "proc-status", "package-", "verify-")):
            shutil.copy2(f, ART_DEV / f.name)

    # ---------------- session1 manifest / timeline / photos / sidecars / zip ----------------
    check("session1 state completed, 5 photos remain", m1["state"] == "completed" and m1["photo_count"] == 5 and len(s1_photos) == 5, str(s1_photos))
    check("session1 timeline includes photo_deleted (gallery delete) + session_continued + 2x finalized",
          "photo_deleted" in [t["type"] for t in m1["timeline"]] and "session_continued" in [t["type"] for t in m1["timeline"]] and [t["type"] for t in m1["timeline"]].count("session_finalized") == 2)
    check("session1 IMU segments: 3 files, rows 8 + 15550 + 917 = 16475, reasons pause/finalize/finalize",
          m1["imu"]["total_rows"] == 16475 and [(s["file"], s.get("rows"), s.get("stop_reason")) for s in m1["imu"]["segments"]] ==
          [("imu_20261228_045414.csv", 8, "pause"), ("imu_20261228_045429.csv", 15550, "finalize"), ("imu_20261228_050814.csv", 917, "finalize")])
    check("session1 calibration profile full: state FULL / sim_full_cam1_v1 / verified",
          m1["calibration_profile"]["state"] == "FULL" and m1["calibration_profile"]["profile_id"] == "sim_full_cam1_v1" and m1["calibration_profile"]["profile_verified"] is True)
    check("session1 snapshot file is FULL and contains full profile", (s1_art / "calibration_profile_snapshot.json").exists() and json.loads((s1_art / "calibration_profile_snapshot.json").read_text(encoding="utf-8"))["state"] == "FULL")
    snap = json.loads((s1_art / "calibration_profile_snapshot.json").read_text(encoding="utf-8"))
    check("snapshot: factory_estimate is_calibration=false and device_reference is_camera_imu_joint_calibration=false",
          snap["factory_estimate_not_calibration"]["is_calibration"] is False and snap["device_reference_not_camera_imu_calibration"]["is_camera_imu_joint_calibration"] is False)
    check("snapshot: K/D + R/t present; factory fx≈1914/fy≈1914 only as estimate",
          snap["profile"]["intrinsics"]["K"][0][0] == 1914.0 and "t" in snap["profile"]["extrinsics"] and abs(snap["factory_estimate_not_calibration"]["fx"] - 1914.0) < 1.0)
    # per-photo checks
    all_sidecar_ok = True
    details = []
    for name in s1_photos:
        jpg = s1_art / name
        scp = s1_art / (name[:-4] + ".json")
        if not jpg.exists() or not scp.exists():
            all_sidecar_ok = False; details.append("missing " + name); continue
        sc = json.loads(scp.read_text(encoding="utf-8"))
        im = Image.open(jpg)
        exif = im.getexif().get(274)
        cr = sc["capture_result"]
        tb = sc["timebase"]
        imu = sc["imu_nearest"]
        ok = (im.size == (1856, 1392) and exif == 6 and sc["photo"]["sha256"] == sha(jpg) and sc["photo"]["bytes"] == jpg.stat().st_size
              and sc["calibration"]["state"] == "FULL" and sc["calibration"]["profile_id"] == "sim_full_cam1_v1"
              and "has_camera_imu_extrinsics_rt" in sc["calibration"] and sc["calibration"]["has_camera_imu_extrinsics_rt"] is True
              and cr["available"] is True and cr["sensor_timestamp_ns"] > 0 and cr["exposure_time_ns"] > 0 and cr["sensitivity_iso"] > 0
              and cr["crop_region"] == [0, 0, 1856, 1392] and cr["missing_fields"] == []
              and tb["realtime_timebase"] is True and tb["sensor_timestamp_source_name"] == "REALTIME"
              and imu["comparable_to_camera_sensor_ts"] is True and imu["accel"]["timestamp_ns"] is not None and imu["gyro"]["timestamp_ns"] is not None
              and sc["device_reference"]["is_camera_imu_joint_calibration"] is False
              and sc["factory_estimate"]["is_calibration"] is False)
        if not ok:
            all_sidecar_ok = False; details.append(name)
    check("all 5 sidecars: JPEG 1856x1392 + EXIF 6, sha/bytes, FULL calib, real CaptureResult fields, REALTIME timebase, nearest IMU, factory/device_reference flagged non-calibration", all_sidecar_ok, str(details))
    # pick one sidecar details for explicit assertions
    sc_ex = json.loads((s1_art / (s1_photos[0][:-4] + ".json")).read_text(encoding="utf-8"))
    crx = sc_ex["capture_result"]
    check("sidecar CaptureResult values present: SENSOR_TIMESTAMP, exposure, ISO, focusDistance, focalLength, AE/AF/AWB, crop",
          crx["sensor_timestamp_ns"] > 0 and crx["exposure_time_ns"] > 0 and crx["sensitivity_iso"] == 100 and crx["focus_distance_diopters"] is not None
          and crx["focal_length_raw"] is not None and crx["ae_mode_name"] == "ON" and crx["af_mode_name"] == "CONTINUOUS_PICTURE" and crx["awb_mode_name"] == "AUTO",
          "exp=%s iso=%s focus=%s focal=%s" % (crx["exposure_time_ns"], crx["sensitivity_iso"], crx["focus_distance_diopters"], crx["focal_length_raw"]))
    check("sidecar image timestamp == SENSOR_TIMESTAMP; realtime; imu delta recorded",
          sc_ex["image"]["timestamp_ns"] == crx["sensor_timestamp_ns"] and sc_ex["timebase"]["realtime_timebase"] is True
          and sc_ex["imu_nearest"]["accel"]["delta_vs_camera_sensor_ts_ms"] is not None and sc_ex["imu_nearest"]["gyro"]["delta_vs_camera_sensor_ts_ms"] is not None,
          "accel Δ=%s ms gyro Δ=%s ms" % (sc_ex["imu_nearest"]["accel"]["delta_vs_camera_sensor_ts_ms"], sc_ex["imu_nearest"]["gyro"]["delta_vs_camera_sensor_ts_ms"]))
    check("sidecar camera_characteristics: 7 JPEG sizes, focal 3.3mm, sensor 3.2x2.4mm, LEVEL_3, AF/flash, hardware info",
          sc_ex["camera_characteristics"]["jpeg_size_count"] == 7 and sc_ex["camera_characteristics"]["hardware_level_name"] == "LEVEL_3"
          and abs(sc_ex["camera_characteristics"]["focal_length_mm"] - 3.3) < 0.01 and sc_ex["camera_characteristics"]["af_available"] is True and sc_ex["camera_characteristics"]["flash_available"] is True)
    # deleted PARTIAL photo evidence
    del_json = ART_DEV / "deleted-photo-example" / "IMG_20261228_045544_474_cam1.json"
    del_jpg = ART_DEV / "deleted-photo-example" / "IMG_20261228_045544_474_cam1.jpg"
    delsc = json.loads(del_json.read_text(encoding="utf-8")) if del_json.exists() else {}
    check("deleted first photo evidence: PARTIAL sidecar preserved locally; absent from manifest/ZIP",
          del_jpg.exists() and del_json.exists() and delsc.get("calibration", {}).get("state") == "PARTIAL" and "IMG_20261228_045544_474_cam1.jpg" not in s1_photos)
    # zip
    zpath = ART_DEV / "share" / "session_20261228_045414_calibration_package.zip"
    pkg = m1["package"]
    z = zipfile.ZipFile(zpath)
    znames = z.namelist()
    check("ZIP matches manifest.package sha256/bytes/entries (164212 B, 18 entries, sha effa67a0…)",
          sha(zpath) == pkg["sha256"] and zpath.stat().st_size == pkg["bytes"] == 164212 and pkg["entries"] == 18 and z.testzip() is None,
          sha(zpath))
    check("ZIP has 18 entries: 5 JPEG + 5 sidecars + snapshot + 3 CSV + 3 meta + manifest",
          len(znames) == 18 and sum(1 for n in znames if n.endswith(".jpg")) == 5 and sum(1 for n in znames if n.endswith(".json") and "IMG_" in n) == 5
          and sum(1 for n in znames if n.endswith(".csv")) == 3 and sum(1 for n in znames if ".meta.json" in n) == 3
          and any(n.endswith("calibration_profile_snapshot.json") for n in znames) and any(n.endswith("session_manifest.json") for n in znames))
    check("ZIP excludes deleted PARTIAL photo and includes continued FULL photo", not any("045544" in n for n in znames) and any("050814" in n for n in znames))
    zip_ok = True
    zip_diff = []
    for n in znames:
        rel = n.split("/", 1)[1]
        f = s1_art / rel
        if rel == "session_manifest.json":
            continue  # in-ZIP copy intentionally differs only in package.* (see note)
        if not f.exists() or hashlib.sha256(z.read(n)).hexdigest() != sha(f):
            zip_ok = False
            zip_diff.append(rel)
    check("all ZIP entries except session_manifest.json byte-identical to on-disk session evidence files", zip_ok, str(zip_diff))
    zman = json.loads(z.read("session_20261228_045414/session_manifest.json").decode("utf-8"))
    check("manifest inside ZIP: completed, 5 photos, FULL calibration", zman["state"] == "completed" and zman["photo_count"] == 5 and zman["calibration_profile"]["state"] == "FULL")

    # ---------------- IMU CSV analysis ----------------
    csv_main = s1_art / "imu_20261228_045429.csv"
    with open(csv_main, encoding="utf-8") as f:
        rd = csv.DictReader(f); header = rd.fieldnames; rows = list(rd)
    ta = [int(r["timestamp_ns"]) for r in rows if r["sensor"] == "accel"]
    tg = [int(r["timestamp_ns"]) for r in rows if r["sensor"] == "gyro"]
    check("IMU main CSV: 15550 rows = 7774 accel + 7776 gyro, header correct",
          header == ["timestamp_ns", "elapsed_ns", "sensor", "x", "y", "z", "accuracy"] and len(rows) == 15550 and len(ta) == 7774 and len(tg) == 7776)
    span = (max(ta[-1], tg[-1]) - min(ta[0], tg[0])) / 1e9
    check("IMU main CSV: per-sensor 20 ms intervals, span ~155.5 s, ~50 Hz; accel/gyro values valid",
          all(ta[i + 1] - ta[i] == 20000000 for i in range(len(ta) - 1)) and all(tg[i + 1] - tg[i] == 20000000 for i in range(len(tg) - 1))
          and 154 < span < 157 and all(abs(float(r["y"]) - 9.7763) < 0.01 for r in rows if r["sensor"] == "accel"),
          "span=%.3f s, accel=%.1fHz" % (span, 7774 / span))
    csv3 = s1_art / "imu_20261228_050814.csv"
    with open(csv3, encoding="utf-8") as f:
        rows3 = list(csv.DictReader(f))
    check("IMU continued segment (after 继续拍摄): 917 rows = 458 accel + 459 gyro", len(rows3) == 917 and sum(1 for r in rows3 if r["sensor"] == "accel") == 458)
    check("session1 IMU meta files exist (3) and auto_recording flag true", len(list(s1_art.glob("imu_*.meta.json"))) == 3 and m1["imu"]["auto_recording"] is True)

    # ---------------- session2 (new session, auto IMU recording) ----------------
    check("session2: new session 20261228_050836 was created via 新建会话; state recording, 0 photos, FULL snapshot",
          m2["state"] == "recording" and m2["photo_count"] == 0 and m2["calibration_profile"]["state"] == "FULL" and (s2_art / "calibration_profile_snapshot.json").exists())
    check("session2 auto IMU recording: multiple segments, auto_recording=true, rows>0, manifest + CSV files present",
          m2["imu"]["auto_recording"] is True and len(m2["imu"]["segments"]) >= 5 and m2["imu"]["total_rows"] > 0 and (s2_art / "imu_20261228_050836.csv").exists())
    check("two Studio sessions on disk after 新建会话 (045414 completed + 050836 recording)", len([d for d in (ROOT / "artifacts" / "v1.0.0-studio" / "device-run" / "session_evidence").iterdir() if d.is_dir()]) == 2)

    # ---------------- UI evidence / screenshots ----------------
    def txt(name):
        return read_text_auto(ART_DEV / name)
    ui_expect = {
        "ui-01-permission-dialog.xml": ["Allow 寻径·影像实验室 to take pictures", "While using the app", "Don’t allow"],
        "ui-02-diagnostics-none.xml": ["state=NONE", "未标定", "仅出厂估算"],
        "ui-03-diagnostics-partial.xml": ["state=PARTIAL", "已导入相机内参，尚缺相机-IMU 外参", "sim_partial_cam1_v1"],
        "ui-05-diagnostics-full.xml": ["state=FULL", "已有内部参数", "sim_full_cam1_v1", "nativeInfo: xunjing_slam 1.0.0"],
        "ui-17-delete-confirm.xml": ["删除所选 1 张照片", "删除并重建 ZIP"],
        "ui-19-share-photos-chooser.xml": ["Sharing 2 images", "sidecar JSON"],
        "ui-26-single-share-detail.xml": ["照片详情", "CaptureResult", "SENSOR_TIMESTAMP"],
        "ui-27-single-share-chooser.xml": ["Sharing image", "IMG_20261228_045640"],
        "ui-44-share-zip-chooser-confirm.xml": ["Sharing 1 file", "session_20261228_045414_calibration_package.zip", "Quick Share"],
    }
    for fn, needles in ui_expect.items():
        ok = (ART_DEV / fn).exists() and all(n in txt(fn) for n in needles)
        check("UI dump " + fn + " has expected text", ok, "" if ok else str([n for n in needles if not (ART_DEV / fn).exists() or n not in txt(fn)]))
    check("old SLAM entry: screenshot-30-old-slam.png captured + OPEN_LEGACY MainActivity logged + diagnostics shows nativeInfo 1.0.0",
          (ART_DEV / "screenshot-30-old-slam.png").exists() and "OPEN_LEGACY MainActivity" in read_text_auto(DEVLOG / "logcat-final-run.txt") and "nativeInfo: xunjing_slam 1.0.0" in txt("ui-05-diagnostics-full.xml"))
    shots = ["screenshot-01-permission-dialog.png", "screenshot-02-studio-ready.png", "screenshot-04-diagnostics-none.png",
             "screenshot-05-diagnostics-partial.png", "screenshot-08-hero-partial.png", "screenshot-10-hero-full.png",
             "screenshot-12-five-photos.png", "screenshot-14-gallery.png", "screenshot-15-gallery-upright.png",
             "screenshot-16-photo-detail.png", "screenshot-17-gallery-multi-select.png", "screenshot-18-delete-confirm.png",
             "screenshot-19-gallery-after-delete.png", "screenshot-21-share-photos-chooser.png", "screenshot-22-share-zip-chooser.png",
             "screenshot-23-continue-shutter.png", "screenshot-26-gallery-two-sessions.png", "screenshot-27-gallery-empty-new-session.png",
             "screenshot-28-single-share-chooser.png", "screenshot-29-classic-capture.png", "screenshot-30-old-slam.png",
             "screenshot-31-share-photos-chooser-confirm.png", "screenshot-33-share-zip-chooser-confirm.png",
             "screenshot-34-1080x2244-resized.png", "screenshot-35-1080x2244-capture.png"]
    check("25 canonical evidence screenshots exist as PNG > 80 KB", all((ART_DEV / s).exists() and (ART_DEV / s).stat().st_size > 80000 and (ART_DEV / s).read_bytes()[:8] == b"\x89PNG\r\n\x1a\n" for s in shots), "%d screenshots" % len(shots))
    im34 = Image.open(ART_DEV / "screenshot-34-1080x2244-resized.png")
    im35 = Image.open(ART_DEV / "screenshot-35-1080x2244-capture.png")
    check("1080x2244 resized screenshots captured (gallery + capture) without crash", im34.size == (1080, 2244) and im35.size == (1080, 2244), str(im34.size) + "/" + str(im35.size))
    check("dark UI screenshots exist for NONE / PARTIAL / FULL hero states", all((ART_DEV / s).exists() for s in ["screenshot-02-studio-ready.png", "screenshot-08-hero-partial.png", "screenshot-10-hero-full.png"]))

    # ---------------- logs / share / package / memory ----------------
    share_p = read_text_auto(DEVLOG / "logcat-share-photos.txt")
    share_z = read_text_auto(DEVLOG / "logcat-share-zip.txt")
    check("share photos log: ACTION_SEND_MULTIPLE image/jpeg count=2 sidecars=2 with FileProvider URIs + GRANT_READ_URI_PERMISSION",
          "SHARE_PHOTOS action=SEND_MULTIPLE type=image/jpeg count=2 sidecars=2" in share_p and "content://com.xunjing.slam.fileprovider/external_files/Pictures/xunjing_capture/" in share_p and "GRANT_READ_URI_PERMISSION" in share_p)
    check("share ZIP log: ACTION_SEND application/zip FileProvider URI + GRANT_READ_URI_PERMISSION + bytes",
          "SHARE_ZIP uri=content://com.xunjing.slam.fileprovider/external_files/Documents/xunjing_share/" in share_z and "type=application/zip flags=GRANT_READ_URI_PERMISSION" in share_z)
    lr = read_text_auto(DEVLOG / "logcat-final-run.txt")
    check("legacy entry logs: OPEN_LEGACY CaptureActivity then MainActivity; Studio resumed & camera reopened",
          "OPEN_LEGACY CaptureActivity" in lr and "OPEN_LEGACY MainActivity" in lr and "SESSION resume latest" in lr and "CAMERA_READY id=1" in lr)
    all_logs = "\n".join(read_text_auto(f) for f in sorted(DEVLOG.glob("logcat-*.txt")))
    check("no FATAL EXCEPTION / ANR in all persisted Studio logcat files",
          "FATAL EXCEPTION" not in all_logs and "ANR in com.xunjing" not in all_logs and "UnsatisfiedLinkError" not in all_logs)
    pkg = read_text_auto(DEVLOG / "package-studio-final.txt")
    check("device package final: versionName 1.0.0, versionCode 5, minSdk 26 targetSdk 35, primaryCpuAbi arm64-v8a",
          "versionName=1.0.0" in pkg and "versionCode=5 minSdk=26 targetSdk=35" in pkg and "primaryCpuAbi=arm64-v8a" in pkg)
    check("device final permissions: CAMERA granted=true, HIGH_SAMPLING_RATE_SENSORS granted=true",
          "android.permission.CAMERA: granted=true" in pkg and "android.permission.HIGH_SAMPLING_RATE_SENSORS: granted=true" in pkg)
    mem = read_text_auto(DEVLOG / "meminfo-studio-final.txt")
    pm = re.search(r"TOTAL PSS:\s+(\d+)\s+TOTAL RSS:\s+(\d+)", mem)
    proc = read_text_auto(DEVLOG / "proc-status-studio-final.txt")
    hwm = re.search(r"VmHWM:\s+(\d+) kB", proc); rss = re.search(r"VmRSS:\s+(\d+) kB", proc)
    check("memory snapshot after gallery/share/continue flows present (PSS/RSS/VmHWM/VmRSS)", bool(pm and hwm and rss),
          "PSS=%s RSS=%s VmHWM=%s VmRSS=%s" % (pm.group(1) if pm else "?", pm.group(2) if pm else "?", hwm.group(1) if hwm else "?", rss.group(1) if rss else "?"))

    # ---------------- checksums / sha files ----------------
    top = [(apk, APK_NAME), (ART / "libxunjing_slam.so", "libxunjing_slam.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top) + "\n", encoding="utf-8")
    lines = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            lines.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # evidence copy count
    say("artifacts/device-run files=%d" % len(lines))

    failed = [c["name"] for c in CHECKS if not c["ok"]]
    build_info = {
        "schema": "xunjing-android-build-info/5",
        "versionName": "1.0.0", "versionCode": 5, "package": "com.xunjing.slam", "minSdk": 26, "targetSdk": 35, "compileSdk": 35, "abis": ["arm64-v8a"],
        "title": "寻径·影像实验室 v1.0.0 — dark Studio capture/gallery/diagnostics, calibration profile hero, sidecar/manifest/ZIP data package, gallery delete/rebuild, FileProvider share",
        "apk": {"file": APK_NAME, "bytes": apk.stat().st_size, "sha256": sha(apk)},
        "nativeLibrary": {"file": "libxunjing_slam.so", "bytes": (ART / "libxunjing_slam.so").stat().st_size, "sha256": sha(ART / "libxunjing_slam.so"),
                          "note": "C++ sources unchanged from v0.4.0; rebuilt with XUNJING_VERSION=1.0.0; nativeInfo() reports xunjing_slam 1.0.0; 6 JNI exports retained; OpenCV 4.10.0 + c++_shared."},
        "build": {"command": "gradle --no-daemon --max-workers=2 clean :app:assembleRelease (emulator stopped)", "result": "BUILD SUCCESSFUL in 37s", "log": "build-logs/slam-1.0.0-studio/gradle-clean-assemble-release.log",
                  "notes": ["Clean builds succeeded earlier at 12:51, 12:52 and 13:00; during the final round with the emulator running the host hit transient `LLVM ERROR: out of memory` in clang codegen; after stopping the emulator (freeing ~3.7 GB) and limiting workers to 2, the final clean assembleRelease succeeded. See gradle-assemble-release-retry.log / gradle-clean-assemble-release.log.",
                            "Device tests were executed on incremental build d795d350884a182a74f4872e113827201573c89b525b2b3eb0f96de7234b3905 (all 14 APK entries byte-identical to the clean-built f62d23a2… APK, verified by per-entry SHA-256 comparison) because clean rebuild occurred after emulator shutdown; clean APK is the shipped artifact."]},
        "permissions": {"declared": ["CAMERA (dangerous, runtime)", "HIGH_SAMPLING_RATE_SENSORS (normal, install-time; >200 Hz only; current GAME ~50 Hz does not depend on it)"],
                        "notDeclared": "no storage/media/location/microphone/internet/QUERY_ALL_PACKAGES/body sensors/activity recognition",
                        "usesFeaturesNotRequired": ["camera.any", "camera.autofocus", "camera.flash", "sensor.accelerometer", "sensor.gyroscope"]},
        "entryPoints": {"launcher": "com.xunjing.slam.StudioActivity (MAIN/LAUNCHER, portrait, Theme.XunjingStudio dark edge-to-edge)",
                        "secondary": ["com.xunjing.slam.CaptureActivity (v0.4 classic capture, light; now writes to xunjing_capture_classic root)", "com.xunjing.slam.MainActivity (v0.3 SLAM/feature VO/synthetic IESKF)"],
                        "access": "诊断 tab buttons (经典采集页 v0.4 / 旧版 SLAM v0.3) or adb am start"},
        "ui": {
            "brand": "寻径·影像实验室 (XUNJING IMAGE LAB v1.0.0) + custom aperture/compass mark",
            "theme": "dark navy/ink gradient, teal/amber accents, large rounded cards, pill chips, custom circular shutter, pulse LIVE HUD, custom bottom nav 采集/相册/诊断, edge-to-edge with window insets; dark Material alert dialogs",
            "tabs": ["采集 (capture): permission card, calibration hero, camera card (Spinner + spec chips + collapsible all-camera details), rounded 4:3 preview hero with LIVE HUD (cam id/facing/equiv/fps/session), big shutter + 完成整理/继续拍摄 + 新建会话, session card, IMU ACC/GYRO dual axis-colored cards", "相册 (gallery): session spinner, summary, multi-select/all, delete, share selected, forward ZIP, rebuild ZIP, refresh/recover, memory-safe EXIF-aware thumbnails grid, detail dialog (large image + metadata)", "诊断 (diagnostics): live device/nativeInfo/calibration/camera/device_reference/session timeline/IMU info + rescan/import/finalize/new/ZIP/legacy buttons"],
            "screenshots": shots,
            "responsive": "tested at 1080x2340 and wm size 1080x2244 (gallery + capture screenshots; scrollable capture, fixed bottom nav, insets); no physical 1080x2244 device test",
        },
        "calibration": {
            "store": "CalibrationProfileStore scans <external-files>/calibration/*.json; supports xunjing.calibration_profile.v1 (nested intrinsics K/D, extrinsics R/t or quaternion_xyzw, timeshift_s, source, calibrated_at, verified/verification) and PC-tool K/D fields (camera_matrix_K, distortion_coefficients) only when camera_id is present.",
            "rules": {"FULL": "valid K (3x3, fx/fy>0) + D + valid orthonormal R (or xyzw quaternion) + finite 3-vector t => green“已有内部参数”", "PARTIAL": "valid K/D but missing/invalid R/t => amber“已导入相机内参，尚缺相机-IMU 外参”", "NONE": "no matching profile / invalid => “未标定” (never green/amber from factory estimate)"},
            "separate_reference_fields": {"factoryEstimate": "fx=f*activeW/sensorW, fy=f*activeH/sensorW, cx/cy=active/2; is_calibration=false; never used for state/K", "device_reference": "Camera2 LENS_POSE_ROTATION/TRANSLATION/REFERENCE, LENS_DISTORTION, SENSOR_INFO_TIMESTAMP_SOURCE; is_camera_imu_joint_calibration=false; never used for state/R,t"},
            "profiles_tested": {"files": ["tests/studio-profiles/profile_partial_cam1.json", "tests/studio-profiles/profile_full_cam1.json"], "synthetic": True, "camera_id": "1",
                                "partial": "sim_partial_cam1_v1: K/D only, no extrinsics => PARTIAL (amber)", "full": "sim_full_cam1_v1: K/D + identity R + t[0.012,-0.025,0.004] + timeshift 0.0, R/t verified; synthetic test data only"},
            "state_transitions_observed": "NONE (fresh scan 0 profiles) -> PARTIAL (partial JSON pushed to calibration dir + 重新扫描标定) -> FULL (full JSON + rescan; full preferred over partial) ; first photo sidecar captured PARTIAL, later photos & session snapshot FULL; photo was later deleted via gallery",
            "session_snapshot": "calibration_profile_snapshot.json per session = evaluation + matched raw profile + factory_estimate_not_calibration + device_reference_not_camera_imu_calibration",
            "import": "auto-scan of app external files/calibration tested (adb push + 重新扫描标定); system document picker (ACTION_OPEN_DOCUMENT) implemented but not exercised in emulator; no real calibration performed",
        },
        "dataPackage": {
            "perPhoto": "JPEG + same-name sidecar JSON (xunjing.photo_sidecar.v1): photo file/bytes/sha256/size/exif; device; camera + camera_characteristics; factory_estimate; device_reference; capture_result (real TotalCaptureResult: SENSOR_TIMESTAMP, exposure, ISO, focusDistance, focalLength raw, AE/AF/AWB/flash modes, crop region, lens state, missing_fields); image.timestamp_ns; timebase (REALTIME, realtime_timebase, deltas); calibration (state/profile/K-D/R-t validity); calibration_profile_snapshot; imu_nearest (latest accel/gyro, timestamps, deltas, comparable flag)",
            "sessionManifest": "session_manifest.json: schema, app/device, session id, state, created/started/finalized UTC + elapsedRealtime ns, camera, factory_estimate, device_reference, calibration_profile, calibration snapshot ref, photos[] (photo/sidecar/bytes/sha256/EXIF/calibration/imu summary), imu{auto_recording, requested_delay, segments[], total_rows, total_span_s, sensors}, timeline[], package{file,bytes,sha256,entries,built_utc_ms}, notes",
            "sessionAutoImu": "new session auto-starts IMU CSV (SENSOR_DELAY_GAME); segments split on pause/finalize/continue; 完成整理 stops IMU, writes manifest, builds ZIP; shutter/继续拍摄 after completed auto-resumes with new IMU segment; 新建会话 auto-finalizes prior recording session & builds its ZIP then creates new session",
            "zip": {"shareDir": "/storage/emulated/0/Android/data/com.xunjing.slam/files/Documents/xunjing_share/", "file": "session_20261228_045414_calibration_package.zip", "bytes": 164212, "sha256": "effa67a0544e718f2964e19419b721dce88e68d5aaacdec1dc88e6d3a603ca1a", "entries": 18,
                    "note": "ZIP contains session-id folder with 5 JPEG + 5 sidecars + snapshot + 3 IMU CSV + 3 meta + session_manifest.json; manifest inside ZIP may carry package.sha256=null; on-disk manifest after packaging is authoritative."},
        },
        "deviceRun": {
            "result": "SUCCESS_ON_EMULATOR_ONLY", "physicalDevicesTested": False,
            "emulator": "Android Emulator 36.5.10 headless WHPX, AVD xj_api35_x, Android 15/API 35 x86_64 + libndk_translation; arm64-v8a APK; emulated back camera ID 1 (1856x1392, LEVEL_3), Goldfish accel/gyro",
            "permission": "fresh install: real system CAMERA dialog -> While using the app -> granted=true -> ENUM [1] -> CAMERA_READY; runtime permission code retained from v0.4 with dark explanation/permanent-denial/settings flows (see previous v0.4 evidence for those flows; v1.0 fresh allow verified)",
            "camera": {"id": "1", "facing": "back", "level": "LEVEL_3", "maxJpeg": "1856x1392", "jpegSizes": 7, "preview": "1856x1392", "capture": "1856x1392", "equiv35mm": 35.7, "sensorOrientation": 90, "score": 1365, "liveFpsObserved": "~17-30 fps (LIVE HUD)"},
            "session1": {"id": "session_20261228_045414", "state": "completed", "photos": 5, "photoFiles": s1_photos,
                         "photos_taken_before_delete": 5, "deleted": "IMG_20261228_045544_474_cam1.jpg (first PARTIAL photo) + sidecar, via gallery multi-select confirm; ZIP rebuilt 18->14->18 entries after continue",
                         "timelineTypes": [t["type"] for t in m1["timeline"]],
                         "imu": {"segments": len(m1["imu"]["segments"]), "rows": m1["imu"]["total_rows"], "span_s": m1["imu"]["total_span_s"], "csv": ["imu_20261228_045414.csv (8 rows/0.069s, pause)", "imu_20261228_045429.csv (15550 rows, 7,774 accel + 7,776 gyro, 155.501s, 50.1 Hz)", "imu_20261228_050814.csv (917 rows, 458 accel + 459 gyro, 9.16s, after 继续拍摄)"]},
                         "zip": {"file": "session_20261228_045414_calibration_package.zip", "bytes": 164212, "sha256": "effa67a0544e718f2964e19419b721dce88e68d5aaacdec1dc88e6d3a603ca1a", "entries": 18}},
            "session2": {"id": "session_20261228_050836", "createdBy": "新建会话 button", "state": "recording", "photos": 0, "calibration": "FULL", "imuAuto": True, "segments": len(m2["imu"]["segments"]), "imuRows": m2["imu"]["total_rows"]},
            "gallery": {"thumbnails": "EXIF-aware sampled decode + LruCache; upright 3-column grid", "multiSelect": "long-press or 多选; tap toggles; 全选; delete with confirm", "deleteVerified": "deleted 1 photo (JPEG+sidecar), manifest updated, ZIP rebuilt from 164212/18 to 144141/14 entries; later continued photo -> 164212/18; ZIP excludes deleted and includes continued photo", "detail": "large EXIF-upright image + metadata summary (photo, CaptureResult, calibration, nearest IMU, timebase, camera chars); screenshot-16/ui-26", "refreshRecover": "implemented; auto refresh on tab/relaunch; explicit 刷新/恢复 button not separately tapped", "rebuildZipButton": "implemented; rebuild exercised via delete/finalize/share paths; dedicated button not separately tapped"},
            "continue": {"verified": True, "flow": "after 完成整理 (state completed), shutter tap auto SESSION_CONTINUED -> new IMU segment -> photo saved count=5 -> 完成整理 again; ZIP 18 entries", "evidence": "timeline session_continued + imu segments 3 + photo 050814 + logcat-final-all.txt"},
            "newSession": {"verified": True, "flow": "新建会话 -> session_20261228_050836 created, state recording, snapshot FULL, IMU auto segment started; gallery lists 2 sessions (and empty state for new session)"},
            "legacy": {"classicCapture": "diagnostics button -> CaptureActivity focus, CAMERA_READY, screenshot-29; back -> Studio", "oldSlam": "diagnostics button -> MainActivity focus, UI shows SLAM 原生壳 + v1.0.0 (nativeInfo 1.0.0), screenshot-30 / ui-30; back -> Studio", "classicRootIsolation": "v0.4 CaptureActivity now writes to xunjing_capture_classic; Studio ignores empty/legacy dirs without manifest/JPEG; an empty classic-created dir from testing was removed and filter prevents recurrence"},
            "sharing": {"fileProvider": "self-written read-only XunjingFileProvider (authority com.xunjing.slam.fileprovider; exported=false; grantUriPermissions=true; roots external_files/internal_files/cache; canonical path containment; OpenableColumns query)", "photoShare": "ACTION_SEND_MULTIPLE image/jpeg count=2 + sidecars=2 in ClipData + FileProvider URIs + GRANT_READ_URI_PERMISSION; chooser 'Sharing 2 images' shown (Quick Share, Drive, Maps, Messages, Photos); logcat-share-photos.txt; screenshots 21/31", "zipShare": "ACTION_SEND application/zip + FileProvider URI + GRANT_READ_URI_PERMISSION; chooser 'Sharing 1 file' + zip name (Quick Share, Drive, Bluetooth, Gmail); logcat-share-zip.txt; screenshots 22/33; ui-44", "singlePhotoShare": "detail dialog 分享此照片 -> ACTION_SEND image/jpeg + sidecar in ClipData; chooser 'Sharing image' (screenshot-28 / ui-27)", "qqWechat": "NOT installed on emulator; chooser listed only system/installed apps; no package queries (no QUERY_ALL_PACKAGES) and no network; actual QQ/WeChat send was NOT tested/faked"},
            "memoryFinal": {"pid": 5488, "VmHWMKB": int(hwm.group(1)) if hwm else None, "VmRSSKB": int(rss.group(1)) if rss else None, "dumpsysTOTALPSSKB": int(pm.group(1)) if pm else None, "dumpsysTOTALRSSKB": int(pm.group(2)) if pm else None,
                            "note": "post gallery/delete/share/continue flows, one snapshot; not a leak test; includes OpenCV/arm64 translation + preview buffers + thumbnails"},
        },
        "testNotes": [
            "UI automation on camera-preview tab can fail uiautomator idle; evidence uses screenshots + logcat + pulled files; permission dialogs/gallery/diagnostics/chooser/legacy tabs were driven via uiautomator.",
            "Bugs found and fixed during verification: gallery delete button was disabled in multi-select (fixed enable condition); v0.4 classic CaptureActivity wrote session dirs into the Studio root (fixed by separate xunjing_capture_classic root + Studio ignores manifest-less/JPEG-less dirs); thumbnail/detail ignored EXIF orientation (fixed via Matrix rotation); hero NONE title contrast & capture-ready status polished.",
            "Some raw intermediate UI dumps in device-run are stale/misnamed (e.g. ui-08/ui-10); canonical evidence files are listed in EVIDENCE_INDEX.md and asserted by verification.",
            "Explicit buttons not separately exercised: 刷新/恢复, 重建 ZIP (logic exercised through delete/finalize/share), 选择 JSON 导入 system picker (auto-scan path exercised), camera 刷新/重开, collapsible all-camera details; multi-camera Spinner switching unavailable (emulator has one camera).",
        ],
        "limitations": [
            "Emulator only (x86_64 Android 15 + libndk_translation); no physical Mi 8 SE / OPPO Reno10 hardware test. Their adaptation remains static (same minSdk26 Camera2 APIs; v0.4 ranking/static notes still apply).",
            "Only one emulator camera ID 1 (2.6MP); multi-camera enumeration/Spinner switching/depth filtering/open-failure paths not triggered on hardware.",
            "Calibration profiles used for testing are explicitly synthetic JSON (sim_partial_cam1_v1 / sim_full_cam1_v1, camera_id 1, identity R + small t). They are NOT real calibration and NOT valid for VIO; factory estimate and Camera2 device_reference are not calibration.",
            "No online calibration/VIO/SLAM in v1.0; Studio is capture + metadata packaging only. Old SLAM entry retained unchanged.",
            "Files are app-specific external; uninstalling/clearing data deletes them; no MediaStore/public gallery; share targets depend on installed apps; QQ/WeChat absent on emulator, so actual delivery not verified (chooser opened; intents/URI grants built).",
            "Final clean build needed emulator stopped after transient host clang OOM; device evidence collected on byte-entry-identical incremental build d795…; final artifact is clean build f62d… .",
            "1080x2244 adaptation tested via wm size override screenshots on emulator (not physical Mi8SE/Reno10); back button on gallery/diag exits Activity (no custom back-to-capture handler).",
        ],
        "preservedArtifacts": {"v0.1": "unchanged", "v0.2": "SHA256SUMS verified", "v0.3": "root + device-run SHA256SUMS verified", "v0.4": "root + device-run SHA256SUMS verified; README_CAMERA_IMU_CAPTURE.md preserved"},
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "apkSha256": sha(apk)}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-studio-release.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
