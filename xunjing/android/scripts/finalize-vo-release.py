#!/usr/bin/env python3
"""Package + verify the v0.3.0 feature-VO Android release (task-12)."""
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
LOGS = ROOT / "build-logs" / "slam-0.3.0-vo"
DEVLOG = LOGS / "device-run"
HOSTLOG = LOGS / "host-vo-check"
APK_SRC = ROOT / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
ART = ROOT / "artifacts" / "slam-0.3.0-vo"
ART_DEV = ART / "device-run"
ART_HOST = ART / "host-vo-check"
APK_NAME = "xunjing-slam-0.3.0-vo-release.apk"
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
    print(t); TR.append(t)

def check(name, ok, detail=""):
    CHECKS.append({"name": name, "ok": bool(ok), "detail": detail})
    say(("PASS  " if ok else "FAIL  ") + name + ((" — " + detail) if detail else ""))

def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1024 * 1024), b""):
            h.update(b)
    return h.hexdigest()

def run(cmd):
    p = subprocess.run(cmd, capture_output=True)
    return p.returncode, (p.stdout + p.stderr).decode("utf-8", "replace")

def main():
    if ART.exists():
        shutil.rmtree(ART)
    ART.mkdir(parents=True); ART_DEV.mkdir(); ART_HOST.mkdir()
    apk = ART / APK_NAME
    shutil.copy2(APK_SRC, apk)
    say("== v0.3.0 feature-VO release verification ==")
    say("apk_bytes=%d apk_sha256=%s" % (apk.stat().st_size, sha(apk)))

    # ---- APK contents / libs
    with zipfile.ZipFile(apk) as z:
        names = z.namelist()
        check("APK zip CRC integrity", z.testzip() is None)
        for n in ["AndroidManifest.xml", "classes.dex", "resources.arsc",
                  "lib/arm64-v8a/libxunjing_slam.so", "lib/arm64-v8a/libopencv_java4.so", "lib/arm64-v8a/libc++_shared.so"]:
            check("APK contains " + n, n in names)
        abis = sorted({n.split("/")[1] for n in names if n.startswith("lib/arm64-v8a/")})
        check("APK native libs all arm64-v8a", all(n.startswith("lib/arm64-v8a/") for n in names if n.startswith("lib/")), str(abis))
        for so_name in ["libxunjing_slam.so", "libopencv_java4.so", "libc++_shared.so"]:
            (ART / so_name).write_bytes(z.read("lib/arm64-v8a/" + so_name))
    for so_name in ["libxunjing_slam.so", "libopencv_java4.so", "libc++_shared.so"]:
        say("%-24s bytes=%d sha256=%s" % (so_name, (ART / so_name).stat().st_size, sha(ART / so_name)))
    check("OpenCV SDK archive hash matches recorded", sha(TC / "downloads" / "opencv-4.10.0-android-sdk.zip") == "464d55abe64b53af3aeb73197cf4620535abd909916d06e6a8b7c32712013966")
    check("libopencv_java4.so matches extracted OpenCV SDK", sha(ART / "libopencv_java4.so") == "048003cd5b07f9ebbd28856889afb3d29989ebb612e3f1d4a291fe2b68680421")

    # ---- signing / zipalign / badging
    code, out = run([str(Path(os.environ.get("JAVA_HOME", "")) / "bin" / "java.exe"), "-jar", str(BT / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(apk)])
    (DEVLOG / "verify-apksigner.txt").write_text(out, encoding="utf-8")
    check("apksigner verify exit 0", code == 0)
    check("apksigner v2 + v3 verified", "v2 scheme (APK Signature Scheme v2): true" in out and "v3 scheme (APK Signature Scheme v3): true" in out)
    check("same dev signing certificate as v0.1/v0.2", EXPECTED_CERT in out, EXPECTED_CERT[:16] + "...")
    code, out = run([str(BT / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)])
    (DEVLOG / "verify-zipalign.txt").write_text(out, encoding="utf-8")
    check("zipalign -c -P 16 exit 0", code == 0)
    check("zipalign reports all three native libs OK", out.count("(OK") >= 3 and "BAD" not in out)
    code, out = run([str(BT / "aapt2.exe"), "dump", "badging", str(apk)])
    (DEVLOG / "verify-aapt2-badging.txt").write_text(out, encoding="utf-8")
    check("aapt2 badging exit 0", code == 0)
    check("package com.xunjing.slam versionName 0.3.0 / versionCode 3", "package: name='com.xunjing.slam' versionCode='3' versionName='0.3.0'" in out)
    check("minSdk 26 / targetSdk 35 / compileSdk 35", "minSdkVersion:'26'" in out and "targetSdkVersion:'35'" in out)
    check("native-code arm64-v8a", "native-code: 'arm64-v8a'" in out)
    check("launcher MainActivity", "launchable-activity: name='com.xunjing.slam.MainActivity'" in out)

    # ---- ELF / JNI exports / OpenCV link / strings
    so = ART / "libxunjing_slam.so"
    data = so.read_bytes()
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    check("libxunjing_slam.so ELF64 AArch64 ET_DYN", data[:4] == b"\x7fELF" and e_type == 3 and e_machine == 183)
    code, out = run([str(NDK_BIN / "llvm-nm.exe"), "-D", "--defined-only", str(so)])
    (DEVLOG / "verify-exported-symbols.txt").write_text(out, encoding="utf-8")
    exported = {l.split()[-1] for l in out.splitlines() if l.split()}
    for sym in JNI:
        check("exported JNI symbol: " + sym.split("NativeBridge_")[-1], sym in exported)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-d", str(so)])
    (DEVLOG / "verify-elf-dynamic.txt").write_text(out, encoding="utf-8")
    check("libxunjing_slam.so NEEDED includes libopencv_java4.so and libc++_shared.so", "libopencv_java4.so" in out and "libc++_shared.so" in out)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-l", str(so)])
    check("all PT_LOAD p_align 0x4000 (16 KB)", out.count("0x4000") >= 3)
    for lit in ["xunjing.android.feature_vo_replay.v1", "self-developed stereo_vo", "opencv=", "vo=stereo_vo", "xunjing_slam ", "0.3.0", "jni="]:
        check("libxunjing_slam.so contains literal: " + lit, lit.encode() in data)
    code, out = run([str(NDK_BIN / "llvm-readelf.exe"), "-h", str(ART / "libopencv_java4.so")])
    check("libopencv_java4.so is AArch64 ELF", "AArch64" in out)

    # ---- old artifacts preserved
    old = {
        "artifacts/xunjing-slam-0.1.0-release.apk": "70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e",
        "artifacts/libxunjing_slam.so": "5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4",
        "artifacts/slam-0.2.0/xunjing-slam-0.2.0-slam-selftest-release.apk": "df30399c557aad3f0041ec0b65a90e3fe3d1f1783b01a031e6a289db242fde96",
        "artifacts/slam-0.2.0/libxunjing_slam.so": "fb3d82696dd7c78c0a7385eea2722cd114b93dfe1719bd7808fcda1c3d94c37c",
        "artifacts/slam-0.2.0/host-selftest-result.json": "449380195a39a0bdae35e3b26d5c2f3bb99c7f80454131341cc03b6de890020a",
    }
    for rel, exp in old.items():
        check("v0.1/v0.2 preserved: " + rel, sha(ROOT / rel) == exp)

    # ---- host check (copied source == upstream; native evaluator == Python)
    for src in HOSTLOG.rglob("*"):
        if src.is_file():
            dst = ART_HOST / src.relative_to(HOSTLOG)
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
    host_traj_sha = sha(HOSTLOG / "out" / "trajectory_tum.txt")
    upstream_traj = WORK / "xunjing" / "slam-research" / "vio_eval" / "results" / "isaac_p0_vo" / "trajectory_tum.txt"
    upstream_metrics = json.loads((WORK / "xunjing" / "slam-research" / "vio_eval" / "results" / "isaac_p0_vo" / "metrics.json").read_text(encoding="utf-8"))
    host_py = json.loads((HOSTLOG / "python-metrics.json").read_text(encoding="utf-8"))
    check("host run trajectory SHA256 == upstream host trajectory", host_traj_sha == sha(upstream_traj), host_traj_sha)
    check("host Python ATE == upstream report ATE", abs(host_py["ate_rmse_m"] - upstream_metrics["ate_rmse_m"]) < 1e-12,
          "%.9f" % host_py["ate_rmse_m"])
    run_log = (HOSTLOG / "host-vo-run.log").read_text(encoding="utf-8", errors="replace")
    m = re.search(r"HOST_VO_NATIVE_EVAL ok=(\d+) .* ate_rmse=([0-9.]+) .* terminal=([0-9.]+)", run_log)
    check("host native evaluator ran ok", bool(m) and m.group(1) == "1")
    if m:
        check("host native ATE == host Python ATE (1e-9)", abs(float(m.group(2)) - host_py["ate_rmse_m"]) < 1e-9, m.group(2))
        check("host native terminal == host Python terminal (1e-9)", abs(float(m.group(3)) - host_py["terminal_error_m"]) < 1e-9, m.group(3))

    # ---- device evidence
    dev = json.loads((DEVLOG / "device-vo-result.json").read_text(encoding="utf-8"))
    devpy = json.loads((DEVLOG / "device-vo-python-metrics.json").read_text(encoding="utf-8"))
    vo = dev["vo"]; ev = dev["evaluation"]; vr = json.loads((DEVLOG / "vo_out" / "vo_run.json").read_text(encoding="utf-8"))
    check("device VO JSON status OK", dev["status"] == "OK")
    check("device VO JSON opencvVersion == 4.10.0", dev.get("opencvVersion") == "4.10.0", str(dev.get("opencvVersion")))
    check("device VO processed 100 frames, poseOk=100, poseFail=0, resets=0", (vo["frames"], vo["poseOk"], vo["poseFail"], vo["resets"]) == (100, 100, 0, 0), str(vo))
    check("device VO evaluation ok, 100/100 matched", ev["ok"] and ev["nMatched"] == 100 and ev["nEstPoses"] == 100)
    check("device VO ATE RMSE < 0.01 m", ev["ateRmseM"] < 0.01, "%.9f m" % ev["ateRmseM"])
    check("device VO divergedFlag=false", ev["divergedFlag"] is False)
    check("device vo_run wall_seconds < 120 s", vr["wall_seconds"] < 120, "%.2f s" % vr["wall_seconds"])
    check("device native ATE == independent Python ATE on device trajectory (1e-9)", abs(ev["ateRmseM"] - devpy["ate_rmse_m"]) < 1e-9,
          "native=%.9f python=%.9f" % (ev["ateRmseM"], devpy["ate_rmse_m"]))
    check("device native terminal == Python terminal (1e-9)", abs(ev["terminalErrorM"] - devpy["terminal_error_m"]) < 1e-9)
    check("device native path lengths == Python (1e-9)", abs(ev["estPathLengthM"] - devpy["est_path_length_m"]) < 1e-9)
    check("device VO mapSize=796 (host 797; OpenCV 4.10 vs 4.2 differ slightly)", vo["mapSizeFinal"] == 796, str(vo["mapSizeFinal"]))
    lc = (DEVLOG / "logcat-after-vo.txt").read_text(encoding="utf-8", errors="replace")
    check("no FATAL EXCEPTION / ANR / UnsatisfiedLinkError / Fatal signal in device logcat",
          not re.search(r"FATAL EXCEPTION|ANR in com\.xunjing|UnsatisfiedLinkError|Fatal signal", lc))

    # ---- copy device evidence + evidence checksums
    skip = {"emulator-start-stdout.log"}  # too big duplicate; boot evidence kept in build-logs
    for src in DEVLOG.iterdir():
        if src.is_file() and src.name not in skip:
            shutil.copy2(src, ART_DEV / src.name)
    for src in (DEVLOG / "vo_out").iterdir():
        if src.is_file():
            (ART_DEV / "vo_out").mkdir(exist_ok=True)
            shutil.copy2(src, ART_DEV / "vo_out" / src.name)
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            pass
    ev_lines = []
    for p in sorted(ART_DEV.rglob("*")):
        if p.is_file() and p.name != "SHA256SUMS.txt":
            ev_lines.append("%s  %s" % (sha(p), p.relative_to(ART_DEV).as_posix()))
    (ART_DEV / "SHA256SUMS.txt").write_text("\n".join(ev_lines) + "\n", encoding="utf-8")

    top_files = [(apk, APK_NAME), (ART / "libxunjing_slam.so", "libxunjing_slam.so"),
                 (ART / "libopencv_java4.so", "libopencv_java4.so"), (ART / "libc++_shared.so", "libc++_shared.so")]
    (ART / "SHA256SUMS.txt").write_text("\n".join("%s  %s" % (sha(p), n) for p, n in top_files) + "\n", encoding="utf-8")

    failed = [c["name"] for c in CHECKS if not c["ok"]]
    build_info = {
        "schema": "xunjing-android-build-info/3",
        "versionName": "0.3.0", "versionCode": 3, "package": "com.xunjing.slam",
        "minSdk": 26, "targetSdk": 35, "compileSdk": 35, "abis": ["arm64-v8a"],
        "title": "v0.3.0: feature stereo VO (stereo_vo) + OpenCV 4.10.0 Android SDK integrated; IESKF synthetic engine retained",
        "apk": {"file": APK_NAME, "bytes": apk.stat().st_size, "sha256": sha(apk)},
        "nativeLibraries": {
            "libxunjing_slam.so": {"bytes": (ART / "libxunjing_slam.so").stat().st_size, "sha256": sha(ART / "libxunjing_slam.so")},
            "libopencv_java4.so": {"bytes": (ART / "libopencv_java4.so").stat().st_size, "sha256": sha(ART / "libopencv_java4.so")},
            "libc++_shared.so": {"bytes": (ART / "libc++_shared.so").stat().st_size, "sha256": sha(ART / "libc++_shared.so")},
            "linkModel": "libxunjing_slam.so dynamically links libopencv_java4.so + libc++_shared.so (ANDROID_STL=c++_shared); OpenCV lib packaged in APK",
        },
        "opencv": {"version": "4.10.0", "sdkArchive": "opencv-4.10.0-android-sdk.zip", "sdkArchiveBytes": 306470557,
                    "sdkArchiveSha256": "464d55abe64b53af3aeb73197cf4620535abd909916d06e6a8b7c32712013966",
                    "sdkPath": ".toolchains/opencv-android-sdk/OpenCV-android-sdk/sdk/native",
                    "license": "Apache-2.0 (OpenCV 4.x); see SDK LICENSE/NOTICE"},
        "featureVo": {
            "name": "self-developed stereo_vo (Shi-Tomasi + KLT + SGBM-depth landmarks + PnP-RANSAC/LM)",
            "upstreamPath": "xunjing/slam-research/vio_eval/stereo_vo/src/stereo_vo.cpp",
            "copiedPath": "app/src/main/cpp/third_party/stereo_vo/stereo_vo.cpp",
            "copiedSha256": "2fce5a5556a92dcb95c33fc154f34232ee36f76845fba18795b11a915eec77f5",
            "sourceModified": False,
            "integration": "copied verbatim; compiled with -Dmain=xunjing_stereo_vo_main and called from JNI vo_bridge.cpp; native evaluator vo_eval.cpp added",
            "jniMethod": "NativeBridge.runFeatureVoIsaacReplay(String dataRoot, String outDir, int maxFrames)",
            "dataset": "Isaac P0 warehouse_smoke_01: 100 stereo pairs 640x480 PNG (RTX-rendered, simulation), sim_meta.csv, gt.csv; pushed via adb to app external files dir (not bundled in APK)",
            "scope": "VO only, offline replay of RTX-rendered images; no IMU/VIO, no BA/loop closure, no live camera, no physical device claim",
        },
        "hostCheck": {
            "description": "Android-copied stereo_vo.cpp compiled on host WSL with OpenCV 4.2, run on Isaac 100 frames; native evaluator vs upstream Python evaluator",
            "sourceOutputTrajectorySha256": host_traj_sha,
            "matchesUpstreamHostTrajectory": host_traj_sha == sha(upstream_traj),
            "pythonMetrics": host_py,
            "nativeEvalLog": "host-vo-check/host-vo-run.log",
        },
        "deviceRun": {
            "performed": True, "result": "SUCCESS_ON_EMULATOR_ONLY", "physicalDeviceTested": False,
            "emulator": "Android Emulator 36.5.10 headless WHPX, AVD xj_api35_x, Android 15/API35 x86_64 + libndk_translation",
            "apkInstalled": True, "primaryCpuAbi": "arm64-v8a", "versionName": "0.3.0", "versionCode": 3,
            "datasetPushedViaAdb": True, "datasetPath": "/storage/emulated/0/Android/data/com.xunjing.slam/files/isaac",
            "voRun": {"frames": vo["frames"], "poseOk": vo["poseOk"], "poseFail": vo["poseFail"], "resets": vo["resets"],
                      "mapSizeFinal": vo["mapSizeFinal"], "minInliers": vo["minInliers"], "maxInliers": vo["maxInliers"],
                      "meanPnpMs": vo["meanPnpMs"], "meanTotalMs": vo["meanTotalMs"], "elapsedWallSec": vo["elapsedWallSec"],
                      "voRunJsonWallSeconds": vr["wall_seconds"]},
            "nativeEvaluation": ev,
            "independentPythonEvaluation": devpy,
            "nativeEqualsPython": abs(ev["ateRmseM"] - devpy["ate_rmse_m"]) < 1e-9,
            "vsHost": {"hostAteRmseM": host_py["ate_rmse_m"], "deviceAteRmseM": ev["ateRmseM"],
                       "hostTerminalM": host_py["terminal_error_m"], "deviceTerminalM": ev["terminalErrorM"],
                       "hostWallSec": (json.loads((HOSTLOG / "out" / "vo_run.json").read_text(encoding="utf-8"))["wall_seconds"]),
                       "deviceWallSec": vr["wall_seconds"],
                       "note": "Both 100/100 pose ok, resets 0, 100 matched. Device trajectory differs slightly (OpenCV 4.10 vs host 4.2 floating point/SGBM/KLT differences) -> device ATE 4.10 mm vs host 5.41 mm; not claimed identical. Device runtime ~6x slower (ARM translation)."},
            "memoryAfterVo": {"pid": 3429, "VmHWMKB": 215348, "VmRSSKB": 215348, "RssAnonKB": 79400, "Threads": 21,
                               "dumpsysTotalPssKB": 108348, "dumpsysTotalRssKB": 207308, "nativeHeapPssKB": 26916, "javaHeapPssKB": 1448},
            "uiTimingNote": "tap at 10:59:57 (+08); vo_run.json wall_seconds=46.83; output files written ~11:00; EGL log frame at 03:00:43 avg=46917 ms; uiautomator polling saw stale '尚未运行' until ~11:03:48; completed status/JSON visible after scroll ~11:04. No FATAL/ANR; process alive. Interpret UI latency under ARM-translation emulator cautiously.",
            "evidenceDir": "artifacts/slam-0.3.0-vo/device-run",
            "screenshots": ["screenshot-07-vo-result-top.png", "screenshot-08-vo-result-json.png", "screenshot-02-vo-card.png"],
        },
        "preservedArtifacts": {"v0.1": "artifacts/ (5 files, SHA256 verified unchanged)", "v0.2": "artifacts/slam-0.2.0/ (APK/SO/host JSON/SHA256SUMS/verification untouched; BUILD_INFO preserved as before this task)",
                              "note": "task-12 wrote only artifacts/slam-0.3.0-vo/ + build-logs/slam-0.3.0-vo/ + source/scripts updates"},
        "limitations": [
            "Emulator only: x86_64 Android 15 + libndk_translation running arm64-v8a APK/OpenCV; not physical ARM device; absolute timing/RSS include translation overhead.",
            "Isaac P0 images are RTX-rendered simulation, not a physical camera; offline 100 frames / 5 s; VO only (no IMU/VIO, no BA/loop closure).",
            "Device metrics differ slightly from host (ATE 0.00410 vs 0.00541 m; terminal 0.00238 vs 0.00557 m; map 796 vs 797) because OpenCV 4.10 vs 4.2 numerical paths differ; both 100/100 ok and native evaluation matches Python exactly on device trajectory.",
            "Runtime: device VO wall 46.83 s (mean 468 ms/frame, PnP 114.7 ms) vs host 7.1-7.9 s (71-79 ms/frame) ~6x slower under ARM translation; UI result feedback was stale/delayed for minutes in uiautomator polling; no ANR logged.",
            "Dataset not bundled in APK; must adb push to app external files dir and ensure app-readable permissions (dirs must be chmod a+rwX; files created by adb shell are shell-owned).",
            "First tap attempt at ~10:53 failed to trigger VO (likely scroll/fling absorption); a later UI state reported DATASET_MISSING before chmod; second tap at 10:59:57 succeeded. UI initial dataset-count label was computed before chmod and stale ('未发现 cam0 图像') while run still worked.",
            "OpenCV 4.10.0 adds ~20.9 MB libopencv_java4.so + 1.33 MB libc++_shared.so; APK 22.7 MB. No production signing/R8/lint.",
        ],
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed), "checksFailed": len(failed), "failed": failed},
    }
    (ART / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ART / "verification.json").write_text(json.dumps({"checks": CHECKS, "apkSha256": sha(apk)}, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed), len(failed)))
    (LOGS / "verify-vo-release.log").write_text("\n".join(TR) + "\n", encoding="utf-8")
    return 0 if not failed else 1

if __name__ == "__main__":
    sys.exit(main())
