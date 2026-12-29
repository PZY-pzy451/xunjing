#!/usr/bin/env python3
"""v0.2.0 post-build verification and artifact packaging for the SLAM-integrated APK.

Unlike scripts/verify-release.py (v0.1.0 metadata-only shell), this script:
  * leaves all v0.1 evidence in artifacts/ and build-logs/ untouched (and asserts it)
  * packages the new APK + bundled .so + host engine JSON under artifacts/slam-0.2.0/
  * verifies APK zip/signature/alignment/manifest/DEX, ELF AArch64 + 16KB alignment,
    exactly 5 JNI exports, and engine/self-test strings inside libxunjing_slam.so
  * validates the actual host JNI engine self-test JSON metrics (real engine run)
  * writes SHA256SUMS.txt, BUILD_INFO.json, verification.json and build-logs/slam-0.2.0/*
Exit code 0 iff all checks pass.
"""
from __future__ import annotations

import datetime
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

ANDROID_DIR = Path(__file__).resolve().parent.parent
WORKSPACE = ANDROID_DIR.parent.parent
TOOLCHAINS = WORKSPACE / ".toolchains"
SDK = TOOLCHAINS / "sdk"
BUILD_TOOLS = SDK / "build-tools" / "35.0.1"
NDK_REV = "26.2.11394342"
NDK_BIN = SDK / "ndk" / NDK_REV / "toolchains" / "llvm" / "prebuilt" / "windows-x86_64" / "bin"
ARTIFACTS = ANDROID_DIR / "artifacts" / "slam-0.2.0"
LOGS = ANDROID_DIR / "build-logs" / "slam-0.2.0"
APK_SRC = ANDROID_DIR / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
APK_NAME = "xunjing-slam-0.2.0-slam-selftest-release.apk"
SO_NAME = "libxunjing_slam.so"
HOST_JSON_NAME = "host-selftest-result.json"
SO_ENTRY = "lib/arm64-v8a/libxunjing_slam.so"

EXPECTED_JNI_SYMBOLS = {
    "Java_com_xunjing_slam_NativeBridge_nativeInfo",
    "Java_com_xunjing_slam_NativeBridge_nativeTargetApi",
    "Java_com_xunjing_slam_NativeBridge_slamCoreAvailable",
    "Java_com_xunjing_slam_NativeBridge_slamHardwareReady",
    "Java_com_xunjing_slam_NativeBridge_runSyntheticSlamSelfTest",
}
EXPECTED_CERT_SHA256 = "6bbbad216ad9a379449e8ada01d13e25ec44a5f8442998bc111b001fbec2d707"

# v0.1.0 shell evidence that must remain byte-identical.
V01_EXPECTED = {
    "artifacts/xunjing-slam-0.1.0-release.apk": "70127cdd96f64dd154ef07eed2ed859b0447c2b38f2afb5e82e70f335de6e17e",
    "artifacts/libxunjing_slam.so": "5ef76b2328ed106706e9bbb1bd4ab605c80333db6ca5ff7d054115f906c179c4",
    "build-logs/gradle-clean-assemble-release.log": None,
    "build-logs/host-jni-smoke.log": None,
    "build-logs/verify-release.log": None,
}

CHECKS: list[dict] = []
TRANSCRIPT: list[str] = []

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:  # pragma: no cover
    pass


def say(text: str = "") -> None:
    print(text)
    TRANSCRIPT.append(text)


def check(name: str, ok: bool, detail: str = "") -> bool:
    CHECKS.append({"name": name, "ok": bool(ok), "detail": detail})
    say(("PASS  " if ok else "FAIL  ") + name + ((" — " + detail) if detail else ""))
    return bool(ok)


def run(cmd, log_name: str | None = None, timeout: int = 180) -> tuple[int, str]:
    try:
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=timeout, cwd=str(ANDROID_DIR))
        out = proc.stdout.decode("utf-8", errors="replace")
        code = proc.returncode
    except Exception as exc:  # noqa: BLE001
        out = "EXCEPTION: %r\n" % (exc,)
        code = 127
    if log_name:
        (LOGS / log_name).write_text(
            "$ " + (cmd if isinstance(cmd, str) else " ".join(str(c) for c in cmd)) + "\n\n" + out,
            encoding="utf-8",
        )
    return code, out


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def find_java() -> str:
    jh = os.environ.get("JAVA_HOME")
    if jh:
        cand = Path(jh) / "bin" / "java.exe"
        if cand.exists():
            return str(cand)
    found = shutil.which("java")
    if found:
        return found
    raise RuntimeError("java not found (set JAVA_HOME)")


def parse_elf(data: bytes) -> dict:
    info: dict = {
        "magic_ok": data[:4] == b"\x7fELF",
        "class_64": data[4] == 2,
        "little_endian": data[5] == 1,
    }
    e_type, e_machine = struct.unpack_from("<HH", data, 16)
    info["e_type"] = e_type
    info["e_machine"] = e_machine
    e_phoff = struct.unpack_from("<Q", data, 32)[0]
    e_shoff = struct.unpack_from("<Q", data, 40)[0]
    e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHHHH", data, 54)
    loads = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type = struct.unpack_from("<I", data, off)[0]
        if p_type == 1:
            p_flags, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align = struct.unpack_from("<IQQQQQQ", data, off + 4)
            loads.append({"flags": p_flags, "offset": p_offset, "filesz": p_filesz, "memsz": p_memsz, "align": p_align})
    info["loads"] = loads
    names = []
    if e_shoff and e_shnum:
        shstr_off = e_shoff + e_shstrndx * e_shentsize
        shstr_offset = struct.unpack_from("<Q", data, shstr_off + 24)[0]
        for i in range(e_shnum):
            sh = e_shoff + i * e_shentsize
            sh_name, _sh_type = struct.unpack_from("<II", data, sh)
            end = data.find(b"\x00", shstr_offset + sh_name)
            names.append(data[shstr_offset + sh_name : end].decode("ascii", "replace"))
    info["sections"] = names
    return info


def main() -> int:
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    LOGS.mkdir(parents=True, exist_ok=True)
    say("== Xunjing Android v0.2.0 SLAM-integrated release verification ==")
    say("time_utc=%s" % datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"))

    # ------------------------------------------------- preserve v0.1 evidence
    say("\n-- v0.1.0 shell evidence preservation --")
    for rel, expected_hash in V01_EXPECTED.items():
        p = ANDROID_DIR / rel
        exists = p.is_file()
        if expected_hash is not None:
            actual = sha256_file(p) if exists else ""
            check("v0.1 preserved byte-identical: %s" % rel, exists and actual == expected_hash, actual)
        else:
            check("v0.1 evidence still present: %s" % rel, exists, ("%d bytes" % p.stat().st_size) if exists else "missing")
    old_verify = (ANDROID_DIR / "build-logs" / "verify-release.log")
    if old_verify.is_file():
        old_text = old_verify.read_text(encoding="utf-8", errors="replace")
        check("v0.1 verify log still reports 57/57", "57 checks, 57 passed, 0 failed" in old_text)
        check("v0.1 host JNI log still reports 9/9", "HOST_JNI_SMOKE_PASSED=9 FAILED=0" in (ANDROID_DIR / "build-logs" / "host-jni-smoke.log").read_text(encoding="utf-8", errors="replace"))

    if not APK_SRC.is_file():
        say("FATAL: APK not found: %s (build first)" % APK_SRC)
        return 2
    apk = ARTIFACTS / APK_NAME
    so = ARTIFACTS / SO_NAME
    shutil.copy2(APK_SRC, apk)
    say("apk_source=%s" % APK_SRC)
    say("apk_artifact=%s" % apk)

    # ------------------------------------------------------------- zip contents
    say("\n-- APK zip contents --")
    with zipfile.ZipFile(apk) as z:
        names = z.namelist()
        infos = {i.filename: i for i in z.infolist()}
        for i in z.infolist():
            say("  %-46s size=%-9d compressed=%-9d method=%s" % (i.filename, i.file_size, i.compress_size, i.compress_type))
        check("APK zip CRC integrity (testzip)", z.testzip() is None)
        for required in ("AndroidManifest.xml", "classes.dex", "resources.arsc", SO_ENTRY):
            check("APK contains %s" % required, required in names)
        abi_entries = [n for n in names if n.startswith("lib/")]
        check("APK native entries are exactly arm64-v8a/libxunjing_slam.so", abi_entries == [SO_ENTRY], repr(abi_entries))
        so_info = infos.get(SO_ENTRY)
        check("libxunjing_slam.so is stored uncompressed (JNI loads from APK)", bool(so_info) and so_info.compress_type == zipfile.ZIP_STORED)
        if so_info:
            so_bytes = z.read(SO_ENTRY)
            so.write_bytes(so_bytes)
            check("extracted .so size == zip entry size", len(so_bytes) == so_info.file_size, "%d bytes" % len(so_bytes))
        dex_info = infos.get("classes.dex")
        check("DEX grew beyond metadata-only shell (classes.dex > 12000 B)", bool(dex_info) and dex_info.file_size > 12000,
              "%d bytes" % (dex_info.file_size if dex_info else 0))

    apk_sha = sha256_file(apk)
    so_sha = sha256_file(so)
    apk_size = apk.stat().st_size
    so_size = so.stat().st_size
    say("apk_bytes=%d apk_sha256=%s" % (apk_size, apk_sha))
    say("so_bytes=%d  so_sha256=%s" % (so_size, so_sha))
    check("native .so embeds the real engine (size > 300 KB vs 214 KB metadata-only)", so_size > 300000, "%d bytes" % so_size)

    # ---------------------------------------------------------------- apksigner
    say("\n-- apksigner verify --")
    java = find_java()
    code, out = run([java, "-jar", str(BUILD_TOOLS / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(apk)],
                    "verify-apksigner.txt")
    say(out.strip()[:1000])
    check("apksigner verify exit code 0", code == 0)
    check("apksigner: v2 signature verified", "Verified using v2 scheme (APK Signature Scheme v2): true" in out)
    check("apksigner: v3 signature verified", "Verified using v3 scheme (APK Signature Scheme v3): true" in out)
    cert_sha = ""
    m = re.search(r"Signer #1 certificate SHA-256 digest:\s*([0-9a-f]{64})", out)
    if m:
        cert_sha = m.group(1)
    cert_dn = ""
    m = re.search(r"Signer #1 certificate DN:\s*(.+)", out)
    if m:
        cert_dn = m.group(1).strip()
    check("APK signed by dev certificate CN=Xunjing Dev", cert_dn.startswith("CN=Xunjing Dev"), cert_dn)
    check("signing certificate unchanged vs v0.1.0 (SHA-256 matches)", cert_sha == EXPECTED_CERT_SHA256, cert_sha)
    say("signer_cert_sha256=%s" % cert_sha)

    # ----------------------------------------------------------------- zipalign
    say("\n-- zipalign -c -P 16 -v 4 --")
    code, out = run([str(BUILD_TOOLS / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)], "verify-zipalign.txt")
    say(out.strip()[:900])
    check("zipalign -c -P 16 exit code 0", code == 0)
    check("zipalign reports libxunjing_slam.so OK + uncompressed",
          bool(re.search(r"lib/arm64-v8a/libxunjing_slam\.so \(OK\)\s*$", out, re.M)))
    check("zipalign reports no BAD entries", "BAD" not in out)

    # -------------------------------------------------------------------- aapt2
    say("\n-- aapt2 dump badging --")
    code, out = run([str(BUILD_TOOLS / "aapt2.exe"), "dump", "badging", str(apk)], "verify-aapt2-badging.txt")
    say(out.strip()[:800])
    check("aapt2 badging exit code 0", code == 0)
    check("package name com.xunjing.slam", "package: name='com.xunjing.slam'" in out)
    check("versionName 0.2.0 / versionCode 2", "versionName='0.2.0'" in out and "versionCode='2'" in out)
    check("minSdkVersion 26", "minSdkVersion:'26'" in out)
    check("targetSdkVersion 35", "targetSdkVersion:'35'" in out)
    check("native-code is arm64-v8a only", "native-code: 'arm64-v8a'" in out and "native-code:" in out)
    check("launchable activity com.xunjing.slam.MainActivity", "launchable-activity: name='com.xunjing.slam.MainActivity'" in out)
    check("application label 寻径 SLAM", "application-label:'寻径 SLAM'" in out)

    # ---------------------------------------------------- apkanalyzer manifest/dex
    say("\n-- apkanalyzer manifest print / dex packages --")
    apkanalyzer = SDK / "cmdline-tools" / "latest" / "bin" / "apkanalyzer.bat"
    code_m, manifest_out = run('cmd.exe /d /s /c ""%s" manifest print "%s""' % (apkanalyzer, apk), "verify-manifest.txt")
    code_d, dex_out = run('cmd.exe /d /s /c ""%s" dex packages --defined-only "%s""' % (apkanalyzer, apk), "verify-dex-packages.txt")
    check("apkanalyzer manifest print exit code 0", code_m == 0)
    check("manifest: package=com.xunjing.slam", 'package="com.xunjing.slam"' in manifest_out)
    check("manifest: versionName=0.2.0 / versionCode 2 / minSdk=26 / targetSdk=35",
          'android:versionName="0.2.0"' in manifest_out and 'android:versionCode="2"' in manifest_out
          and 'android:minSdkVersion="26"' in manifest_out and 'android:targetSdkVersion="35"' in manifest_out)
    check("manifest: extractNativeLibs=false", 'android:extractNativeLibs="false"' in manifest_out)
    check("manifest: MainActivity is exported launcher", 'com.xunjing.slam.MainActivity' in manifest_out and 'android:exported="true"' in manifest_out)
    check("apkanalyzer dex packages exit code 0", code_d == 0)
    check("DEX contains NativeBridge class", "com.xunjing.slam.NativeBridge" in dex_out)
    for method in ("nativeInfo()", "nativeTargetApi()", "slamCoreAvailable()", "slamHardwareReady()", "runSyntheticSlamSelfTest()"):
        check("DEX contains NativeBridge.%s" % method, re.search(r"NativeBridge[^\n]*\b" + re.escape(method), dex_out) is not None)
    check("DEX contains MainActivity class", "com.xunjing.slam.MainActivity" in dex_out)
    say("dex classes/methods for com.xunjing.slam.NativeBridge:")
    for line in dex_out.splitlines():
        if "com.xunjing.slam.NativeBridge" in line:
            say("  " + line.strip())

    # ------------------------------------------------------------------- ELF/JNI
    say("\n-- ELF / JNI symbol / engine string verification --")
    data = so.read_bytes()
    elf = parse_elf(data)
    readelf = str(NDK_BIN / "llvm-readelf.exe")
    llvm_nm = str(NDK_BIN / "llvm-nm.exe")
    code_h, out_h = run([readelf, "-h", str(so)])
    code_l, out_l = run([readelf, "-l", str(so)])
    code_d2, out_d = run([readelf, "-d", str(so)])
    run([readelf, "-S", str(so)], "verify-elf-sections.txt")
    code_nm, out_nm = run([llvm_nm, "-D", "--defined-only", str(so)], "verify-exported-symbols.txt")
    (LOGS / "verify-elf-headers.txt").write_text(
        "$ llvm-readelf -h -l -d libxunjing_slam.so\n\n" + out_h + "\n" + out_l + "\n" + out_d, encoding="utf-8")
    check("ELF magic / ELF64 / little-endian", elf["magic_ok"] and elf["class_64"] and elf["little_endian"])
    check("ELF e_type == ET_DYN (3, shared object)", elf["e_type"] == 3, "e_type=%d" % elf["e_type"])
    check("ELF e_machine == EM_AARCH64 (183)", elf["e_machine"] == 183, "e_machine=%d" % elf["e_machine"])
    loads = elf["loads"]
    check("ELF has PT_LOAD segments", len(loads) >= 2, str(len(loads)))
    check("all PT_LOAD p_align == 0x4000 (16 KB page compatible)", all(l["align"] == 0x4000 for l in loads),
          ", ".join(hex(l["align"]) for l in loads))
    check("ELF has RX and RW LOAD segments, no W+X segment",
          any((l["flags"] & 1) and (l["flags"] & 4) for l in loads)
          and any((l["flags"] & 2) and not (l["flags"] & 1) for l in loads)
          and not any((l["flags"] & 3) == 3 for l in loads))
    check("ELF symbol table stripped (.symtab absent)", ".symtab" not in elf["sections"])
    check("ELF debug sections stripped (.debug* absent)", not any(s.startswith(".debug") for s in elf["sections"]))
    check("ELF has .dynsym and .text", ".dynsym" in elf["sections"] and ".text" in elf["sections"])
    needed = re.findall(r"\(NEEDED\)\s+Shared library: \[([^\]]+)\]", out_d)
    soname = re.findall(r"\(SONAME\)\s+Library soname: \[([^\]]+)\]", out_d)
    check("SONAME == libxunjing_slam.so", soname == [SO_NAME], repr(soname))
    check("NEEDED libc.so present", "libc.so" in needed, repr(needed))
    check("no libc++_shared.so / OpenCV dependency", "libc++_shared.so" not in needed and not any("opencv" in n.lower() for n in needed), repr(needed))
    exported = {line.split()[-1] for line in out_nm.splitlines() if line.split()}
    check("exactly the 5 expected JNI symbols are exported", exported == EXPECTED_JNI_SYMBOLS, ", ".join(sorted(exported)))
    for sym in sorted(EXPECTED_JNI_SYMBOLS):
        check("exported symbol: %s" % sym, sym in exported)

    # Metadata + engine/self-test literals inside the stripped release .so.
    for literal, label in [
        (b"xunjing_slam ", "xunjing_slam metadata literal"),
        (b"0.2.0", "0.2.0 version literal"),
        (b"abi=", "abi= literal"),
        (b"cxx=", "cxx= literal"),
        (b"jni=", "jni= literal"),
        (b"slamCore=", "slamCore= literal"),
        (b"integrated(synthetic)", "integrated(synthetic) capability literal"),
        (b"hardware=", "hardware= literal"),
        (b"not-integrated", "not-integrated hardware literal"),
        (b"engine=stereo-inertial-iekf/", "engine=stereo-inertial-iekf/ literal"),
        (b"xunjing_stereo_inertial_iekf", "engine name string"),
        (b"xunjing.android.slam_selftest.v1", "self-test JSON schema string"),
        (b"closedRmsePosM", "closedRmsePosM JSON metric key"),
        (b"openRmsePosM", "openRmsePosM JSON metric key"),
        (b"updateSuccesses", "updateSuccesses JSON metric key"),
        (b"gtSeededMap", "gtSeededMap JSON config key"),
        (b"realSensors", "realSensors JSON honesty flag"),
        (b"opencvLinked", "opencvLinked JSON honesty flag"),
        (b"groundTruthAnchoredFirstFrameMap", "groundTruthAnchoredFirstFrameMap JSON honesty flag"),
        (b"Synthetic ray-cast stereo depth", "synthetic-scope note string"),
    ]:
        check(".so contains %s" % label, literal in data)

    # -------------------------------------------------- host JNI engine self-test
    say("\n-- host JNI engine execution evidence --")
    host_json_src = LOGS / HOST_JSON_NAME
    host_json_artifact = ARTIFACTS / HOST_JSON_NAME
    host_data: dict | None = None
    if host_json_src.is_file():
        shutil.copy2(host_json_src, host_json_artifact)
        try:
            host_data = json.loads(host_json_artifact.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            say("host JSON parse error: %r" % (exc,))
    check("host self-test JSON exists (%s)" % HOST_JSON_NAME, host_json_src.is_file())
    if host_data is not None:
        hm = host_data.get("metrics", {})
        hc = host_data.get("config", {})
        say("host_engine_metrics=" + json.dumps(hm, ensure_ascii=False))
        check("host self-test status == OK", host_data.get("status") == "OK", str(host_data.get("status")))
        check("host self-test schema == xunjing.android.slam_selftest.v1", host_data.get("schema") == "xunjing.android.slam_selftest.v1")
        check("host self-test engine == xunjing_stereo_inertial_iekf", host_data.get("engine") == "xunjing_stereo_inertial_iekf")
        check("host self-test engineVersion == 0.1.0", host_data.get("engineVersion") == "0.1.0")
        check("host self-test marks synthetic=true", host_data.get("synthetic") is True)
        check("host self-test marks realSensors=false", host_data.get("realSensors") is False)
        check("host self-test marks opencvLinked=false", host_data.get("opencvLinked") is False)
        check("host self-test config gtSeededMap=true", hc.get("gtSeededMap") is True and host_data.get("groundTruthAnchoredFirstFrameMap") is True)
        check("host self-test config seed == 20261227", hc.get("seed") == 20261227, str(hc.get("seed")))
        check("host self-test imuSamples == 1201", hm.get("imuSamples") == 1201, str(hm.get("imuSamples")))
        check("host self-test depthFrames == 121", hm.get("depthFrames") == 121, str(hm.get("depthFrames")))
        check("host self-test updateAttempts == 120", hm.get("updateAttempts") == 120, str(hm.get("updateAttempts")))
        check("host self-test updateSuccesses == 120", hm.get("updateSuccesses") == 120, str(hm.get("updateSuccesses")))
        check("host self-test updateFailures == 0", hm.get("updateFailures") == 0, str(hm.get("updateFailures")))
        check("host self-test treeValid == true", hm.get("treeValid") is True)
        check("host self-test mapPointsFinal == 19644", hm.get("mapPointsFinal") == 19644, str(hm.get("mapPointsFinal")))
        check("host self-test openRmsePosM > 1.0 m (pure IMU drifts)", float(hm.get("openRmsePosM", 0)) > 1.0, str(hm.get("openRmsePosM")))
        check("host self-test closedRmsePosM in (0, 0.10) m", 0.0 < float(hm.get("closedRmsePosM", 0)) < 0.10, str(hm.get("closedRmsePosM")))
        check("host self-test closedRmsePosM < 10% of openRmsePosM", float(hm.get("closedRmsePosM", 9)) < 0.1 * float(hm.get("openRmsePosM", 0)))
        check("host self-test closedTerminalPosErrM < 0.10 m", float(hm.get("closedTerminalPosErrM", 9)) < 0.10, str(hm.get("closedTerminalPosErrM")))
        check("host self-test closedRmseRotDeg < 3 deg", float(hm.get("closedRmseRotDeg", 99)) < 3.0, str(hm.get("closedRmseRotDeg")))
        check("host self-test inlierRatioOfCandidates > 0.70", float(hm.get("inlierRatioOfCandidates", 0)) > 0.70, str(hm.get("inlierRatioOfCandidates")))
        check("host self-test runtimeSec > 0.5 s (engine actually computed)", float(hm.get("runtimeSec", 0)) > 0.5, str(hm.get("runtimeSec")))
    else:
        check("host self-test JSON parsed", False, "missing or invalid")

    host_native = None
    host_jni = None
    native_log = LOGS / "host-native-info-test.log"
    jni_log = LOGS / "host-slam-jni-smoke.log"
    if native_log.is_file():
        m = re.search(r"HOST_NATIVE_INFO_TESTS_PASSED=(\d+) FAILED=(\d+)", native_log.read_text(encoding="utf-8", errors="replace"))
        if m:
            host_native = {"passed": int(m.group(1)), "failed": int(m.group(2))}
    if jni_log.is_file():
        m = re.search(r"HOST_SLAM_JNI_SMOKE_PASSED=(\d+) FAILED=(\d+)", jni_log.read_text(encoding="utf-8", errors="replace"))
        if m:
            host_jni = {"passed": int(m.group(1)), "failed": int(m.group(2))}
    check("host C++ metadata test passed (19/19)", host_native == {"passed": 19, "failed": 0}, repr(host_native))
    check("host Java->JNI->C++ engine smoke passed (39/39)", host_jni == {"passed": 39, "failed": 0}, repr(host_jni))

    # ------------------------------------------------------- optional emulator attempt
    emulator_attempt = None
    emu_path = LOGS / "emulator-attempt.json"
    if emu_path.is_file():
        try:
            emulator_attempt = json.loads(emu_path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            emulator_attempt = {"status": "unreadable", "error": repr(exc)}
    say("emulator_attempt=" + json.dumps(emulator_attempt, ensure_ascii=False))

    # ------------------------------------------------------------------- hashes
    say("\n-- SHA256SUMS --")
    files_for_sums = [(apk, APK_NAME), (so, SO_NAME)]
    if host_json_artifact.is_file():
        files_for_sums.append((host_json_artifact, HOST_JSON_NAME))
    sums_lines = ["%s  %s" % (sha256_file(p), n) for p, n in files_for_sums]
    sums = "\n".join(sums_lines) + "\n"
    (ARTIFACTS / "SHA256SUMS.txt").write_text(sums, encoding="utf-8")
    say(sums.strip())

    # ---------------------------------------------------------------- build info
    failed_names = [c["name"] for c in CHECKS if not c["ok"]]
    source_manifest = ANDROID_DIR / "app" / "src" / "main" / "cpp" / "third_party" / "slam" / "COPIED_FILES.sha256"
    build_info = {
        "schema": "xunjing-android-build-info/2",
        "generatedAtUtc": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
        "project": "xunjing/android v0.2.0 — JNI -> C++ stereo-inertial-iekf synthetic engine integration",
        "supersedes": "v0.1.0 metadata-only shell (artifacts/ and build-logs/ preserved untouched)",
        "package": "com.xunjing.slam",
        "versionName": "0.2.0",
        "versionCode": 2,
        "minSdk": 26,
        "targetSdk": 35,
        "compileSdk": 35,
        "abis": ["arm64-v8a"],
        "nativeLibrary": SO_NAME,
        "nativeLibraryBuildType": "release",
        "slamEngine": {
            "name": "xunjing_stereo_inertial_iekf",
            "version": "0.1.0",
            "source": "third_party/slam (copied snapshot of xunjing/slam-research/stereo-inertial-iekf)",
            "dependencies": "Eigen 3.3.7 headers (third_party/eigen), C++17 standard library; OpenCV NOT linked (SGBM stub, opencvLinked=false)",
            "jniMethods": ["runSyntheticSlamSelfTest", "slamCoreAvailable", "slamHardwareReady"],
            "mode": "synthetic closed-loop replay only (no camera/IMU hardware bridge, no real-time streaming, no loop closure)",
            "expectedNativeInfoOnArm64": "xunjing_slam 0.2.0 | abi=arm64-v8a | api=26 | cxx=201703 | build=release | jni=2 | slamCore=integrated(synthetic) | engine=stereo-inertial-iekf/0.1.0 | hardware=not-integrated",
            "copiedSourceManifest": str(source_manifest.relative_to(ANDROID_DIR)).replace("\\", "/"),
        },
        "apk": {"file": APK_NAME, "bytes": apk_size, "sha256": apk_sha},
        "nativeLibraryFile": {"file": SO_NAME, "bytes": so_size, "sha256": so_sha},
        "hostSelfTestResult": {
            "file": HOST_JSON_NAME,
            "bytes": host_json_artifact.stat().st_size if host_json_artifact.is_file() else None,
            "sha256": sha256_file(host_json_artifact) if host_json_artifact.is_file() else None,
            "host": "x86_64 Linux harness build (abi=host-x86_64, api=0, build=host-jni); NOT the arm64 APK execution",
            "metrics": host_data.get("metrics") if host_data else None,
            "config": host_data.get("config") if host_data else None,
        },
        "signing": {
            "schemesVerified": ["v2", "v3"],
            "certificateDn": cert_dn,
            "certificateSha256": cert_sha,
            "certificateUnchangedVsV010": cert_sha == EXPECTED_CERT_SHA256,
            "keyNote": "DEV-ONLY self-signed key in .toolchains/keys (not for production distribution)",
        },
        "toolchain": {
            "os": "Windows 11 host, PowerShell + WSL2 (Ubuntu 20.04, g++ 9.4.0) for host tests",
            "jdk": "Temurin JDK 21 (Windows build); Linux Temurin 21.0.13.1 only for host JNI smoke",
            "gradle": "8.7",
            "androidGradlePlugin": "8.6.1",
            "ndk": "26.2.11394342 (android-ndk-r26c-windows.zip, SHA1 verified)",
            "cmake": "3.22.1",
            "buildTools": "35.0.1",
            "platform": "android-35",
            "eigen": "3.3.7 headers copied from WSL /usr/include/eigen3 into third_party/eigen",
        },
        "hostTests": {
            "nativeInfoCppTest": host_native,
            "jniEngineSmoke": host_jni,
            "note": "Host x86_64 Linux harness: compiled the same NativeBridge.java + bridge/engine sources + vendored Eigen; ran runSyntheticSlamSelfTest() through a real JVM in ~4.5 s. Validates JNI wiring and engine computation, NOT arm64 Android runtime.",
        },
        "deviceRun": emulator_attempt if emulator_attempt else {
            "performed": False,
            "reason": "No physical arm64 device attached; emulator attempt results recorded separately (see build-logs/slam-0.2.0/emulator-*).",
        },
        "scope": "Synthetic closed-loop SLAM research engine linked and JNI-executable; no real camera/IMU, no hardware driver, no real-time SLAM, no loop closure, no production SLAM claim.",
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed_names), "checksFailed": len(failed_names), "failed": failed_names},
    }
    (ARTIFACTS / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ARTIFACTS / "verification.json").write_text(json.dumps({
        "generatedAtUtc": build_info["generatedAtUtc"],
        "checks": CHECKS,
        "apkSha256": apk_sha,
        "soSha256": so_sha,
        "hostSelfTestSha256": sha256_file(host_json_artifact) if host_json_artifact.is_file() else None,
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed_names), len(failed_names)))
    say("ARTIFACTS: %s" % ARTIFACTS)
    (LOGS / "verify-slam-release.log").write_text("\n".join(TRANSCRIPT) + "\n", encoding="utf-8")
    return 0 if not failed_names else 1


if __name__ == "__main__":
    sys.exit(main())
