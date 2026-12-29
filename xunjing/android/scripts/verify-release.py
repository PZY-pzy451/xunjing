#!/usr/bin/env python3
"""Post-build verification and artifact packaging for the Xunjing Android scaffold.

Run from anywhere with the bundled Python 3.12:
    python xunjing/android/scripts/verify-release.py

What it does (all checks are real command/file observations, no fabricated data):
  * copies the Gradle release APK into xunjing/android/artifacts/
  * extracts the exact libxunjing_slam.so bundled in the APK into artifacts/
  * checks APK zip contents / CRC / stored+aligned native library
  * runs apksigner verify, zipalign -c -P 16, aapt2 dump badging, apkanalyzer
  * parses the ELF header/program headers/sections and checks exported JNI symbols
  * writes SHA256SUMS.txt, BUILD_INFO.json, verification.json and build-logs/*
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
ARTIFACTS = ANDROID_DIR / "artifacts"
LOGS = ANDROID_DIR / "build-logs"
APK_SRC = ANDROID_DIR / "app" / "build" / "outputs" / "apk" / "release" / "app-release.apk"
APK_NAME = "xunjing-slam-0.1.0-release.apk"
SO_NAME = "libxunjing_slam.so"
SO_ENTRY = "lib/arm64-v8a/libxunjing_slam.so"
EXPECTED_JNI_SYMBOLS = {
    "Java_com_xunjing_slam_NativeBridge_nativeInfo",
    "Java_com_xunjing_slam_NativeBridge_nativeTargetApi",
    "Java_com_xunjing_slam_NativeBridge_slamCoreAvailable",
}

CHECKS: list[dict] = []
TRANSCRIPT: list[str] = []

# Native tool output can contain U+FFFD for non-UTF-8 console paths; make the
# console writer lossless/UTF-8 regardless of the Windows ANSI code page.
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


def run(cmd: list[str] | str, log_name: str | None = None, timeout: int = 180) -> tuple[int, str]:
    """Run a command, optionally save its combined stdout/stderr to build-logs/log_name."""
    try:
        proc = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            timeout=timeout,
            cwd=str(ANDROID_DIR),
        )
        out = proc.stdout.decode("utf-8", errors="replace")
        code = proc.returncode
    except Exception as exc:  # noqa: BLE001 - report any tool failure accurately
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
    java_home = os.environ.get("JAVA_HOME")
    if java_home:
        candidate = Path(java_home) / "bin" / ("java.exe" if os.name == "nt" else "java")
        if candidate.exists():
            return str(candidate)
    found = shutil.which("java")
    if found:
        return found
    raise RuntimeError("java not found (set JAVA_HOME)")


def parse_elf(data: bytes) -> dict:
    """Minimal ELF64-LE parser for the checks we need."""
    info: dict = {}
    info["magic_ok"] = data[:4] == b"\x7fELF"
    info["class_64"] = data[4] == 2
    info["little_endian"] = data[5] == 1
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
        if p_type == 1:  # PT_LOAD
            p_flags, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align = struct.unpack_from(
                "<IQQQQQQ", data, off + 4
            )
            loads.append(
                {"flags": p_flags, "offset": p_offset, "filesz": p_filesz, "memsz": p_memsz, "align": p_align}
            )
    info["loads"] = loads
    # section names
    names = []
    if e_shoff and e_shnum:
        shstr_off = e_shoff + e_shstrndx * e_shentsize
        shstr_offset = struct.unpack_from("<Q", data, shstr_off + 24)[0]
        for i in range(e_shnum):
            sh = e_shoff + i * e_shentsize
            sh_name, sh_type = struct.unpack_from("<II", data, sh)
            end = data.find(b"\x00", shstr_offset + sh_name)
            names.append(data[shstr_offset + sh_name : end].decode("ascii", "replace"))
    info["sections"] = names
    return info


def main() -> int:
    ARTIFACTS.mkdir(exist_ok=True)
    LOGS.mkdir(exist_ok=True)
    say("== Xunjing Android release verification ==")
    say("time_utc=%s" % datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"))

    if not APK_SRC.is_file():
        say("FATAL: APK not found: %s (build first)" % APK_SRC)
        return 2
    apk = ARTIFACTS / APK_NAME
    so = ARTIFACTS / SO_NAME
    shutil.copy2(APK_SRC, apk)
    say("apk_source=%s" % APK_SRC)
    say("apk_artifact=%s" % apk)

    # ------------------------------------------------------------------ zip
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

    apk_sha = sha256_file(apk)
    so_sha = sha256_file(so)
    apk_size = apk.stat().st_size
    so_size = so.stat().st_size
    say("apk_bytes=%d apk_sha256=%s" % (apk_size, apk_sha))
    say("so_bytes=%d  so_sha256=%s" % (so_size, so_sha))

    # -------------------------------------------------------------- apksigner
    say("\n-- apksigner verify --")
    java = find_java()
    code, out = run(
        [java, "-jar", str(BUILD_TOOLS / "lib" / "apksigner.jar"), "verify", "--verbose", "--print-certs", str(apk)],
        "verify-apksigner.txt",
    )
    say(out.strip()[:1200])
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
    say("signer_cert_sha256=%s" % cert_sha)

    # --------------------------------------------------------------- zipalign
    say("\n-- zipalign -c -P 16 -v 4 --")
    code, out = run([str(BUILD_TOOLS / "zipalign.exe"), "-c", "-P", "16", "-v", "4", str(apk)], "verify-zipalign.txt")
    say(out.strip()[:1200])
    check("zipalign -c -P 16 exit code 0", code == 0)
    check("zipalign reports libxunjing_slam.so OK + uncompressed", bool(re.search(r"lib/arm64-v8a/libxunjing_slam\.so \(OK\)\s*$", out, re.M)))
    check("zipalign reports no BAD entries", "BAD" not in out)

    # --------------------------------------------------------------- aapt2
    say("\n-- aapt2 dump badging --")
    code, out = run([str(BUILD_TOOLS / "aapt2.exe"), "dump", "badging", str(apk)], "verify-aapt2-badging.txt")
    say(out.strip()[:900])
    check("aapt2 badging exit code 0", code == 0)
    check("package name com.xunjing.slam", "package: name='com.xunjing.slam'" in out)
    check("versionName 0.1.0 / versionCode 1", "versionName='0.1.0'" in out and "versionCode='1'" in out)
    check("minSdkVersion 26", "minSdkVersion:'26'" in out)
    check("targetSdkVersion 35", "targetSdkVersion:'35'" in out)
    check("native-code is arm64-v8a only", "native-code: 'arm64-v8a'" in out and "native-code:" in out)
    check("launchable activity com.xunjing.slam.MainActivity", "launchable-activity: name='com.xunjing.slam.MainActivity'" in out)
    check("application label 寻径 SLAM", "application-label:'寻径 SLAM'" in out)

    # ------------------------------------------------------ apkanalyzer manifest/dex
    say("\n-- apkanalyzer manifest print / dex packages --")
    apkanalyzer = SDK / "cmdline-tools" / "latest" / "bin" / "apkanalyzer.bat"
    manifest_cmd = 'cmd.exe /d /s /c ""%s" manifest print "%s""' % (apkanalyzer, apk)
    code_m, manifest_out = run(manifest_cmd, "verify-manifest.txt")
    dex_cmd = 'cmd.exe /d /s /c ""%s" dex packages --defined-only "%s""' % (apkanalyzer, apk)
    code_d, dex_out = run(dex_cmd, "verify-dex-packages.txt")
    check("apkanalyzer manifest print exit code 0", code_m == 0)
    check("manifest: package=com.xunjing.slam", 'package="com.xunjing.slam"' in manifest_out)
    check("manifest: versionName=0.1.0 / minSdk=26 / targetSdk=35",
          'android:versionName="0.1.0"' in manifest_out
          and 'android:minSdkVersion="26"' in manifest_out
          and 'android:targetSdkVersion="35"' in manifest_out)
    check("manifest: extractNativeLibs=false", 'android:extractNativeLibs="false"' in manifest_out)
    check("manifest: MainActivity is exported launcher", 'com.xunjing.slam.MainActivity' in manifest_out and 'android:exported="true"' in manifest_out)
    check("apkanalyzer dex packages exit code 0", code_d == 0)
    check("DEX contains NativeBridge class", "com.xunjing.slam.NativeBridge" in dex_out)
    check("DEX contains nativeInfo() method", re.search(r"NativeBridge[^\n]*\bnativeInfo\(\)", dex_out) is not None)
    check("DEX contains nativeTargetApi() method", re.search(r"NativeBridge[^\n]*\bnativeTargetApi\(\)", dex_out) is not None)
    check("DEX contains slamCoreAvailable() method", re.search(r"NativeBridge[^\n]*\bslamCoreAvailable\(\)", dex_out) is not None)
    check("DEX contains MainActivity class", "com.xunjing.slam.MainActivity" in dex_out)
    say("dex classes/methods for com.xunjing.slam.NativeBridge:")
    for line in dex_out.splitlines():
        if "com.xunjing.slam.NativeBridge" in line:
            say("  " + line.strip())

    # ------------------------------------------------------------------ ELF
    say("\n-- ELF / JNI symbol verification --")
    data = so.read_bytes()
    elf = parse_elf(data)
    readelf = str(NDK_BIN / "llvm-readelf.exe")
    llvm_nm = str(NDK_BIN / "llvm-nm.exe")
    code_h, out_h = run([readelf, "-h", str(so)], "verify-elf-headers.txt")
    code_l, out_l = run([readelf, "-l", str(so)])
    code_d2, out_d = run([readelf, "-d", str(so)])
    code_s, out_s = run([readelf, "-S", str(so)], "verify-elf-sections.txt")
    code_nm, out_nm = run([llvm_nm, "-D", "--defined-only", str(so)], "verify-exported-symbols.txt")
    (LOGS / "verify-elf-headers.txt").write_text(
        "$ llvm-readelf -h -l -d libxunjing_slam.so\n\n" + out_h + "\n" + out_l + "\n" + out_d, encoding="utf-8"
    )
    check("ELF magic / ELF64 / little-endian", elf["magic_ok"] and elf["class_64"] and elf["little_endian"])
    check("ELF e_type == ET_DYN (3, shared object)", elf["e_type"] == 3, "e_type=%d" % elf["e_type"])
    check("ELF e_machine == EM_AARCH64 (183)", elf["e_machine"] == 183, "e_machine=%d" % elf["e_machine"])
    loads = elf["loads"]
    check("ELF has PT_LOAD segments", len(loads) >= 2, str(len(loads)))
    check("all PT_LOAD p_align == 0x4000 (16 KB page compatible)", all(l["align"] == 0x4000 for l in loads), ", ".join(hex(l["align"]) for l in loads))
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
    check("no libc++_shared.so dependency (static STL hidden)", "libc++_shared.so" not in needed, repr(needed))
    exported = set()
    for line in out_nm.splitlines():
        parts = line.split()
        if parts:
            exported.add(parts[-1])
    check("exactly the 3 expected JNI symbols are exported", exported == EXPECTED_JNI_SYMBOLS, ", ".join(sorted(exported)))
    for sym in sorted(EXPECTED_JNI_SYMBOLS):
        check("exported symbol: %s" % sym, sym in exported)
    check(".so contains 'xunjing_slam ' metadata literal", b"xunjing_slam " in data)
    check(".so contains 'slamCore=' and 'not-integrated' honest capability literals",
          b"slamCore=" in data and b"not-integrated" in data)
    check(".so contains '0.1.0' version literal", b"0.1.0" in data)
    check(".so contains 'abi=' literal", b"abi=" in data)
    check(".so contains 'cxx=' literal", b"cxx=" in data)

    # ---------------------------------------------------------------- hashes
    say("\n-- SHA256SUMS --")
    sums = "%s  %s\n%s  %s\n" % (apk_sha, APK_NAME, so_sha, SO_NAME)
    (ARTIFACTS / "SHA256SUMS.txt").write_text(sums, encoding="utf-8")
    say(sums.strip())

    # ----------------------------------------------------- host test summaries
    host_native = None
    host_jni = None
    native_log = LOGS / "host-native-info-test.log"
    jni_log = LOGS / "host-jni-smoke.log"
    if native_log.is_file():
        m = re.search(r"HOST_NATIVE_INFO_TESTS_PASSED=(\d+) FAILED=(\d+)", native_log.read_text(encoding="utf-8", errors="replace"))
        if m:
            host_native = {"passed": int(m.group(1)), "failed": int(m.group(2))}
    if jni_log.is_file():
        m = re.search(r"HOST_JNI_SMOKE_PASSED=(\d+) FAILED=(\d+)", jni_log.read_text(encoding="utf-8", errors="replace"))
        if m:
            host_jni = {"passed": int(m.group(1)), "failed": int(m.group(2))}
    check("host C++ nativeInfo test passed (14/14)", host_native == {"passed": 14, "failed": 0}, repr(host_native))
    check("host Java->JNI->C++ smoke test passed (9/9)", host_jni == {"passed": 9, "failed": 0}, repr(host_jni))

    # ------------------------------------------------------------- build info
    failed_names = [c["name"] for c in CHECKS if not c["ok"]]
    build_info = {
        "schema": "xunjing-android-build-info/1",
        "generatedAtUtc": datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds"),
        "project": "xunjing/android — minimal Android native shell (Java + JNI + C++17)",
        "package": "com.xunjing.slam",
        "versionName": "0.1.0",
        "versionCode": 1,
        "minSdk": 26,
        "targetSdk": 35,
        "compileSdk": 35,
        "abis": ["arm64-v8a"],
        "nativeLibrary": SO_NAME,
        "nativeLibrarySoname": SO_NAME,
        "nativeLibraryBuildType": "release",
        "expectedNativeInfoOnArm64": "xunjing_slam 0.1.0 | abi=arm64-v8a | api=26 | cxx=201703 | build=release | jni=1 | slamCore=not-integrated",
        "apk": {"file": APK_NAME, "bytes": apk_size, "sha256": apk_sha},
        "nativeLibraryFile": {"file": SO_NAME, "bytes": so_size, "sha256": so_sha},
        "signing": {
            "schemesVerified": ["v2", "v3"],
            "certificateDn": cert_dn,
            "certificateSha256": cert_sha,
            "keyNote": "DEV-ONLY self-signed key in .toolchains/keys (not for production distribution)",
        },
        "toolchain": {
            "os": "Windows 11 host, PowerShell + WSL2 (Ubuntu 20.04, g++ 9.4.0) for host tests",
            "jdk": "Temurin JDK 21 (Windows build); Linux Temurin 21.0.13.1 only for host JNI smoke",
            "gradle": "8.7",
            "androidGradlePlugin": "8.6.1",
            "ndk": "26.2.11394342 (downloaded android-ndk-r26c-windows.zip, SHA1 verified)",
            "cmake": "3.22.1",
            "buildTools": "35.0.1",
            "platform": "android-35",
        },
        "hostTests": {
            "nativeInfoCppTest": host_native,
            "jniSmokeOnLinuxJvm": host_jni,
            "note": "host-x86_64 builds (abi=host-x86_64, api=0); they validate code/JNI wiring, not the arm64 Android runtime.",
        },
        "deviceRun": {
            "performed": False,
            "reason": "No physical arm64 Android device attached (adb devices empty); no emulator was installed/launched. The ABI-specific arm64-v8a .so was verified statically (ELF, JNI exports, APK packaging/signature), not executed on-device.",
        },
        "scope": "nativeInfo metadata + build toolchain verification ONLY. No SLAM core is linked; slamCoreAvailable()==false.",
        "verification": {"checksTotal": len(CHECKS), "checksPassed": len(CHECKS) - len(failed_names), "checksFailed": len(failed_names), "failed": failed_names},
    }
    (ARTIFACTS / "BUILD_INFO.json").write_text(json.dumps(build_info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (ARTIFACTS / "verification.json").write_text(
        json.dumps({"generatedAtUtc": build_info["generatedAtUtc"], "checks": CHECKS, "apkSha256": apk_sha, "soSha256": so_sha}, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    say("\n== SUMMARY: %d checks, %d passed, %d failed ==" % (len(CHECKS), len(CHECKS) - len(failed_names), len(failed_names)))
    say("ARTIFACTS: %s" % ARTIFACTS)
    (LOGS / "verify-release.log").write_text("\n".join(TRANSCRIPT) + "\n", encoding="utf-8")
    return 0 if not failed_names else 1


if __name__ == "__main__":
    sys.exit(main())
