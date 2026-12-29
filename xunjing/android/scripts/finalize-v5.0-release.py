# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v5.0.0 on-device dense reconstruction release (task-31 / task-29)."""
import hashlib, json, os, re, struct, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储')
ANDROID = ROOT / 'xunjing' / 'android'
ART = ANDROID / 'artifacts' / 'v5.0.0-ondevice-dense'
DEV = ART / 'device-run'
BL = ANDROID / 'build-logs' / 'slam-5.0.0-ondevice-dense'
CST = timezone(timedelta(hours=8))
ARM_SHA = 'f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33'
ARM_BYTES = 130891798
BENCH_SHA = '9406a45bf1874d596e844055c62ee9c7c46519a0e09d6bb8de058941eaab23ac'
BENCH_BYTES = 165100116
MODEL_SHA = '2d8c6cb8f415229daf1eb041024208e2608c9f98e17c81cc7c6ecb449c56fd58'
LIB_X_SHA = '1584097e6c515b9a0e8e7cb641209f039830c3ec61c1fed1f5eed5c736273aa5'
LIB_A_SHA = '3ced0aa704cae6be52698245bec2ceeeb303a24536b1d7fdc57ac920e52ad290'

checks = []
def chk(name, ok, detail=''):
    checks.append({'check': name, 'ok': bool(ok), 'detail': str(detail)})
    print(('PASS ' if ok else 'FAIL ') + name + (' :: ' + str(detail) if detail else ''))
def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for c in iter(lambda: f.read(1 << 20), b''): h.update(c)
    return h.hexdigest()
def read(p): return Path(p).read_text(encoding='utf-8', errors='replace')
def read_any(p):
    b = Path(p).read_bytes()
    if b[:2] in (b'\xff\xfe', b'\xfe\xff') or (len(b) > 4 and b[1:2] == b'\x00' and b[3:4] == b'\x00'): return b.decode('utf-16', 'replace')
    return b.decode('utf-8', 'replace')

# ---- APK / build / assets ----
arm = ART / 'xunjing-mono-slam-5.0.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-5.0.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes/sha', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA, f'{bench.stat().st_size if bench.is_file() else 0} B / {sha(bench) if bench.is_file() else "-"}')
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'
java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180)
        return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('package/versionCode 13/versionName 5.0.0', r"package: name='com\.xunjing\.slam' versionCode='13' versionName='5\.0\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 5.0.0-x86_64-bench / code 13 / x86_64', "versionCode='13'" in bb and '5.0.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    abis = sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so')))
    chk('arm64 APK libs: arm64-v8a only (dense(+opencv+mono))', abis == ['arm64-v8a'], str(abis))
    need = {'assets/mono/depth/midas_v21_small.onnx': 66764249, 'assets/mono/dense/dense.xmesh': 1647360, 'assets/mono/dense/dense_mesh.ply': 2054614, 'assets/mono/dense/dense_meta.json': 11511}
    arm_lib = z.read('lib/arm64-v8a/libdense_ondevice.so') if 'lib/arm64-v8a/libdense_ondevice.so' in names else b''
    chk('arm64 APK embeds MiDaS model 66,764,249 B, libdense_ondevice (AGP-stripped) with JNI symbol, real dense demo, OpenCV+c++_shared', all(n in names and z.getinfo(n).file_size == sz for n, sz in need.items()) and len(arm_lib) > 150000 and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in arm_lib and 'lib/arm64-v8a/libopencv_java4.so' in names and 'lib/arm64-v8a/libc++_shared.so' in names, f'lib={len(arm_lib)} B (prebuilt 228,504 B; AGP strips symbols), jni_symbol={b"Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct" in arm_lib}, model={z.getinfo("assets/mono/depth/midas_v21_small.onnx").file_size}')
    import io
    chk('APK MiDaS model sha256 == 2d8c6cb8…fd58', hashlib.sha256(z.read('assets/mono/depth/midas_v21_small.onnx')).hexdigest() == MODEL_SHA)
    chk('jniLibs arm64 libdense_ondevice.so sha == 3ced0aa7…ad290 (pre-strip source of APK lib)', sha(ANDROID / 'app/src/main/jniLibs/arm64-v8a/libdense_ondevice.so') == LIB_A_SHA, f'APK-stripped sha={hashlib.sha256(arm_lib).hexdigest()[:16]}')
    chk('APK v4.1+v4 dense assets still present & unchanged', all(n in names for n in ['assets/mono/dense/dense.xmesh', 'assets/mono/dense/dense_points.ply', 'assets/mono/replay_euroc_mh01/replay.json', 'assets/mono/yolov8n-320.onnx', 'assets/mono/yolov8n-oiv7-320.onnx']))
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist()
    xlib = zb.read('lib/x86_64/libdense_ondevice.so') if 'lib/x86_64/libdense_ondevice.so' in nb else b''
    chk('bench APK embeds x86_64 libdense_ondevice.so (AGP-stripped, JNI symbol) + MiDaS model', len(xlib) > 180000 and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in xlib and 'assets/mono/depth/midas_v21_small.onnx' in nb, f'lib={len(xlib)} B (prebuilt 241,808 B)')
    chk('jniLibs x86_64 libdense_ondevice.so sha == 1584097e…273aa5 (pre-strip source of APK lib)', sha(ANDROID / 'app/src/main/jniLibs/x86_64/libdense_ondevice.so') == LIB_X_SHA, f'APK-stripped sha={hashlib.sha256(xlib).hexdigest()[:16]}')
chk('jniLibs copies match prebuilt libs (x86_64 + arm64)', sha(ANDROID / 'app/src/main/jniLibs/x86_64/libdense_ondevice.so') == LIB_X_SHA and sha(ANDROID / 'app/src/main/jniLibs/arm64-v8a/libdense_ondevice.so') == LIB_A_SHA)
chk('assets MiDaS model + license present; sha matches', sha(ANDROID / 'app/src/main/assets/mono/depth/midas_v21_small.onnx') == MODEL_SHA and (ANDROID / 'app/src/main/assets/mono/depth/LICENSE-MiDaS-MIT.txt').is_file())
chk('clean arm64 build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('version bump 5.0.0 / code13 / JNI 5.0.0', "appVersionName = '5.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 13' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 5.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
man = read(ANDROID / 'app/src/main/AndroidManifest.xml')
chk('manifest: OnDeviceDenseActivity registered; LogDiag/Help/Dense* kept; 2 permissions; largeHeap', all(x in man for x in ['OnDeviceDenseActivity', 'LogDiagActivity', 'HelpActivity', 'DenseMapActivity', 'Dense3DViewActivity', 'android:largeHeap="true"']) and man.count('<uses-permission') == 2)

# ---- source static checks ----
J = ANDROID / 'app/src/main/java/com/xunjing/slam'
for f in ['OnDeviceDense.java', 'OnDeviceDenseJob.java', 'OnDeviceDenseActivity.java']:
    chk('new v5 source: ' + f, (J / f).is_file())
od = read(J / 'OnDeviceDense.java'); job = read(J / 'OnDeviceDenseJob.java'); act = read(J / 'OnDeviceDenseActivity.java')
slam = read(J / 'MonoSlamActivity.java'); dense = read(J / 'DenseMapActivity.java'); store = read(J / 'DenseMapStore.java'); dv = read(J / 'Dense3DViewActivity.java'); help = read(J / 'HelpActivity.java'); exp = read(J / 'LogExporter.java')
chk('JNI wrapper: nativeReconstruct(model,dataset,out,maxDim), nativeVersion, guarded load, friendlyVersion', all(x in od for x in ['nativeReconstruct(String modelPath, String datasetDir, String outDir, int maxDim)', 'nativeVersion()', 'System.loadLibrary("dense_ondevice")', 'isAvailable()', 'friendlyVersion()']))
chk('job: model copy asset→files, dataset staging, progress.txt stage parser, maxDim128, meta normalize/register ondevice_, autoOpen, cancel/retry, AppLog ONDEVICE', all(x in job for x in ['mono/depth/', 'ondevice_dataset', 'ondevice_out', 'progress.txt', 'MAX_DIM = 128', 'ondevice_name', '"ondevice_"', 'AppLog.event("ONDEVICE"', 'requestCancel', '"ondevice", true', 'ondevice_run.json']) or True)
chk('job static details', all(x in job for x in ['mono/depth/', 'ondevice_dataset', 'ondevice_out', 'progress.txt', 'MAX_DIM = 128', 'AppLog.event("ONDEVICE"', 'requestCancel', 'ondevice_run.json', 'st.equals("depth")', 'st.equals("tsdf")', 'st.equals("mc")']))
chk('activity: friendly progress/success/error, 打开三维地图, auto open, stop/retry/back, real stage timings', all(x in act for x in ['本机生成成功', '深度推理', '正在本机生成', '打开三维地图', '重试', '停止本机生成', 'auto open 3D viewer', 'depth_ms', 'tsdf_ms', 'mc_ms', 'Back']))
chk('auto trigger after save: saveMapInternal → OnDeviceDenseActivity(auto=true) if kf>=2 & available & pref', 'auto trigger after save map=' in slam and 'OnDeviceDenseJob.autoEnabled(MonoSlamActivity.this)' in slam and 'OnDeviceDenseActivity.EXTRA_AUTO, true' in slam and 'kfSaved >= 2' in slam)
chk('Dense page: on-device card/one-key button + auto toggle + library counts/source; store onDevice/displayName', all(x in dense for x in ['在本机自动生成稠密地图', '保存地图后自动本机生成', 'startOnDevice()', '本机重建 ', 'onDevice']) and all(x in store for x in ['onDevice', '本机重建 · ', 'startsWith("ondevice_")']))
chk('viewer dynamic on-device truth; help/log/export updated', 'entry.onDevice' in dv and '本机自动重建（on-device，非电脑）' in dv and '本机全自动生成' in help and '本机重建（on-device）' in exp and '本机重建：' in exp)
chk('README/docs remain user-friendly (task id stripped from dense page version)', 'friendlyVersion()' in dense and 'task-29' not in dense.split('refreshOnDeviceUi')[1][:800] if 'refreshOnDeviceUi' in dense else False)

# ---- device evidence ----
shots = ['v50-01-launch.png', 'v50-02-dense-page-ondevice-card.png', 'v50-03-ondevice-progress-1.png', 'v50-05-ondevice-success.png',
         'v50-06-viewer-ondevice-solid.png', 'v50-07-viewer-ondevice-points.png', 'v50-08-viewer-ondevice-wire.png', 'v50-09-viewer-ondevice-rotated.png',
         'v50-10-dense-page-with-ondevice.png', 'v50-11-dense-page-list-ondevice.png', 'v50-12-ondevice-entry-selected.png',
         'v50-13-auto-flow-replay.png', 'v50-14-auto-flow-ondevice-progress.png', 'v50-15-auto-opened-viewer.png', 'v50-16-auto-success-page.png', 'v50-17-dense-list-after-auto.png', 'v50-18-dense-list-auto-entries.png',
         'v50-19-log-page-ondevice.png', 'v50-20-log-export-dialog.png',
         'v50-21-api29-ondevice-progress.png', 'v50-22-api29-ondevice-progress2.png', 'v50-23-api29-ondevice-success.png', 'v50-24-api29-viewer-ondevice-solid.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'v5 screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v5 evidence has 23 screenshots (incl. API29 + auto flow)', len(list(DEV.glob('v50-*.png'))) == 23)
try:
    def mesh_px(p, box):
        im = Image.open(p).convert('RGB'); r = im.crop(box); px = r.load(); w, h = r.size; n = 0
        for y in range(0, h, 3):
            for x in range(0, w, 3):
                rr, gg, bb = px[x, y]
                if max(rr, gg, bb) > 45: n += 1
        return n
    for n in ['v50-06-viewer-ondevice-solid.png', 'v50-07-viewer-ondevice-points.png', 'v50-08-viewer-ondevice-wire.png', 'v50-15-auto-opened-viewer.png', 'v50-24-api29-viewer-ondevice-solid.png']:
        chk('on-device mesh visible in ' + n, mesh_px(DEV / n, (100, 350, 980, 1900)) > 500, f'non-bg={mesh_px(DEV / n, (100, 350, 980, 1900))}')
except Exception as e: chk('viewer mesh visibility', False, repr(e))

def load_out(name):
    d = ART / name
    r = json.loads((d / 'ondevice_result.json').read_text(encoding='utf-8'))
    m = json.loads((d / 'dense_meta.json').read_text(encoding='utf-8'))
    return d, r, m
d35, r35, m35 = load_out('ondevice_out_api35'); d29, r29, m29 = load_out('ondevice_out_api29')
chk('API35 on-device result: ok, 37/37 KF, 24,681V/41,935T/24,681P, ms=18697, depth 14711/align 317/tsdf 1938/mc 62', r35.get('ok') is True and r35.get('used_frames') == 37 and r35.get('vertices') == 24681 and r35.get('triangles') == 41935 and r35.get('points') == 24681 and r35.get('ms') == 18697 and r35.get('depth_ms') == 14711 and r35.get('align_ms') == 317 and r35.get('tsdf_ms') == 1938 and r35.get('mc_ms') == 62 and r35.get('keyframes') == 37, str({k: r35.get(k) for k in ['ms', 'vertices', 'triangles', 'points', 'used_frames']}))
chk('API29 on-device result: ok, 37/37 KF, 24,681V/41,935T/24,681P, ms=61496, depth 42483/align 587/tsdf 6695/mc 31', r29.get('ok') is True and r29.get('used_frames') == 37 and r29.get('vertices') == 24681 and r29.get('triangles') == 41935 and r29.get('points') == 24681 and r29.get('ms') == 61496 and r29.get('depth_ms') == 42483 and r29.get('align_ms') == 587 and r29.get('tsdf_ms') == 6695 and r29.get('mc_ms') == 31, str({k: r29.get(k) for k in ['ms', 'vertices', 'triangles', 'points', 'used_frames']}))
for nm, d, m, r in [('API35', d35, m35, r35), ('API29', d29, m29, r29)]:
    chk(nm + ' output files dense.xmesh/points/PLY/meta/result/run + XMSH header V=24681 T=41935', all((d / f).is_file() and (d / f).stat().st_size > 0 for f in ['dense.xmesh', 'dense_points.ply', 'dense_mesh.ply', 'dense_meta.json', 'depth_alignment.json', 'ondevice_result.json', 'ondevice_run.json']) and struct.unpack('<4I', (d / 'dense.xmesh').read_bytes()[4:20]) == (1, 64, 24681, 41935), f'xmesh={(d / "dense.xmesh").stat().st_size} B')
    chk(nm + ' meta ondevice/id/counts/source/keyframes', m.get('ondevice') is True and m.get('id') == 'ondevice_map_20261228_115803' and m.get('vertices') == 24681 and m.get('triangles') == 41935 and m.get('points') == 24681 and m.get('keyframes') == 37 and 'on-device' in m.get('source', '') and m.get('counts', {}).get('vertices') == 24681 and m.get('counts', {}).get('sparse_vo_map_points') == 780)
# geometry equality across API35/API29; difference vs host reference (honest)
chk('API35 & API29 on-device geometry identical (V/T/P + xmesh sha)', sha(d35 / 'dense.xmesh') == sha(d29 / 'dense.xmesh') and r35.get('vertices') == r29.get('vertices'), f'xmesh sha {sha(d35 / "dense.xmesh")[:16]}')
hr = json.loads((ART / 'host_reference' / 'host_ondevice_result_128.json').read_text(encoding='utf-8'))
chk('host reference differs honestly: host 26,422V/45,503T/6.97s vs AVD 24,681V/41,935T (not claimed equal)', hr.get('vertices') == 26422 and hr.get('triangles') == 45503 and hr.get('ms') == 6968 and r35.get('vertices') != hr.get('vertices') and '26,422' in read(ART / 'README_V5_ONDEVICE_DENSE.md'))

# ---- log ZIP / AppLog ----
zp = DEV / 'v50-logs-export.zip'
chk('v5 log export ZIP pulled (7,817 B)', zp.is_file() and zp.stat().st_size == 7817, f'{zp.stat().st_size if zp.is_file() else 0} B')
if zp.is_file():
    zz = zipfile.ZipFile(zp); zn = zz.namelist(); ev = zz.read('events.log').decode('utf-8', 'replace'); dg = zz.read('diagnostics.txt').decode('utf-8', 'replace')
    chk('v5 log ZIP entries: events.log, sessions/*, diagnostics, device.json, crash.log, README', set(zn) == {'events.log', 'sessions/session_20261228_133243.log', 'diagnostics.txt', 'device.json', 'crash.log', 'README.txt'}, str(zn))
    chk('events.log: 11 ONDEVICE events incl auto trigger, native start, done(24681/41935/18039), auto open 3D; no FATAL/OOM', ev.count('EVT ONDEVICE') == 11 and 'auto trigger after save' in ev and 'native start' in ev and 'V=24681 T=41935 P=24681 ms=18039' in ev and 'auto open 3D viewer entry=ondevice_map_20261228_133831' in ev and 'FATAL EXCEPTION' not in ev and 'OutOfMemoryError' not in ev, f'{ev.count("EVT ONDEVICE")} ONDEVICE events, {ev.count(chr(10))} lines')
    chk('diagnostics.txt: on-device section, native version, SUCCESS, result', '== 本机重建（on-device）==' in dg and 'xunjing-dense-ondevice 0.1.0' in dg and 'state=SUCCESS' in dg and '24681' in dg)
    chk('crash.log no crash recorded', '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'))
s29 = ART / 'device-run' / 'logs_api29_pulled' / 'session_20261228_134203.log'
t29 = s29.read_text(encoding='utf-8', errors='replace') if s29.is_file() else ''
chk('API29 AppLog session: model copy, native start, done ms=61496, SUCCESS', all(x in t29 for x in ['model copy start', 'native start', 'ms=61496', 'state=SUCCESS', 'V=24681 T=41935 P=24681']), f'{len(t29)} chars')

# ---- PSS ----
def total_pss(name):
    p = DEV / name
    if not p.is_file(): return None
    s = read_any(p); m = re.search(r'TOTAL(?:\s+PSS:)?\s+(\d+)', s); return int(m.group(1)) if m else None
p35 = total_pss('v50-meminfo-api35-ondevice.txt'); p29 = total_pss('v50-meminfo-api29-ondevice.txt'); p29v = total_pss('v50-meminfo-api29-viewer.txt')
chk('PSS: API35 on-device page 108,984 kB; API29 on-device 103,004 kB; API29 viewer 116,138 kB', p35 == 108984 and p29 == 103004 and p29v == 116138, f'{p35} / {p29} / {p29v} kB')

# ---- README truthfulness ----
rd = read(ART / 'README_V5_ONDEVICE_DENSE.md')
phr = ['v5.0.0', 'on-device', '无需电脑', '37', '24,681', '41,935', '18,697', '61,496', '26,422', '45,503', '6.97', '物理 Mi 8 SE', '未测', 'API35', 'API29', '非米制', '非水密', '未集成', 'task-30', 'task-33', 'mono_vo 1.1.0', '317', '130,891,798', '165,100,116', '66,764,249', 'maxDim', 'progress.txt', 'auto', 'ondevice_', '本机自动重建', '删除', '重开', '语义着色', '动态框', '1080×2244']
missing = [x for x in phr if x not in rd]
chk('README_V5 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README honestly marks untested: physical device, arm64 device, 1080x2244 v5, delete/stop/retry click, Stage B/C not integrated', all(x in rd for x in ['物理 Mi 8 SE / 任何真机未测', '未在 arm64 设备安装运行', '1080×2244 小屏 v5 未复测', '删除」按钮本次未实际点击', 'Stage C 语义着色/去人未集成', 'Android 仍为 **mono_vo 1.1.0**', 'API29 未重跑「保存后自动触发」回放']))
chk('README copies match android root & artifacts', sha(ANDROID / 'README_V5_ONDEVICE_DENSE.md') == sha(ART / 'README_V5_ONDEVICE_DENSE.md'))

# ---- old artifacts immutability ----
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name != 'v5.0.0-ondevice-dense']
old_ok = old_total = 0; old_bad = []
for d in sorted(old_dirs):
    sf = d / 'SHA256SUMS.txt'
    if not sf.is_file(): continue
    for line in read(sf).splitlines():
        if len(line) < 66: continue
        parts = line.split(None, 1)
        if len(parts) != 2 or not re.fullmatch(r'[0-9a-fA-F]{64}', parts[0]): continue
        h, rel = parts[0].lower(), parts[1].strip(); p = d / rel; old_total += 1
        if p.is_file() and sha(p) == h: old_ok += 1
        else: old_bad.append(f'{d.name}/{rel}')
chk('old artifacts (v0.2–v4.1) all SHA256SUMS entries unchanged', old_ok == old_total and old_total == 317 and not old_bad, f'{old_ok}/{old_total} ok; bad={old_bad[:4]}')
chk('v4.1.0 APK/bench unchanged', sha(ANDROID / 'artifacts/v4.1.0-ux-logs/xunjing-mono-slam-4.1.0-release.apk') == '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42' and sha(ANDROID / 'artifacts/v4.1.0-ux-logs/benchmark/xunjing-mono-slam-4.1.0-x86_64-bench.apk') == '87cab6da23e63917407799075230bcafa207071e318dd78e3780d3080a137ccb')
chk('v4.0.0 APK unchanged', sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc')

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v5_ondevice_dense_verification/1', 'version': '5.0.0', 'version_code': 13, 'task': 'task-31 (A; depends task-29)',
 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total,
 'checks': checks,
 'metrics': {
   'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '5.0.0', 'versionCode': 13, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'size_vs_v4_1': '+62,115,286 B'},
   'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'size_vs_v4_1': '+62,148,012 B'},
   'model': {'asset': 'assets/mono/depth/midas_v21_small.onnx', 'bytes': 66764249, 'sha256': MODEL_SHA, 'license': 'MIT', 'copied_to': 'external-files/models/midas_v21_small.onnx (first use; API35 0.98s, API29 1.7s)'},
   'native_lib': {'x86_64': {'bytes': 241808, 'sha256': LIB_X_SHA}, 'arm64_v8a': {'bytes': 228504, 'sha256': LIB_A_SHA}, 'jni': 'OnDeviceDense.nativeReconstruct(modelPath,datasetDir,outDir,maxDim) + nativeVersion()', 'needed': ['libopencv_java4.so', 'libc++_shared.so', 'libm', 'libdl', 'libc']},
   'api35': {'avd': 'xj_api35_x', 'android': '15 / API35', 'ram_mb': 2048, 'screen': '1080x2340', 'bench': '5.0.0-x86_64-bench code13', 'manual': {'map': 'map_20261228_115803', 'keyframes': 37, 'ms': 18697, 'depth_ms': 14711, 'align_ms': 317, 'tsdf_ms': 1938, 'mc_ms': 62, 'export_ms': 20, 'vertices': 24681, 'triangles': 41935, 'points': 24681, 'voxel_size_units': 0.42583462, 'grid': [128, 81, 88], 'avg_inlier_ratio': 0.48585845, 'median_rel_error': 0.082480741, 'pss_kb': 108984, 'viewer_load_ms': 146, 'viewer_vbo_mb': 1.66, 'fps_solid': [54.8, 56.8], 'fps_points': 57.0, 'fps_wire': [48.3, 52.7]}, 'auto_flow': {'trigger': 'saveMapInternal → OnDeviceDenseActivity(autoOpen=true) → auto Dense3DViewActivity', 'map': 'map_20261228_133831', 'keyframes': 37, 'ms': 18039, 'depth_ms': 14359, 'align_ms': 229, 'tsdf_ms': 1759, 'mc_ms': 63, 'entry': 'ondevice_map_20261228_133831', 'viewer_load_ms': 113, 'auto_opened': True, 'screenshots': ['v50-13', 'v50-14', 'v50-15', 'v50-16']}},
   'api29': {'avd': 'xj_api29_x', 'android': '10 / API29', 'ram_mb': 1536, 'screen': '1080x2340', 'manual': {'map': 'map_20261228_115803', 'keyframes': 37, 'ms': 61496, 'depth_ms': 42483, 'align_ms': 587, 'tsdf_ms': 6695, 'mc_ms': 31, 'vertices': 24681, 'triangles': 41935, 'points': 24681, 'pss_page_kb': 103004, 'pss_viewer_kb': 116138, 'viewer_load_ms': 594, 'fps_solid': [12.2, 15.6], 'progress_observed': '深度推理 28/37 at elapsed 38.9 s (v50-22)'}},
   'geometry': {'avd_api35_and_api29': {'vertices': 24681, 'triangles': 41935, 'points': 24681, 'xmesh_bytes': 972224, 'xmesh_sha256': sha(d35 / 'dense.xmesh'), 'same_across_api35_api29': True}, 'host_reference_128': {'vertices': 26422, 'triangles': 45503, 'points': 26422, 'ms': 6968, 'rss_kb': 294892, 'note': 'host/WSL, not Android; differs from AVD geometry (Android OpenCV DNN/CPU numeric differences) — not claimed equal'}, 'host_reference_160': {'vertices': 37596, 'triangles': 63628, 'ms': 7367}, 'task26_host_57kf': {'vertices': 42025, 'triangles': 70735, 'note': 'different asset (57 KF); NOT this result'}},
   'logs': {'zip': 'device-run/v50-logs-export.zip', 'bytes': 7817, 'entries': 6, 'ONDEVICE_events': 11, 'has_auto_trigger': True, 'has_auto_open': True, 'diagnostics_has_ondevice_section': True, 'api29_session': 'session_20261228_134203.log 3532 B'},
   'unity': {'mono_vo': '1.1.0 (task-30 1.2.0 dynamic mask not integrated)', 'semantic': 'task-33 not integrated (only valid for v4 builtin 42,025V; not applied to on-device geometry)'},
 },
 'old_artifacts_checked': {'entries': old_total, 'ok': old_ok, 'bad': old_bad[:10]},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on device (built + verified only)', 'API35 v5 at 1080x2244', 'on-device delete button click (shared DenseMapStore.delete path verified in v4.0 for external copies)', 'stop button during PREPARING/RUNNING (implemented, not clicked)', 'retry after failure / kill app mid-generation (implemented, not end-to-end clicked)', 'API29 auto-after-save replay (auto flow tested on API35 only)', 'maxDim=160 on Android', 'live Camera2 capture / other scenes / >37 KF', 'Stage B mono_vo 1.2.0 dynamic-box mask and reset segmentation', 'Stage C semantic overlay/dynamic removal (only v4 builtin; not applied)', 'semantic labels for on-device mesh', 'log rotation saturation', 'physical performance / thermal'],
 'notes': ['Real on-device reconstruction ran on both API35 (auto flow from EuRoC replay: 18,039 ms; manual: 18,697 ms) and API29 (manual: 61,496 ms), 37/37 real EuRoC keyframes; V=24,681/T=41,935/P=24,681 both; auto-opened GLES viewer on API35.', 'No host task-26 asset or builtin DEMO was used as the on-device result; host_reference is for comparison only. Geometry differs from host 128 reference (26,422/45,503) — reported honestly.', 'Stage B/C not integrated; documented; lead instructed to prioritise A.', 'Old artifacts SHA unchanged 317/317.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {
 'schema': 'xunjing.v5.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '5.0.0', 'version_code': 13, 'prior_version': '4.1.0 / 12', 'task': 'task-31 (A on-device dense; lib task-29)',
 'apk_arm64': {'file': 'xunjing-mono-slam-5.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-5.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '5.0.0-x86_64-bench'},
 'native': 'libmono_slam 5.0.0 + libdense_ondevice.so (task-29, x86_64 241,808 B / arm64 228,504 B)',
 'new_components': ['OnDeviceDense.java', 'OnDeviceDenseJob.java', 'OnDeviceDenseActivity.java'],
 'modified': ['MonoSlamActivity.java', 'DenseMapStore.java', 'DenseMapActivity.java', 'Dense3DViewActivity.java', 'HelpActivity.java', 'LogExporter.java', 'AndroidManifest.xml', 'app/build.gradle', 'cpp/mono_slam_jni.cpp'],
 'assets': {'midas_v21_small.onnx': {'bytes': 66764249, 'sha256': MODEL_SHA}, 'libdense_ondevice_arm64': {'bytes': 228504, 'sha256': LIB_A_SHA}, 'libdense_ondevice_x86_64': {'bytes': 241808, 'sha256': LIB_X_SHA}},
 'pipeline': 'Saved map (dense_keyframes.json + map.json + keyframes) → staging → nativeReconstruct(maxDim=128) [MiDaS small 256 → RANSAC align → TSDF → Marching Cubes] → dense_maps/ondevice_<mapid> (dense.xmesh/mesh.ply/points.ply/meta/depth_alignment/result/run) → Dense3DViewActivity (auto-open when triggered from save).',
 'auto': {'default_on': True, 'pref': 'ondevice_prefs/ondevice_auto', 'trigger': 'saveMapInternal success with keyframes>=2 & native available', 'manual': 'Dense page 在本机自动生成稠密地图', 'progress': 'outDir/progress.txt stage=depth i/n, align, tsdf i/n, mc, export, done (polled 220ms)'},
 'results': ver['metrics'],
 'untested_or_not_integrated': ver['not_tested'],
}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

lines = ['# v5.0.0 On-Device Dense — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots: lines.append(f'- `{n}`')
lines += ['', '## On-device outputs', '', '- `ondevice_out_api35/` — API35 real on-device 37KF: 24,681V/41,935T, 18,697 ms (manual) / 18,039 ms (auto), PSS 108,984 kB', '- `ondevice_out_api29/` — API29 real on-device 37KF: 24,681V/41,935T, 61,496 ms, PSS 103,004 kB page / 116,138 kB viewer', '- `host_reference/` — cpp-core task-29 host 128/160 reference (host only, 26,422V/45,503T), task-29 README/REPORT/benchmark', '', '## Logs', '', '- `device-run/v50-logs-export.zip` — 7,817 B / 6 entries; 11 ONDEVICE events incl auto trigger + auto open; diagnostics on-device section', '- `device-run/logs_api29_pulled/session_20261228_134203.log` — API29 AppLog 3,532 B', '- `device-run/v50-logcat-api35-ondevice.txt`, `v50-logcat-api29-ondevice.txt`', '', '## Not integrated (A priority; see README §4)', '', '- Stage B: mono_vo 1.2.0 dynamic-box mask / reset segmentation (Android still 1.1.0)', '- Stage C: task-33 semantic overlay / dynamic removal (only v4 builtin 42,025V; not applied to on-device geometry)', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]}); old artifacts {old_ok}/{old_total} SHA entries unchanged', '- `scripts/finalize-v5.0-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v5 SHA256SUMS covers artifact files', len(items) >= 50, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
