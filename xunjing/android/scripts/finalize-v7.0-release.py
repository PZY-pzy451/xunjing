# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v7.0.0: mono_vo 2.1 map persistence/cross-session prior reloc + warehouse YOLOv8n detection."""
import hashlib, json, os, re, struct, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v7.0.0-persist-detect'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-7.0.0-persist-detect'; CST = timezone(timedelta(hours=8))
ARM_SHA = '7165e63c2e95bcc22ef44a68de8d9e7214dbc75d3a28015d3850047b65861fcb'; ARM_BYTES = 149214056
BENCH_SHA = '08657a55c734d04afd47f5f8526bc6f8ac155876517a1eeac135e159af139811'; BENCH_BYTES = 183455159
MAP_SHA = '22d1f6dc56258c6569d7dd9df91ea331fb67c538878aa04ea9fcf25870a76cea'; MAP_BYTES = 1311392
DET_SHA = 'c60dfc73c0738d49690bcae4787dcb996402e5f1d9bd332edc7be65f03c7fec9'; DET_BYTES = 12650019
UNET_SHA = 'cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89'
MVH_SHA = 'f4aa994a9395315be0d83e3bdd258f43ca0a93df03d90783818816bab1764be4'; MVC_SHA = 'e2564a8dda39fa01417aa83037cc5404e7afd67aa6e5f4a663b5e01f966cfc10'
checks = []
def chk(name, ok, detail=''):
    checks.append({'check': name, 'ok': bool(ok), 'detail': str(detail)}); print(('PASS ' if ok else 'FAIL ') + name + (' :: ' + str(detail) if detail else ''))
def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for c in iter(lambda: f.read(1 << 20), b''): h.update(c)
    return h.hexdigest()
def read(p): return Path(p).read_text(encoding='utf-8', errors='replace')
def read_any(p):
    b = Path(p).read_bytes()
    return b.decode('utf-16', 'replace') if b[:2] in (b'\xff\xfe', b'\xfe\xff') or (len(b) > 4 and b[1:2] == b'\x00' and b[3:4] == b'\x00') else b.decode('utf-8', 'replace')

# ---------- APK / build ----------
arm = ART / 'xunjing-mono-slam-7.0.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-7.0.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha (149,214,056 B / 7165e63c…)', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes/sha (183,455,159 B / 08657a55…)', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA)
chk('v7.0 growth vs v6: arm64 +11,074,890 B; bench +11,074,909 B', ARM_BYTES - 138139166 == 11074890 and BENCH_BYTES - 172380250 == 11074909)
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'; java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180); return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('versionCode 16 / versionName 7.0.0', r"package: name='com\.xunjing\.slam' versionCode='16' versionName='7\.0\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 7.0.0-x86_64-bench / code16 / x86_64', "versionCode='16'" in bb and '7.0.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    chk('arm64 APK libs: arm64-v8a only', sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so'))) == ['arm64-v8a'])
    chk('arm64 APK embeds warehouse_det 4c ONNX (12,650,019 B sha c60dfc73…) + labels/meta/AGPL/licenses/metrics', 'assets/warehouse_det/yolov8n_4c_480.onnx' in names and hashlib.sha256(z.read('assets/warehouse_det/yolov8n_4c_480.onnx')).hexdigest() == DET_SHA and all(x in names for x in ['assets/warehouse_det/yolov8n_4c_480_labels.json', 'assets/warehouse_det/yolov8n_4c_480_meta.json', 'assets/warehouse_det/AGPL-3.0.txt', 'assets/warehouse_det/THIRD_PARTY_LICENSES.md']))
    chk('v6 assets unchanged: warehouse UNet sha cad73939…, 3 samples, nearfield 3 scenes, v4 overlay/removed, MiDaS, dense lib symbol, old nav scene', hashlib.sha256(z.read('assets/warehouse_semantic/warehouse_unet_small.onnx')).hexdigest() == UNET_SHA and all(x in names for x in ['assets/warehouse_semantic/sample_000085.png', 'assets/warehouse_semantic/sample_000092.png', 'assets/warehouse_semantic/sample_000099.png', 'assets/dense_nav_nearfield/nearfield_scene_safe_subarea.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_start_refused.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_v3_unsafe.json', 'assets/mono/dense/dense_semantic_overlay.xmesh', 'assets/mono/dense/dense_dynamic_removed.xmesh', 'assets/mono/depth/midas_v21_small.onnx', 'assets/dense_nav/dense_nav_spatial_scene.json']) and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in z.read('lib/arm64-v8a/libdense_ondevice.so'))
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist(); lib = zb.read('lib/x86_64/libmono_slam.so')
    chk('bench embeds 4c ONNX + x86 dense lib; mono_slam.so exports nativeSaveMap/nativeLoadMap/nativeDetect/nativeSlamStatsJson and v6 JNI', all(x in nb for x in ['assets/warehouse_det/yolov8n_4c_480.onnx', 'assets/warehouse_semantic/warehouse_unet_small.onnx', 'lib/x86_64/libdense_ondevice.so']) and all(sym in lib for sym in [b'Java_com_xunjing_slam_MonoSlamEngine_nativeSaveMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeLoadMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeSlamStatsJson', b'Java_com_xunjing_slam_WarehouseDetector_nativeDetect', b'Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment', b'Java_com_xunjing_slam_MonoSlamEngine_nativeProcessWithBoxes']))
chk('arm64 clean build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('version bump 7.0.0 / code16 / JNI libmono_slam 7.0.0 / mono_vo 2.1.0', "appVersionName = '7.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 16' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 7.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp') and 'mono_vo 2.1.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
chk('Android mono_vo copy == research 2.1.0 (header/cpp sha; saveMap/loadMap/prior fields)', sha(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') == MVH_SHA and sha(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp') == MVC_SHA and 'saveMap' in read(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') and 'prior_relocalized' in read(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h'))

# ---------- source static ----------
J = ANDROID / 'app/src/main/java/com/xunjing/slam'; jni = read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'); act = read(J / 'MonoSlamActivity.java'); eng = read(J / 'MonoSlamEngine.java'); ws = read(J / 'WarehouseDetector.java'); wd = read(J / 'WarehouseDetectActivity.java'); sem = read(J / 'WarehouseSemanticActivity.java'); sp = read(J / 'SpatialMapActivity.java'); dp = read(J / 'DenseMapActivity.java'); man = read(ANDROID / 'app/src/main/AndroidManifest.xml'); help = read(J / 'HelpActivity.java')
chk('JNI: flags bit2/bit3; build min 1000/1000; load prior 30/25/try20/db150/every6/orb1000; BA off; nativeSaveMap/nativeLoadMap; 13 new stats', all(x in jni for x in ['slamFlags & 8', 'slamFlags & 4', 'c.reloc_min_matches = 1000; c.reloc_min_inliers = 1000;', 'c.reloc_max_keyframes_try = 20;', 'c.reloc_min_matches = 30; c.reloc_min_inliers = 25;', 'c.reloc_keyframe_max = 150', 'c.reloc_orb_features = 1000', 'Java_com_xunjing_slam_MonoSlamEngine_nativeSaveMap', 'Java_com_xunjing_slam_MonoSlamEngine_nativeLoadMap', 's.map_loaded', 's.prior_reloc_attempted', 's.prior_reloc_matches', 's.prior_reloc_inliers', 's.prior_reloc_kfs', 's.prior_reloc_ms', 's.prior_reloc_attempts_total', 's.prior_reloc_successes_total', 's.prior_reloc_ms_total', 's.map_recoveries_total']))
chk('JNI detection: nativeDetect, letterbox 480 (pad 114, scale), /255 no mean, raw 8x4725 decode, conf .25, class-aware NMS .45, map back, JSON', all(x in jni for x in ['Java_com_xunjing_slam_WarehouseDetector_nativeDetect', 'kDetIn = 480, kDetNc = 4, kDetN = 4725', 'kDetConf = 0.25f, kDetIou = 0.45f', 'cv::Scalar(114, 114, 114)', '1.0 / 255.0', 'out.size[1] != 4 + kDetNc', 'k.cls == d.cls && wdIou(k, d) > kDetIou', '\\"detections\\":[']))
chk('Java: MonoSlamEngine saveMap/loadMap + native decls; Detector asset 12,650,019 B + nativeDetect', all(x in eng for x in ['saveMap(String path)', 'loadMap(String path)', 'nativeSaveMap', 'nativeLoadMap']) and all(x in ws for x in ['warehouse_det/yolov8n_4c_480.onnx', 'MODEL_BYTES = 12650019L', 'nativeDetect']))
chk('Activity: build/load toggles + saveSlamMap + map state + loadMap at engine create + SLAMV2 prior fields + REPLAY_DONE firstTrack/resets/init', all(x in act for x in ['mSlamMapBuild', 'mSlamMapLoad', 'toggleSlamMapBuild', 'toggleSlamMapLoad', 'saveSlamMap', 'slamMapFile()', 'MAP_LOAD_AT_ENGINE', 'priorAtt=', 'priorOk=', 'priorMatch=', 'priorInl=', 'priorKfs=', 'recoveries=', 'firstTrack=', 'resets=', 'initAttempt=', 'mapBuild=', 'mapLoad=', '建库模式（实验）', '加载旧图重定位（实验）', '保存SLAM地图']))
chk('Detection page: 3 samples, 4 classes, overlay boxes, counts, timing, metrics limits AGPL; registered in manifest; More entry', all(x in wd for x in ['sample_000085.png', 'sample_000092.png', 'sample_000099.png', 'CLS_ZH', 'buildLegend', 'drawDetections', '0.949', '0.9646', '0.8302', '0.7584', '0.6046', 'AGPL-3.0', '非实例分割', '不用于导航安全', '本机推理：总', 'letterbox 480×480']) and 'WarehouseDetectActivity' in man and '仓库目标检测（Isaac 微调 · 本机推理）' in act)
chk('Semantic page updated with UNet cross-view/OOD numbers (same model, no retrain); Help v7 notes present', all(x in sem for x in ['0.7277', '0.5352', '0.4836', 'seqC', 'seqD', 'OOD', '不代表真实仓库/新视角/新布局泛化']) and all(x in help for x in ['仓库目标检测（Isaac 微调，实验）', 'seqC 新视角 0.7277', 'OOD 0.6046']))

# ---------- screenshots ----------
shots = ['v70-01-more-map-build-on.png', 'v70-02-map-saved.png', 'v70-03-more-load-prior-on.png', 'v70-04-prior-reloc-result-viewer.png', 'v70-05-more-detection-entry.png', 'v70-06-warehouse-det-sample085.png', 'v70-07-warehouse-det-sample092.png', 'v70-08-warehouse-det-sample099.png', 'v70-09-log-page.png', 'v70-10-log-export-dialog.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v7.0 evidence has 10 screenshots', len(list(DEV.glob('v70-*.png'))) == 10)
def count_px(p, box, pred):
    im = Image.open(p).convert('RGB').crop(box); px = im.load(); w, h = im.size; n = 0
    for y in range(0, h, 3):
        for x in range(0, w, 3):
            if pred(px[x, y]): n += 1
    return n
try:
    sat = lambda c: (max(c) - min(c)) > 35 and max(c) > 70
    c85 = count_px(DEV / 'v70-06-warehouse-det-sample085.png', (40, 420, 1040, 1420), sat)
    c92 = count_px(DEV / 'v70-07-warehouse-det-sample092.png', (40, 420, 1040, 1420), sat)
    c99 = count_px(DEV / 'v70-08-warehouse-det-sample099.png', (40, 420, 1040, 1420), sat)
    chk('detection overlay visibly colored on 3 samples (boxes/labels)', min(c85, c92, c99) > 1500, f'{c85}/{c92}/{c99}')
    pv = count_px(DEV / 'v70-04-prior-reloc-result-viewer.png', (80, 330, 1000, 1700), lambda c: max(c) > 45)
    chk('prior-reload result viewer has mesh content', pv > 500, f'non-bg={pv}')
except Exception as e: chk('screenshot pixel checks', False, repr(e))
x_det = read(DEV / 'v70-ui-det.xml') if (DEV / 'v70-ui-det.xml').is_file() else ''
chk('detection UI XML: 本机推理完成, 4 类 counts (shelf/pallet/carton/other), 检测结果 80 框 for 099', all(x in x_det for x in ['本机推理完成', '样例 099', '共 80 框', '货架 shelf', '托盘 pallet', '纸箱 carton', '其他 other', 'AGPL-3.0']))

# ---------- persistence evidence ----------
mp = ART / 'slam_map_saved.bin'; mb = mp.read_bytes() if mp.is_file() else b''
chk('saved SLAM map: 1,311,392 B sha 22d1f6dc…; magic MOEV2MAP v1', mp.is_file() and len(mb) == MAP_BYTES and sha(mp) == MAP_SHA and mb[:8] == b'MOEV2MAP' and struct.unpack('<I', mb[8:12])[0] == 1, f'{len(mb)} B')
on = {}
for nm in ['ondevice_baseline_v7', 'ondevice_build_v7', 'ondevice_prior_reload']:
    d = ART / nm; r = json.loads((d / 'ondevice_result.json').read_text(encoding='utf-8')); hdr = struct.unpack('<4I', (d / 'dense.xmesh').read_bytes()[4:20]); on[nm] = (r, hdr)
rb, hb = on['ondevice_baseline_v7']; ru, hu = on['ondevice_build_v7']; rp, hp = on['ondevice_prior_reload']
chk('baseline on-device: 24,681V/41,935T, 37 KFs, ms=14,891 (v5.0/v5.1 geometry)', rb['vertices'] == 24681 and rb['triangles'] == 41935 and rb['keyframes'] == 37 and rb['used_frames'] == 37 and rb['ms'] == 14891 and hb[2:4] == (24681, 41935))
chk('build-mode on-device: 24,681V/41,935T, 37 KFs, ms=13,959 (same geometry as baseline)', ru['vertices'] == 24681 and ru['triangles'] == 41935 and ru['keyframes'] == 37 and ru['ms'] == 13959 and hu[2:4] == (24681, 41935))
chk('prior-reload on-device: 40/40 KFs, 29,076V/50,778T/29,076P, ms=15,549, voxel .42855365', rp['vertices'] == 29076 and rp['triangles'] == 50778 and rp['points'] == 29076 and rp['keyframes'] == 40 and rp['used_frames'] == 40 and rp['ms'] == 15549 and abs(rp['voxel_size_units'] - 0.42855365) < 1e-7 and hp[2:4] == (29076, 50778))

# ---------- logs ----------
zp = DEV / 'v70-logs-export.zip'; s1p = DEV / 'v70-session-baseline-build.log'; s2p = DEV / 'v70-session-reload-det.log'
s1 = read(s1p) if s1p.is_file() else ''; s2 = read(s2p) if s2p.is_file() else ''
chk('v7 log ZIP: 22,486 B / 11 entries; includes 163147 (MAP4/SLAMV2 13/SEG1/ONDEVICE22), active 163359 pulled separately (62 lines: MAP2/SLAMV2 12/DET4/SEG1/ONDEVICE11)', zp.is_file() and zp.stat().st_size == 22486 and len(s1.splitlines()) == 76 and len(s2.splitlines()) == 62 and s1.count('EVT MAP') == 4 and s1.count('EVT SLAMV2') == 13 and s1.count('EVT ONDEVICE') == 22 and s2.count('EVT MAP') == 2 and s2.count('EVT SLAMV2') == 12 and s2.count('EVT DET') == 4 and s2.count('EVT ONDEVICE') == 11, f'zip={zp.stat().st_size if zp.is_file() else 0}')
if zp.is_file():
    zz = zipfile.ZipFile(zp); ev = zz.read('events.log').decode('utf-8', 'replace'); znames = zz.namelist()
    chk('ZIP: events.log 61 lines MAP 2/SLAMV2 12/DET 4/SEG 1/ONDEVICE 11; 163147 included, active 163359 absent; crash clean', len(ev.splitlines()) == 61 and ev.count('EVT MAP') == 2 and ev.count('EVT SLAMV2') == 12 and ev.count('EVT DET') == 4 and 'sessions/session_20261228_163147.log' in znames and 'sessions/session_20261228_163359.log' not in znames and '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'))
chk('session baseline: flags=0; poses 113/tracking 113/firstTrack 7/resets 0; elapsed 4534; map 780 pts/37 KFs', all(x in s1 for x in ['slamFlags=0', 'poses=113 trackingFrames=113', 'elapsedMs=4534', 'firstTrack=7 resets=0 initAttempt=0 initRestarts=0', 'points=780', 'keyframes=37']))
chk('session build: flags=8 mapBuildExp=true; kfStored=20; relocAtt=0 relocOk=0; elapsed 4100', all(x in s1 for x in ['slamFlags=8', 'mapBuildExp=true', 'kfStored=20', 'relocAtt=0 relocOk=0', 'elapsedMs=4100', 'poses=113 trackingFrames=113', 'firstTrack=7 resets=0']))
chk('session save: MAP save requested; bytes=1311392 keyframes=20 map_points=780; SAVED 1280.7 KB', all(x in s1 for x in ['EVT MAP | save requested', '"bytes":1311392', 'keyframes=20', 'map_points=780', 'SAVED SLAM 地图已保存：1280.7 KB']))
chk('session reload: LOAD_AT_ENGINE ok bytes 1311392 relocEnabled=true; frame0 prior 76 match/69 inl/20 KFs/672.2 ms/recoveries=1; loadedLm=780/20 KF', all(x in s2 for x in ['LOAD_AT_ENGINE {"ok":true', '"bytes":1311392', '"relocEnabled":true', 'frame=0 ', 'mapLoaded=true loadedLm=780 loadedKf=20', 'priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=672.2', 'priorAttTot=1 priorOkTot=1 priorMsTot=672.2 recoveries=1']))
chk('session reload REPLAY_DONE: poses=120 tracking=120 firstTrack=0 resets=0 initAttempt=0 initRestarts=0 elapsed 5152; kfStored=39; map 1565 pts/40 KFs; no current reloc att', all(x in s2 for x in ['poses=120 trackingFrames=120', 'elapsedMs=5152', 'firstTrack=0 resets=0 initAttempt=0 initRestarts=0', 'points=1565', 'keyframes=40', 'kfStored=39', 'relocAtt=0 relocOk=0', 'priorAttTotal=1 priorOkTotal=1 priorMsTotal=672.2 recoveries=1']))
chk('session detection: WAREHOUSE_DET 3 samples n=77/78/80, total 300.3/104.7/126.4 ms, counts; DET 4 events; no FATAL/OOM in sessions', all(x in s2 for x in ['n=77', 'total_ms=300.3', 'n=78', 'total_ms=104.7', 'n=80', 'total_ms=126.4', 'shelf=10 pallet=4 carton=57 other=6', 'shelf=10 pallet=4 carton=58 other=6', 'shelf=10 pallet=4 carton=60 other=6']) and 'FATAL EXCEPTION' not in s1 and 'OutOfMemoryError' not in s1 and 'FATAL EXCEPTION' not in s2 and 'OutOfMemoryError' not in s2)
lc = read_any(DEV / 'v70-logcat-persist.txt') if (DEV / 'v70-logcat-persist.txt').is_file() else ''
chk('logcat persist: SLAM_MAP_LOAD ok=1 bytes=1311392; prior SLAMV2_CONFIG orange1000/try20/db150/every6; no app FATAL/OOM (native DET/save lines were cleared before capture; session AppLog holds them)', all(x in lc for x in ['SLAM_MAP_LOAD ok=1', 'SLAM_MAP_LOAD ok=1', 'reloc=1 (orb1000/try20/db150/every6)', 'bytes=1311392', 'recoveries=1']) and 'FATAL EXCEPTION' not in lc and 'OutOfMemoryError' not in lc)
try:
    m = re.search(r'TOTAL PSS:\s+(\d+)', read_any(DEV / 'v70-meminfo-det.txt')); chk('PSS detection page = 349,212 kB', m is not None and int(m.group(1)) == 349212, m.group(0) if m else 'none')
except Exception as e: chk('PSS parse', False, repr(e))

# ---------- README truth ----------
rd = read(ART / 'README_V7_PERSIST_DETECT.md') if (ART / 'README_V7_PERSIST_DETECT.md').is_file() else read(ANDROID / 'README_V7_PERSIST_DETECT.md')
phr = ['v7.0.0', 'code16', '149,214,056', '183,455,159', '1,311,392', '22d1f6dc', 'MOEV2MAP', '672.2', '76', '69', '113', '120', 'firstTrack 0', '29,076', '50,778', '15,549', '24,681', '41,935', '14,891', '13,959', '4534', '5152', '12,650,019', 'c60dfc73', '300.3', '208.6', '64.8', '104.7', '90.6', '126.4', '122.3', '.815', '.808', '.795', '77', '78', '80', '349,212', '436,960', '0.9485', '0.7512', '0.9646', '0.7440', '0.6046', '0.8302', '0.7584', '0.7277', '0.5352', '0.4836', '0.9385', 'AGPL-3.0', '回环/位姿图未实现', 'chaining', '仅当前段', '已见位置', '未测', 'API29', '1080×2244', '317/317', '76/76', '57/57', '84/84', '物理 Mi 8 SE']
missing = [x for x in phr if x not in rd]; chk('README_V7 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README honestly lists untested/limits (physical/API29/2244/real warehouse/OOD/no Android GT/loop not implemented/current segment/seen positions)', all(x in rd for x in ['物理 Mi 8 SE / 任何真机未测', 'API29、1080×2244 未复测', '已见位置同段', '回环/位姿图未实现', '不是真实仓库/新视角/新布局泛化', 'Android 未对 GT 打分', '非实例分割/无跟踪', '仅当前段', '默认阈值长期在线 reloc 会 chaining']))
chk('README copies match android root', sha(ANDROID / 'README_V7_PERSIST_DETECT.md') == sha(ART / 'README_V7_PERSIST_DETECT.md'))

# ---------- old artifacts ----------
def verify_dir(d):
    sf = d / 'SHA256SUMS.txt'
    if not sf.is_file(): return 0, 0, []
    ok = tot = 0; bad = []
    for line in read(sf).splitlines():
        if len(line) < 66: continue
        parts = line.split(None, 1)
        if len(parts) != 2 or not re.fullmatch(r'[0-9a-fA-F]{64}', parts[0]): continue
        h, rel = parts[0].lower(), parts[1].strip(); p = d / rel; tot += 1
        if p.is_file() and sha(p) == h: ok += 1
        else: bad.append(rel)
    return ok, tot, bad
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v7.0.0-persist-detect', 'v6.0.0-warehouse-semantic-nearfield', 'v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    a, b, c = verify_dir(d); ok1 += a; tot1 += b; bad1 += [d.name + '/' + x for x in c]
chk('old v0.2–v4.1 artifacts all SHA entries unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1} bad={bad1[:3]}')
ok5, tot5, _ = verify_dir(ANDROID / 'artifacts/v5.0.0-ondevice-dense'); chk('v5.0.0 artifacts all SHA entries unchanged (76/76)', ok5 == 76 and tot5 == 76)
ok51, tot51, _ = verify_dir(ANDROID / 'artifacts/v5.1.0-bc-integration'); chk('v5.1.0 artifacts all SHA entries unchanged (57/57)', ok51 == 57 and tot51 == 57)
ok6, tot6, bad6 = verify_dir(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield'); chk('v6.0.0 artifacts all SHA entries unchanged (84/84)', ok6 == 84 and tot6 == 84 and not bad6, f'{ok6}/{tot6} bad={bad6[:3]}')
chk('v6.0.0 arm64/bench APK unchanged', sha(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield/xunjing-mono-slam-6.0.0-release.apk') == '557662a34fef56a440ade81598d1d7d43e6a34f4e253c2578fa16dee7e39b434' and sha(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield/benchmark/xunjing-mono-slam-6.0.0-x86_64-bench.apk') == '0f258f86a21ff3de4ab62e7871181ecd666c7b30a838b1ed0bc1ff3fb467114b')
chk('v5.1/v5.0/v4.1/v4.0 release APKs unchanged', sha(ANDROID / 'artifacts/v5.1.0-bc-integration/xunjing-mono-slam-5.1.0-release.apk') == '73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105' and sha(ANDROID / 'artifacts/v5.0.0-ondevice-dense/xunjing-mono-slam-5.0.0-release.apk') == 'f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33' and sha(ANDROID / 'artifacts/v4.1.0-ux-logs/xunjing-mono-slam-4.1.0-release.apk') == '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42' and sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc')

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v7_persist_detect_verification/1', 'version': '7.0.0', 'version_code': 16, 'task': 'task-46', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total, 'checks': checks,
 'metrics': {
  'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '7.0.0', 'versionCode': 16, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'bytes_vs_v6': 11074890},
  'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'bytes_vs_v6': 11074909},
  'persistence': {'engine': 'mono_vo 2.1.0', 'header_sha': MVH_SHA, 'cpp_sha': MVC_SHA, 'map_file': {'bytes': MAP_BYTES, 'sha256': MAP_SHA, 'magic': 'MOEV2MAP v1', 'keyframes': 20, 'map_points': 780, 'save_ms': 5, 'path': '/storage/emulated/0/Android/data/com.xunjing.slam/files/mono_maps/slam_map.bin'}, 'build_mode': {'flags': 8, 'min_matches': 1000, 'min_inliers': 1000, 'orb': 1000, 'try': 10, 'kf_max': 150, 'every': 6}, 'load_prior_mode': {'flags': 4, 'min_matches': 30, 'min_inliers': 25, 'try': 20, 'kf_max': 150, 'orb': 1000, 'every': 6}, 'api35_120f': {'baseline': {'flags': 0, 'poses': 113, 'tracking': 113, 'firstTrack': 7, 'resets': 0, 'initAttempt': 0, 'elapsed_ms': 4534, 'fps': 26.46, 'map_points': 780, 'dense_kfs': 37, 'ondevice': {'V': 24681, 'T': 41935, 'ms': 14891}}, 'build': {'flags': 8, 'poses': 113, 'tracking': 113, 'firstTrack': 7, 'resets': 0, 'kfStored': 20, 'relocAtt': 0, 'relocOk': 0, 'elapsed_ms': 4100, 'fps': 29.26, 'map_points': 780, 'dense_kfs': 37, 'ondevice': {'V': 24681, 'T': 41935, 'ms': 13959}}, 'prior_reload': {'forced_stop_new_process': True, 'flags': 4, 'map_loaded_landmarks': 780, 'map_loaded_keyframes': 20, 'frame0': {'priorAtt': True, 'priorOk': True, 'matches': 76, 'inliers': 69, 'kfs': 20, 'ms': 672.2, 'attempts_total': 1, 'success_total': 1, 'recoveries': 1}, 'poses': 120, 'tracking': 120, 'firstTrack': 0, 'resets': 0, 'initAttempt': 0, 'initRestarts': 0, 'elapsed_ms': 5152, 'fps': 23.29, 'map_points': 1565, 'dense_kfs': 40, 'kfStored_end': 39, 'current_reloc_att': 0, 'current_reloc_ok': 0, 'ondevice': {'V': 29076, 'T': 50778, 'P': 29076, 'kfs': 40, 'ms': 15549, 'voxel': 0.42855365, 'inlier': 0.48766979}}}, 'host_reference_only': {'map': '600f: 1247pts/45KFs/2.93MB', 'B_prior': 'frame0 1/1, 43KFs/50m/44i/545.2ms, 264/264 tracking, resets0, Sim3 ATE 2.71mm, A-map aligned ATE 18.74mm', 'forced_drop': 'no prior 243/254 resets1 ATE88.7mm vs prior 254/254 resets0 ATE3.6mm', 'default_threshold_chaining': '179 attempts/121 success, TRACKING 538/600, ATE 174.4mm, RPE188.4mm/22.1deg, mean40.63ms -> do not use defaults online', 'no_loop_pose_graph': True, 'not_slam_grade': True}, 'no_android_gt': True},
  'detection': {'model': 'yolov8n_4c_480.onnx', 'bytes': DET_BYTES, 'sha256': DET_SHA, 'classes': ['shelf', 'pallet', 'carton', 'other'], 'input': 'RGB640x480 -> letterbox480x480 (scale .75, pad60, fill114) /255 no mean -> NCHW', 'output': '[1,8,4725] raw -> argmax4, conf>=0.25, xyxy, class-aware NMS IoU .45 -> map back 640x480', 'host_metrics': {'official_4c_p0': {'mAP50': 0.9485, 'mAP50_95': 0.7512, 'P': 0.9806, 'R': 0.8984}, 'opencv_cpp_object_aligned': {'AP50': 0.9646, 'AP50_95': 0.7440}, 'eval_json_4c_object4': {'mAP50': 0.9622, 'mAP50_95': 0.7425}, 'generalization_object_AP50': {'P0': 0.9622, 'seqC': 0.8302, 'seqD': 0.7584, 'reverse_core': 0.7673, 'OOD': 0.6046}}, 'api35': {'samples': ['000085', '000092', '000099'], 'first_run_ms': 300.3, 'load_ms': 64.8, 'pre_ms': 26.8, 'forward_ms': 208.6, 'post_ms': 0.1, 'cached_ms': {'092': 104.7, '099': 126.4}, 'cached_forward_ms': {'092': 90.6, '099': 122.3}, 'mean_conf': {'085': 0.815, '092': 0.808, '099': 0.795}, 'boxes': {'085': 77, '092': 78, '099': 80}, 'counts': {'085': {'shelf': 10, 'pallet': 4, 'carton': 57, 'other': 6}, '092': {'shelf': 10, 'pallet': 4, 'carton': 58, 'other': 6}, '099': {'shelf': 10, 'pallet': 4, 'carton': 60, 'other': 6}}, 'pss_kb': 349212, 'rss_kb': 436960}, 'license': 'AGPL-3.0 (Ultralytics COCO pretrained derivative)', 'not_instance_seg_no_tracking': True, 'no_real_warehouse': True},
  'semantic_ood_note': {'P0': 0.9385, 'seqC': 0.7277, 'seqD': 0.5352, 'OOD': 0.4836, 'model_unchanged_sha': UNET_SHA, 'no_retrain': True},
  'regression': {'auto_ondevice_runs': 3, 'auto_opens': 3, 'ondevice_entries': ['ondevice_map_20261228_163218', 'ondevice_map_20261228_163307', 'ondevice_map_20261228_163430'], 'screenshots': 10, 'logs_zip': '22486 B / 11 entries; active session 163359 pulled separately', 'pss_detection_kb': 349212, 'old_artifacts': {'v0.2_v4.1': '317/317', 'v5.0.0': '76/76', 'v5.1.0': '57/57', 'v6.0.0': '84/84'}},
 },
 'evidence': {'screenshots': shots, 'map': 'slam_map_saved.bin', 'ondevice': ['ondevice_baseline_v7', 'ondevice_build_v7', 'ondevice_prior_reload'], 'logs': ['device-run/v70-logs-export.zip', 'device-run/v70-session-baseline-build.log', 'device-run/v70-session-reload-det.log', 'device-run/v70-logcat.txt', 'device-run/v70-logcat-persist.txt'], 'xml': list(p.name for p in DEV.glob('v70-ui-*.xml'))},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on device (clean build + signature/ABI/assets/JNI verified only)', 'API29 on v7.0', '1080x2244 on v7.0', 'map persistence: cross-earlier-segment / arbitrary view / cross-scene / full sequence / natural LOST prior recovery / forced-drop prior recovery / multi-segment merge / BA x persistence / larger maps >20 KFs / load failure/corrupt file/disk full/concurrent save', 'loop closure / pose graph (not implemented in mono_vo 2.1)', 'Android GT ATE/RPE (host numbers only)', 'auto-reset reset_total/resetAnchors semantics', 'detection: Android inference on OOD/seqC/seqD (host same-checkpoint eval only), GT scoring on device, real warehouse/new-view/cross-scene/cam1/augmentation, instance segmentation/tracking, threshold tuning, continuous thermal/long-run, 6c/7c on Android, different resolutions', 'v6 nearfield/semantic pages re-walk in v7 (v6 tested; semantic text changed only)', 'on-device delete/stop/retry click; v5.1/v6 previously untested items'],
 'notes': ['P1 cross-session map persistence verified on API35: build mode (min 1000/1000, no online chaining) + save -> 1,311,392 B MOEV2MAP v1 (20 ORB KFs/780 pts, 5 ms); force-stop + new process + load prior -> frame 0 prior reloc success (76 matches/69 inliers/20 KFs/672.2 ms); 120/120 tracking vs baseline 113/120, firstTrack 0 vs 7, resets 0, init 0; map points 780->1565, dense KFs 37->40; on-device 24,681->29,076V (more tracked frames, NOT accuracy); current online reloc att=0/ok=0 (no chaining); no GT.', 'P2 on-device YOLOv8n 4c detection ran on API35: first 300.3ms (load 64.8/fwd 208.6), cached 104.7/126.4ms; 77/78/80 boxes; shelf 10/pallet 4/carton 57-60/other 6; PSS 349,212kB; Android GT not scored; P0 host mAP50 .9485, C++ .9646; OOD .6046 (drop); AGPL-3.0.', 'P3 UNet semantic page updated with same-model cross-view/OOD numbers (.9385->.7277/.5352/.4836), model SHA unchanged.', 'A on-device auto ran 3x (baseline/build/prior) and auto-opened; v6 features/assets unchanged; old artifacts 317+76+57+84 unchanged; no app FATAL/OOM; logs ZIP active session not included (pulled separately).'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v7.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '7.0.0', 'version_code': 16, 'prior_version': '6.0.0 / 15', 'task': 'task-46',
 'apk_arm64': {'file': 'xunjing-mono-slam-7.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-7.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '7.0.0-x86_64-bench'},
 'native': 'libmono_slam 7.0.0 (mono_vo 2.1.0 persistence + prior reloc + warehouse UNet seg + YOLOv8n 4c det JNI) + libdense_ondevice.so (unchanged)',
 'assets_added': {'warehouse_det/yolov8n_4c_480.onnx': {'bytes': DET_BYTES, 'sha256': DET_SHA}, 'labels': 'warehouse_det/yolov8n_4c_480_labels.json', 'license': 'AGPL-3.0.txt', 'metrics': 'warehouse_det_4c_metrics.json', 'benchmark': 'warehouse_det_4c_benchmark.json'},
 'new_components': ['mono_vo 2.1.0 (saveMap/loadMap/prior reloc)', 'nativeSaveMap/nativeLoadMap + 13 stats + slamFlags bit2/bit3', 'MonoSlamActivity map build/load/save UI + logs + REPLAY_DONE fields', 'WarehouseDetector.java + WarehouseDetectActivity.java + nativeDetect', 'WarehouseSemanticActivity OOD note', 'HelpActivity v7 notes', 'AndroidManifest WarehouseDetectActivity'],
 'results': ver['metrics'], 'untested_or_not_integrated': ver['not_tested']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v7.0.0 SLAM Map Persistence + Cross-session Prior Reloc + Warehouse Detection — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots: lines.append(f'- `{n}`')
lines += ['', '## Persistence', '', '- `slam_map_saved.bin` — 1,311,392 B, MOEV2MAP v1, 20 ORB KFs / 780 pts, sha 22d1f6dc…', '- baseline: poses 113/tracking 113/firstTrack 7 → prior reload: poses 120/tracking 120/firstTrack 0, frame0 prior 76 match/69 inl/20 KFs/672.2 ms', '- `ondevice_baseline_v7/`, `ondevice_build_v7/`, `ondevice_prior_reload/`', '', '## Detection', '', '- `on-device` 4c YOLOv8n: 085 300.3 ms / 77 boxes; 092 104.7 ms / 78; 099 126.4 ms / 80; PSS 349,212 kB', '- host metrics: P0 mAP50 .9485/.9646, OOD .6046; AGPL-3.0; no Android GT', '', '## Logs', '', '- `device-run/v70-logs-export.zip` — 22,486 B / 11 entries; 163147 (MAP4/SLAMV2 13/SEG1/ONDEVICE22)', '- `device-run/v70-session-reload-det.log` — active session 163359 (62 lines: MAP2/SLAMV2 12/DET4/SEG1/ONDEVICE11)', '- `device-run/v70-logcat*.txt`, `v70-meminfo-det.txt`', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]}); old 317 + 76 + 57 + 84 SHA entries unchanged', '- `scripts/finalize-v7.0-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v7.0 SHA256SUMS covers artifact files', len(items) >= 50, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
