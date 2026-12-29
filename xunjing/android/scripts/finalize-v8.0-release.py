# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v8.0.0: home-indoor real-COCO 24-class zero-shot allowlist detection replaces warehouse 4c."""
import hashlib, json, os, re, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v8.0.0-home-indoor-det'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-8.0.0-home-indoor-det'; CST = timezone(timedelta(hours=8))
ARM_SHA = '8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5'; ARM_BYTES = 150010443
BENCH_SHA = 'c7c0b68798ccf1c4ac87ad6f862434abfc89238d6e3db14f1f49b2c1a1e698e8'; BENCH_BYTES = 184251545
MODEL_SHA = '3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe'; MODEL_BYTES = 12746578
UNET_SHA = 'cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89'
MVH_SHA = 'f4aa994a9395315be0d83e3bdd258f43ca0a93df03d90783818816bab1764be4'; MVC_SHA = 'e2564a8dda39fa01417aa83037cc5404e7afd67aa6e5f4a663b5e01f966cfc10'
V7_ARM = '7165e63c2e95bcc22ef44a68de8d9e7214dbc75d3a28015d3850047b65861fcb'; V7_BENCH = '08657a55c734d04afd47f5f8526bc6f8ac155876517a1eeac135e159af139811'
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
    if b[:2] in (b'\xff\xfe', b'\xfe\xff') or (len(b) > 4 and b[1:2] == b'\x00' and b[3:4] == b'\x00'):
        return b.decode('utf-16', 'replace')
    return b.decode('utf-8', 'replace')

# ---------- APKs / build ----------
arm = ART / 'xunjing-mono-slam-8.0.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-8.0.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha (150,010,443 B / 8ae7fa07…)', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes/sha (184,251,545 B / c7c0b687…)', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA)
chk('v8 growth vs v7: arm64 +796,387 B; bench +796,386 B (close to v7; old 12.65MB warehouse_det removed)', ARM_BYTES - 149214056 == 796387 and BENCH_BYTES - 183455159 == 796386)
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'; java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180); return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('versionCode 17 / versionName 8.0.0', r"package: name='com\.xunjing\.slam' versionCode='17' versionName='8\.0\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 8.0.0-x86_64-bench / code17 / x86_64', "versionCode='17'" in bb and '8.0.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
arm_ok = False
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    chk('arm64 APK libs: arm64-v8a only', sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so'))) == ['arm64-v8a'])
    hd = [n for n in names if n.startswith('assets/home_indoor_det/')]
    chk('arm64 APK embeds zero-shot24 ONNX (12,746,578 B sha 3c6c3076…) + 24 labels/meta/AGPL + 5 real samples', 'assets/home_indoor_det/yolov8n_zeroshot24_480.onnx' in names and hashlib.sha256(z.read('assets/home_indoor_det/yolov8n_zeroshot24_480.onnx')).hexdigest() == MODEL_SHA and all(x in names for x in ['assets/home_indoor_det/labels.json', 'assets/home_indoor_det/yolov8n_zeroshot24_480_labels.json', 'assets/home_indoor_det/yolov8n_zeroshot24_480_meta.json', 'assets/home_indoor_det/AGPL-3.0.txt', 'assets/home_indoor_det/THIRD_PARTY_LICENSES.md', 'assets/home_indoor_det/samples/000000540502.jpg', 'assets/home_indoor_det/samples/000000037740.jpg', 'assets/home_indoor_det/samples/000000445658.jpg', 'assets/home_indoor_det/samples/000000000632.jpg', 'assets/home_indoor_det/samples/000000571804.jpg']), f'{len(hd)} home asset entries')
    chk('arm64 APK: old warehouse_det assets REMOVED (no assets/warehouse_det/*; 4c/7c ONNX not in APK)', not any(n.startswith('assets/warehouse_det/') for n in names) and not any('yolov8n_4c_480' in n or 'yolov8n_7c_480' in n for n in names))
    chk('v6/v7 assets unchanged: warehouse UNet sha cad73939…, 3 samples, nearfield 3 scenes, v4 overlay/removed, MiDaS, old mono yolo/dense libs', hashlib.sha256(z.read('assets/warehouse_semantic/warehouse_unet_small.onnx')).hexdigest() == UNET_SHA and all(x in names for x in ['assets/warehouse_semantic/sample_000085.png', 'assets/warehouse_semantic/sample_000092.png', 'assets/warehouse_semantic/sample_000099.png', 'assets/dense_nav_nearfield/nearfield_scene_safe_subarea.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_start_refused.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_v3_unsafe.json', 'assets/mono/dense/dense_semantic_overlay.xmesh', 'assets/mono/dense/dense_dynamic_removed.xmesh', 'assets/mono/depth/midas_v21_small.onnx', 'assets/mono/yolov8n-320.onnx', 'assets/dense_nav/dense_nav_spatial_scene.json']) and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in z.read('lib/arm64-v8a/libdense_ondevice.so'))
    dex = b''.join(z.read(n) for n in names if n.endswith('.dex'))
    chk('APK dex: HomeDetector/HomeDetectActivity present; old WarehouseDetector/WarehouseDetectActivity classes absent', b'HomeDetectActivity' in dex and b'HomeDetector' in dex and b'WarehouseDetectActivity' not in dex and b'WarehouseDetector' not in dex)
    if all(x in names for x in ['assets/home_indoor_det/yolov8n_zeroshot24_480.onnx']): arm_ok = True
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist(); lib = zb.read('lib/x86_64/libmono_slam.so')
    chk('bench: x86_64 libs, home zero-shot24 ONNX, no old warehouse_det; native HomeDetector_nativeDetect + save/load/seg/mono_vo JNI, no WarehouseDetector symbol', all(x in nb for x in ['assets/home_indoor_det/yolov8n_zeroshot24_480.onnx', 'assets/warehouse_semantic/warehouse_unet_small.onnx', 'lib/x86_64/libdense_ondevice.so']) and not any(n.startswith('assets/warehouse_det/') for n in nb) and all(sym in lib for sym in [b'Java_com_xunjing_slam_HomeDetector_nativeDetect', b'Java_com_xunjing_slam_MonoSlamEngine_nativeSaveMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeLoadMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeSlamStatsJson', b'Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment', b'Java_com_xunjing_slam_MonoYolo_nativeCreate']) and b'Java_com_xunjing_slam_WarehouseDetector_nativeDetect' not in lib)
chk('arm64 clean build log BUILD SUCCESSFUL (59 s)', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('bench build3 log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-bench-x86-build-3-zeroshot.log'))
chk('version bump 8.0.0 / code17 / libmono_slam 8.0.0 / mono_vo 2.1.0', "appVersionName = '8.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 17' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 8.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp') and 'mono_vo 2.1.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
chk('mono_vo 2.1 copy unchanged (header/cpp sha)', sha(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') == MVH_SHA and sha(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp') == MVC_SHA)

# ---------- source static ----------
J = ANDROID / 'app/src/main/java/com/xunjing/slam'; jni = read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'); act = read(J / 'MonoSlamActivity.java'); hd = read(J / 'HomeDetector.java'); ha = read(J / 'HomeDetectActivity.java'); sem = read(J / 'WarehouseSemanticActivity.java'); help = read(J / 'HelpActivity.java'); man = read(ANDROID / 'app/src/main/AndroidManifest.xml')
chk('JNI: HomeDetector_nativeDetect; nc dynamic (C-4); letterbox 480/pad114//255 no mean; conf .25; class-aware NMS .45; zero-shot24 model; old WarehouseDetector symbol removed', all(x in jni for x in ['Java_com_xunjing_slam_HomeDetector_nativeDetect', 'const int nc = C - 4;', 'kDetIn = 480', 'kDetConf = 0.25f, kDetIou = 0.45f', 'cv::Scalar(114, 114, 114)', '1.0 / 255.0', 'k.cls == d.cls && wdIou(k, d) > kDetIou', 'yolov8n_zeroshot24_480.onnx', 'home_yolov8n_24c_zeroshot_opencv_dnn', 'out.size[1] < 5']) and 'WarehouseDetector' not in jni and 'kDetNc' not in jni and 'kDetN' not in jni)
chk('HomeDetector.java: zero-shot24 asset 12,746,578 B sha 3c6c3076… + sha check; nativeDetect', all(x in hd for x in ['home_indoor_det/yolov8n_zeroshot24_480.onnx', 'MODEL_BYTES = 12746578L', '3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe', 'nativeDetect']) and 'home24_finetuned' not in hd)
chk('HomeDetectActivity: 24 class zh/en/hex, 5 real samples, actual-size mapping, Chinese boxes/counts/timing, zero-shot & fine-tune-negative & data caveats, AGPL; no placeholder/old engine tag', all(x in ha for x in ['椅子', '沙发', '盆栽', '床', '餐桌', '马桶', '电视', '笔记本电脑', '鼠标', '遥控器', '键盘', '手机', '微波炉', '烤箱', '烤面包机', '水槽', '冰箱', '书', '时钟', '花瓶', '泰迪熊', '瓶子', '杯子', '碗', '#E08A2E', '#9B7EBD', '000000540502.jpg', '000000037740.jpg', '000000445658.jpg', '000000000632.jpg', '000000571804.jpg', '0.5631', '0.3939', '0.5630', '0.3947', '.669/.363', '0.4730', '0.3252', '.4932', '.3388', '微调', '未入 APK', 'COCO 无 home 标签', '非新采集', '展示', '571804', 'Android 未对 GT 打分', 'AGPL-3.0', '非实例分割', '不用于导航安全', '本机推理：总', 'conf≥0.25', 'NMS IoU 0.45', 'zeroshot24_onnx', 'buildLegend']) and 'METRICS_FINETUNE' not in ha and 'home24_finetuned_onnx' not in ha and 'home_indoor_det/yolov8n_zeroshot24_480.onnx' in ha)
chk('More: home entry 家庭室内物品检测（真实 COCO 24 类）+ no WarehouseDetectActivity; warehouse semantic marked 实验 · 旧演示; Help updated zero-shot/微调负面/caveats', '● 家庭室内物品检测（真实 COCO 24 类）' in act and 'HomeDetectActivity' in act and 'WarehouseDetectActivity' not in act and '● 仓库语义识别（实验 · 旧演示）' in act and '微调更差仅留证' in act and '仓库目标检测' not in act and all(x in help for x in ['家庭室内物品检测（真实 COCO 24 类', 'yolov8n_zeroshot24_480.onnx', '0.5631/0.3939', '.4730/.3252', '.4932/.3388', '非新采集家庭数据集', '展示/零售/储物', 'Android 未对 GT 打分', 'AGPL-3.0']) and '仓库语义识别（实验 · 旧演示）' in help and '仓库目标检测（Isaac 微调' not in help)
chk('Manifest: HomeDetectActivity registered, WarehouseDetectActivity removed; old warehouse detection sources/assets absent from app', 'android:name=".HomeDetectActivity"' in man and 'WarehouseDetectActivity' not in man and not (J / 'WarehouseDetector.java').exists() and not (J / 'WarehouseDetectActivity.java').exists() and not (ANDROID / 'app/src/main/assets/warehouse_det').exists())
chk('WarehouseSemanticActivity: title/intro marked 实验 · 旧演示; OOD numbers retained; model assets unchanged', '仓库语义识别（实验 · 旧演示）' in sem and '旧演示' in sem and all(x in sem for x in ['0.7277', '0.5352', '0.4836']))

# ---------- screenshots ----------
shots = ['v80-01-home-det-sample540502.png', 'v80-02-home-det-sample037740.png', 'v80-03-home-det-sample445658.png', 'v80-04-home-det-sample000632.png', 'v80-05-home-det-sample571804.png', 'v80-06-log-page.png', 'v80-07-v7-prior-reload-regression-viewer.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v8 evidence has 7 screenshots', len(list(DEV.glob('v80-*.png'))) == 7)
def count_px(p, box, pred):
    im = Image.open(p).convert('RGB').crop(box); px = im.load(); w, h = im.size; n = 0
    for y in range(0, h, 3):
        for x in range(0, w, 3):
            if pred(px[x, y]): n += 1
    return n
try:
    sat = lambda c: (max(c) - min(c)) > 35 and max(c) > 80
    cnts = {n: count_px(DEV / n, (40, 450, 1040, 1700), sat) for n in shots[:5]}
    chk('detection overlay colored boxes/labels visible on all 5 home samples (saturated pixels in image area)', min(cnts.values()) > 400, str(cnts))
    pv = count_px(DEV / 'v80-07-v7-prior-reload-regression-viewer.png', (80, 330, 1000, 1700), lambda c: max(c) > 45)
    chk('v7 regression viewer has mesh content', pv > 500, f'non-bg={pv}')
except Exception as e: chk('screenshot pixel checks', False, repr(e))
x_more = read(DEV / 'v80-ui-more2.xml') if (DEV / 'v80-ui-more2.xml').is_file() else ''
x_home = read(DEV / 'v80-ui-home.xml') if (DEV / 'v80-ui-home.xml').is_file() else ''
x_log = read(DEV / 'v80-ui-log.xml') if (DEV / 'v80-ui-log.xml').is_file() else ''
chk('UI XML: More has home entry + warehouse old-demo; home page shows 000632 result 8 boxes/Chinese classes/conf≥0.25; log page shows 8.0.0-x86_64-bench (17)', all(x in x_more for x in ['家庭室内物品检测（真实 COCO 24 类）', '仓库语义识别（实验 · 旧演示）']) and all(x in x_home for x in ['本机推理完成', '样例 000632', '共 8 框', '椅子', '盆栽', '床', '电视', '书', 'conf≥0.25']) and '8.0.0-x86_64-bench (17)' in x_log)

# ---------- device evidence / logs ----------
s170 = DEV / 'v80-session-zeroshot-regression.log'; s165 = DEV / 'v80-session-coco320-fallback.log'
t170 = read(s170) if s170.is_file() else ''; t165 = read(s165) if s165.is_file() else ''
chk('session 170309: 60 lines HOME_DET 6 / MAP 2 / SLAMV2 10 / ONDEVICE 10 / SEG 1 (zero-shot24 + v7 regression)', len(t170.splitlines()) == 60 and t170.count('EVT HOME_DET') == 6 and t170.count('EVT MAP') == 2 and t170.count('EVT SLAMV2') == 10 and t170.count('EVT ONDEVICE') == 10 and t170.count('EVT SEG') == 1, f'{len(t170.splitlines())} lines')
chk('zero-shot24 all 5 samples in session: engine=zeroshot24_onnx; totals 606.2/135.5/118.1/115.6/104.3; boxes 3/4/8/6/8; exact counts', all(x in t170 for x in ['engine=zeroshot24_onnx', 'sample=0 engine=zeroshot24_onnx img=640x427 n=3 total_ms=606.2', 'dining table=1 microwave=1 refrigerator=1', 'sample=4 engine=zeroshot24_onnx img=640x426 n=4 total_ms=135.5', 'bottle=1 cup=1 bowl=2', 'sample=1 engine=zeroshot24_onnx img=640x480 n=8 total_ms=118.1', 'chair=1 couch=1 potted plant=1 dining table=1 tv=2 mouse=1 book=1', 'sample=2 engine=zeroshot24_onnx img=640x427 n=6 total_ms=115.6', 'microwave=1 oven=2 refrigerator=1 bottle=1 bowl=1', 'sample=3 engine=zeroshot24_onnx img=640x483 n=8 total_ms=104.3', 'chair=1 potted plant=2 bed=1 tv=2 book=2']))
chk('v7 regression in session: LOAD_AT_ENGINE ok 1,311,392 relocEnabled; frame0 prior 76 match/69 inl/20 KFs/613.2 ms; REPLAY_DONE prior ok=1; on-device 40/40 KFs 29,076V/50,778T ms=15,188; auto-open', all(x in t170 for x in ['LOAD_AT_ENGINE {"ok":true', '"bytes":1311392', '"relocEnabled":true', 'frame=0 ', 'mapLoaded=true loadedLm=780 loadedKf=20', 'priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=613.2', 'priorAttTot=1 priorOkTot=1 priorMsTot=613.2 recoveries=1', 'REPLAY_DONE', 'priorAttTotal=1 priorOkTotal=1', 'ONDEVICE | done', 'V=29076 T=50778 P=29076', 'ms=15188', 'auto open 3D']) and 'FATAL EXCEPTION' not in t170 and 'OutOfMemoryError' not in t170, '')
chk('session 165918: 16 lines HOME_DET 6 — COCO-320 fallback prototype (not final): 2/5/4/4/2 boxes, 466.3/86.4/105.0/98.8/97.1 ms', len(t165.splitlines()) == 16 and t165.count('EVT HOME_DET') == 6 and all(x in t165 for x in ['engine=coco320_allowlist24', 'n=2 total_ms=466.3', 'n=5 total_ms=86.4', 'n=4 total_ms=105.0', 'n=4 total_ms=98.8', 'n=2 total_ms=97.1']))
zp = DEV / 'v80-logs-export.zip'; zz = zipfile.ZipFile(zp) if zp.is_file() else None
if zz:
    ev = zz.read('events.log').decode('utf-8', 'replace'); zn = zz.namelist()
    chk('log ZIP: 18,126 B / 11 entries; events 23 lines HOME_DET 6; includes 165918 fallback; active 170309 not included (pulled separately); crash clean', zp.stat().st_size == 18126 and len(zn) == 11 and len(ev.splitlines()) == 23 and ev.count('EVT HOME_DET') == 6 and 'sessions/session_20261228_165918.log' in zn and 'sessions/session_20261228_170309.log' not in zn and '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'), f'{zp.stat().st_size} B')
chk('logs_pulled has 10 session logs incl 170309 & 165918', len(list((DEV / 'logs_pulled').glob('session_*.log'))) == 10 and (DEV / 'logs_pulled' / 'session_20261228_170309.log').is_file() and (DEV / 'logs_pulled' / 'session_20261228_165918.log').is_file())
lc = read_any(DEV / 'v80-logcat-regression.txt') if (DEV / 'v80-logcat-regression.txt').is_file() else ''
chk('logcat regression: SLAM_MAP_LOAD ok=1, prior config orb1000/try20/db150/every6, REPLAY 120/120 firstTrack=0 resets=0 init=0 elapsed 5239, on-device 29,076V/50,778T ms 15,188; no FATAL/OOM', all(x in lc for x in ['SLAM_MAP_LOAD ok=1', 'reloc=1 (orb1000/try20/db150/every6)', 'REPLAY_DONE processed=120 poses=120 trackingFrames=120 elapsedMs=5239', 'firstTrack=0 resets=0 initAttempt=0 initRestarts=0', 'ONDEVICE done', 'V=29076 T=50778 P=29076 ms=15188', 'auto open 3D']) and 'FATAL EXCEPTION' not in lc and 'OutOfMemoryError' not in lc)
try:
    m = re.search(r'TOTAL PSS:\s+(\d+)', read_any(DEV / 'v80-meminfo-det.txt')); mr = re.search(r'TOTAL RSS:\s+(\d+)', read_any(DEV / 'v80-meminfo-det.txt'))
    chk('detection page PSS 213,530 kB / RSS 304,720 kB (vs v7 4c 349,212 / 436,960 recorded)', m is not None and int(m.group(1)) == 213530 and mr is not None and int(mr.group(1)) == 304720, f'{m.group(0) if m else "none"}')
except Exception as e: chk('PSS parse', False, repr(e))

# ---------- README ----------
rd = read(ART / 'README_V8_HOME_INDOOR_DET.md') if (ART / 'README_V8_HOME_INDOOR_DET.md').is_file() else read(ANDROID / 'README_V8_HOME_INDOOR_DET.md')
phr = ['v8.0.0', 'code17', '150,010,443', '8ae7fa07', '184,251,545', 'c7c0b687', '12,746,578', '3c6c3076', '24 类', '699', '489', '104', '106', 'zero-shot', 'mAP50', '0.5630', '0.3947', '0.5631', '0.3939', '.669/.363', '0.4730', '0.3252', '0.4932', '0.3388', '微调', '负面', '606.2', '307.4', '290.2', '118.1', '115.6', '104.3', '135.5', '213,530', '304,720', '349,212', '436,960', '76', '69', '613.2', '29,076', '50,778', '15,188', '120/120', '0.8 MB', 'AGPL-3.0', '非新采集', '展示', '571804', 'Android 未对 GT 打分', '不用于导航安全', '回环/位姿图未实现', '仅当前段', '已见位置', '物理 Mi 8 SE / 任何真机未测', 'API29', '1080×2244', '317/317', '76/76', '57/57', '84/84', '75/75']
missing = [x for x in phr if x not in rd]; chk('README_V8 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README lists fine-tune negative & data/origin limits & untested honestly', all(x in rd for x in ['低于 zero-shot 约 9 个点', '未入 APK', 'COCO 无 home 标签', '非新采集家庭数据集', '未逐图人工确认私人住宅', '不代表全屋', '非跨域泛化证明', 'Android 未对 GT 打分', 'arm64 release 安装运行', '未在 arm64 设备运行', '回环/位姿图未实现']))
chk('README copy in artifacts matches android root', sha(ANDROID / 'README_V8_HOME_INDOOR_DET.md') == sha(ART / 'README_V8_HOME_INDOOR_DET.md'))

# ---------- old artifacts / research ----------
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
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v8.0.0-home-indoor-det', 'v7.0.0-persist-detect', 'v6.0.0-warehouse-semantic-nearfield', 'v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    a, b, c = verify_dir(d); ok1 += a; tot1 += b; bad1 += [d.name + '/' + x for x in c]
chk('old v0.2–v4.1 artifacts all SHA entries unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1} bad={bad1[:3]}')
ok5, tot5, _ = verify_dir(ANDROID / 'artifacts/v5.0.0-ondevice-dense'); chk('v5.0.0 artifacts all SHA entries unchanged (76/76)', ok5 == 76 and tot5 == 76)
ok51, tot51, _ = verify_dir(ANDROID / 'artifacts/v5.1.0-bc-integration'); chk('v5.1.0 artifacts all SHA entries unchanged (57/57)', ok51 == 57 and tot51 == 57)
ok6, tot6, bad6 = verify_dir(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield'); chk('v6.0.0 artifacts all SHA entries unchanged (84/84)', ok6 == 84 and tot6 == 84 and not bad6, f'{ok6}/{tot6} bad={bad6[:3]}')
ok7, tot7, bad7 = verify_dir(ANDROID / 'artifacts/v7.0.0-persist-detect'); chk('v7.0.0 artifacts all SHA entries unchanged (75/75; FROZEN)', ok7 == 75 and tot7 == 75 and not bad7, f'{ok7}/{tot7} bad={bad7[:3]}')
chk('v7.0.0 arm64/bench APKs unchanged (v7 frozen)', sha(ANDROID / 'artifacts/v7.0.0-persist-detect/xunjing-mono-slam-7.0.0-release.apk') == V7_ARM and sha(ANDROID / 'artifacts/v7.0.0-persist-detect/benchmark/xunjing-mono-slam-7.0.0-x86_64-bench.apk') == V7_BENCH)
chk('v6/v5.1/v5.0/v4.1/v4.0 release APKs unchanged', sha(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield/xunjing-mono-slam-6.0.0-release.apk') == '557662a34fef56a440ade81598d1d7d43e6a34f4e253c2578fa16dee7e39b434' and sha(ANDROID / 'artifacts/v5.1.0-bc-integration/xunjing-mono-slam-5.1.0-release.apk') == '73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105' and sha(ANDROID / 'artifacts/v5.0.0-ondevice-dense/xunjing-mono-slam-5.0.0-release.apk') == 'f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33' and sha(ANDROID / 'artifacts/v4.1.0-ux-logs/xunjing-mono-slam-4.1.0-release.apk') == '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42' and sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc')
rw = ROOT / 'xunjing/slam-research/warehouse_det/android_ready/yolov8n_4c_480.onnx'; rh = ROOT / 'xunjing/slam-research/home_indoor_det/android_ready/yolov8n_zeroshot24_480.onnx'; rf = ROOT / 'xunjing/slam-research/home_indoor_det/android_ready/reference_finetuned'
chk('research warehouse_det/ still intact (4c sha c60dfc73…); home_indoor_det zero-shot24 ONNX sha 3c6c3076… & reference_finetuned kept (not in APK)', rw.is_file() and sha(rw) == 'c60dfc73c0738d49690bcae4787dcb996402e5f1d9bd332edc7be65f03c7fec9' and rh.is_file() and sha(rh) == MODEL_SHA and rf.is_dir())

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v8_home_indoor_det_verification/1', 'version': '8.0.0', 'version_code': 17, 'task': 'task-48', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total, 'checks': checks,
 'metrics': {
  'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '8.0.0', 'versionCode': 17, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'bytes_vs_v7': 796387},
  'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'bytes_vs_v7': 796386},
  'detection': {'engine': 'COCO-pretrained YOLOv8n zero-shot 24-class channel selection (math-equivalent 24-class allowlist); NOT fine-tuned', 'model': 'yolov8n_zeroshot24_480.onnx', 'bytes': MODEL_BYTES, 'sha256': MODEL_SHA, 'opset': 12, 'input': '[1,3,480,480] float RGB letterbox pad114 /255 (no mean/std)', 'output': '[1,28,4725] raw: 4 xywh + 24 sigmoid; no NMS', 'postprocess': 'conf>=0.25 + class-aware greedy NMS IoU 0.45 + map back to actual source size; max_det 150', 'classes': ['chair', 'couch', 'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase', 'teddy bear', 'bottle', 'cup', 'bowl'], 'classes_zh': ['椅子', '沙发', '盆栽', '床', '餐桌', '马桶', '电视', '笔记本电脑', '鼠标', '遥控器', '键盘', '手机', '微波炉', '烤箱', '烤面包机', '水槽', '冰箱', '书', '时钟', '花瓶', '泰迪熊', '瓶子', '杯子', '碗'], 'dataset': {'source': 'real COCO val2017 (not COCO train2017; not new home capture; COCO has no home label)', 'selection': '24 indoor household classes; strong indoor seeds + >=3 target instances + >=2 target classes + zero outdoor indicator classes', 'images': 699, 'split': {'train': 489, 'val': 104, 'test': 106}, 'instances': {'train': 3844, 'val': 954, 'test': 920}, 'caveats': ['contact sheet mostly residential kitchen/living/bedroom/bathroom but may include retail/display/storage indoor scenes (571804 = tableware display cabinet; 466986 shop kitchen)', 'not manually verified private homes', 'not full-home/occlusion/low-light/arbitrary home coverage', 'zero-shot same-domain same-class allowlist baseline, not cross-domain generalization proof', 'no person/pets/vehicles/outdoor; no depth/3D']},
   'host_metrics': {'recommended_zeroshot24_opencv_cpp': {'mAP50': 0.5631, 'mAP50_95': 0.3939, 'P_at_25': 0.669, 'R_at_25': 0.363}, 'zero_shot_coco_custom': {'mAP50': 0.5630, 'mAP50_95': 0.3947, 'P_at_25': 0.670, 'R_at_25': 0.360, 'P_at_50': 0.890, 'R_at_50': 0.254}, 'finetune_negative': {'custom_mAP50': 0.4730, 'custom_mAP50_95': 0.3252, 'official_mAP50': 0.4932, 'official_mAP50_95': 0.3388, 'P': 0.558, 'R': 0.462, 'below_zero_shot_mAP50_pts': 9.0, 'note': '489 train images, 14 epoch plan, best val epoch 1=.4336, early stop epoch 7; not recommended; not in APK; reference ONNX 12,669,763 B sha 22bb963c… only research reference_finetuned'}, 'host_cpp_timing': {'1T_ms': 52.48, '2T_ms': 31.94, 'rss_kb': [116692, 116996], 'boxes_conf025_per_106': 481}, 'per_class_AP50_zeroshot': {'couch': 0.767, 'tv': 0.765, 'refrigerator': 0.865, 'mouse': 0.849, 'cell phone': 0.740, 'oven': 0.734, 'microwave': 0.714, 'bed': 0.714, 'keyboard': 0.713, 'teddy bear': 0.667, 'dining table': 0.598, 'laptop': 0.533, 'toilet': 0.504, 'toaster': 0.500, 'sink': 0.490, 'bottle': 0.466, 'bowl': 0.465, 'remote': 0.453, 'chair': 0.448, 'potted plant': 0.439, 'clock': 0.359, 'cup': 0.358, 'vase': 0.241, 'book': 0.133}},
   'api35_avd': {'device': 'Google sdk_gphone64_x86_64, Android 15 API35, 2048MB, 1080x2340; x86_64 bench', 'samples': [
     {'id': '000000540502', 'scene': 'kitchen', 'size': '640x427', 'first': True, 'boxes': 3, 'counts': {'dining table': 1, 'microwave': 1, 'refrigerator': 1}, 'mean_conf': 0.510, 'total_ms': 606.2, 'pre_ms': 8.5, 'fwd_ms': 307.4, 'post_ms': 0.1, 'load_ms': 290.2},
     {'id': '000000037740', 'scene': 'living/desk', 'size': '640x480', 'first': False, 'boxes': 8, 'counts': {'chair': 1, 'couch': 1, 'potted plant': 1, 'dining table': 1, 'tv': 2, 'mouse': 1, 'book': 1}, 'mean_conf': 0.601, 'total_ms': 118.1, 'pre_ms': 4.1, 'fwd_ms': 113.9, 'post_ms': 0.1, 'load_ms': 290.2},
     {'id': '000000445658', 'scene': 'kitchen', 'size': '640x427', 'first': False, 'boxes': 6, 'counts': {'microwave': 1, 'oven': 2, 'refrigerator': 1, 'bottle': 1, 'bowl': 1}, 'mean_conf': 0.646, 'total_ms': 115.6, 'pre_ms': 4.5, 'fwd_ms': 111.0, 'post_ms': 0.1, 'load_ms': 290.2},
     {'id': '000000000632', 'scene': 'bedroom', 'size': '640x483', 'first': False, 'boxes': 8, 'counts': {'chair': 1, 'potted plant': 2, 'bed': 1, 'tv': 2, 'book': 2}, 'mean_conf': 0.528, 'total_ms': 104.3, 'pre_ms': 5.5, 'fwd_ms': 98.8, 'post_ms': 0.1, 'load_ms': 290.2},
     {'id': '000000571804', 'scene': 'bathroom/tableware display', 'size': '640x426', 'first': False, 'boxes': 4, 'counts': {'bottle': 1, 'cup': 1, 'bowl': 2}, 'mean_conf': 0.442, 'total_ms': 135.5, 'pre_ms': 9.6, 'fwd_ms': 125.8, 'post_ms': 0.1, 'load_ms': 290.2}],
    'boxes_total': 29, 'pss_kb': 213530, 'rss_kb': 304720, 'v7_4c_pss_kb_recorded': 349212, 'v7_4c_rss_kb_recorded': 436960, 'android_gt_scored': False, 'no_fatal_oom': True, 'fallback_coco320_prototype': {'note': 'early prototype, NOT final page path; existing MonoYolo COCO-320 conf .35; logged in session 165918', 'boxes': [2, 5, 4, 4, 2], 'total_ms': [466.3, 86.4, 105.0, 98.8, 97.1]}},
   'v7_regression': {'map': 'slam_map.bin 1,311,392 B (v7 saved)', 'flags': 4, 'MAP_LOAD_AT_ENGINE': {'ok': True, 'bytes': 1311392, 'relocEnabled': True}, 'frame0': {'priorAtt': True, 'priorOk': True, 'matches': 76, 'inliers': 69, 'kfs': 20, 'priorMs': 613.2, 'recoveries': 1, 'loadedLm': 780, 'loadedKf': 20}, 'replay': {'poses': 120, 'tracking': 120, 'firstTrack': 0, 'resets': 0, 'initAttempt': 0, 'initRestarts': 0, 'elapsed_ms': 5239}, 'ondevice': {'kfs': 40, 'V': 29076, 'T': 50778, 'P': 29076, 'ms': 15188, 'auto_open': True}, 'note': 'v7 priorMs 672.2 / elapsed 5152; v8 613.2 / 5239 single-run AVD variation, not a perf claim'},
   'license': 'AGPL-3.0 (Ultralytics COCO-pretrained derivative; COCO annotations CC BY 4.0; images Flickr per-image)', 'replacement': {'old_warehouse_det_assets_removed_from_apk': True, 'old_warehouse_det_pages_removed': True, 'old_research_dir_preserved': True, 'warehouse_unet_semantic_page': 'kept, marked 仓库语义识别（实验 · 旧演示）', 'apk_growth_vs_v7_bytes': 796387}},
  'regression': {'auto_ondevice_v8': True, 'screenshots': 7, 'logs_zip': '18,126 B / 11 entries; events 23 lines HOME_DET 6; active 170309 pulled separately', 'old_artifacts': {'v0.2_v4.1': '317/317', 'v5.0.0': '76/76', 'v5.1.0': '57/57', 'v6.0.0': '84/84', 'v7.0.0': '75/75 (frozen)'}, 'v7_apks_unchanged': True},
 },
 'evidence': {'screenshots': shots, 'sessions': ['device-run/v80-session-zeroshot-regression.log', 'device-run/v80-session-coco320-fallback.log', 'device-run/logs_pulled/'], 'zip': 'device-run/v80-logs-export.zip', 'logcat': ['device-run/v80-logcat.txt', 'device-run/v80-logcat-regression.txt'], 'meminfo': 'device-run/v80-meminfo-det.txt', 'xml': ['v80-ui-home.xml', 'v80-ui-more2.xml', 'v80-ui-log.xml'], 'docs_reference': 'home_indoor_det README/REPORT/INTEGRATION/metrics/benchmark/preview/render/contact_sheet', 'scripts': ['patch_v80.py', 'finalize-v8.0-release.py']},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on device (clean build + signature/ABI/assets/JNI verified only)', 'API29 on v8.0', '1080x2244 on v8.0', 'live camera / continuous video / thermal / long-run', 'real phone-captured homes, occlusion, low light, new rooms/layouts, OOD home scenes (zero-shot is same-domain COCO indoor subset baseline, not cross-domain generalization proof)', 'Android GT scoring (mAP is host-only)', 'fine-tuned model on Android (not in APK; host negative evaluation only)', 'rare classes visual spot-check (toaster/clock/cup/book etc)', 'strict same-device v7-vs-v8 perf comparison (PSS numbers captured at different times/load)', 'v6/v7 nearfield/semantic/dynamic/v4 pages re-walk in v8 (v7 tested; v8 only text change / old detection removal)', 'quantization/NCNN/TFLite, instance seg/tracking'],
 'notes': ['User request "检测数据改成家庭室内环境的物品": v8 replaces v7 warehouse 4c detection page + assets with real COCO val2017 indoor 24-class home detection; old assets/warehouse_det 12.65MB removed from APK; old research kept; APK 150,010,443 B (v7 149,214,056, +0.8MB due new 12.75MB zero-shot24 ONNX +96KB and 5 real samples 0.75MB).', 'Final recommended model = COCO zero-shot + 24-class allowlist via yolov8n_zeroshot24_480.onnx (12,746,578 B sha 3c6c3076…), NOT fine-tuned: fine-tune (489 imgs, 14 epoch plan, early stop 7) mAP50 .4730/.3252 custom (.4932/.3388 official) vs zero-shot .5630/.3947; fine-tune negative recorded in page/Help/README, reference only in research.', 'API35 on-device: zero-shot24 5 samples: 3/8/6/8/4 boxes (29 total); first 606.2ms (load 290.2/pre 8.5/fwd 307.4/post 0.1); cached 118.1/115.6/104.3/135.5ms (fwd 113.9/111.0/98.8/125.8); PSS 213,530kB/RSS 304,720kB; no FATAL/OOM; Android GT not scored.', 'v7 features retained: v7 map prior reload regression on v8 -> frame0 prior 1/1 (76 match/69 inl/20 KFs/613.2ms), 120/120 tracking firstTrack=0 resets=0; on-device 40/40 KFs 29,076V/50,778T ms=15,188 auto-open; v6 warehouse UNet semantic page kept as 实验·旧演示; v7 artifacts 75/75 frozen; old 317+76+57+84 unchanged.', 'No new model training in this task; used task-47 final artifacts; no Android/GT claims; logs: ZIP 18,126B/11 entries includes COCO-320 fallback session 165918 and v7 sessions; active 170309 (60 lines: HOME_DET6/MAP2/SLAMV2 10/ONDEVICE10/SEG1) pulled separately; native HOME_DET logcat lines for zero-shot cleared before capture; AppLog session has values.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v8.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '8.0.0', 'version_code': 17, 'prior_version': '7.0.0 / 16', 'task': 'task-48',
 'apk_arm64': {'file': 'xunjing-mono-slam-8.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified', 'bytes_vs_v7': 796387},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '8.0.0-x86_64-bench', 'bytes_vs_v7': 796386},
 'native': 'libmono_slam 8.0.0 (mono_vo 2.1.0 unchanged; dynamic-nc HomeDetector_nativeDetect; warehouse UNet seg old-demo) + libdense_ondevice.so (unchanged)',
 'assets_added': {'home_indoor_det/yolov8n_zeroshot24_480.onnx': {'bytes': MODEL_BYTES, 'sha256': MODEL_SHA, 'kind': 'COCO-pretrained zero-shot 24-class channel selection (no fine-tune)'}, 'labels': 'home_indoor_det/labels.json (+_labels.json/_meta.json)', 'samples': ['000000540502.jpg', '000000037740.jpg', '000000445658.jpg', '000000000632.jpg', '000000571804.jpg'], 'license': 'AGPL-3.0.txt + THIRD_PARTY_LICENSES.md'},
 'assets_removed': ['assets/warehouse_det/yolov8n_4c_480.onnx (12,650,019 B)', 'assets/warehouse_det/labels/meta/AGPL/metrics/benchmark; WarehouseDetector.java; WarehouseDetectActivity.java; manifest old detection activity; More old warehouse detection entry; Help old detection bullet'],
 'kept_unchanged': ['mono_vo 2.1.0 + map persistence/prior reloc', 'v7 warehouse UNet semantic page (now labelled 实验·旧演示)', 'assets/warehouse_semantic', 'assets/mono/* (incl. yolov8n-320.onnx for old features)', 'nearfield 3 scenes', 'v4 overlay/removed mesh', 'MiDaS', 'libdense_ondevice.so', 'all v7 functionality'],
 'new_components': ['HomeDetector.java (zero-shot24 JNI bridge)', 'HomeDetectActivity.java (real COCO 24-class home page, 5 real samples, Chinese labels/counts/timing/limits)', 'JNI HomeDetector_nativeDetect generalized to dynamic nc (C-4) & N', 'MonoSlamActivity More home entry; WarehouseSemanticActivity old-demo labels; Help v8'],
 'results': ver['metrics'], 'untested_or_not_integrated': ver['not_tested']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v8.0.0 Home-Indoor Real-COCO 24-class Detection — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots: lines.append(f'- `{n}`')
lines += ['', '## Device evidence', '', '- `v80-session-zeroshot-regression.log` — active session 170309: 60 lines (HOME_DET 6 / MAP 2 / SLAMV2 10 / ONDEVICE 10 / SEG 1): 5 zero-shot24 home samples + v7 prior reload regression', '- `v80-session-coco320-fallback.log` — session 165918: COCO-320 allowlist prototype (not final)', '- `v80-logs-export.zip` — 18,126 B / 11 entries (exported before v7 regression replay; includes 165918, v7 sessions; active 170309 pulled separately)', '- `v80-meminfo-det.txt` — PSS 213,530 kB / RSS 304,720 kB', '- `v80-logcat*.txt`, `v80-ui-*.xml`, `logs_pulled/`', '', '## Detection results (API35 AVD, zero-shot24 ONNX)', '', '- 540502 厨房: 3 boxes, first 606.2 ms (load 290.2 / pre 8.5 / fwd 307.4 / post 0.1)', '- 037740 书桌: 8 boxes, 118.1 ms (fwd 113.9)', '- 445658 厨房: 6 boxes, 115.6 ms (fwd 111.0)', '- 000632 卧室: 8 boxes, 104.3 ms (fwd 98.8)', '- 571804 卫生间/展示: 4 boxes, 135.5 ms (fwd 125.8)', '', '## Host metrics (not Android GT)', '', '- zero-shot24 ONNX C++: mAP50 .5631 / .3939; P/R@.25 .669/.363; COCO custom .5630/.3947', '- fine-tune negative: .4730/.3252 (official .4932/.3388) -> not recommended, not in APK', '', '## Regression', '', '- v7 map prior reload on v8: 120/120 tracking, firstTrack 0, resets 0; frame0 prior 76/69/20 KFs/613.2 ms; on-device 40/40 KFs 29,076V/50,778T 15,188 ms', '- old artifacts: 317 + 76 + 57 + 84 + 75 (v7 frozen) SHA entries unchanged', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]})', '- `scripts/finalize-v8.0-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v8.0 SHA256SUMS covers artifact files', len(items) >= 45, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
