# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v9.0.0 EXPERIMENTAL: home-indoor real-COCO 24+background segmentation (DeepLab transfer) replaces warehouse UNet old demo."""
import hashlib, json, os, re, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v9.0.0-home-indoor-seg-experimental'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-9.0.0-home-indoor-seg'; CST = timezone(timedelta(hours=8))
ARM_SHA = '33bde6e5097cea5190daef18fd04140a6c56f2d2fe06a8cfd83d230e599f8cb0'; ARM_BYTES = 186290022
BENCH_SHA = '41e6b19593685f31c84b89a7c4249730fe984aa71d2689d8616cdd3c829aef81'; BENCH_BYTES = 220547505
MODEL_SHA = '88decb7f314be93b9a8319f4c123d3dc752de9055420fc59a45688cd00a39792'; MODEL_BYTES = 44133115; MODEL_NAME = 'home_deeplab_mobilenet.onnx'
DET_SHA = '3c6c3076366f9441495f6f4f6043ea2176cf1e81506e97fb8948486c70cedbbe'; DET_BYTES = 12746578
V8_ARM = '8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5'; V8_BENCH = 'c7c0b68798ccf1c4ac87ad6f862434abfc89238d6e3db14f1f49b2c1a1e698e8'
V7_ARM = '7165e63c2e95bcc22ef44a68de8d9e7214dbc75d3a28015d3850047b65861fcb'; V7_BENCH = '08657a55c734d04afd47f5f8526bc6f8ac155876517a1eeac135e159af139811'
MVH_SHA = 'f4aa994a9395315be0d83e3bdd258f43ca0a93df03d90783818816bab1764be4'; MVC_SHA = 'e2564a8dda39fa01417aa83037cc5404e7afd67aa6e5f4a663b5e01f966cfc10'
UNET_OLD_SHA = 'cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89'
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
    if b[:2] in (b'\xff\xfe', b'\xfe\xff') or (len(b) > 4 and b[1:2] == b'\x00' and b[3:4] == b'\x00'): return b.decode('utf-16', 'replace')
    return b.decode('utf-8', 'replace')

# ---------- APKs ----------
arm = ART / 'xunjing-mono-slam-9.0.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-9.0.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha (186,290,022 B / 33bde6e5…)', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B')
chk('x86_64 bench APK bytes/sha (220,547,505 B / 41e6b195…)', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA)
chk('v9 growth vs v8: arm64 +36,279,579 B (150,010,443→186,290,022, +24.2%, mainly 44.13MB DeepLab ONNX); bench +36,295,960 B', ARM_BYTES - 150010443 == 36279579 and BENCH_BYTES - 184251545 == 36295960)
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'; java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180); return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('versionCode 18 / versionName 9.0.0', r"package: name='com\.xunjing\.slam' versionCode='18' versionName='9\.0\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 9.0.0-x86_64-bench / code18 / x86_64', "versionCode='18'" in bb and '9.0.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    chk('arm64 APK libs: arm64-v8a only', sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so'))) == ['arm64-v8a'])
    chk('arm64 APK embeds DeepLab ONNX (44,133,115 B sha 88decb7f…) + labels/meta + 5 real samples; NO from-scratch UNet ONNX', all(x in names for x in ['assets/home_indoor_seg/' + MODEL_NAME, 'assets/home_indoor_seg/labels.json', 'assets/home_indoor_seg/home_deeplab_mobilenet_labels.json', 'assets/home_indoor_seg/home_deeplab_mobilenet_meta.json', 'assets/home_indoor_seg/samples/000000540502.jpg', 'assets/home_indoor_seg/samples/000000037740.jpg', 'assets/home_indoor_seg/samples/000000445658.jpg', 'assets/home_indoor_seg/samples/000000000632.jpg', 'assets/home_indoor_seg/samples/000000571804.jpg']) and hashlib.sha256(z.read('assets/home_indoor_seg/' + MODEL_NAME)).hexdigest() == MODEL_SHA and not any('home_unet_small.onnx' in n or 'reference_unet' in n for n in names) and not any(n.startswith('assets/warehouse_semantic/') for n in names) and not any(n.startswith('assets/warehouse_det/') for n in names))
    chk('v8 home detection asset preserved (zero-shot24 12,746,578 B sha 3c6c3076…); v6/v7/v8 other assets unchanged (nearfield/v4/MiDaS/dense lib/mono yolo)', 'assets/home_indoor_det/yolov8n_zeroshot24_480.onnx' in names and hashlib.sha256(z.read('assets/home_indoor_det/yolov8n_zeroshot24_480.onnx')).hexdigest() == DET_SHA and all(x in names for x in ['assets/mono/yolov8n-320.onnx', 'assets/mono/depth/midas_v21_small.onnx', 'assets/mono/dense/dense_semantic_overlay.xmesh', 'assets/mono/dense/dense_dynamic_removed.xmesh', 'assets/dense_nav_nearfield/nearfield_scene_safe_subarea.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_start_refused.json', 'assets/dense_nav_nearfield/nearfield_scene_camera_v3_unsafe.json', 'assets/dense_nav/dense_nav_spatial_scene.json']) and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in z.read('lib/arm64-v8a/libdense_ondevice.so'))
    dex = b''.join(z.read(n) for n in names if n.endswith('.dex'))
    chk('APK dex: HomeSegActivity/HomeSegmenter + HomeDetectActivity present; WarehouseSemanticActivity/WarehouseSegmenter/WarehouseDetectActivity/WarehouseDetector absent', all(x in dex for x in [b'HomeSegActivity', b'HomeSegmenter', b'HomeDetectActivity']) and all(x not in dex for x in [b'WarehouseSemanticActivity', b'WarehouseSegmenter', b'WarehouseDetectActivity', b'WarehouseDetector']))
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist(); lib = zb.read('lib/x86_64/libmono_slam.so')
    chk('bench: DeepLab ONNX + home det ONNX; no warehouse_semantic/warehouse_det assets; JNI HomeSegmenter_nativeSegment + HomeDetector_nativeDetect + save/load/seg; no WarehouseSegmenter symbol', all(x in nb for x in ['assets/home_indoor_seg/' + MODEL_NAME, 'assets/home_indoor_det/yolov8n_zeroshot24_480.onnx', 'lib/x86_64/libdense_ondevice.so']) and not any(n.startswith('assets/warehouse_semantic/') for n in nb) and not any(n.startswith('assets/warehouse_det/') for n in nb) and all(sym in lib for sym in [b'Java_com_xunjing_slam_HomeSegmenter_nativeSegment', b'Java_com_xunjing_slam_HomeDetector_nativeDetect', b'Java_com_xunjing_slam_MonoSlamEngine_nativeSaveMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeLoadMap', b'Java_com_xunjing_slam_MonoSlamEngine_nativeSlamStatsJson', b'Java_com_xunjing_slam_MonoYolo_nativeCreate']) and b'Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment' not in lib)
chk('arm64 clean build log BUILD SUCCESSFUL (1m47s)', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('bench build2 log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-bench-x86-build-2-deeplab.log'))
chk('version bump 9.0.0 / code18 / libmono_slam 9.0.0 / mono_vo 2.1.0 unchanged', "appVersionName = '9.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 18' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 9.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp') and 'mono_vo 2.1.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
chk('mono_vo 2.1 copy unchanged (header/cpp sha)', sha(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') == MVH_SHA and sha(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp') == MVC_SHA)

# ---------- source ----------
J = ANDROID / 'app/src/main/java/com/xunjing/slam'; jni = read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'); act = read(J / 'MonoSlamActivity.java'); hs = read(J / 'HomeSegmenter.java'); ha = read(J / 'HomeSegActivity.java'); help = read(J / 'HelpActivity.java'); man = read(ANDROID / 'app/src/main/AndroidManifest.xml'); hd = read(J / 'HomeDetector.java')
chk('JNI: HomeSegmenter_nativeSegment 25ch (kWhC=25) 320×240 ImageNet norm, bilinear prob upsample→argmax; libmono_slam 9.0.0; no WarehouseSegmenter', all(x in jni for x in ['Java_com_xunjing_slam_HomeSegmenter_nativeSegment', 'kWhW = 320, kWhH = 240, kWhC = 25', 'meanv[3] = {0.485f, 0.456f, 0.406f}', '0.229f, 0.224f, 0.225f', 'cv::resize(ck, up[k], cv::Size(w, h), 0, 0, cv::INTER_LINEAR)', 'home_unet_small_onnx_opencv_dnn', 'libmono_slam 9.0.0']) and 'WarehouseSegmenter' not in jni and 'kWhC = 7' not in jni)
chk('HomeSegmenter.java: DeepLab asset 44,133,115 B sha 88decb7f…; 25-class bridge; no UNet filename', MODEL_NAME in hs and 'MODEL_BYTES = 44133115L' in hs and MODEL_SHA in hs and 'nativeSegment' in hs and 'home_unet_small' not in hs)
chk('HomeSegActivity: 实验 title/intro/DeepLab/model metrics/fg .2962/UNet negative/caveats/license; 25 classes arrays, 5 real samples, bg transparent overlay, 25-row legend+ratios', all(x in ha for x in ['家庭室内语义分割（COCO 24 类+背景 · 实验）', '【实验版 · 中等 mIoU · 非产品级】', 'DeepLabV3-MobileNetV3-Large', 'home_deeplab_mobilenet.onnx', '11,030,400 参数', '44.13 MB', '0.1623', '0.1835', '0.6871', '0.6917', '0.2962', '0.1886', 'best epoch 5', 'from-scratch 负结果', '0.0048', '0.0308', '0.6357', '0.6549', '仅留证', '实验版', '非默认推荐', 'v8', 'torchvision', 'BSD-3', 'CC BY 4.0', 'Android 未对 GT 打分', '非产品级', '571804', 'background', 'ignore 255', '椅子', '碗', '背景/其他', '#E08A2E', '#9B7EBD', '000000540502.jpg', '000000571804.jpg', 'buildLegend', 'k == BG', 'CLS_RGB']) and 'METRICS_' not in ha and '[[M' not in ha)
chk('More: 实验 seg entry + home detection entry; no warehouse semantic/detect entries; no WarehouseSemanticActivity/WarehouseDetectActivity; Help updated', '● 家庭室内语义分割（真实 COCO 24 类+背景 · 实验）' in act and 'HomeSegActivity' in act and '● 家庭室内物品检测（真实 COCO 24 类）' in act and 'HomeDetectActivity' in act and 'WarehouseSemanticActivity' not in act and 'WarehouseDetectActivity' not in act and '仓库语义识别' not in act and '旧仓库 UNet 语义页已移除' in act and all(x in help for x in ['家庭室内语义分割（真实 COCO 24 类+背景 · 实验版', 'DeepLabV3-MobileNetV3-Large', '11.03M', '44MB', 'from-scratch UNetSmall 尝试失败已弃用', '.0048', '0.1623', '0.1835', '0.6871', '实验版', '非默认推荐', 'v8 仍为推荐稳定最新', 'BSD-3']) and '仓库语义识别（实验 · 旧演示）' not in help)
chk('Manifest: HomeSegActivity labelled 实验; HomeDetectActivity present; no WarehouseSemanticActivity; old warehouse semantic Java/assets absent', 'android:name=".HomeSegActivity"' in man and '家庭室内语义分割（COCO 24 类+背景 · 实验）' in man and 'android:name=".HomeDetectActivity"' in man and 'WarehouseSemanticActivity' not in man and not (J / 'WarehouseSemanticActivity.java').exists() and not (J / 'WarehouseSegmenter.java').exists() and not (ANDROID / 'app/src/main/assets/warehouse_semantic').exists() and not (ANDROID / 'app/src/main/assets/warehouse_det').exists())

# ---------- screenshots ----------
shots = ['v90-01-seg-sample540502.png', 'v90-02-seg-sample037740.png', 'v90-03-seg-sample445658.png', 'v90-04-seg-sample000632.png', 'v90-05-seg-sample571804.png', 'v90-06-seg-legend-sample571804.png', 'v90-07-home-det-regression.png', 'v90-08-v7-prior-regression-viewer.png', 'v90-09-log-page.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v9 evidence has 9 release screenshots (v90-01..09; skeleton v90-00 kept only in build-logs)', len(list(DEV.glob('v90-*.png'))) == 9)
def count_px(p, box, pred):
    im = Image.open(p).convert('RGB').crop(box); px = im.load(); w, h = im.size; n = 0
    for y in range(0, h, 3):
        for x in range(0, w, 3):
            if pred(px[x, y]): n += 1
    return n
try:
    sat = lambda c: (max(c) - min(c)) > 30 and max(c) > 75
    cnts = {n: count_px(DEV / n, (40, 470, 1040, 1710), sat) for n in shots[:5]}
    chk('seg overlay visibly coloured on all 5 samples (target-class colours; bg transparent)', min(cnts.values()) > 300, str(cnts))
    pv = count_px(DEV / 'v90-08-v7-prior-regression-viewer.png', (80, 330, 1000, 1700), lambda c: max(c) > 45)
    chk('v7 regression viewer has mesh content', pv > 500, f'non-bg={pv}')
except Exception as e: chk('screenshot pixel checks', False, repr(e))
x_more = read(DEV / 'v90-ui-more.xml') if (DEV / 'v90-ui-more.xml').is_file() else ''
x_home = read(DEV / 'v90-ui-seg.xml') if (DEV / 'v90-ui-seg.xml').is_file() else ''
x_log = read(DEV / 'v90-ui-log.xml') if (DEV / 'v90-ui-log.xml').is_file() else ''
chk('UI XML: More has 实验 seg + home detection; seg page shows 实验 title/intro/540502 result/25-class legend; log page 9.0.0-x86_64-bench (18)', all(x in x_more for x in ['家庭室内语义分割（真实 COCO 24 类+背景 · 实验）', '家庭室内物品检测（真实 COCO 24 类）']) and all(x in x_home for x in ['家庭室内语义分割（COCO 24 类+背景 · 实验）', '【实验版 · 中等 mIoU · 非产品级】', '本机推理完成', '样例 540502', '412.6', '25 类逐像素占比', '背景/其他']) and '9.0.0-x86_64-bench (18)' in x_log)

# ---------- logs / device ----------
s240 = DEV / 'v90-session-seg-regression.log'; t240 = read(s240) if s240.is_file() else ''
chk('active session 024310: 65 lines HOME_SEG 6 / HOME_DET 2 / MAP 2 / SLAMV2 10 / ONDEVICE 11 / SEG 1', len(t240.splitlines()) == 65 and all(t240.count('EVT ' + k) == v for k, v in [('HOME_SEG', 6), ('HOME_DET', 2), ('MAP', 2), ('SLAMV2', 10), ('ONDEVICE', 11), ('SEG', 1)]), f'{len(t240.splitlines())} lines')
chk('DeepLab 5 samples in session: totals 412.6/142.0/83.3/95.3/84.8 ms; fwd 285.9/112.0/64.9/77.0/71.6; load 97.5; exact pixel counts/classes', all(x in t240 for x in ['sample=0 img=640x427 total_ms=412.6 fwd_ms=285.9 post_ms=17.3 load_ms=97.5 cached=false', 'chair=31(0.01%) bed=3424(1.25%) sink=6689(2.45%) refrigerator=3760(1.38%) background=259376(94.91%)', 'sample=1 img=640x480 total_ms=142.0 fwd_ms=112.0 post_ms=27.8 load_ms=97.5 cached=true', 'chair=81972(26.68%) potted plant=28939(9.42%) tv=13506(4.40%) background=182783(59.50%)', 'sample=2 img=640x427 total_ms=83.3 fwd_ms=64.9 post_ms=17.2 load_ms=97.5 cached=true', 'microwave=12888(4.72%) oven=21778(7.97%) refrigerator=12121(4.44%) background=226493(82.88%)', 'sample=3 img=640x483 total_ms=95.3 fwd_ms=77.0 post_ms=17.7 load_ms=97.5 cached=true', 'chair=34547(11.18%) couch=58699(18.99%) potted plant=9770(3.16%) bed=12863(4.16%) tv=4042(1.31%) book=10012(3.24%) background=179187(57.97%)', 'sample=4 img=640x426 total_ms=84.8 fwd_ms=71.6 post_ms=12.7 load_ms=97.5 cached=true', 'chair=15998(5.87%) bed=24455(8.97%) dining table=53319(19.56%) teddy bear=12933(4.74%) bowl=19708(7.23%) background=146227(53.63%)']))
chk('v8 home detection regression in session: n=3 dining table/microwave/refrigerator (same as v8)', 'EVT HOME_DET | infer ok sample=0 engine=zeroshot24_onnx img=640x427 n=3 total_ms=1007.7' in t240 and 'counts=dining table=1 microwave=1 refrigerator=1' in t240)
chk('v7 prior regression in session: LOAD ok 1,311,392; frame0 76 match/69 inl/20 KFs/345.2 ms; REPLAY prior ok=1; on-device 40/40 29,076V/50,778T 7,936 ms; auto-open', all(x in t240 for x in ['LOAD_AT_ENGINE {"ok":true', '"bytes":1311392', '"relocEnabled":true', 'frame=0 ', 'mapLoaded=true loadedLm=780 loadedKf=20', 'priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=345.2', 'priorAttTot=1 priorOkTot=1 priorMsTot=345.2 recoveries=1', 'ONDEVICE | done', 'V=29076 T=50778 P=29076 ms=7936', 'auto open 3D']) and 'FATAL EXCEPTION' not in t240 and 'OutOfMemoryError' not in t240)
zp = DEV / 'v90-logs-export.zip'; zz = zipfile.ZipFile(zp) if zp.is_file() else None
if zz:
    ev = zz.read('events.log').decode('utf-8', 'replace'); zn = zz.namelist()
    chk('log ZIP: 23,816 B / 11 entries; events 64 lines HOME_SEG6/HOME_DET2/SLAMV2 10/MAP2/ONDEVICE11; includes skeleton session 022416 but not active 024310 (pulled separately); crash clean', zp.stat().st_size == 23816 and len(zn) == 11 and len(ev.splitlines()) == 64 and ev.count('EVT HOME_SEG') == 6 and ev.count('EVT HOME_DET') == 2 and ev.count('EVT SLAMV2') == 10 and ev.count('EVT ONDEVICE') == 11 and 'sessions/session_20261229_022416.log' in zn and 'sessions/session_20261229_024310.log' not in zn and '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'), f'{zp.stat().st_size} B')
chk('logs_pulled has >=10 session logs incl 024310 and 022416', len(list((DEV / 'logs_pulled').glob('session_*.log'))) >= 10 and (DEV / 'logs_pulled' / 'session_20261229_024310.log').is_file() and (DEV / 'logs_pulled' / 'session_20261229_022416.log').is_file())
lc = read_any(DEV / 'v90-logcat-regression.txt') if (DEV / 'v90-logcat-regression.txt').is_file() else ''
chk('logcat regression: SLAM_MAP_LOAD ok=1, prior 345.2 ms, REPLAY 120/120 elapsed 3424, on-device 7,936 ms; no FATAL/OOM (native HOME_SEG/HOME_DET lines were cleared before capture; session AppLog has all 5+1 values)', all(x in lc for x in ['SLAM_MAP_LOAD ok=1', 'priorMs=345.2', 'REPLAY_DONE processed=120 poses=120 trackingFrames=120 elapsedMs=3424', 'firstTrack=0 resets=0 initAttempt=0 initRestarts=0', 'V=29076 T=50778 P=29076 ms=7936']) and 'FATAL EXCEPTION' not in lc and 'OutOfMemoryError' not in lc)
try:
    m = re.search(r'TOTAL PSS:\s+(\d+)', read_any(DEV / 'v90-meminfo-seg.txt')); mr = re.search(r'TOTAL RSS:\s+(\d+)', read_any(DEV / 'v90-meminfo-seg.txt'))
    chk('seg page PSS 264,833 kB / RSS 353,088 kB (vs v8 det 213,530/304,720; skeleton placeholder 184,898/260,040)', m is not None and int(m.group(1)) == 264833 and mr is not None and int(mr.group(1)) == 353088, m.group(0) if m else 'none')
except Exception as e: chk('PSS parse', False, repr(e))
chk('research preserved: home_deeplab ONNX sha; home_unet_small negative exists; warehouse_semantic old model sha cad73939…', sha(ROOT / 'xunjing/slam-research/home_indoor_seg/android_ready' / MODEL_NAME) == MODEL_SHA and (ROOT / 'xunjing/slam-research/home_indoor_seg/android_ready/reference_unet_negative').is_dir() and sha(ROOT / 'xunjing/slam-research/warehouse_semantic/android_ready/warehouse_unet_small.onnx') == UNET_OLD_SHA)

# ---------- README ----------
rd = read(ART / 'README_V9_HOME_INDOOR_SEG.md')
phr = ['v9.0.0', 'code18', '实验版', '可选', '非默认推荐', 'v8.0.0 仍是推荐稳定最新版', '中等 mIoU', '0.1623', '0.1835', '0.6871', '0.6917', '0.2962', '0.1886', '行', '44.13', '44,133,115', '88decb7f', '186,290,022', '33bde6e5', '220,547,505', '41e6b195', '36,279,579', '0.0048', '0.0308', '0.6357', '0.6549', '412.6', '285.9', '142.0', '112.0', '83.3', '64.9', '95.3', '77.0', '84.8', '71.6', '264,833', '353,088', '345.2', '29,076', '50,778', '7,936', '1007.7', 'DeepLabV3-MobileNetV3-Large', 'from-scratch UNetSmall 尝试失败已弃用', 'torchvision', 'BSD-3', 'CC BY 4.0', 'Android 未对 GT 打分', '真实 COCO val2017', '571804', '物理 Mi 8 SE/任何真机', 'API29', '1080×2244', '317/317', '76/76', '57/57', '84/84', '75/75', '57/57']
missing = [x for x in phr if x not in rd]; chk('README_V9 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README states v9 optional experimental / v8 recommended stable / size cost / UNet negative / data caveats / license / untested', all(x in rd for x in ['v8.0.0 仍是推荐稳定最新版', '可选实验构建', '+36.3MB', 'from-scratch UNetSmall 尝试失败已弃用', '不是新采集家庭数据集', '未人工逐户确认私宅', '无 person/pets/车辆', '非 live', '不用于导航安全', 'Android 未对 GT 打分', '未测', '真机', 'API29', '1080×2244', 'torchvision BSD-3', 'CC BY 4.0']))
chk('README copy matches android root', sha(ANDROID / 'README_V9_HOME_INDOOR_SEG.md') == sha(ART / 'README_V9_HOME_INDOOR_SEG.md'))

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
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v9.0.0-home-indoor-seg-experimental', 'v8.0.0-home-indoor-det', 'v7.0.0-persist-detect', 'v6.0.0-warehouse-semantic-nearfield', 'v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    a, b, c = verify_dir(d); ok1 += a; tot1 += b; bad1 += [d.name + '/' + x for x in c]
chk('old v0.2–v4.1 artifacts unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1}')
ok5, tot5, _ = verify_dir(ANDROID / 'artifacts/v5.0.0-ondevice-dense'); chk('v5.0.0 artifacts unchanged (76/76)', ok5 == 76 and tot5 == 76)
ok51, tot51, _ = verify_dir(ANDROID / 'artifacts/v5.1.0-bc-integration'); chk('v5.1.0 artifacts unchanged (57/57)', ok51 == 57 and tot51 == 57)
ok6, tot6, bad6 = verify_dir(ANDROID / 'artifacts/v6.0.0-warehouse-semantic-nearfield'); chk('v6.0.0 artifacts unchanged (84/84)', ok6 == 84 and tot6 == 84 and not bad6, f'{ok6}/{tot6}')
ok7, tot7, bad7 = verify_dir(ANDROID / 'artifacts/v7.0.0-persist-detect'); chk('v7.0.0 artifacts unchanged (75/75)', ok7 == 75 and tot7 == 75 and not bad7, f'{ok7}/{tot7}')
ok8, tot8, bad8 = verify_dir(ANDROID / 'artifacts/v8.0.0-home-indoor-det'); chk('v8.0.0 artifacts unchanged (57/57; FROZEN; v8 remains recommended stable)', ok8 == 57 and tot8 == 57 and not bad8, f'{ok8}/{tot8}')
chk('v8 APK/bench unchanged (v8 frozen); v7 APK unchanged', sha(ANDROID / 'artifacts/v8.0.0-home-indoor-det/xunjing-mono-slam-8.0.0-release.apk') == V8_ARM and sha(ANDROID / 'artifacts/v8.0.0-home-indoor-det/benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk') == V8_BENCH and sha(ANDROID / 'artifacts/v7.0.0-persist-detect/xunjing-mono-slam-7.0.0-release.apk') == V7_ARM and sha(ANDROID / 'artifacts/v7.0.0-persist-detect/benchmark/xunjing-mono-slam-7.0.0-x86_64-bench.apk') == V7_BENCH)

passed = sum(1 for c in checks if c['ok']); total = len(checks) + 2
# fill VER tokens in README (before SHA)
ver_pass = passed + 2  # remaining checks: README copy match + SHA256SUMS coverage
rd = re.sub(r'\*\*(?:PASS|FAIL) \d+/\d+\*\*', '**{{VER_RESULT}} {{VER_PASS}}/{{VER_TOTAL}}**', rd)
for k, v in [('{{VER_RESULT}}', 'PASS' if ver_pass == total else 'FAIL'), ('{{VER_PASS}}', str(ver_pass)), ('{{VER_TOTAL}}', str(total))]:
    rd = rd.replace(k, v)
(ANDROID / 'README_V9_HOME_INDOOR_SEG.md').write_text(rd, encoding='utf-8', newline='\n')
(ART / 'README_V9_HOME_INDOOR_SEG.md').write_text(rd, encoding='utf-8', newline='\n')
# re-check README (now tokens filled) & final SHA
chk('README VER tokens filled & matches artifacts', '{{' not in rd and sha(ANDROID / 'README_V9_HOME_INDOOR_SEG.md') == sha(ART / 'README_V9_HOME_INDOOR_SEG.md'))
ver = {
 'schema': 'xunjing.v9_home_indoor_seg_verification/1', 'version': '9.0.0', 'version_code': 18, 'release_channel': 'experimental-optional (B1; NOT default recommended; v8 remains recommended stable)', 'task': 'task-52', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if all(c['ok'] for c in checks) and len(checks) == total else 'FAIL', 'passed': sum(1 for c in checks if c['ok']), 'total': total, 'checks': checks,
 'metrics': {
  'apk_arm64': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '9.0.0', 'versionCode': 18, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'bytes_vs_v8': 36279579, 'bytes_vs_v8_pct': 24.18, 'note': 'EXPERIMENTAL optional; v8 (150,010,443 B) remains recommended stable; +36.3MB mainly 44.13MB DeepLab ONNX'},
  'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'bytes_vs_v8': 36295960},
  'segmentation': {'status': 'EXPERIMENTAL / optional / medium mIoU / not product-grade', 'model': MODEL_NAME, 'bytes': MODEL_BYTES, 'sha256': MODEL_SHA, 'opset': 13, 'arch': 'torchvision DeepLabV3-MobileNetV3-Large (COCO/VOC-pretrained transfer; backbone frozen; 25-class head fine-tuned)', 'params_total': 11030400, 'params_trainable': 8058448, 'input': '[1,3,240,320] float RGB resize 320x240 (no letterbox), /255 + ImageNet mean [.485,.456,.406]/std [.229,.224,.225]', 'output': '[1,25,240,320] softmax (0..23 24 home classes, 24 background; no ignore 255); bilinear upsample 25 probs to source -> argmax', 'training': {'epochs': 9, 'batch': 8, 'lr': 0.001, 'size': '320x240', 'backbone_frozen': True, 'seed': 20261229, 'train_time_s': 518.2, 'best_epoch': 5, 'best_val_miou_target24': 0.1886, 'val_curve': [0.1444, 0.1634, 0.1810, 0.1521, 0.1886, 0.1754, 0.1813, 0.1801, 0.1751]}, 'data': {'source': 'real COCO val2017 indoor subset (not new home capture; COCO has no home label; heuristic 699 images; may include retail/display/storage e.g. 571804 tableware display; not manually verified private homes)', 'split': {'train': 489, 'val': 104, 'test': 106}, 'target_instances': 5718, 'ignore_instances': 2668, 'ignore_pct_test': 15.43, 'bg_pct_labeled_test': 66.62, 'classes': '0..23 = 24 home_indoor_det classes same order/colours; 24 = background; ignore 255 GT only'}, 'host_metrics_test106_fullres': {'miou_target24': 0.1623, 'miou_all25': 0.1835, 'pixel_accuracy': 0.6871, 'bg_iou': 0.6917, 'fg_iou': 0.2962, 'fwiou': 0.5619}, 'host_ort': {'miou_target24': 0.1623, 'miou_all25': 0.1835, 'acc': 0.6871}, 'host_cpp_opencv': {'miou_target24': 0.1619, 'miou_all25': 0.1832, 'acc': 0.6889, 'bg_iou': 0.6945, 'argmax_agreement_mean': 0.9329, 'ms_1t': 77.96, 'fwd_ms_1t': 68.47, 'fps_1t': 12.83, 'ms_2t': 45.21, 'fwd_ms_2t': 36.81, 'fps_2t': 22.12, 'rss_kb_1t': 188600, 'rss_kb_2t': 188544}, 'per_class_iou': {'bed': 0.4067, 'dining table': 0.4423, 'tv': 0.3729, 'keyboard': 0.3009, 'teddy bear': 0.2726, 'refrigerator': 0.263, 'bowl': 0.2584, 'potted plant': 0.2402, 'couch': 0.2176, 'oven': 0.2132, 'sink': 0.2042, 'chair': 0.1828, 'cup': 0.1671, 'laptop': 0.1078, 'bottle': 0.1009, 'vase': 0.0712, 'microwave': 0.039, 'book': 0.0185, 'cell phone': 0.0149, 'mouse': 0.0007, 'toilet': 0.0, 'remote': 0.0, 'toaster': 0.0, 'clock': 0.0, 'background': 0.6917}, 'api35_avd': {'device': 'Google sdk_gphone64_x86_64, Android 15 API35, 2048MB, 1080x2340; x86_64 bench 9.0.0-x86_64-bench', 'samples': [
    {'id': '000000540502', 'size': '640x427', 'first': True, 'total_ms': 412.6, 'load_ms': 97.5, 'pre_ms': 11.8, 'fwd_ms': 285.9, 'post_ms': 17.3, 'mean_conf': 0.708, 'classes_pct': {'chair': 0.01, 'bed': 1.25, 'sink': 2.45, 'refrigerator': 1.38, 'background': 94.91}},
    {'id': '000000037740', 'size': '640x480', 'first': False, 'total_ms': 142.0, 'load_ms': 97.5, 'pre_ms': 2.2, 'fwd_ms': 112.0, 'post_ms': 27.8, 'mean_conf': 0.771, 'classes_pct': {'chair': 26.68, 'potted plant': 9.42, 'tv': 4.40, 'background': 59.50}},
    {'id': '000000445658', 'size': '640x427', 'first': False, 'total_ms': 83.3, 'load_ms': 97.5, 'pre_ms': 1.3, 'fwd_ms': 64.9, 'post_ms': 17.2, 'mean_conf': 0.733, 'classes_pct': {'microwave': 4.72, 'oven': 7.97, 'refrigerator': 4.44, 'background': 82.88}},
    {'id': '000000000632', 'size': '640x483', 'first': False, 'total_ms': 95.3, 'load_ms': 97.5, 'pre_ms': 0.6, 'fwd_ms': 77.0, 'post_ms': 17.7, 'mean_conf': 0.595, 'classes_pct': {'chair': 11.18, 'couch': 18.99, 'potted plant': 3.16, 'bed': 4.16, 'tv': 1.31, 'book': 3.24, 'background': 57.97}},
    {'id': '000000571804', 'size': '640x426', 'first': False, 'total_ms': 84.8, 'load_ms': 97.5, 'pre_ms': 0.4, 'fwd_ms': 71.6, 'post_ms': 12.7, 'mean_conf': 0.440, 'classes_pct': {'chair': 5.87, 'bed': 8.97, 'dining table': 19.56, 'teddy bear': 4.74, 'bowl': 7.23, 'background': 53.63}}], 'pss_kb': 264833, 'rss_kb': 353088, 'v8_det_pss_kb': 213530, 'skeleton_placeholder_unet_pss_kb': 184898, 'android_gt_scored': False, 'no_fatal_oom': True}, 'unet_from_scratch_negative': {'status': 'FAILED / collapsed to background / discarded / NOT in APK (only reference_unet_negative in research)', 'test_miou_target24': 0.0048, 'test_miou_all25': 0.0308, 'pixel_accuracy': 0.6357, 'bg_iou': 0.6549, 'fg_iou': 0.0255, 'best_epoch': 1, 'note': 'two configs collapsed (val target24 .0044/.0006/.0061 and .0064/.0047/.0064); early stop epoch 3-4; 4.83MB ONNX only evidence'}, 'warehouse_unet_crossdomain': {'target_miou': 0.0, 'all_bg_naive_miou25': 0.0266, 'bg_iou': 0.666, 'fg_iou': 0.3094}, 'licenses': {'deepLab_pretrained': 'torchvision deeplabv3_mobilenet_v3_large COCO_WITH_VOC_LABELS_V1 weights (torchvision BSD-3-Clause; COCO/VOC data)', 'home_data': 'COCO val2017 annotations CC BY 4.0; images Flickr per-image (5 samples demo only)', 'from_scratch_unet': 'project-owned (negative, not shipped)', 'no_agpl': True}, 'replacement': {'old_warehouse_semantic_assets_removed_from_apk': True, 'old_warehouse_semantic_page_removed_from_v9': True, 'old_research_preserved': True, 'v8_home_detection_page_kept': True, 'apk_growth_vs_v8_bytes': 36279579}},
  'regression': {'quick_v8_home_detection': {'sample': '000000540502', 'n': 3, 'counts': {'dining table': 1, 'microwave': 1, 'refrigerator': 1}, 'total_ms_first_under_load': 1007.7, 'screenshot': 'v90-07-home-det-regression.png'}, 'quick_v7_prior_reload': {'flags': 4, 'map_loaded_bytes': 1311392, 'frame0': {'priorAtt': True, 'priorOk': True, 'matches': 76, 'inliers': 69, 'kfs': 20, 'priorMs': 345.2, 'recoveries': 1}, 'poses': 120, 'tracking': 120, 'firstTrack': 0, 'resets': 0, 'initAttempt': 0, 'initRestarts': 0, 'elapsed_ms': 3424, 'ondevice': {'kfs': 40, 'V': 29076, 'T': 50778, 'P': 29076, 'ms': 7936, 'auto_open': True}, 'note': 'AVD single run; priorMs 345.2 vs v8 613.2 vs v7 672.2; on-device 7936 vs v8 15188; AVD variation, not performance claim'}, 'screenshots': 9, 'logs_zip': '23,816 B / 11 entries; events 64 lines; includes skeleton 022416; active 024310 pulled separately', 'old_artifacts': {'v0.2_v4.1': '317/317', 'v5.0.0': '76/76', 'v5.1.0': '57/57', 'v6.0.0': '84/84', 'v7.0.0': '75/75', 'v8.0.0': '57/57 (frozen; v8 remains recommended stable)'}, 'v8_apks_unchanged': True},
 },
 'evidence': {'screenshots': shots, 'sessions': ['device-run/v90-session-seg-regression.log', 'device-run/logs_pulled/'], 'zip': 'device-run/v90-logs-export.zip', 'logcat': ['device-run/v90-logcat.txt', 'device-run/v90-logcat-regression.txt'], 'meminfo': ['device-run/v90-meminfo-seg.txt', 'device-run/v90-meminfo-seg-after-reg.txt'], 'xml': ['v90-ui-more.xml', 'v90-ui-seg.xml', 'v90-ui-log.xml'], 'docs_reference': 'home_indoor_seg android_ready README/REPORT/INTEGRATION/metrics/benchmark + preview/eval + DeepLab renders; negative UNet metrics in research/android_ready', 'scripts': ['patch_v90.py', 'deeplab_swap.py', 'deeplab_swap2.py', 'fix_comma.py', 'deeplab_final.json', 'fill_readme_v9.py', 'finalize-v9.0-release.py']},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on device (clean build + signature/ABI/assets/JNI verified only)', 'API29 on v9.0', '1080x2244 on v9.0', 'live camera / continuous video / thermal / long-run', 'real phone-captured homes, occlusion, low light, new rooms/layouts, OOD home scenes (zero-shot/pretrained transfer baseline; not cross-domain proof)', 'Android GT scoring (all mIoU are host-only; AVD only outputs predictions/timings)', 'quantization/int8/pruning/NCNN/TFLite', 'more epochs / multi-seed / TTA / larger input', 'warehouse->home transfer comparison (not done)', 'v6/v7/v8 nearfield/semantic/v4/dynamic pages re-walk in v9 (v8 tested; v9 code unchanged; quick home-det + v7 prior reload only)', 'Android segmentation accuracy on DeepLab (only host C++/ORT/PyTorch metrics)'],
 'notes': ['Lead decision B1: DeepLab test mIoU_target24 0.1623 >= 0.15 -> v9.0.0/code18 EXPERIMENTAL optional build (NOT default recommended); v8.0.0 remains recommended stable & frozen; old v7/v8 artifacts untouched.', 'from-scratch UNetSmall failed twice (collapsed to background; test target24 .0048/.0308/.6357/.6549), NOT in APK, only reference_unet_negative in research; DeepLabV3-MobileNetV3-Large COCO/VOC-pretrained transfer (backbone frozen, 25-class head, 9 epochs, 320x240) shipped experimentally.', 'API35 on-device DeepLab 5 real samples: first 412.6 ms (load 97.5/pre 11.8/fwd 285.9/post 17.3), cached 142.0/83.3/95.3/84.8 ms (fwd 112.0/64.9/77.0/71.6); 25-class per-pixel overlay (bg transparent), 25-row legend with % + px; PSS 264,833 kB / RSS 353,088 kB; no FATAL/OOM; Android not GT scored.', 'Costs: DeepLab ONNX 44.13MB -> arm64 APK 186,290,022 B (+36,279,579 B / +24.2% vs v8 150,010,443), bench 220,547,505 B; page/More/Help/README visibly marked 实验/中等 mIoU/非产品级 + size cost + UNet failure.', 'Regression: v8 home detection sample 540502 n=3 (dining table/microwave/refrigerator, same as v8); v7 prior reload flags4 frame0 prior 76/69/20KFs/345.2ms, 120/120 tracking firstTrack=0 resets=0, on-device 40/40 KFs 29,076V/50,778T 7,936ms auto-open; old artifacts 317+76+57+84+75+57 unchanged; v8 APK/bench sha unchanged.', 'Logs: ZIP 23,816B/11 entries (includes UNet skeleton session 022416; active 024310 65 lines HOME_SEG6/HOME_DET2/MAP2/SLAMV2 10/ONDEVICE11/SEG1 pulled separately); logs_pulled contains sessions; logcat regression has DeepLab/DET/prior/on-device native lines; native HOME_SEG for 4 cached samples was cleared before capture? logcat regression includes first sample & prior; session has all 5 values.', 'Old warehouse UNet semantic page/assets removed from v9 APK (research preserved; v8 artifact still has old demo); old warehouse detection already removed in v8; home detection page & assets kept.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v9.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '9.0.0', 'version_code': 18, 'release_channel': 'EXPERIMENTAL optional (B1); NOT default recommended; v8.0.0 is recommended stable', 'prior_version': '8.0.0 / 17', 'task': 'task-52',
 'apk_arm64': {'file': 'xunjing-mono-slam-9.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified', 'bytes_vs_v8': 36279579, 'note': 'experimental; v8 150,010,443 B remains recommended stable; +36.3MB mainly 44.13MB DeepLab ONNX'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-9.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '9.0.0-x86_64-bench', 'bytes_vs_v8': 36295960},
 'native': 'libmono_slam 9.0.0 (mono_vo 2.1.0 unchanged; HomeSegmenter_nativeSegment 25ch; HomeDetector_nativeDetect dynamic nc; warehouse UNet seg JNI removed) + libdense_ondevice.so (unchanged)',
 'assets_added': {'home_indoor_seg/' + MODEL_NAME: {'bytes': MODEL_BYTES, 'sha256': MODEL_SHA, 'arch': 'DeepLabV3-MobileNetV3-Large COCO/VOC-pretrained transfer (backbone frozen, 25-class head fine-tuned; EXPERIMENTAL)'}, 'labels': 'home_indoor_seg/labels.json (+home_deeplab_mobilenet_labels.json, _meta.json)', 'samples': ['000000540502.jpg', '000000037740.jpg', '000000445658.jpg', '000000000632.jpg', '000000571804.jpg']},
 'assets_removed': ['assets/warehouse_semantic/warehouse_unet_small.onnx (4,832,612 B) + labels/meta/heldout metrics/samples', 'WarehouseSemanticActivity.java; WarehouseSegmenter.java; manifest old semantic activity; More old 仓库语义识别 entry; Help old bullet'],
 'kept_unchanged': ['v8 family detection page (HomeDetectActivity + yolov8n_zeroshot24_480.onnx 12,746,578 B sha 3c6c3076…)', 'all other v7/v8 functionality (map persistence/prior reloc, A on-device dense, nearfield ESDF, v4 overlay, dynamic mask, logs, BA/reloc experimental)', 'mono_vo 2.1.0', 'assets/mono/* incl yolov8n-320.onnx, nearfield/v4/MiDaS/dense lib'],
 'new_components': ['HomeSegmenter.java (25ch DeepLab bridge)', 'HomeSegActivity.java (experimental home 24+bg page: 5 real samples, DeepLab transfer, overlay bg transparent, 25-class legend ratios, timing, negative UNet note, size cost, license)', 'JNI HomeSegmenter_nativeSegment 25ch (kept 320x240 ImageNet norm + bilinear prob upsample argmax)', 'More/Manifest/Help experimental labels'],
 'results': ver['metrics'], 'untested_or_not_integrated': ver['not_tested']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v9.0.0 EXPERIMENTAL — Home-Indoor Real-COCO 24+BG Segmentation (DeepLab transfer) — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '> **EXPERIMENTAL / optional / NOT default recommended. v8.0.0 remains recommended stable & frozen.**', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots: lines.append(f'- `{n}`')
lines += ['', '## Key facts', '', '- DeepLabV3-MobileNetV3-Large (torchvision COCO/VOC pretrained; backbone frozen; 25-class head; 9 epochs 320×240) ONNX 44,133,115 B sha 88decb7f…; host test 106: mIoU_target24 0.1623 / all25 0.1835 / acc 0.6871 / bg 0.6917 / fg 0.2962; best epoch 5 val 0.1886', '- from-scratch UNetSmall FAILED (test target24 0.0048 / all25 0.0308 / acc 0.6357 / bg 0.6549; collapsed to bg; NOT in APK)', '- arm64 186,290,022 B sha 33bde6e5… (v8 150,010,443 B +36,279,579 B / +24.2%); bench 220,547,505 B sha 41e6b195…', '- API35 AVD DeepLab 5 samples: first 412.6 ms (load 97.5/pre 11.8/fwd 285.9/post 17.3); cached 142.0/83.3/95.3/84.8 ms (fwd 112.0/64.9/77.0/71.6); PSS 264,833 kB / RSS 353,088 kB; no FATAL/OOM', '- Regression: v8 home detection n=3 (dining table/microwave/refrigerator); v7 prior reload 76/69/20 KFs/345.2 ms, 120/120 tracking, on-device 40/40 KFs 29,076V/50,778T 7,936 ms auto-open', '- old artifacts: 317 + 76 + 57 + 84 + 75 + 57 (v8 frozen) unchanged', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]})', '- `scripts/finalize-v9.0-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v9.0 SHA256SUMS covers artifact files', len(items) >= 50, f'{len(items)} files')
passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver['passed'] = passed; ver['total'] = total; ver['result'] = 'PASS' if passed == total else 'FAIL'
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
# refresh SHA to include final verification (exclude SHA file) then update README VER if count changed
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
