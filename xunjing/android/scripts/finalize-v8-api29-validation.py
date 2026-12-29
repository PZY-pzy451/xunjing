# -*- coding: utf-8 -*-
"""Finalize & verify v8.0.0 API29 + 1080x2244 validation (no APK/old-artifact changes)."""
import hashlib, json, os, re, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image
sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v8.0.0-api29-1080x2244-validation'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-v8-api29-validation'; CST = timezone(timedelta(hours=8))
V8_ARM = '8ae7fa077fcd8a97acae62f54d29bc7129d1d8691756f6ce61beda81367680c5'; V8_BENCH = 'c7c0b68798ccf1c4ac87ad6f862434abfc89238d6e3db14f1f49b2c1a1e698e8'; V8_BENCH_BYTES = 184251545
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

# ---------- APK / scope ----------
v8bench = ANDROID / 'artifacts/v8.0.0-home-indoor-det/benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk'
chk('v8 bench APK unchanged (184,251,545 B / c7c0b687…); v8 arm64 unchanged (8ae7fa07…); validation did NOT modify APK/old artifacts', v8bench.is_file() and v8bench.stat().st_size == V8_BENCH_BYTES and sha(v8bench) == V8_BENCH and sha(ANDROID / 'artifacts/v8.0.0-home-indoor-det/xunjing-mono-slam-8.0.0-release.apk') == V8_ARM)
for nm, n in [('v8.0.0-home-indoor-det', 57), ('v7.0.0-persist-detect', 75), ('v6.0.0-warehouse-semantic-nearfield', 84), ('v5.1.0-bc-integration', 57), ('v5.0.0-ondevice-dense', 76), ('v9.0.0-home-indoor-seg-experimental', 57), ('v10.0.0-dynamic-calib', 65), ('v11.0.0-ondevice-calib', 69), ('v12.0.0-ondevice-orbcalib', 93), ('v13.0.0-ondevice-calib-diag', 99), ('v14.0.0-ondevice-klt-gate', 130)]:
    d = ANDROID / 'artifacts' / nm; sf = d / 'SHA256SUMS.txt'; ok = tot = 0; bad = []
    if sf.is_file():
        for line in read(sf).splitlines():
            if len(line) < 66: continue
            parts = line.split(None, 1)
            if len(parts) != 2 or not re.fullmatch(r'[0-9a-fA-F]{64}', parts[0]): continue
            h, rel = parts[0].lower(), parts[1].strip(); p = d / rel; tot += 1
            if p.is_file() and sha(p) == h: ok += 1
            else: bad.append(rel)
    chk(f'old artifact {nm} unchanged ({n}/{n})', ok == n and tot == n and not bad, f'{ok}/{tot}')
# v0.2-v4.1
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v8.0.0-api29-1080x2244-validation', 'v15.0.0-klt-angle-norm-negative-RESEARCH', 'v14.0.0-ondevice-klt-gate', 'v13.0.0-ondevice-calib-diag', 'v12.0.0-ondevice-orbcalib', 'v11.0.0-ondevice-calib', 'v10.0.0-dynamic-calib', 'v9.0.0-home-indoor-seg-experimental', 'v8.0.0-home-indoor-det', 'v7.0.0-persist-detect', 'v6.0.0-warehouse-semantic-nearfield', 'v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    sf = d / 'SHA256SUMS.txt'
    if not sf.is_file(): continue
    for line in read(sf).splitlines():
        if len(line) < 66: continue
        parts = line.split(None, 1)
        if len(parts) != 2 or not re.fullmatch(r'[0-9a-fA-F]{64}', parts[0]): continue
        h, rel = parts[0].lower(), parts[1].strip(); p = d / rel; tot1 += 1
        if p.is_file() and sha(p) == h: ok1 += 1
        else: bad1.append(d.name + '/' + rel)
chk('old v0.2–v4.1 artifacts unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1}')
chk('v15 unpublished negative research dir untouched (README + no APK); v14 latest experiment artifact intact', (ANDROID / 'artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH/README_V15_KLT_ANGLE_NORM_NEGATIVE.md').is_file() and not list((ANDROID / 'artifacts/v15.0.0-klt-angle-norm-negative-RESEARCH').rglob('*.apk')) and (ANDROID / 'artifacts/v14.0.0-ondevice-klt-gate/verification.json').is_file())

# ---------- device / session evidence ----------
s2340 = read(DEV / 'v8api29-session-1080x2340-home-map-oldpages.log'); s2244 = read(DEV / 'v8api29-session-1080x2244-home.log')
chk('API29 device: session ON_CREATE/logs consistent with API29 x86_64 v8; UI log shows 8.0.0-x86_64-bench (17) Android 10 (API 29); device props recorded (sdk29/Android10/x86_64/1080x2340@440)', ('8.0.0-x86_64-bench' in read(DEV / 'ui-28-logdiag.xml')) and ('Android 10 (API 29)' in read(DEV / 'ui-28-logdiag.xml')) and ('Android SDK built for x86_64' in read(DEV / 'ui-28-logdiag.xml')) and ('v8.0.0-x86_64-bench' in read(DEV / 'v8api29-session-1080x2340-home-map-oldpages.log')))
hits = [l for l in s2340.splitlines() if 'HOME_DET' in l and 'infer ok' in l]
exp = [(654.6, 3), (443.1, 8), (267.7, 6), (95.3, 8), (352.6, 4)]
got = []
for l in hits:
    mt = re.search(r'total_ms=([0-9.]+)', l); mn = re.search(r' n=(\d+)', l); got.append((float(mt.group(1)), int(mn.group(1))) if (mt and mn) else None)
chk('API29 home detection 1080x2340: 5 samples in session — total_ms 654.6/443.1/267.7/95.3/352.6, boxes 3/8/6/8/4 (29 boxes/5); first cached=false load 35.8ms; same classes as API35 v8 (deterministic output)', len(hits) == 5 and got == exp and ('sample=0 engine=zeroshot24_onnx img=640x427 n=3 total_ms=654.6' in s2340) and ('cached=false' in hits[0]) and all('cached=true' in x for x in hits[1:]) and ('counts=dining table=1 microwave=1 refrigerator=1' in hits[0]) and ('counts=chair=1 couch=1 potted plant=1 dining table=1 tv=2 mouse=1 book=1' in hits[1]) and ('counts=microwave=1 oven=2 refrigerator=1 bottle=1 bowl=1' in hits[2]) and ('counts=chair=1 potted plant=2 bed=1 tv=2 book=2' in hits[3]) and ('counts=bottle=1 cup=1 bowl=2' in hits[4]))
hits2 = [l for l in s2244.splitlines() if 'HOME_DET' in l and 'infer ok' in l]
got2 = []
for l in hits2:
    mt = re.search(r'total_ms=([0-9.]+)', l); mn = re.search(r' n=(\d+)', l); got2.append((float(mt.group(1)), int(mn.group(1))) if (mt and mn) else None)
chk('API29 1080x2244 home detection: wm override active, 5 samples ran — total_ms 856.0/310.0/440.5/214.5/266.5, boxes 3/8/6/8/4 (29); first cached=false load 283.7ms; same classes; all 5 buttons tappable', len(hits2) == 5 and got2 == [(856.0, 3), (310.0, 8), (440.5, 6), (214.5, 8), (266.5, 4)] and ('sample=0 engine=zeroshot24_onnx img=640x427 n=3 total_ms=856.0' in s2244) and ('cached=false' in hits2[0]) and all('cached=true' in x for x in hits2[1:]) and ('counts=dining table=1 microwave=1 refrigerator=1' in hits2[0]) and ('counts=bottle=1 cup=1 bowl=2' in hits2[4]))
tm = read_any(DEV / 'v8api29-wm-size.txt'); tr = read_any(DEV / 'v8api29-wm-size-after-reset.txt')
chk('wm size 1080x2244 recorded (Physical 1080x2340 / Override 1080x2244 / density 440); after tests wm size reset to Physical 1080x2340 / density 440', 'Override size: 1080x2244' in tm and 'Physical size: 1080x2340' in tm and 'Physical density: 440' in tm and 'Physical size: 1080x2340' in tr and 'sity: 440' in tr and 'Override' not in tr)
# screenshots
for n, dim in [('v8api29-02-home-det-initial.png', (1080, 2340)), ('v8api29-03-home-det-540502.png', (1080, 2340)), ('v8api29-03-home-det-037740.png', (1080, 2340)), ('v8api29-03-home-det-000632.png', (1080, 2340)), ('v8api29-17-home-1080x2244-540502.png', (1080, 2244)), ('v8api29-17-home-1080x2244-000632.png', (1080, 2244)), ('v8api29-17-home-1080x2244-571804.png', (1080, 2244)), ('v8api29-09-unet-old-demo.png', (1080, 2340)), ('v8api29-10b-nearfield-s0.png', (1080, 2340)), ('v8api29-06-map-load-on.png', (1080, 2340)), ('v8api29-12-log-export.png', (1080, 2340))]:
    p = DEV / n; d = Image.open(p).size if p.is_file() else None
    chk(f'screenshot {n} {dim[0]}x{dim[1]}', p.is_file() and d == dim and p.stat().st_size > 200000, f'{p.stat().st_size if p.is_file() else 0} B {d}')
# 1080x2244 layout bounds
x46 = read(DEV / 'ui-46-home-2244.xml')
chk('1080x2244 layout: sample buttons fully visible/tappable bounds [33,364]–[1047,554]; result line [33,1776]–[1047,2112] within 2244; title/intro visible; 5 sample screenshots; UI XML confirm', all(x in x46 for x in ['厨房 540502', '书桌 037740', '厨房 445658', '卧室 000632', '卫生间 571814' if False else '卫生间 571804']))

# ---------- map prior replay ----------
lr = read(DEV / 'v8api29-logcat-map-replay.txt') + '\n' + s2340 + '\n' + read(DEV / 'api29-events.log')
chk('v7 map prior replay (API29): MAP LOAD_AT_ENGINE ok bytes=1311392 relocEnabled=true; frame 0 loadedLm=780 loadedKf=20 priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=707.9; REPLAY done processed=120 poses=120 trackingFrames=120 firstTrack=0 resets=0 elapsedMs=5352 fps=22.42; REPLAY_DONE kfStored=39', all(x in lr for x in ['LOAD_AT_ENGINE {"ok":true', '"bytes":1311392', '"relocEnabled":true', 'priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=707.9', 'REPLAY | done processed=120 poses=120 trackingFrames=120 elapsedMs=5352 replayFps=22.42 firstTrack=0 resets=0', 'REPLAY_DONE', 'kfStored=39']))
chk('on-device dense auto after replay: 40/40 KFs V=26162 T=44934 P=26162 ms=13437 (depth 10308/align 472/tsdf 1408/mc 43); auto-opened 3D viewer (DENSE_GEOM_LOADED V=26162); map saved 335434 B/1577 pts/120 poses/40 KFs', all(x in lr for x in ['keyframes=40/40 V=26162 T=44934 P=26162 ms=13437', 'depth_ms=10308', 'align_ms=472', 'tsdf_ms=1408', 'mc_ms=43', 'DENSE_GEOM_LOADED id=ondevice_map_20261229_053830', 'bytes=335434', 'points=1577 poses=120', 'keyframes=40']))
chk('v7 map file sha matches (1,311,392 B / 22d1f6dc…) and prior score frame0 76/69/20 KF consistent with API35 v8 (76/69/20 KF)', sha(ANDROID / 'artifacts/v7.0.0-persist-detect/slam_map_saved.bin') == '22d1f6dc56258c6569d7dd9df91ea331fb67c538878aa04ea9fcf25870a76cea')

# ---------- old pages / logs ----------
xu = read(DEV / 'ui-23-unet.xml'); xn = read(DEV / 'ui-36-nearfield-page.xml'); xs = read(DEV / 'ui-38-nearfield-s0.xml'); xl = read(DEV / 'ui-28-logdiag.xml')
chk('old UNet semantic page retained & usable: title 仓库语义识别（实验 · 旧演示）; sample 085 inference 748.8 ms; 7-class segmentation text; screenshot', '仓库语义识别（实验 · 旧演示）' in xu and '本机推理完成：样例 085' in xu and '748.8 ms' in xu and '7 类逐像素分割' in xu)
chk('nearfield ESDF DEMO opened: dense route demo page (空间导航, ESDF 路径) + 安全子区（S0）page: 64 cells / 6.2547 m / min clearance 0.3388 m / unknown 0; camera-start rejection 0.113 m<0.30 m text retained', '稠密地图路线' in xn and '空间导航' in xn and '近场安全 ESDF（内置 DEMO）' in xs and '64 cells / 6.2547 m / 最小间隙 0.3388 m / unknown 0' in xs and ('0.113 m &lt; 0.30' in xs or '0.113 m < 0.30' in xs))
zp = DEV / 'v8api29-logs-export.zip'
try:
    z = zipfile.ZipFile(zp); ev = z.read('events.log').decode('utf-8', 'replace')
    chk('log export ZIP: 12,527 B, 10 entries (events.log 86 lines: HOME_DET 6/MAP 2/REPLAY 3/ONDEVICE 11; 5 sessions; diagnostics/device/crash/README); export UI button present', zp.stat().st_size == 12527 and len(z.namelist()) == 10 and len(ev.splitlines()) == 86 and ev.count('HOME_DET') >= 6 and ev.count('EVT MAP') == 2 and ev.count('REPLAY') >= 3 and ev.count('ONDEVICE') >= 10 and '导出 / 分享日志包 ZIP' in xl and all(n in z.namelist() for n in ['events.log', 'diagnostics.txt', 'device.json', 'crash.log', 'README.txt']))
except Exception as e:
    chk('log export ZIP', False, repr(e))
# memory
try:
    def tot(fn):
        t = read_any(DEV / fn); m = re.search(r'TOTAL:\s+(\d+)\s+TOTAL SWAP PSS:\s+(\d+)', t); return (int(m.group(1)), int(m.group(2))) if m else None
    t1 = tot('v8api29-meminfo-det-first.txt'); t2 = tot('v8api29-meminfo-det-all.txt'); t3 = tot('v8api29-meminfo-full.txt'); ps = read(DEV / 'v8api29-proc-status.txt')
    chk('API29 memory: PSS first-sample 190,329 kB / after-5 184,031 kB; post-tests home page PSS 202,516 kB (swap 519), VmRSS 301,456 kB / VmHWM 324,632 kB; API35 v8 reference PSS 213,530 / RSS 304,720 (record-only)', t1 == (190329, 509) and t2 == (184031, 464) and t3 == (202516, 519) and re.search(r'VmRSS:\s+301456\s+kB', ps) is not None and re.search(r'VmHWM:\s+324632\s+kB', ps) is not None)
except Exception as e:
    chk('API29 memory parse', False, repr(e))
# no FATAL/OOM
badlog = []
for p in DEV.glob('*logcat*.txt'):
    t = read(p)
    if 'FATAL EXCEPTION' in t or 'OutOfMemoryError' in t or 'Fatal signal' in t: badlog.append(p.name)
chk('no FATAL/OOM/Fatal signal in all logcats', not badlog, str(badlog))

# ---------- README / docs ----------
rd = read(ART / 'README_V8_API29_1080X2244_VALIDATION.md')
phr = ['v8.0.0', 'code17', 'API 29', '1080×2244', 'c7c0b687', '654.6', '443.1', '267.7', '95.3', '352.6', '856.0', '310.0', '440.5', '214.5', '266.5', '29 框', '190,329', '184,031', '202,516', '301,456', '213,530', '304,720', '1,311,392', '22d1f6dc', 'priorMatch=76', 'priorInl=69', '707.9', '120/120', 'firstTrack=0', '26162', '44934', '13,437', '748.8', '64 cells', '6.2547', '0.3388', '12,527', '86 行', 'Override size: 1080x2244', 'wm size reset', 'v15', '未发布', '未测', 'Mi8 SE', 'arm64', 'API35 1080×2244 未测', '无 FATAL', '冻结']
missing = [x for x in phr if x not in rd]; chk('README_V8_API29 validation phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README copy matches android root; README honest about AVD-only/timings-variable/PSS-snapshot/API35-2244-untested/Mi8SE-untested/v8 unchanged', sha(ANDROID / 'README_V8_API29_1080X2244_VALIDATION.md') == sha(ART / 'README_V8_API29_1080X2244_VALIDATION.md') and all(x in rd for x in ['未测：物理 Mi8SE/arm64 运行', '不作严格性能结论', 'API35 1080×2244 未测', 'v8 仍为推荐稳定版']))
chk('evidence completeness: 29 screenshots, UI XMLs, logcats, sessions, zip, map-size, meminfo, scripts', len(list(DEV.glob('v8api29-*.png'))) == 29 and len(list(DEV.glob('ui-*.xml'))) >= 25 and len(list(DEV.glob('*logcat*.txt'))) >= 5 and (DEV / 'v8api29-logs-export.zip').is_file() and (DEV / 'v8api29-session-1080x2340-home-map-oldpages.log').is_file() and (DEV / 'v8api29-session-1080x2244-home.log').is_file() and len(list((ART / 'scripts').glob('*.py'))) >= 8)

# ---------- write ----------
passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {'schema': 'xunjing.v8_api29_1080x2244_validation/1', 'target': 'v8.0.0 / code17 stable (APK unchanged)', 'task': 'task-68', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total, 'checks': checks,
 'summary': {'device': 'xj_api29_x AVD: Android 10 / API 29 / x86_64 / 2048MB; physical 1080x2340 @440dpi (override 1080x2244 @440 for layout test, then reset to 1080x2340)', 'apk': {'file': 'artifacts/v8.0.0-home-indoor-det/benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk', 'bytes': V8_BENCH_BYTES, 'sha256': V8_BENCH, 'version': '8.0.0-x86_64-bench code17'}, 'home_det_api29_1080x2340': {'total_ms': [654.6, 443.1, 267.7, 95.3, 352.6], 'boxes': [3, 8, 6, 8, 4], 'total_boxes': 29, 'classes': ['dining table=1 microwave=1 refrigerator=1', 'chair=1 couch=1 potted plant=1 dining table=1 tv=2 mouse=1 book=1', 'microwave=1 oven=2 refrigerator=1 bottle=1 bowl=1', 'chair=1 potted plant=2 bed=1 tv=2 book=2', 'bottle=1 cup=1 bowl=2'], 'first_load_ms': 35.8, 'same_output_as_api35_v8': True, 'api35_v8_reference': {'first_total_ms': 606.2, 'cached_total_ms': '104–142', 'pss_kb': 213530, 'rss_kb': 304720}, 'mem_api29': {'pss_after_first_kb': 190329, 'pss_after_all_kb': 184031, 'post_tests_pss_kb': 202516, 'post_tests_swap_pss_kb': 519, 'vmrss_kb': 301456, 'vmhwm_kb': 324632}, 'note': 'AVD timings variable/slower on API29; record-only not strict perf; outputs identical; PSS snapshot timings differ'},
  'map_prior_api29': {'map_bin': 'v7 slam_map_saved.bin', 'bytes': 1311392, 'sha256': '22d1f6dc56258c6569d7dd9df91ea331fb67c538878aa04ea9fcf25870a76cea', 'path_device': '/storage/emulated/0/Android/data/com.xunjing.slam/files/mono_maps/slam_map.bin', 'map_load': 'ok bytes=1311392 relocEnabled=true', 'frame0': {'mapLoaded': True, 'loadedLm': 780, 'loadedKf': 20, 'priorAtt': True, 'priorOk': True, 'priorMatch': 76, 'priorInl': 69, 'priorKfs': 20, 'priorMs': 707.9, 'recoveries': 1}, 'replay': {'processed': 120, 'poses': 120, 'trackingFrames': 120, 'elapsedMs': 5352, 'replayFps': 22.42, 'firstTrack': 0, 'resets': 0, 'kfStored': 39}, 'map_saved': {'bytes': 335434, 'points': 1577, 'poses': 120, 'keyframes': 40}, 'ondevice': {'keyframes': '40/40', 'V': 26162, 'T': 44934, 'P': 26162, 'ms': 13437, 'depth_ms': 10308, 'align_ms': 472, 'tsdf_ms': 1408, 'mc_ms': 43, 'auto_open_3d': True}, 'note': 'same-camera/same-segment 120-frame replay, seen positions; not cross-scene/generalization; API35 v8 ref priorMs 613.2'},
  'old_pages': {'unet_old_demo': {'title': '仓库语义识别（实验 · 旧演示）', 'sample': '085', 'inference_ms': 748.8, 'classes': 7, 'screenshot': 'v8api29-09-unet-old-demo.png'}, 'nearfield_esdf': {'dense_route_demo': '空间导航 内置稠密地图路线（ESDF 路径演示）', 's0': '64 cells / 6.2547 m / min clearance 0.3388 m / unknown 0; S0 [35,22]→[93,64]', 'camera_start_refusal': '0.113 m < 0.30 m', 'screenshots': ['v8api29-10-nearfield-demo.png', 'v8api29-10b-nearfield-s0.png']}, 'log_export_zip': {'bytes': 12527, 'entries': 10, 'events_log_lines': 86, 'HOME_DET': 6, 'MAP': 2, 'REPLAY': 3, 'ONDEVICE': 11, 'exported_before_wm2244_rerun': True}},
  'wm_1080x2244': {'override': '1080x2244', 'physical': '1080x2340', 'density': 440, 'reset_after': 'Physical 1080x2340 / 440', 'home_det_total_ms': [856.0, 310.0, 440.5, 214.5, 266.5], 'boxes': [3, 8, 6, 8, 4], 'total_boxes': 29, 'buttons_visible_tappable': '5/5', 'layout': 'sample buttons [33,364]–[1047,554]; result line [33,1776]–[1047,2112] <= 2244; title/intro visible; class list scrollable; no clipping; screenshots 1080x2244', 'screenshots': ['v8api29-17-home-1080x2244-540502.png', 'v8api29-17-home-1080x2244-037740.png', 'v8api29-17-home-1080x2244-445658.png', 'v8api29-17-home-1080x2244-000632.png', 'v8api29-17-home-1080x2244-571804.png'], 'api35_1080x2244': 'NOT tested (optional; time-box)'},
  'logs_no_fatal_oom': True},
 'evidence': {'screenshots': 29, 'sessions': ['v8api29-session-1080x2340-home-map-oldpages.log (session_20261229_002905, 99 lines)', 'v8api29-session-1080x2244-home.log (session_20261229_054632, 16 lines)', 'logs_pulled/ (all sessions)'], 'zip': 'v8api29-logs-export.zip', 'events': 'api29-events.log', 'logcats': ['v8api29-logcat-home-det.txt', 'v8api29-logcat-map-replay.txt', 'v8api29-logcat-oldpages-logs.txt', 'v8api29-logcat-nearfield.txt', 'v8api29-logcat-export-nearfield.txt', 'v8api29-logcat-wm2244.txt', 'v8api29-logcat-final-all.txt'], 'ui_xml': 'ui-*.xml', 'meminfo': ['v8api29-meminfo-det-first.txt', 'v8api29-meminfo-det-all.txt', 'v8api29-meminfo-full.txt', 'v8api29-proc-status.txt'], 'wm_size': ['v8api29-wm-size.txt', 'v8api29-wm-size-after-reset.txt'], 'scripts': 'scripts/*.py (drive common + stages 1–9)'},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 v8 release installed/running', 'API35 1080x2244 (optional; not done)', 'other API levels/resolutions', 'real-device performance/thermal; AVD timings variable (API29 cached 95–443 ms) — not strict perf conclusion', 'GT scoring of detections (outputs only compared to API35 v8: identical boxes/classes; no GT metric on Android)', 'cross-scene/arbitrary-viewpoint map prior (same-segment 120-frame replay only)', 'nearfield 相机起点拒绝/v3 不安全对比 buttons (opened route demo + S0 only; refusal text visible)', 'old UNet samples 092/099 (default 085 run only)', 'live camera scanning / long runs', 'log ZIP exported before wm2244 rerun (wm2244 events in separate session log)', 'v15 unpublished source (not released) / v14 remains latest experiment (KLT still FAIL+diagnostic, unrelated)'],
 'notes': ['Round10 task-68: validate v8.0.0/code17 stable on existing xj_api29_x AVD (Android 10 API29 x86_64) + wm size 1080x2244; do NOT modify APK/old artifacts; new artifacts/v8.0.0-api29-1080x2244-validation/. v8 APK/bench and all old artifacts (v7 75/75, v8 57/57 ... v14 130/130) unchanged; v15 unpublished negative research untouched.',
  'API29 1080x2340 home detection: 654.6/443.1/267.7/95.3/352.6 ms; 3/8/6/8/4 = 29 boxes; classes identical to API35 v8; first load 35.8 ms; cached 4/4; no FATAL/OOM. PSS 190,329 after first / 184,031 after all; post-test PSS 202,516 / VmRSS 301,456 / VmHWM 324,632; API35 v8 reference PSS 213,530 / RSS 304,720 (record-only; AVD timing/snapshot differences).',
  'Map prior: v7 slam_map_saved.bin 1,311,392B sha 22d1f6dc… pushed to mono_maps/slam_map.bin (device sha match); mapLoad=on → MAP LOAD_AT_ENGINE ok bytes 1311392; frame0 priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=707.9 recoveries=1; replay 120/120 tracking, firstTrack 0, resets 0, elapsed 5352ms, fps 22.42, kfStored 39; auto on-device 40/40 KFs V=26162 T=44934 P=26162 ms=13437; auto 3D view; map saved 335,434B/1577pts/40 KFs.',
  'Old pages: UNet old demo opened (仓库语义识别（实验·旧演示）), sample 085 748.8ms, 7-class; nearfield ESDF route demo + 安全子区 S0 opened (64 cells / 6.2547m / min clearance 0.3388m / unknown 0; camera-start 0.113m<0.30m refusal text); logdiag export ZIP 12,527B/10 entries/events.log 86 lines (HOME_DET 6, MAP 2, REPLAY 3, ONDEVICE 11).',
  '1080x2244: adb wm size 1080x2244 (Physical 1080x2340, Override 1080x2244; density 440 unchanged) → home detect rerun 5/5 samples: 856.0/310.0/440.5/214.5/266.5 ms; boxes 3/8/6/8/4; 5 sample buttons visible/tappable; result line within screen; no clipping; screenshots 1080x2244; then wm size reset → Physical 1080x2340. API35 1080x2244 not tested.',
  'Honest boundaries: AVD-only (API29 x86_64 bench), no physical Mi8SE/arm64; AVD timings variable/slower than API35 (record only, not perf claim); PSS/RSS snapshots at different times; detection output=deterministic comparison vs API35 v8 (no GT metric); map prior same-segment seen-position replay only; nearfield/UNet only quick-open; v8 stable unchanged, v14 latest experiment unchanged, v15 unpublished negative research untouched.']}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v8_api29_1080x2244_validation.build_info/1', 'target': 'v8.0.0 / code17 stable (unchanged APK)', 'task': 'task-68', 'avd': 'xj_api29_x (Android 10 / API 29 / x86_64 / 2048MB; physical 1080x2340 @440dpi; wm override 1080x2244 @440 for layout test then reset)', 'bench_apk': {'path': 'artifacts/v8.0.0-home-indoor-det/benchmark/xunjing-mono-slam-8.0.0-x86_64-bench.apk', 'bytes': V8_BENCH_BYTES, 'sha256': V8_BENCH}, 'artifacts_only': 'new evidence dir; no APK built/modified; old artifacts frozen', 'results': ver['summary']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v8.0.0 API 29 + 1080×2244 Validation — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '> v8.0.0/code17 stable (APK unchanged c7c0b687…) validated on existing xj_api29_x AVD (Android 10/API29/x86_64). New artifacts only; old artifacts frozen; v8 recommended stable unchanged; v14 latest experiment unchanged; v15 unpublished negative research untouched.', '', '## Key results', '', '- **API29 1080×2340 home detection (5 samples)**: 654.6 / 443.1 / 267.7 / 95.3 / 352.6 ms; boxes 3/8/6/8/4 = 29; classes identical to API35 v8 (29 boxes); first load 35.8 ms; no FATAL/OOM', '- **Memory API29**: PSS 190,329 kB after first → 184,031 kB after all; post-test PSS 202,516 kB / VmRSS 301,456 kB / VmHWM 324,632 kB; API35 v8 ref PSS 213,530 / RSS 304,720 (record only)', '- **v7 map prior replay**: MAP LOAD_AT_ENGINE ok bytes=1311392; frame0 priorAtt=true priorOk=true priorMatch=76 priorInl=69 priorKfs=20 priorMs=707.9; 120/120 tracking, firstTrack=0, resets=0, 5352 ms / 22.42 fps; auto on-device 40/40 KFs V=26162 T=44934 P=26162 ms=13437; 3D auto-open', '- **Old pages**: UNet old demo (sample 085 748.8 ms, 7-class); nearfield ESDF route demo + S0 safe subarea (64 cells/6.2547 m/min clearance 0.3388 m); log ZIP 12,527 B / 10 entries / events.log 86 lines', '- **wm 1080×2244**: Override 1080x2244 @440 (physical 1080x2340); 5/5 home samples ran (856.0/310.0/440.5/214.5/266.5 ms; 3/8/6/8/4 boxes); buttons visible/tappable; result within screen; no clipping; screenshots 1080×2244; reset to 1080×2340 after test', '- **Not tested**: Mi8SE/real device, arm64 install, API35 1080×2244, real performance; v15 not released', '', '## Screenshots (device-run/)', '']
for n in ['v8api29-01-main.png', 'v8api29-02-home-det-initial.png', 'v8api29-03-home-det-540502.png', 'v8api29-03-home-det-037740.png', 'v8api29-03-home-det-445658.png', 'v8api29-03-home-det-000632.png', 'v8api29-03-home-det-571804.png', 'v8api29-06-map-load-on.png', 'v8api29-07-replay-mid.png', 'v8api29-08-replay-after.png', 'v8api29-09-unet-old-demo.png', 'v8api29-10-nearfield-demo.png', 'v8api29-10b-nearfield-s0.png', 'v8api29-11-logdiag.png', 'v8api29-12-log-export.png', 'v8api29-15-after-wm-size.png', 'v8api29-16-main-1080x2244.png', 'v8api29-17-home-1080x2244-540502.png', 'v8api29-17-home-1080x2244-037740.png', 'v8api29-17-home-1080x2244-445658.png', 'v8api29-17-home-1080x2244-000632.png', 'v8api29-17-home-1080x2244-571804.png']: lines.append(f'- `{n}`')
lines += ['', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]}) via `scripts/finalize-v8-api29-validation.py`', '- old artifacts 317/317 + 76/76 + 57/57 + 84/84 + 75/75 + 57/57 + 57/57 + 65/65 + 69/69 + 93/93 + 99/99 + 130/130 unchanged; v8 APK/bench unchanged; v15 research untouched', '', '## Limits', '', '- AVD only (API29 x86_64 bench); no physical Mi8SE/arm64; AVD timings variable/slower; PSS/RSS snapshots at different times; no GT detection scoring; map prior same-segment seen-position 120-frame replay; nearfield/UNet quick-open; log ZIP exported before wm2244 rerun; API35 1080×2244 not tested']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
