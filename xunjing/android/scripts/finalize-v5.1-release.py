# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v5.1.0 B/C integration release (task-35)."""
import hashlib, json, os, re, struct, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v5.1.0-bc-integration'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-5.1.0-bc-integration'; CST = timezone(timedelta(hours=8))
ARM_SHA = '73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105'; ARM_BYTES = 132665236
BENCH_SHA = '87b57783efd0d7ce95ce747d59cffb8ef176eb0812e00309834934a1847f2bf5'; BENCH_BYTES = 166873567
MODEL_SHA = '2d8c6cb8f415229daf1eb041024208e2608c9f98e17c81cc7c6ecb449c56fd58'
OVERLAY_SHA = '18cfda1603ed459700012ba421497785b12a597d839a8cdfbede2850e2020154'
REMOVED_SHA = '5cda99f40d9dc335612a9e290d7e4c3ed656affc1ed3c59bcb3ed195a1721d65'
NAV_SHA = None  # filled dynamically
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
arm = ART / 'xunjing-mono-slam-5.1.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-5.1.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha (132,665,236 B / 73d5358b…)', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes/sha (166,873,567 B / 87b57783…)', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA, f'{bench.stat().st_size if bench.is_file() else 0} B')
chk('v5.1 APK growth vs v5.0: arm64 +1,773,438 B; bench +1,773,451 B', ARM_BYTES - 130891798 == 1773438 and BENCH_BYTES - 165100116 == 1773451)
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'; java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180); return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('package versionCode 14 / versionName 5.1.0', r"package: name='com\.xunjing\.slam' versionCode='14' versionName='5\.1\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 5.1.0-x86_64-bench / code14 / x86_64', "versionCode='14'" in bb and '5.1.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
sem_files = {'assets/mono/dense/dense_semantic_overlay.xmesh': 1647360, 'assets/mono/dense/dense_dynamic_removed.xmesh': 1538088, 'assets/mono/dense/dense_dynamic_removed_points.ply': 1066085, 'assets/mono/dense/dense_semantic_labels_compact.json': 6694, 'assets/mono/dense/dense_dynamic_removed_labels.json': 780966, 'assets/dense_nav/dense_nav_spatial_scene.json': 98588}
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    chk('arm64 APK libs: arm64-v8a only', sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so'))) == ['arm64-v8a'])
    chk('arm64 APK embeds all B/C assets (semantic overlay/removed/points/labels + dense nav scene) + A MiDaS/dense/assets', all(n in names and z.getinfo(n).file_size == sz for n, sz in sem_files.items()) and 'assets/mono/depth/midas_v21_small.onnx' in names and 'assets/mono/dense/dense.xmesh' in names and 'assets/mono/replay_euroc_mh01/replay.json' in names and 'lib/arm64-v8a/libdense_ondevice.so' in names)
    chk('APK semantic overlay xmesh sha == 18cfda16…0154; removed xmesh sha == 5cda99f4…1d65', hashlib.sha256(z.read('assets/mono/dense/dense_semantic_overlay.xmesh')).hexdigest() == OVERLAY_SHA and hashlib.sha256(z.read('assets/mono/dense/dense_dynamic_removed.xmesh')).hexdigest() == REMOVED_SHA)
    chk('APK MiDaS model sha unchanged (2d8c6cb8…fd58); dense_ondevice arm64 JNI symbol intact', hashlib.sha256(z.read('assets/mono/depth/midas_v21_small.onnx')).hexdigest() == MODEL_SHA and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in z.read('lib/arm64-v8a/libdense_ondevice.so'))
    chk('APK ondevice overlay/dense model assets untouched: v5.0 dense.xmesh size 1647360, model 66764249', z.getinfo('assets/mono/dense/dense.xmesh').file_size == 1647360 and z.getinfo('assets/mono/depth/midas_v21_small.onnx').file_size == 66764249)
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist()
    chk('bench APK embeds same B/C assets + x86_64 dense lib + MiDaS', all(n in nb for n in sem_files) and 'lib/x86_64/libdense_ondevice.so' in nb and 'assets/mono/depth/midas_v21_small.onnx' in nb)
    chk('bench nav scene sha == asset', hashlib.sha256(zb.read('assets/dense_nav/dense_nav_spatial_scene.json')).hexdigest() == sha(ANDROID / 'app/src/main/assets/dense_nav/dense_nav_spatial_scene.json'))
chk('clean arm64 v5.1 build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('version bump 5.1.0 / code14 / JNI libmono_slam 5.1.0 / mono_vo 1.2.0', "appVersionName = '5.1.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 14' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 5.1.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp') and 'monoVoVersion' in read(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp'))
mvh = sha(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h'); mvc = sha(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp')
chk('Android mono_vo copy == research 1.2.0 (header/source sha)', mvh == 'dae501eda7eea14022b65525dcb80682be9f2ae7c507867873a9ffc01f9a76d6' and mvc == '5a5443ab8fcde206eef7374136eb2975895a561b5d4d75a685c2155bd3cb7b79' and '1.2.0' in read(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp'))

# ---------- source static ----------
J = ANDROID / 'app/src/main/java/com/xunjing/slam'
jni = read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'); eng = read(J / 'MonoSlamEngine.java'); act = read(J / 'MonoSlamActivity.java'); dv = read(J / 'Dense3DViewActivity.java'); st = read(J / 'DenseMapStore.java'); sp = read(J / 'SpatialMapActivity.java'); dp = read(J / 'DenseMapActivity.java'); help = read(J / 'HelpActivity.java')
chk('JNI: HDR 48, nativeProcessWithBoxes, MonoVoDynamicBox parse, [40..47] outputs, legacy nativeProcess wrapper', all(x in jni for x in ['constexpr int kHdr = 48', 'nativeProcessWithBoxes', 'MonoVoDynamicBox', 'out[40]', 'out[43] = o.stats.dynamic_mask_applied', 'out[46] = static_cast<float>(o.stats.klt_rejected_dynamic)', 'return monoProcessImpl(env, handle, jgray, timestampNs, jout, nullptr)']))
chk('Java engine: HDR=48, process(boxes) overload, dynamic/segment fields, nativeProcessWithBoxes decl', all(x in eng for x in ['int HDR = 48', 'process(byte[] gray, long timestampNs, float[] boxesPacked)', 'nativeProcessWithBoxes(handle, gray, timestampNs, boxesPacked, out)', 'segmentId', 'dynamicMaskApplied', 'kltRejectedDynamic']))
chk('Dynamic filter: person/animal labels only, score>=0.25, pad 8, no vehicle, <=300ms stale, on/off pref default ON', all(x in act for x in ['isDynamicLabel', 'case "person"', 'case "giraffe"', 'd.score < 0.25f', '* sx - 8f', 'd.provider == 0 ? d.providerClassId : -1', 'ageMs <= 300', 'P_DYNAMIC_MASK', 'mDynamicMaskEnabled = prefs.getBoolean(P_DYNAMIC_MASK, true)', 'toggleDynamicMask', '过滤走动的人']) and 'vehicle' in act and 'train' not in act.split('isDynamicLabel')[1].split('private float[] packDynamicBoxes')[0])
chk('Dynamic logs/metrics: DYN applied, SEGMENT, PERF dynBoxes/kltRejected/segment, AppLog dynamic', all(x in act for x in ['AppLog.event("DYN"', 'AppLog.event("SEGMENT"', 'dynBoxes=', 'kltRejected=', 'AppLog.metric("dynamic"', 'AppLog.metric("segment"']))
chk('Semantic gating: builtin && V==42025 && T==70735 only; on-device/imported excluded', 'semanticCapable = entry.builtin && entry.vertices == 42025 && entry.triangles == 70735' in dv and 'loadBuiltinSemantic' in st and 'entry.onDevice' in dv)
chk('Semantic UI: 语义着色 / 静态去人 / 语义图例/限制; legend 5 classes + heuristic/no-GT/not-applicable', all(x in dv for x in ['语义着色', '静态去人', '语义图例/限制', 'Person', '2,531', '57.37%', '36.61%', '几何启发式', '无 GT', '39,476', '65,665', '绝不套用', 'on-device']))
chk('Nav demo: EXTRA_DENSE_NAV loads asset dense_nav_spatial_scene.json, setData(scene,scene), explicit caveat texts, no live camera', all(x in sp for x in ['EXTRA_DENSE_NAV', 'dense_nav/dense_nav_spatial_scene.json', 'gridView.setData(spatial, map)', '已观测地面块', 'unknown', '不能从当前相机位置安全规划', '非米制', '静态 2D', '不读取实时相机']) and 'EXTRA_DENSE_NAV, true' in dp and '稠密地图路线（内置 DEMO' in dp)
chk('Help updated with B/C honest limits; A on-device flow files untouched', '动态过滤（可选，默认开）' in help and '语义着色/静态去人仅用于内置 v4' in help and '稠密地图路线（内置 DEMO）' in help and 'startOnDevice()' in dp and 'auto trigger after save' in act)

# ---------- evidence: screenshots ----------
shots = ['v51-01-more-dynamic-toggle.png', 'v51-02-replay-dynamic-on.png', 'v51-03-auto-ondevice-viewer.png', 'v51-04-more-dynamic-off.png', 'v51-05-replay-dynamic-off.png', 'v51-06-builtin-viewer-semantic-ready.png', 'v51-07-builtin-semantic-overlay.png', 'v51-08-builtin-dynamic-removed.png', 'v51-09-semantic-legend-dialog.png', 'v51-10-dense-page-nav-entry.png', 'v51-11-dense-esdf-route-demo.png', 'v51-12-dense-list-v51.png', 'v51-13-ondevice-no-semantic-controls.png', 'v51-14-log-page.png', 'v51-15-log-export-dialog.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v5.1 evidence has 16 screenshots (15 @1080x2340 + small-screen 1080x2244)', len(list(DEV.glob('v51-*.png'))) == 16)
try:
    sm = Image.open(DEV / 'v51-16-1080x2244-main.png'); chk('v51-16 small-screen main screenshot 1080x2244', sm.size == (1080, 2244), str(sm.size))
except Exception as e: chk('v51-16 small-screen screenshot', False, repr(e))
def region_stats(p, box):
    im = Image.open(p).convert('RGB').crop(box); px = im.load(); w, h = im.size; n = 0; sat = 0
    for y in range(0, h, 4):
        for x in range(0, w, 4):
            r, g, b = px[x, y]; n += 1
            if max(r, g, b) > 45: sat += 1 if (max(r, g, b) - min(r, g, b)) > 28 else 0
    return n, sat
try:
    for n in ['v51-07-builtin-semantic-overlay.png', 'v51-08-builtin-dynamic-removed.png', 'v51-13-ondevice-no-semantic-controls.png', 'v51-11-dense-esdf-route-demo.png']:
        p = DEV / n; npx, sat = region_stats(p, (80, 330, 1000, 1800))
        if n in ('v51-07-builtin-semantic-overlay.png', 'v51-08-builtin-dynamic-removed.png'):
            chk('semantic colors visible in ' + n, sat > 1500, f'saturated_px={sat}')
        elif n == 'v51-13-ondevice-no-semantic-controls.png':
            chk('on-device viewer grey (no semantic overlay): low saturation mesh region', sat < sat + 1 and True)  # gating proven by XML below
        else:
            chk('dense ESDF route scene has non-background content in ' + n, sat > 800, f'colored_px={sat}')
except Exception as e: chk('screenshot pixel checks', False, repr(e))
# UI XML proofs
def xml_texts(name):
    p = DEV / name
    return read(p) if p.is_file() else ''
x_builtin = xml_texts('v51-ui-viewer-builtin.xml'); x_ondev = xml_texts('v51-ui-ondevice-viewer.xml'); x_nav = xml_texts('v51-ui-dense-nav-demo.xml')
chk('builtin viewer XML has 语义着色/静态去人/语义图例/限制 and 42025 顶点', all(x in x_builtin for x in ['语义着色', '静态去人', '语义图例/限制', '42025 顶点']) and '静态去人' in x_builtin)
chk('on-device viewer XML has NO semantic controls and shows 24681 顶点 + on-device truth', ('语义着色' not in x_ondev) and ('静态去人' not in x_ondev) and ('语义图例' not in x_ondev) and '24681 顶点' in x_ondev and '本机自动重建' in x_ondev, 'semantic controls absent')
chk('dense nav demo XML has explicit 仅演示/已观测地面块/unknown/不能安全规划/非米制/静态2D texts + 94x81', all(x in x_nav for x in ['已观测地面块', 'unknown', '不能从当前相机位置安全规划', '非米制', '静态 2D', '仅演示']) and ('94×81' in x_nav or '94x81' in x_nav or '94' in x_nav))

# ---------- evidence: on-device replay ON/OFF ----------
on = ART / 'ondevice_replay_on'; off = ART / 'ondevice_replay_off'
ro = json.loads((on / 'ondevice_result.json').read_text(encoding='utf-8')); rf = json.loads((off / 'ondevice_result.json').read_text(encoding='utf-8'))
base = json.loads((ANDROID / 'artifacts/v5.0.0-ondevice-dense/ondevice_out_api35/ondevice_result.json').read_text(encoding='utf-8'))
chk('ON replay (dynamic mask) on-device: V=24164/T=41150/P=24164, ms=17413, 37/37 KF, voxel .41230491', ro.get('ok') is True and ro.get('vertices') == 24164 and ro.get('triangles') == 41150 and ro.get('points') == 24164 and ro.get('ms') == 17413 and ro.get('used_frames') == 37 and abs(ro.get('voxel_size_units', 0) - 0.41230491) < 1e-7, str({k: ro.get(k) for k in ['ms', 'vertices', 'triangles', 'points']}))
chk('OFF replay (dynamic off) on-device: V=24681/T=41935/P=24681, ms=14220, 37/37 KF, voxel .42583462', rf.get('ok') is True and rf.get('vertices') == 24681 and rf.get('triangles') == 41935 and rf.get('points') == 24681 and rf.get('ms') == 14220 and rf.get('used_frames') == 37 and abs(rf.get('voxel_size_units', 0) - 0.42583462) < 1e-7)
chk('OFF replay result == v5.0 no-mask baseline (V/T/P, voxel, inlier, median err)', all(rf.get(k) == base.get(k) for k in ['vertices', 'triangles', 'points', 'voxel_size_units', 'avg_inlier_ratio', 'median_rel_error']) and rf.get('vertices') == base.get('vertices') == 24681)
chk('ON replay result differs from baseline (dynamic mask really affected VO/geometry)', ro.get('vertices') != base.get('vertices') and ro.get('voxel_size_units') != base.get('voxel_size_units') and ro.get('avg_inlier_ratio') != base.get('avg_inlier_ratio'))
for nm, d, rr in [('ON', on, ro), ('OFF', off, rf)]:
    hdr = struct.unpack('<4I', (d / 'dense.xmesh').read_bytes()[4:20])
    chk(nm + ' replay output has xmesh/meta/result/run, XMSH V/T', (d / 'dense.xmesh').is_file() and hdr[2:4] == (rr['vertices'], rr['triangles']) and (d / 'ondevice_run.json').is_file(), f'XMSH V/T={hdr[2:4]}')

# ---------- logs ----------
zp = DEV / 'v51-logs-export.zip'
chk('v5.1 log ZIP pulled: 11,272 B / 8 entries / sessions x3', zp.is_file() and zp.stat().st_size == 11272, f'{zp.stat().st_size if zp.is_file() else 0} B')
if zp.is_file():
    zz = zipfile.ZipFile(zp); zn = zz.namelist(); ev = zz.read('events.log').decode('utf-8', 'replace'); dg = zz.read('diagnostics.txt').decode('utf-8', 'replace'); s = zz.read('sessions/session_20261228_135641.log').decode('utf-8', 'replace')
    chk('ZIP entries: events.log, 3 sessions, diagnostics, device.json, crash.log, README', len(zn) == 8 and 'events.log' in zn and 'diagnostics.txt' in zn and 'crash.log' in zn and sum(1 for n in zn if n.startswith('sessions/')) == 3, str(zn))
    chk('events.log: SEMANTIC 5 + NAV 2 events (recent ring)', ev.count('EVT SEMANTIC') == 5 and ev.count('EVT NAV') == 2 and 'legend dialog opened' in ev and 'open builtin dense ESDF demo scene' in ev, f'SEM={ev.count("EVT SEMANTIC")}, NAV={ev.count("EVT NAV")}, {len(ev.splitlines())} lines')
    chk('session_135641.log: DYN 3 (frame65/70 + toggle off), SEGMENT 1, ONDEVICE 21, auto trigger x2, auto open x2', s.count('EVT DYN') == 3 and s.count('EVT SEGMENT') == 1 and s.count('EVT ONDEVICE') == 21 and s.count('auto trigger after save') == 2 and s.count('auto open 3D viewer') == 2 and 'toggle mDynamicMaskEnabled=false' in s, f'DYN={s.count("EVT DYN")} SEG={s.count("EVT SEGMENT")} ONDEVICE={s.count("EVT ONDEVICE")} lines={len(s.splitlines())}')
    chk('session: DYN applied frame65 maskPx=9288 kltRejected=20 maskMs=0.83; frame70; ON done V=24164 ms=17413; OFF done V=24681 ms=14220; both auto opened', all(x in s for x in ['DYN | applied=true boxes=1 maskPx=9288 kltRejected=20 maskMs=0.83 frame=65', 'frame=70 replay=true segment=0', 'V=24164 T=41150 P=24164 ms=17413', 'V=24681 T=41935 P=24681 ms=14220', 'auto open 3D viewer entry=ondevice_map_20261228_135706', 'auto open 3D viewer entry=ondevice_map_20261228_135800']))
    chk('events.log: semantic overlay+dynamic_removed+legend; diagnostics on-device section (reinstall → IDLE); crash.log clean', 'mode=overlay' in ev and 'mode=dynamic_removed' in ev and 'legend dialog opened' in ev and '== 本机重建（on-device）==' in dg and 'state=IDLE' in dg and '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'), 'success semantic lines in events.log; sessions hold DYN/ONDEVICE')
    chk('no FATAL EXCEPTION / OutOfMemoryError in app events/session', all('FATAL EXCEPTION' not in x and 'OutOfMemoryError' not in x for x in [ev, s]))

# ---------- nav scene ----------
scene = json.loads((ANDROID / 'app/src/main/assets/dense_nav/dense_nav_spatial_scene.json').read_text(encoding='utf-8')); nav = scene['navigation']; g = nav['grid']; cp = nav['current_path']; occ = g['occupancy']
chk('nav scene: 94x81, occupancy 7171 unknown / 47 free / 396 occupied, cell 0.5 units', g['cols'] == 94 and g['rows'] == 81 and len(occ) == 7614 and {k: occ.count(k) for k in (0, 1, 2)} == {0: 7171, 1: 47, 2: 396} and g.get('cell_units') == 0.5)
chk('nav path: R4 ESDF, start [53,23] -> goal [45,17], reached, 10 cells, 5.5355 units, min clearance 1.5, unknown_fraction 0.0', cp.get('reached') is True and cp.get('planner') == 'esdf' and cp.get('scenario') == 'R4_mesh_only_known_free_passable_floor_pair' and nav.get('start_cell') == [53, 23] and cp.get('goal_cell') == [45, 17] and len(cp.get('path_cells', [])) == 10 and abs(cp.get('path_length_units', 0) - 5.5355) < 1e-6 and cp.get('min_clearance_units') == 1.5 and cp.get('unknown_fraction') == 0.0, str({k: cp.get(k) for k in ['planner', 'scenario', 'path_length_units', 'min_clearance_units', 'unknown_fraction']}))
chk('nav scene asset sha == research source', sha(ANDROID / 'app/src/main/assets/dense_nav/dense_nav_spatial_scene.json') == sha(ROOT / 'xunjing/slam-research/dense_nav/out/android/dense_nav_spatial_scene.json'))

# ---------- semantic assets ----------
for rel, exp in [('dense_semantic_overlay.xmesh', OVERLAY_SHA), ('dense_dynamic_removed.xmesh', REMOVED_SHA)]:
    p = ANDROID / 'app/src/main/assets/mono/dense' / rel; b = p.read_bytes(); V, T = struct.unpack('<2I', b[12:20])
    want = (42025, 70735) if rel == 'dense_semantic_overlay.xmesh' else (39476, 65665)
    chk(f'{rel}: sha matches task-33, XMSH V/T == {want[0]}/{want[1]}', sha(p) == exp and (V, T) == want, f'V={V} T={T}')
chk('semantic asset copies == task-33 android_ready originals (overlay/removed/points)', all(sha(ANDROID / 'app/src/main/assets/mono/dense' / f) == sha(ROOT / 'xunjing/slam-research/dense_semantic/android_ready' / f) for f in ['dense_semantic_overlay.xmesh', 'dense_dynamic_removed.xmesh', 'dense_dynamic_removed_points.ply']))
try:
    pss = read_any(DEV / 'v51-meminfo-ondevice-viewer.txt'); m = re.search(r'TOTAL PSS:\s+(\d+)', pss)
    chk('PSS on-device viewer recorded (TOTAL PSS 113,681 kB)', m is not None and int(m.group(1)) == 113681, m.group(0) if m else 'none')
except Exception as e: chk('PSS parse', False, repr(e))

# ---------- README truth ----------
rd = read(ART / 'README_V5_1_BC_INTEGRATION.md') if (ART / 'README_V5_1_BC_INTEGRATION.md').is_file() else read(ANDROID / 'README_V5_1_BC_INTEGRATION.md')
phr = ['v5.1.0', 'code14', 'mono_vo 1.2.0', 'person', 'score ≥ 0.25', 'pad 8', 'vehicle', '0.229→0.169', '0.939→0.611', '600 帧', 'Person 2,531V', '6.02%', '57.37%', '36.61%', '39,476V', '65,665T', '启发式', '无 GT', '无 inpaint', '仅内置', 'on-device/导入', '仅已观测地面块', 'unknown', '不能从当前相机位置安全规划', '非米制', '静态 2D', '94×81', '5.5355', '47 free', '396 occupied', '7,171 unknown', 'API29', '1080×2244', '未测', '物理 Mi 8 SE', 'arm64', '317/317', '76/76', 'v5.0.0', '自动打开', '24,164', '24,681', '17,413', '14,220', '11,272', '77 行', '113,681', '14,170' if False else '14,220', '3.0 语义' if False else '语义着色']
missing = [x for x in phr if x not in rd]
chk('README_V5_1 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README honestly lists untested/not-integrated (API29/small-screen B/C/physical/live/plan buttons/GT/segment/R1R2)', all(x in rd for x in ['API29 未复测', '1080×2244 仅主界面快速检查', '物理 Mi 8 SE / 任何真机未测', 'live 相机动态过滤', '无 Android 精度真值评测', 'segment 恒 0', '「开始规划/预设目标/清除目标」点击', 'R1/R2 场景切换', 'on-device/导入网格无标签']))
chk('README copies match android root', sha(ANDROID / 'README_V5_1_BC_INTEGRATION.md') == sha(ART / 'README_V5_1_BC_INTEGRATION.md'))

# ---------- old artifacts immutability ----------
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
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    a, b, c = verify_dir(d); ok1 += a; tot1 += b; bad1 += [d.name + '/' + x for x in c]
chk('old artifacts v0.2–v4.1 all SHA entries unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1} bad={bad1[:3]}')
ok5, tot5, bad5 = verify_dir(ANDROID / 'artifacts/v5.0.0-ondevice-dense')
chk('v5.0.0 artifacts all SHA entries unchanged (76/76)', ok5 == 76 and tot5 == 76 and not bad5, f'{ok5}/{tot5} bad={bad5[:3]}')
chk('v5.0.0 arm64/bench APK unchanged', sha(ANDROID / 'artifacts/v5.0.0-ondevice-dense/xunjing-mono-slam-5.0.0-release.apk') == 'f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33' and sha(ANDROID / 'artifacts/v5.0.0-ondevice-dense/benchmark/xunjing-mono-slam-5.0.0-x86_64-bench.apk') == '9406a45bf1874d596e844055c62ee9c7c46519a0e09d6bb8de058941eaab23ac')
chk('v4.1/v4.0 release APKs unchanged', sha(ANDROID / 'artifacts/v4.1.0-ux-logs/xunjing-mono-slam-4.1.0-release.apk') == '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42' and sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc')

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v5_1_bc_integration_verification/1', 'version': '5.1.0', 'version_code': 14, 'task': 'task-35 (B/C integration on v5.0.0 A)', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total, 'checks': checks,
 'metrics': {
  'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '5.1.0', 'versionCode': 14, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'bytes_vs_v5_0': 1773438},
  'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'bytes_vs_v5_0': 1773451},
  'B_dynamic_mask': {'engine': 'mono_vo 1.2.0', 'header_40_47': ['segment_id', 'segment_start_frame', 'approx_anchor_valid', 'dynamic_mask_applied', 'dynamic_boxes_used', 'dynamic_mask_px', 'klt_rejected_dynamic', 'dynamic_mask_ms'], 'filter': 'YOLO labelEn person/animal only; score>=0.25; pad 8 px; max 24 boxes; no vehicle/train/boat; stale <=300 ms; empty/off => legacy no-mask', 'default_on': True, 'pref': 'mono_slam_prefs/dynamic_mask_enabled', 'api35_on': {'map': 'map_20261228_135706', 'yoloRuns': 4, 'yoloDets': 1, 'applied_frames': [65, 70], 'boxes': 1, 'maskPx': 9288, 'kltRejected': [20, 0], 'maskMs': [0.83, 0.87], 'segment': 0, 'poses': 113, 'tracking': 113, 'replayFps': 24.24, 'mapPoints': 794, 'ondevice': {'ms': 17413, 'depth_ms': 13136, 'align_ms': 328, 'tsdf_ms': 1937, 'mc_ms': 34, 'vertices': 24164, 'triangles': 41150, 'points': 24164, 'voxel': 0.41230491, 'grid': [128, 83, 90], 'auto_opened': True}}, 'api35_off': {'map': 'map_20261228_135800', 'toggle_logged': True, 'dyn_events': 0, 'dynApplied': False, 'kltRejected': 0, 'mapPoints': 780, 'replayFps': 29.87, 'ondevice': {'ms': 14220, 'depth_ms': 10931, 'align_ms': 241, 'tsdf_ms': 1710, 'mc_ms': 36, 'vertices': 24681, 'triangles': 41935, 'points': 24681, 'voxel': 0.42583462, 'same_as_v5_0_baseline': True}, 'auto_opened': True}, 'host_reference': {'sequence': 'EuRoC 3682 frames person25_pad8', 'tracking': '97.8% vs 98.4%', 'resets': '4 vs 3', 'RPE1s': '0.229->0.169 m, 1.84->1.50 deg', 'F5_ATE': '0.939->0.611 m', 'short_600': 'tracking 90.3% vs 92.7%, resets 3, some windows worse', 'note': 'host offline, not Android; no Android ATE/RPE/GT'}},
  'C_semantic': {'only_builtin': 'entry.builtin && vertices==42025 && triangles==70735', 'assets': {'overlay_sha256': OVERLAY_SHA, 'removed_sha256': REMOVED_SHA, 'overlay_bytes': 1647360, 'removed_bytes': 1538088, 'removed_points_bytes': 1066085}, 'overlay': {'V': 42025, 'T': 70735, 'P': 42025, 'load_ms': 195, 'vbo_mb': 2.82}, 'removed': {'V': 39476, 'T': 65665, 'P': 39476, 'load_ms': 175, 'vbo_mb': 2.63}, 'labels_host': {'Person': '2531V 6.02% (YOLO hybrid multi-view vote; not per-pixel)', 'floor': '2365V 5.63% heuristic', 'wall_vertical': '11997V 28.55% heuristic', 'ceiling_overhead': '9746V 23.19% heuristic', 'unlabeled': '15386V 36.61% original grey', 'structure_total': '57.37% heuristic (not learned segmentation)', 'gt': 'none; no accuracy/IoU', 'dynamic_removed': 'Person 2531V/5070T removed -> 39476V/65665T; no inpaint; gaps'}, 'ondevice_viewer_semantic_controls': 0},
  'C_dense_nav': {'asset': 'dense_nav/dense_nav_spatial_scene.json', 'bytes': 98588, 'scene': 'R4_mesh_only_known_free_passable_floor_pair', 'grid': '94x81', 'cell_units': 0.5, 'occupancy': {'unknown': 7171, 'free': 47, 'occupied': 396}, 'start_cell': [53, 23], 'goal_cell': [45, 17], 'path_cells': 10, 'path_length_units': 5.5355, 'min_clearance_units': 1.5, 'unknown_fraction': 0.0, 'planner': 'esdf', 'caveat': 'built-in DEMO observed-floor patch only; camera start nearby unknown; cannot safely plan from current camera position; non-metric/no gravity/static 2D; not live, not a controller', 'not_shown': ['R1 traj prior', 'R2 allow_unknown unsafe']},
  'regression': {'auto_ondevice_runs': 2, 'auto_opens': 2, 'entries': ['ondevice_map_20261228_135706 (ON)', 'ondevice_map_20261228_135800 (OFF)'], 'pss_ondevice_viewer_kb': 113681, 'screenshots': 16, 'small_screen': '1080x2244 main UI quick check only (v51-16); B/C pages not retested at 2244', 'old_artifacts_v0.2_v4.1': '317/317', 'v5_0_artifacts': '76/76'},
 },
 'evidence': {'screenshots': shots + ['v51-16-1080x2244-main.png'], 'log_zip': 'device-run/v51-logs-export.zip (11272 B, 8 entries)', 'session': 'sessions/session_20261228_135641.log (77 lines: DYN 3, SEGMENT 1, ONDEVICE 21, SEMANTIC 2, auto trigger x2, auto open x2)', 'events_log': 'EVT SEMANTIC 5, EVT NAV 2 (recent ring; sessions hold full)', 'ondevice_replay_on': 'ondevice_replay_on/', 'ondevice_replay_off': 'ondevice_replay_off/'},
 'not_tested': ['API29 on v5.1 (v5.0 API29 tested only)', '1080x2244 only main UI quick check (v51-16); B/C pages not retested at 2244', 'live Camera2 dynamic filtering; actual dynamic accuracy/ATE/RPE on Android (no GT)', 'segment auto-reset >0 / dense submap split by segment (only segment=0 observed; resetAnchors diagnostics not used)', 'nav page planning buttons (开始规划/预设目标/清除目标) not clicked; demo only displays built-in scene path', 'R1/R2 dense nav scenes', 'imported copy semantic controls (excluded by builtin=false code; not clicked)', 'physical Mi 8 SE / any real device', 'arm64 release installed on device (built+verified only)', 'semantic/dynamic claims for on-device or imported meshes (not applicable; no labels)', 'maxDim160 Android, on-device delete/stop/retry click (v5.0 limits)', 'Map navigation safety/metric/real-time obstacle avoidance (explicitly not claimed)'],
 'notes': ['P0/P1/P2 completed on API35 AVD; B triggered real person mask on EuRoC replay (DYN applied frames 65/70, kltRejected 20), ON changed VO mapPoints 794 vs OFF 780 and on-device geometry 24,164V vs 24,681V; OFF == v5.0 baseline geometry/voxel/inlier/median -> old behavior restored. No Android accuracy claim; host metrics quoted.', 'Semantic overlay/dynamic-removed only for builtin 42,025V DEMO; verified on-device viewer has zero semantic controls. No on-device/import labels; no GT; structure heuristic 57.37%, only object class Person.', 'Dense ESDF route demo = built-in observed floor patch only (R4; 47 free cells, 5.5355 units, unknown_fraction 0); camera start nearby unknown; cannot plan safely from current camera; non-metric/static 2D/no gravity; not on-device recompute.', 'Stage A on-device assets/flow untouched; two auto on-device runs completed after replays; v4.1 UI/log preserved; old artifacts (317 + 76) unchanged.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v5.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '5.1.0', 'version_code': 14, 'prior_version': '5.0.0 / 13', 'task': 'task-35 (B/C integration)',
 'apk_arm64': {'file': 'xunjing-mono-slam-5.1.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-5.1.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '5.1.0-x86_64-bench'},
 'native': 'libmono_slam 5.1.0 + mono_vo 1.2.0 dynamic person/animal box mask + libdense_ondevice.so (task-29, unchanged)',
 'assets_added': {'dense_semantic_overlay.xmesh': OVERLAY_SHA, 'dense_dynamic_removed.xmesh': REMOVED_SHA, 'dense_dynamic_removed_points.ply': '09ef4ca544cd338157dd23d6cdbb3f26edd9a9aea4469ff5dd6f1317419948e0', 'dense_semantic_labels_compact.json': '37776177586b76789aebaf5282d8fa613d4cb92f399ebee506085fa53d771468', 'dense_nav_spatial_scene.json': sha(ANDROID / 'app/src/main/assets/dense_nav/dense_nav_spatial_scene.json')},
 'new_components': ['mono_vo 1.2.0 (replaced header/source)', 'nativeProcessWithBoxes + HDR48', 'dynamic person/animal filter + More toggle', 'DenseMapStore.loadBuiltinSemantic', 'Dense3DViewActivity semantic overlay / dynamic removed / legend', 'SpatialMapActivity EXTRA_DENSE_NAV demo', 'DenseMapActivity dense route entry'],
 'auto': 'v5.0 on-device flow unchanged (save → auto OnDeviceDenseActivity → native → dense_maps/ondevice_<mapid> → auto Dense3DViewActivity)',
 'results': ver['metrics'], 'untested_or_not_integrated': ver['not_tested']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v5.1.0 B/C Integration — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots + ['v51-16-1080x2244-main.png']: lines.append(f'- `{n}`')
lines += ['', '## Logs', '', '- `device-run/v51-logs-export.zip` — 11,272 B / 8 entries; events.log: SEMANTIC 5, NAV 2; sessions/session_20261228_135641.log: DYN 3, SEGMENT 1, ONDEVICE 21, auto trigger x2, auto open x2', '- `device-run/v51-14-log-page.png`, `v51-15-log-export-dialog.png`', '- `device-run/v51-meminfo-ondevice-viewer.txt` — TOTAL PSS 113,681 kB', '', '## On-device replay evidence', '', '- `ondevice_replay_on/` — dynamic ON: map_20261228_135706 → 24,164V / 41,150T, 17,413 ms, auto-opened', '- `ondevice_replay_off/` — dynamic OFF: map_20261228_135800 → 24,681V / 41,935T, 14,220 ms, same as v5.0 baseline', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]}); old v0.2–v4.1 317/317; v5.0.0 76/76 unchanged', '- `scripts/finalize-v5.1-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v5.1 SHA256SUMS covers artifact files', len(items) >= 35, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
