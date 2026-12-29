# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v6.0.0 (warehouse on-device UNet + nearfield safe ESDF + optional mono_vo 2.0 BA/reloc)."""
import hashlib, json, os, re, struct, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储'); ANDROID = ROOT / 'xunjing' / 'android'; ART = ANDROID / 'artifacts' / 'v6.0.0-warehouse-semantic-nearfield'; DEV = ART / 'device-run'; BL = ANDROID / 'build-logs' / 'slam-6.0.0-warehouse-semantic'; CST = timezone(timedelta(hours=8))
ARM_SHA = '557662a34fef56a440ade81598d1d7d43e6a34f4e253c2578fa16dee7e39b434'; ARM_BYTES = 138139166
BENCH_SHA = '0f258f86a21ff3de4ab62e7871181ecd666c7b30a838b1ed0bc1ff3fb467114b'; BENCH_BYTES = 172380250
MODEL_SHA = 'cad73939371e73e75a7b70f6e7b8e6f0856d0efe75d8825487a45ccfbb93fa89'; MODEL_BYTES = 4832612
MVH_SHA = '78ef2eee588d231ee4e4a483d89e4e74b91b5577f9bef81d41fe306a57b4f02d'; MVC_SHA = 'b38771a785fe21708bafc6f0217934c45a1c87ffa2b0fa64d673acd15f140032'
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

# ---------- APK / builds ----------
arm = ART / 'xunjing-mono-slam-6.0.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-6.0.0-x86_64-bench.apk'
chk('arm64 release APK bytes/sha (138,139,166 B / 557662a3…)', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes/sha (172,380,250 B / 0f258f86…)', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA)
chk('v6.0 growth vs v5.1: arm64 +5,473,930 B; bench +5,506,683 B', ARM_BYTES - 132665236 == 5473930 and BENCH_BYTES - 166873567 == 5506683)
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'; signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'; java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=180); return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('versionCode 15 / versionName 6.0.0', r"package: name='com\.xunjing\.slam' versionCode='15' versionName='6\.0\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 6.0.0-x86_64-bench / code15 / x86_64', "versionCode='15'" in bb and '6.0.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
wh_files = {'assets/warehouse_semantic/warehouse_unet_small.onnx': MODEL_BYTES, 'assets/warehouse_semantic/warehouse_unet_small_labels.json': 1142, 'assets/warehouse_semantic/sample_000085.png': 290321, 'assets/warehouse_semantic/sample_000092.png': 295225, 'assets/warehouse_semantic/sample_000099.png': 298225}
nf_files = {'assets/dense_nav_nearfield/nearfield_scene_safe_subarea.json': 110952, 'assets/dense_nav_nearfield/nearfield_scene_camera_start_refused.json': 107438, 'assets/dense_nav_nearfield/nearfield_scene_camera_v3_unsafe.json': 109241, 'assets/dense_nav_nearfield/README_ANDROID_V6.md': 11318}
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    chk('arm64 APK libs: arm64-v8a only', sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so'))) == ['arm64-v8a'])
    chk('arm64 APK embeds warehouse model (4,832,612 B) + labels + 3 held-out samples + nearfield 3 scenes', all(n in names and z.getinfo(n).file_size == sz for n, sz in {**wh_files, **nf_files}.items()))
    chk('APK warehouse model sha == cad73939…fa89; labels/meta present', hashlib.sha256(z.read('assets/warehouse_semantic/warehouse_unet_small.onnx')).hexdigest() == MODEL_SHA and 'assets/warehouse_semantic/warehouse_unet_small_meta.json' in names and 'assets/warehouse_semantic/heldout_metrics_unet_small_rl.json' in names)
    chk('A assets unchanged: MiDaS 66,764,249 B, arm64 dense lib JNI symbol, v4 dense.xmesh, v4 semantic overlay/removed, old dense_nav scene', 'assets/mono/depth/midas_v21_small.onnx' in names and z.getinfo('assets/mono/depth/midas_v21_small.onnx').file_size == 66764249 and b'Java_com_xunjing_slam_OnDeviceDense_nativeReconstruct' in z.read('lib/arm64-v8a/libdense_ondevice.so') and 'assets/mono/dense/dense.xmesh' in names and 'assets/mono/dense/dense_semantic_overlay.xmesh' in names and 'assets/mono/dense/dense_dynamic_removed.xmesh' in names and 'assets/dense_nav/dense_nav_spatial_scene.json' in names)
if bench.is_file():
    zb = zipfile.ZipFile(bench); nb = zb.namelist()
    chk('bench embeds same warehouse/nearfield assets + x86_64 dense lib + MuDaS + mono_vo 2.0 JNI symbols', all(n in nb for n in {**wh_files, **nf_files}) and 'lib/x86_64/libdense_ondevice.so' in nb and 'lib/x86_64/libmono_slam.so' in nb and b'Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment' in zb.read('lib/x86_64/libmono_slam.so') and b'Java_com_xunjing_slam_MonoSlamEngine_nativeSlamStatsJson' in zb.read('lib/x86_64/libmono_slam.so'))
    chk('bench mono_slam.so exports nativeCreate/nativeProcessWithBoxes/JNI (not stripped away)', all(sym in zb.read('lib/x86_64/libmono_slam.so') for sym in [b'Java_com_xunjing_slam_MonoSlamEngine_nativeCreate', b'Java_com_xunjing_slam_MonoSlamEngine_nativeProcessWithBoxes', b'Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment']))
chk('arm64 clean build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('version bump 6.0.0 / code15 / JNI libmono_slam 6.0.0', "appVersionName = '6.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 15' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 6.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
chk('Android mono_vo copy == research 2.0.0 (header/cpp sha; kMonoVoApiVersionMajor=2; BA/reloc fields)', sha(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') == MVH_SHA and sha(ANDROID / 'app/src/main/cpp/mono_vo/src/mono_vo_engine.cpp') == MVC_SHA and 'kMonoVoApiVersionMajor = 2' in read(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h') and 'enable_local_ba' in read(ANDROID / 'app/src/main/cpp/mono_vo/include/mono_vo_engine.h'))

# ---------- source static ----------
J = ANDROID / 'app/src/main/java/com/xunjing/slam'
jni = read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'); cm = read(ANDROID / 'app/src/main/cpp/CMakeLists.txt'); act = read(J / 'MonoSlamActivity.java'); eng = read(J / 'MonoSlamEngine.java'); ws = read(J / 'WarehouseSegmenter.java'); wa = read(J / 'WarehouseSemanticActivity.java'); sp = read(J / 'SpatialMapActivity.java'); dp = read(J / 'DenseMapActivity.java'); man = read(ANDROID / 'app/src/main/AndroidManifest.xml'); help = read(J / 'HelpActivity.java')
chk('JNI warehouse seg: nativeWarehouseSegmenter symbol, 320x240 RGB ImageNet preprocess, 7-class softmax upsample/argmax, model cache/mutex, returns JSON', all(x in jni for x in ['Java_com_xunjing_slam_WarehouseSegmenter_nativeSegment', 'kWhW = 320, kWhH = 240, kWhC = 7', '0.485f, 0.456f, 0.406f', '0.229f, 0.224f, 0.225f', 'dnn::readNetFromONNX', 'g_wh_mutex', 'cv::resize(ck, up[k], cv::Size(w, h)', 'probs[k] = static_cast<float>(psum[k] / npix)', '"ok\\":true']))
chk('JNI mono_vo 2.0: nativeCreate(...,slamFlags), nativeSlamStatsJson, light BA w16/e4/i3, derated reloc orb600/try5/db20/every8, default flags 0', all(x in jni for x in ['jint slamFlags', 'nativeSlamStatsJson', 'ba_window_frames = 16', 'ba_every_n_frames = 4', 'ba_max_iterations = 3', 'reloc_orb_features = 600', 'reloc_max_keyframes_try = 5', 'reloc_keyframe_max = 20', 'reloc_keyframe_every_frames = 8', 'h->lastStats = o.stats', 'slamFlags = 0']))
chk('CMake: Eigen include for mono_slam; features2d via libopencv_java4; mono_vo 2.0 source compiled', '${XUNJING_EIGEN_ROOT}' in cm and 'mono_vo_engine.cpp' in cm and 'mono_slam_jni.cpp' in cm)
chk('Java WarehouseSegmenter: asset model copy 4,832,612 B + nativeSegment; WarehouseSemanticActivity: 3 samples, 7 classes, overlay/legend/proportions/timing/limits', all(x in ws for x in ['warehouse_semantic/warehouse_unet_small.onnx', 'MODEL_BYTES = 4832612L', 'nativeSegment']) and all(x in wa for x in ['sample_000085.png', 'sample_000092.png', 'sample_000099.png', 'CLS_ZH', 'ground'.replace('ground','floor'), 'mIoU 0.9385', '97.88%', '0.9358', '偏乐观', '不是 live', '非检测/实例模型', '不用于导航安全', 'buildOverlay', 'buildLegend', '本机推理：总']))
chk('WarehouseSemanticActivity registered; More warehouse entry + BA/reloc toggles default OFF', 'WarehouseSemanticActivity' in man and '仓库语义识别（Isaac 微调 · 本机推理）' in act and '局部BA（实验）：关' in act and '重定位（实验）：关' in act and 'P_SLAM_BA = "slamv2_local_ba_exp"' in act and 'prefs.getBoolean(P_SLAM_BA, false)' in act)
chk('Activity: flags passed to engine, toggles recreate engine, SLAMV2 stats logging only when ON, REPLAY_DONE totals', all(x in act for x in ['new MonoSlamEngine(w, h, cal, preset, slamFlags)', 'toggleSlamBa', 'toggleSlamReloc', 'recreateEngineForSlamV2', 'AppLog.event("SLAMV2",', '"REPLAY_DONE baExp="', 'mSlamBaEnabled || mSlamRelocEnabled']))
chk('MonoSlamEngine: 5-arg ctor/nativeCreate flags + slamStatsJson/nativeSlamStatsJson', 'slamFlags' in eng and 'nativeCreate(width, height, cal.fx, cal.fy, cal.cx, cal.cy, cal.dist, preset, slamFlags)' in eng and 'slamStatsJson()' in eng and 'nativeSlamStatsJson' in eng)
chk('Nearfield: EXTRA_DENSE_NAV_ASSET + 3 asset-specific honest texts; Dense 3 buttons; no live/driver', all(x in sp for x in ['EXTRA_DENSE_NAV_ASSET', 'nearfield_scene_safe_subarea', 'nearfield_scene_camera_start_refused', 'nearfield_scene_camera_v3_unsafe', 'start_not_passable', 'reached=false', '6.2547', '0.3388', '2.9386', '0.0799', '3.12%', '1.615', '相机悬在托盘', '不读实时相机'] ) and all(x in dp for x in ['安全子区（S0）', '相机起点（拒绝）', 'v3 不安全对比', 'nearfield_scene_safe_subarea.json', '不能从相机起点安全规划']))
chk('Help v6 notes (warehouse/nearfield/BA-reloc) present', all(x in help for x in ['仓库语义识别（Isaac 微调，实验）', '近场安全路线（内置 DEMO）', '局部BA / 重定位（实验，默认关）']))

# ---------- screenshots ----------
shots = ['v60-01-more-entries.png', 'v60-02-warehouse-seg-sample085.png', 'v60-03-warehouse-seg-sample092.png', 'v60-04-warehouse-seg-sample099.png', 'v60-04b-warehouse-limits.png', 'v60-05-dense-nearfield-entries.png', 'v60-06-nearfield-camera-start-refused.png', 'v60-07-nearfield-safe-subarea.png', 'v60-08-nearfield-v3-unsafe.png', 'v60-09-more-slamv2-toggles.png', 'v60-10-more-ba-on.png', 'v60-11-more-reloc-on.png', 'v60-12-auto-viewer-after-reloc.png', 'v60-13-log-page.png', 'v60-14-log-export-dialog.png']
for n in shots:
    p = DEV / n; ok = p.is_file() and p.stat().st_size > 40000; dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'screenshot {n} 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v6.0 evidence has 15 screenshots', len(list(DEV.glob('v60-*.png'))) == 15)
def count_px(p, box, pred):
    im = Image.open(p).convert('RGB').crop(box); px = im.load(); w, h = im.size; n = 0
    for y in range(0, h, 3):
        for x in range(0, w, 3):
            if pred(px[x, y]): n += 1
    return n
try:
    sat = lambda c: (max(c) - min(c)) > 30 and max(c) > 60
    c085 = count_px(DEV / 'v60-02-warehouse-seg-sample085.png', (80, 330, 1000, 1000), sat)
    c092 = count_px(DEV / 'v60-03-warehouse-seg-sample092.png', (80, 330, 1000, 1000), sat)
    c099 = count_px(DEV / 'v60-04-warehouse-seg-sample099.png', (80, 330, 1000, 1000), sat)
    chk('warehouse overlay visibly colored on all 3 samples (550px grid sample)', min(c085, c092, c099) > 1500, f'{c085}/{c092}/{c099}')
    yellow = lambda c: c[0] > 170 and c[1] > 140 and c[2] < 120
    ys = count_px(DEV / 'v60-07-nearfield-safe-subarea.png', (80, 350, 1000, 1750), yellow)
    yr = count_px(DEV / 'v60-06-nearfield-camera-start-refused.png', (80, 350, 1000, 1750), yellow)
    yu = count_px(DEV / 'v60-08-nearfield-v3-unsafe.png', (80, 350, 1000, 1750), yellow)
    chk('nearfield: safe scene shows long yellow ESDF path; refused scene has no path (far fewer yellow px)', ys > 800 and yr < ys / 2.5 and yu > 100 and yu < ys, f'safe={ys} refused={yr} unsafe={yu}')
except Exception as e: chk('screenshot pixel checks', False, repr(e))
def xt(name):
    p = DEV / name; return read(p) if p.is_file() else ''
x_wh = xt('v60-ui-warehouse.xml'); x_safe = xt('v60-ui-nearfield-safe.xml'); x_ref = xt('v60-ui-nearfield-refused.xml'); x_uns = xt('v60-ui-nearfield-unsafe.xml'); x_dense = xt('v60-ui-dense-nearfield.xml'); x_more = xt('v60-ui-more-slamv2c.xml')
chk('warehouse UI XML: 7 class names + proportions + 本机推理完成 + held-out + overlay button', all(x in x_wh for x in ['地面 floor', '墙 wall', '天花板 ceiling', '货架 shelf', '托盘 pallet', '纸箱 carton', '其他 other', '本机推理完成', 'held-out test', '显示：语义叠加', '样本' if False else '样例 085']))
chk('nearfield safe XML: S0 [35,22]→[93,64], 64 cells / 6.2547 m / 0.3388 m / unknown 0, 1.615, camera start 0.113<0.30', all(x in x_safe for x in ['S0 [35,22]', '[93,64]', '64 cells / 6.2547 m / 最小间隙 0.3388 m / unknown 0', '1.615 m', '0.113 m &lt; 0.30 m', 'S0 不是相机起点', '仅已观测安全子区']))
chk('nearfield refused XML: start_not_passable, 0.113 m < 0.30 m, reached=false, no route; camera above pallet; cannot plan from camera start', all(x in x_ref for x in ['start_not_passable', 'clearance 0.113 m &lt; 机器人半径 0.30 m', 'reached=false', '不画路线', '相机悬在托盘', '不能从当前相机位置安全规划', '已观测安全块']))
chk('nearfield unsafe XML: UNSAFE warning, 32 cells / 2.9386 m / 0.0799 m / unknown 3.12%, not a safe route', all(x in x_uns for x in ['UNSAFE 对比', '32 cells / 2.9386 m / 最小间隙 0.0799 m / unknown 3.12%', '不要当推荐路径', '不是安全/可达推荐', '不能用于导航']))
chk('nearfield entries + BA/reloc toggles visible in XML', all(x in x_dense for x in ['近场安全 ESDF', '安全子区（S0）', '相机起点（拒绝）', 'v3 不安全对比', '相机悬在托盘/金属格栅上方']) and all(x in x_more for x in ['局部BA（实验）：关', '重定位（实验）：关', '实验开关，默认关']))

# ---------- on-device baseline / BA / reloc ----------
on = {}
for nm in ['ondevice_baseline', 'ondevice_ba_light', 'ondevice_reloc']:
    d = ART / nm; on[nm] = (json.loads((d / 'ondevice_result.json').read_text(encoding='utf-8')), struct.unpack('<4I', (d / 'dense.xmesh').read_bytes()[4:20]), d)
rb, hb, _ = on['ondevice_baseline']; ra, ha, _ = on['ondevice_ba_light']; rr, hr, _ = on['ondevice_reloc']
chk('baseline on-device: 24,681V/41,935T/24,681P, ms=6136, voxel .42583462 (v5.0/v5.1 baseline geometry)', rb['vertices'] == 24681 and rb['triangles'] == 41935 and rb['points'] == 24681 and rb['ms'] == 6136 and abs(rb['voxel_size_units'] - 0.42583462) < 1e-7 and hb[2:4] == (24681, 41935))
chk('BA-light on-device: 23,941V/41,448T/23,941P, ms=7444, voxel .41562656, inlier .43492185 (geometry changed by real BA)', ra['vertices'] == 23941 and ra['triangles'] == 41448 and ra['points'] == 23941 and ra['ms'] == 7444 and abs(ra['voxel_size_units'] - 0.41562656) < 1e-7 and abs(ra['avg_inlier_ratio'] - 0.43492185) < 1e-6 and ha[2:4] == (23941, 41448))
chk('reloc-on on-device: 24,681V/41,935T, ms=7725; xmesh identical to baseline (reloc not triggered, expected)', rr['vertices'] == 24681 and rr['triangles'] == 41935 and rr['ms'] == 7725 and on['ondevice_baseline'][2].joinpath('dense.xmesh').read_bytes() == on['ondevice_reloc'][2].joinpath('dense.xmesh').read_bytes())

# ---------- logs ----------
zp = DEV / 'v60-logs-export.zip'
chk('v6 log ZIP pulled (17,344 B / 10 entries)', zp.is_file() and zp.stat().st_size == 17344, f'{zp.stat().st_size if zp.is_file() else 0} B')
sess = DEV / 'v60-session-slamv2.log'; st = read(sess) if sess.is_file() else ''
if zp.is_file():
    zz = zipfile.ZipFile(zp); ev = zz.read('events.log').decode('utf-8', 'replace'); dg = zz.read('diagnostics.txt').decode('utf-8', 'replace'); zn = zz.namelist()
    chk('ZIP: 10 entries; events.log 114 lines with SLAMV2 24 + SEG 1; sessions include v6 155337 (SEG 4, NAV 6) and v5.1 140117 (NAV 2)', len(zn) == 10 and ev.count('EVT SLAMV2') == 24 and ev.count('EVT SEG') == 1 and 'sessions/session_20261228_155337.log' in zn and 'sessions/session_20261228_140117.log' in zn and 'sessions/session_20261228_155911.log' not in zn, f'SLAMV2={ev.count("EVT SLAMV2")} SEG={ev.count("EVT SEG")} NAV={ev.count("EVT NAV")}')
    s337 = zz.read('sessions/session_20261228_155337.log').decode('utf-8', 'replace'); s117 = zz.read('sessions/session_20261228_140117.log').decode('utf-8', 'replace')
    chk('ZIP sessions: 155337 = SEG 4 + NAV 6 (v6 warehouse/nearfield); 140117 = NAV 2 (v5.1 old route)', s337.count('EVT SEG') == 4 and s337.count('EVT NAV') == 6 and s117.count('EVT NAV') == 2, f'155337 SEG={s337.count("EVT SEG")} NAV={s337.count("EVT NAV")}')
    chk('ZIP on-device diagnostics section + crash clean; no app FATAL/OOM in events', '== 本机重建（on-device）==' in dg and '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace') and 'FATAL EXCEPTION' not in ev and 'OutOfMemoryError' not in ev)
chk('pulled active session_155911.log: 104 lines; SLAMV2 24, ONDEVICE 29, SEG 1; no FATAL/OOM', len(st.splitlines()) == 104 and st.count('EVT SLAMV2') == 24 and st.count('EVT ONDEVICE') == 29 and st.count('EVT SEG') == 1 and 'FATAL EXCEPTION' not in st and 'OutOfMemoryError' not in st, f'{len(st.splitlines())} lines')
chk('session A/B: engine flags 0/1/2; BA 25 runs/158.7ms/poses14/obs3463; reloc kfStored=16 att=0 ok=0; REPLAY_DONE totals & 3 auto on-device done/auto-open', all(x in st for x in ['engine create preset=3 slamFlags=0', 'engine create preset=3 slamFlags=1', 'engine create preset=3 slamFlags=2', 'runs=25 baMs=158.7', 'baPoses=14 baObs=3463', 'kf=16', 'relocAtt=0 relocOk=0', 'kfStored=16', 'V=23941 T=41448 P=23941 ms=7444', 'V=24681 T=41935 P=24681 ms=6136', 'V=24681 T=41935 P=24681 ms=7725', 'auto open 3D viewer entry=ondevice_map_20261228_160005', 'auto open 3D viewer entry=ondevice_map_20261228_160058', 'auto open 3D viewer entry=ondevice_map_20261228_160131']))
try:
    m = re.search(r'TOTAL PSS:\s+(\d+)', read_any(DEV / 'v60-meminfo-warehouse.txt')); chk('PSS warehouse semantic page = 187,781 kB', m is not None and int(m.group(1)) == 187781, m.group(0) if m else 'none')
except Exception as e: chk('PSS parse', False, repr(e))

# ---------- README truth ----------
rd = read(ART / 'README_V6_SEMANTIC_NEARFIELD.md') if (ART / 'README_V6_SEMANTIC_NEARFIELD.md').is_file() else read(ANDROID / 'README_V6_SEMANTIC_NEARFIELD.md')
phr = ['v6.0.0', 'code15', 'warehouse_unet_small.onnx', '4.83 MB', '0.9385', '97.88%', '0.9358', '99.08%', '0.9372', '偏乐观', 'held-out', '294.2', '148.4', '58.0', '49.6', '0.897', '22.53', '69,201', '187,781', '真实仓库', '未验证', '非 live', 'on-device mesh', '94×89', '6.2547', '0.3388', '0.113', '0.30', '2.9386', '0.0799', '3.12%', '1.615', 'start_not_passable', 'reached=false', '相机悬在托盘', '仅已观测安全子区', '非自动米制', '静态 2D', '不读实时相机', 'mono_vo 2.0.0', '默认 OFF', 'w16/e4/i3', 'orb600', 'try5', 'db20', 'every8', '2333', '2701', '3011', '51.42', '44.42', '39.85', '158.7', '752', '780', '23,941', '24,681', 'kfStored=16', '无回环', 'SLAM 级', '15/27', '101', '146.9', '131.9', '2.356', '0.190', '0.1247', '317/317', '76/76', '57/57']
missing = [x for x in phr if x not in rd]; chk('README_V6 truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README honestly lists untested/not-done (physical/arm64/API29/2244/mesh semantic/reloc untriggered/GT/loop)', all(x in rd for x in ['物理 Mi 8 SE / 任何真机未测', 'API29、1080×2244 未复测', 'on-device mesh 语义着色', '重定位尝试/成功路径未触发', '无 Android 精度真值', '未达 SLAM 级', '同场景后续帧、偏乐观', '2048MB', '未在 arm64 设备运行']))
chk('README includes scene note/README data discrepancy (94×89 vs 93×89; 6.555/0.319 old note)', '6.555 m/0.319 m' in rd and '93×89' in rd and '94×89' in rd)
chk('README copies match android root', sha(ANDROID / 'README_V6_SEMANTIC_NEARFIELD.md') == sha(ART / 'README_V6_SEMANTIC_NEARFIELD.md'))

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
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name not in ('v6.0.0-warehouse-semantic-nearfield', 'v5.1.0-bc-integration', 'v5.0.0-ondevice-dense')]
ok1 = tot1 = 0; bad1 = []
for d in sorted(old_dirs):
    a, b, c = verify_dir(d); ok1 += a; tot1 += b; bad1 += [d.name + '/' + x for x in c]
chk('old v0.2–v4.1 artifacts all SHA entries unchanged (317/317)', ok1 == 317 and tot1 == 317 and not bad1, f'{ok1}/{tot1} bad={bad1[:3]}')
ok5, tot5, bad5 = verify_dir(ANDROID / 'artifacts/v5.0.0-ondevice-dense'); chk('v5.0.0 artifacts all SHA entries unchanged (76/76)', ok5 == 76 and tot5 == 76 and not bad5, f'{ok5}/{tot5}')
ok51, tot51, bad51 = verify_dir(ANDROID / 'artifacts/v5.1.0-bc-integration'); chk('v5.1.0 artifacts all SHA entries unchanged (57/57)', ok51 == 57 and tot51 == 57 and not bad51, f'{ok51}/{tot51}')
chk('v5.1.0 arm64/bench APK unchanged', sha(ANDROID / 'artifacts/v5.1.0-bc-integration/xunjing-mono-slam-5.1.0-release.apk') == '73d5358bbfe1d4311b5918c621e167ae7f2f78c0675c61d1d4e8e3da6b2a8105' and sha(ANDROID / 'artifacts/v5.1.0-bc-integration/benchmark/xunjing-mono-slam-5.1.0-x86_64-bench.apk') == '87b57783efd0d7ce95ce747d59cffb8ef176eb0812e00309834934a1847f2bf5')
chk('v5.0/v4.1/v4.0 release APKs unchanged', sha(ANDROID / 'artifacts/v5.0.0-ondevice-dense/xunjing-mono-slam-5.0.0-release.apk') == 'f948e8922d8f62966b9766b1ebc72ff18e6f568394d23b9fe81b977a3a0b5c33' and sha(ANDROID / 'artifacts/v4.1.0-ux-logs/xunjing-mono-slam-4.1.0-release.apk') == '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42' and sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc')

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v6_semantic_nearfield_verification/1', 'version': '6.0.0', 'version_code': 15, 'task': 'task-42', 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total, 'checks': checks,
 'metrics': {
  'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '6.0.0', 'versionCode': 15, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'bytes_vs_v5_1': 5473930},
  'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'bytes_vs_v5_1': 5506683},
  'warehouse_semantic': {'model': 'warehouse_unet_small.onnx', 'model_bytes': MODEL_BYTES, 'model_sha256': MODEL_SHA, 'classes': 7, 'params': 1205399, 'input': 'RGB 640x480 -> 320x240, /255 + ImageNet mean/std, NCHW', 'output': '7x240x320 softmax -> bilinear upsample 640x480 -> argmax', 'host_metrics': {'pytorch_test_full_miou': 0.9385, 'pytorch_test_full_acc': 0.9788, 'opencv_cpp_cpu_miou': 0.9358, 'argmax_agreement_pytorch': 0.9908, 'ort_miou': 0.9372, 'ort_acc': 0.9786, 'ci_miou_02555': 0.012, 'oiv7_416_miou': 0.0869}, 'api35': {'samples': ['000085', '000092', '000099'], 'first_run_ms': 294.2, 'load_ms': 148.4, 'pre_ms': 4.8, 'forward_ms': 127.9, 'post_ms': 13.1, 'cached_ms': {'092': 58.0, '099': 49.6}, 'cached_forward_ms': {'092': 53.8, '099': 45.1}, 'reentry_ms': 281.9, 'reentry_load_ms': 76.5, 'mean_conf': 0.897, 'proportions_pct_085': {'floor': 22.53, 'wall': 4.24, 'ceiling': 18.09, 'shelf': 22.47, 'pallet': 1.91, 'carton': 22.25, 'other': 8.51}, 'proportions_px_085': {'floor': 69201, 'wall': 13034, 'ceiling': 55582, 'shelf': 69032, 'pallet': 5874, 'carton': 68347, 'other': 26130}, 'pss_kb': 187781, 'rss_kb': 284804}, 'not_done': ['on-device mesh semantic colouring', 'GT scoring on device', 'real warehouse/cross-scene/cam1/augmentation', 'mAP/instance head']},
  'nearfield': {'scenes': ['safe_subarea', 'camera_start_refused', 'camera_v3_unsafe'], 'grid': '94x89', 'cell_units': 0.5, 'cell_m': 0.07985, 'occupancy': {'unknown': 3143, 'free': 1945, 'occupied': 3278}, 'safe': {'start': [35, 22], 'goal': [93, 64], 'cells': 64, 'path_m': 6.2547, 'min_clearance_m': 0.3388, 'unknown_fraction': 0.0, 's0_dist_m': 1.615, 'reached': True}, 'refused': {'start': [32, 2], 'goal': [35, 22], 'reached': False, 'status': 'start_not_passable', 'clearance_m': 0.113, 'robot_radius_m': 0.30}, 'v3_unsafe': {'start': [32, 2], 'goal': [35, 22], 'cells': 32, 'path_m': 2.9386, 'min_clearance_m': 0.0799, 'unknown_fraction': 0.0312, 'unknown_cells': 1, 'reached': True, 'planner': 'v3_unknown_allowed'}, 'data_note_discrepancy': 'scene note fields old (6.555/0.319; v3 2.639/0.08/3.7%); README says 93x89; actual JSON grid 94x89 and current_path 6.2547/0.3388, 2.9386/0.0799/3.12% (match paths_summary N1/N2). UI uses current_path values.', 'gt_anchor_only': 'EuRoC GT up/scale (1 unit=0.15971 m, Sim3 RMS 1.0 cm); offline demo only, NOT automatic metric; relative_fallback -> displayed relative', 'not_live': True},
  'slam_v2': {'engine': 'mono_vo 2.0.0', 'header_sha': MVH_SHA, 'cpp_sha': MVC_SHA, 'default_off': True, 'toggles': ['局部BA（实验）', '重定位（实验）'], 'ba_light': 'w16/e4/i3', 'reloc_derated': 'orb600/try5/db20/every8', 'header': 'HDR=48 unchanged; nativeSlamStatsJson returns 20 new stats', 'api35_120f': {'baseline': {'flags': 0, 'poses': 113, 'tracking': 113, 'kf': 37, 'map_points': 780, 'elapsed_ms': 2333, 'fps': 51.42, 'ondevice': {'V': 24681, 'T': 41935, 'ms': 6136}}, 'ba_light': {'flags': 1, 'ba_runs': 25, 'ba_ms': 158.7, 'ba_poses': 14, 'max_ba_obs': 3463, 'poses': 113, 'tracking': 113, 'map_points': 752, 'elapsed_ms': 2701, 'fps': 44.42, 'ondevice': {'V': 23941, 'T': 41448, 'ms': 7444, 'voxel': 0.41562656, 'inlier': 0.43492185}}, 'reloc': {'flags': 2, 'keyframes_stored': 16, 'reloc_attempts': 0, 'reloc_successes': 0, 'note': '120-frame replay had no LOST; reloc attempt/success path NOT triggered; only keyframe DB built', 'map_points': 780, 'elapsed_ms': 3011, 'fps': 39.85, 'ondevice': {'V': 24681, 'T': 41935, 'ms': 7725, 'same_xmesh_as_baseline': True}}}, 'host_evidence_only': {'600_heavy_ba': 'TRACKING 556->554, ATE 146.9->131.9mm, RPE1s 84.1->61.3mm, mean_process 11.13->24.92ms', '600_light_ba': 'ATE 126.4mm, RPE 59.3mm, mean_process 12.29ms', 'full_heavy_ba': 'TRACKING 3624->3501, resets 3->4, ATE 1.5466->1.2800m, RPE1s 0.229->0.235', 'full_light_ba': 'TRACKING 3625, mean 13.40ms, ATE 2.356m (+52% worse)', 'forced_drop_reloc': 'TRACKING 540->572/590, resets 3->1, ATE 0.190->0.1247m, 27 attempts 15 success, ~101ms/attempt, 40 KFs', 'not_slam_grade': True, 'no_loop_no_persistence_no_cross_reset': True}, 'no_android_gt': True},
  'regression': {'auto_ondevice_runs': 3, 'auto_opens': 3, 'ondevice_entries': ['ondevice_map_20261228_160005', 'ondevice_map_20261228_160058', 'ondevice_map_20261228_160131'], 'screenshots': 15, 'logs_zip': '17344 B / 10 entries (active session 155911 not included; separately pulled 15396 B / 104 lines)', 'pss_warehouse_kb': 187781, 'old_artifacts': {'v0.2_v4.1': '317/317', 'v5.0.0': '76/76', 'v5.1.0': '57/57'}},
 },
 'evidence': {'screenshots': shots, 'ondevice': ['ondevice_baseline', 'ondevice_ba_light', 'ondevice_reloc'], 'logs': ['device-run/v60-logs-export.zip', 'device-run/v60-session-slamv2.log', 'device-run/logs_pulled/session_20261228_155911.log', 'device-run/v60-logcat-slamv2.txt'], 'xml': ['v60-ui-warehouse.xml', 'v60-ui-nearfield-safe.xml', 'v60-ui-nearfield-refused.xml', 'v60-ui-nearfield-unsafe.xml', 'v60-ui-dense-nearfield.xml', 'v60-ui-more-slamv2c.xml']},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on device (clean build + signature/ABI/assets/JNI verified only)', 'API29 on v6.0 (only v5.0/v5.1 tested on API29)', '1080x2244 on v6.0', 'on-device warehouse semantic mesh colouring / projection voting (NOT DONE; 2D page only)', 'GT scoring of on-device warehouse predictions (host PyTorch/OpenCV/ORT metrics only)', 'real warehouse / other scenes / cam1 / augmentation / different resolutions / continuous long-run thermal', 'nearfield plan buttons (开始规划/预设目标/清除目标) not clicked; no on-device replan/ESDF; R1/R2 not shown; 3D overlay/real robot not done', 'BA heavy/default/full-sequence on Android; BA+reloc together; BA x dynamic mask; natural LOST reloc attempt/success (120-frame replay had 0 LOST); reloc latency/success on Android; GT ATE/RPE on Android', 'loop closure / pose graph / map persistence / multi-session merge / cross-reset relocalization (not implemented in mono_vo 2.0)', 'v5.1 on-device delete/stop/retry click; v4 semantic overlay regression beyond unchanged assets/code', 'live camera for any v6 feature; crash/kill recovery for warehouse page'],
 'notes': ['P1 on-device warehouse UNet really ran on API35: first 294.2ms (load 148.4 / fwd 127.9), cached 58.0ms & 49.6ms, mean_conf .897; 3 held-out Isaac same-scene frames; overlay/legend/proportions/timing screenshots; strict synthetic-domain caveats.', 'P2 nearfield 3 scenes loaded into SpatialGridView.setData (94x89): safe 64 cells/6.2547m/0.3388m/unknown0; camera start refused (0.113m<0.30m, reached=false, no path); v3 unsafe 32 cells/2.9386m/0.0799m/3.12% unknown with red warning; explicit offline GT-anchor/non-metric/static-2D/no-live/no-driver caveats.', 'P3 mono_vo 2.0.0 integrated with default-OFF experimental toggles (light BA / derated reloc); baseline flags=0 matches v5.0/v5.1 geometry; BA actually ran 25x/158.7ms on 120-frame replay and changed map points 780->752 and on-device geometry 24,681->23,941; reloc only built 16 KFs (att=0, no LOST) - not validated; host evidence mixed, no loops/persistence/cross-reset, NOT SLAM-grade; no Android GT.', 'A on-device auto flow ran 3x (baseline/BA/reloc) and auto-opened; old artifacts 317 + 76 + 57 unchanged; no app FATAL/OOM; logs ZIP active session not included (separately pulled).'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
build = {'schema': 'xunjing.v6.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '6.0.0', 'version_code': 15, 'prior_version': '5.1.0 / 14', 'task': 'task-42',
 'apk_arm64': {'file': 'xunjing-mono-slam-6.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-6.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '6.0.0-x86_64-bench'},
 'native': 'libmono_slam 6.0.0 (mono_vo 2.0.0 + warehouse UNet seg JNI) + libdense_ondevice.so (task-29 unchanged)',
 'assets_added': {'warehouse_unet_small.onnx': {'bytes': MODEL_BYTES, 'sha256': MODEL_SHA}, 'warehouse_samples': ['sample_000085.png', 'sample_000092.png', 'sample_000099.png'], 'nearfield_scenes': ['nearfield_scene_safe_subarea.json', 'nearfield_scene_camera_start_refused.json', 'nearfield_scene_camera_v3_unsafe.json']},
 'new_components': ['WarehouseSegmenter.java', 'WarehouseSemanticActivity.java', 'mono_slam_jni.cpp nativeWarehouseSegmenter + nativeSlamStatsJson + slamFlags', 'mono_vo 2.0.0 (BA/reloc optional experimental)', 'DenseMapActivity nearfield card', 'SpatialMapActivity EXTRA_DENSE_NAV_ASSET', 'MonoSlamActivity BA/reloc toggles + SLAMV2 logs', 'HelpActivity v6 notes', 'AndroidManifest WarehouseSemanticActivity'],
 'results': ver['metrics'], 'untested_or_not_integrated': ver['not_tested']}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
lines = ['# v6.0.0 Warehouse Semantic + Nearfield Safe ESDF + optional SLAM v2 — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/, 1080×2340)', '']
for n in shots: lines.append(f'- `{n}`')
lines += ['', '## On-device outputs', '', '- `ondevice_baseline/` — flags=0: 24,681V/41,935T, 6,136 ms; v5.0/v5.1 baseline geometry', '- `ondevice_ba_light/` — BA light: 23,941V/41,448T, 7,444 ms; BA 25 runs / 158.7 ms', '- `ondevice_reloc/` — reloc on: 24,681V/41,935T, 7,725 ms; 16 KFs built, 0 reloc attempts (no LOST)', '', '## Logs', '', '- `device-run/v60-logs-export.zip` — 17,344 B / 10 entries; events.log: SLAMV2 24, SEG 1; session 155337: SEG 4, NAV 6; session 140117: NAV 2', '- `device-run/v60-session-slamv2.log` — active session 155911 pulled separately (15,396 B / 104 lines: SLAMV2 24, ONDEVICE 29, SEG 1)', '- `device-run/v60-logcat-slamv2.txt`, `v60-meminfo-warehouse.txt` (TOTAL PSS 187,781 kB)', '', '## Verification', '', f'- Result **{ver["result"]}** ({ver["passed"]}/{ver["total"]}); old 317 + 76 + 57 SHA entries unchanged', '- `scripts/finalize-v6.0-release.py`']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v6.0 SHA256SUMS covers artifact files', len(items) >= 50, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
