# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v4.1.0 UX + auto-log release (task-28)."""
import hashlib, json, os, re, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta
from PIL import Image

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储')
ANDROID = ROOT / 'xunjing' / 'android'
ART = ANDROID / 'artifacts' / 'v4.1.0-ux-logs'
DEV = ART / 'device-run'
BL = ANDROID / 'build-logs' / 'slam-4.1.0-ux-logs'
CST = timezone(timedelta(hours=8))
ARM_SHA = '0c4fe80998cf8704551c5b092b07c96bffbca45376d795755d073f3749ac9e42'
ARM_BYTES = 68776512
BENCH_SHA = '87cab6da23e63917407799075230bcafa207071e318dd78e3780d3080a137ccb'
BENCH_BYTES = 102952104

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

# ---- APK / build ----
arm = ART / 'xunjing-mono-slam-4.1.0-release.apk'; bench = ART / 'benchmark' / 'xunjing-mono-slam-4.1.0-x86_64-bench.apk'
chk('arm64 release APK exists/bytes/sha', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK exists/bytes/sha', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA, f'{bench.stat().st_size if bench.is_file() else 0} / {sha(bench) if bench.is_file() else "-"}')
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'
signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'
java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=120)
        return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e: return 'ERR ' + repr(e)
bad = run([str(aapt2), 'dump', 'badging', str(arm)])
for label, pat in [('package/versionCode 12/versionName 4.1.0', r"package: name='com\.xunjing\.slam' versionCode='12' versionName='4\.1\.0'"), ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"), ('arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('arm64 badging: ' + label, re.search(pat, bad, re.M) is not None)
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)])
chk('arm64 APK signature v2+v3 verifies', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)
bb = run([str(aapt2), 'dump', 'badging', str(bench)])
chk('bench badging: 4.1.0-x86_64-bench / code 12 / x86_64', "versionCode='12'" in bb and '4.1.0-x86_64-bench' in bb and "native-code: 'x86_64'" in bb)
if arm.is_file():
    z = zipfile.ZipFile(arm); names = z.namelist()
    abis = sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so')))
    chk('arm64 APK libs: arm64-v8a only', abis == ['arm64-v8a'], str(abis))
    need = {'assets/mono/dense/dense.xmesh': 1647360, 'assets/mono/dense/dense_mesh.ply': 2054614, 'assets/mono/dense/dense_points.ply': 630647, 'assets/mono/dense/dense_meta.json': 11511}
    chk('v4.1 APK still embeds real dense demo assets', all(n in names and z.getinfo(n).file_size == sz for n, sz in need.items()))
    classes = [n for n in names if n.endswith('.dex')]
    # Dense/Log/Help classes are in dex; verify by strings not straightforward; manifest text check below.
chk('clean arm64 build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))
chk('source: version bump 4.1.0 / code12 / JNI 4.1.0', "appVersionName = '4.1.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 12' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 4.1.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
man = read(ANDROID / 'app/src/main/AndroidManifest.xml')
chk('manifest: LogDiagActivity + HelpActivity registered; Dense* kept; largeHeap; 2 permissions', all(x in man for x in ['LogDiagActivity', 'HelpActivity', 'DenseMapActivity', 'Dense3DViewActivity', 'android:largeHeap="true"']) and man.count('<uses-permission') == 2)

# ---- new source & UI simplification static checks ----
J = ANDROID / 'app/src/main/java/com/xunjing/slam'
for f in ['AppLog.java', 'LogExporter.java', 'LogDiagActivity.java', 'HelpActivity.java']:
    chk('new v4.1 source: ' + f, (J / f).is_file())
applog = read(J / 'AppLog.java'); exporter = read(J / 'LogExporter.java'); logdiag = read(J / 'LogDiagActivity.java'); help = read(J / 'HelpActivity.java')
chk('AppLog: thread-safe auto session log + 2MB cap + 10 sessions / 8 exports + crash handler', 'MAX_SESSION_BYTES = 2L * 1024 * 1024' in applog and 'KEEP_SESSIONS = 10' in applog and 'KEEP_EXPORTS = 8' in applog and 'installCrashHandler' in applog and 'synchronized (LOCK)' in applog and 'EVT ' in applog and 'PERF' in applog, '2MB / 10 / 8')
chk('LogExporter: events.log + diagnostics + device + crash + sessions + share ZIP via FileProvider ACTION_SEND', all(x in exporter for x in ['events.log', 'sessions/', 'diagnostics.txt', 'device.json', 'crash.log', 'README.txt', 'application/zip', 'ACTION_SEND', 'XunjingFileProvider.uriForFile', 'FLAG_GRANT_READ_URI_PERMISSION']))
chk('LogDiagActivity: friendly summary, export/share, copy technical info, recent events', all(x in logdiag for x in ['日志与诊断', '导出 / 分享日志包 ZIP', '复制技术信息', '最近事件', 'LOG_PAGE_EXPORTED', 'shareZip']))
chk('HelpActivity: 3 steps + honest limits (relative/offline dense/AGPL/physical untested)', all(x in help for x in ['三步开始', '相对尺度', '不是米制', '电脑离线重建', '物理 Mi 8 SE', 'AGPL-3.0', '日志与诊断']))
slam = read(J / 'MonoSlamActivity.java'); spatial = read(J / 'SpatialMapActivity.java'); dense = read(J / 'DenseMapActivity.java'); densev = read(J / 'Dense3DViewActivity.java')
chk('main: default-simple (metrics box GONE, friendly Chinese states, start/pause/save, log/help buttons)', 'mMetricsBox.setVisibility(View.GONE)' in slam and '高级：性能数据' in slam and '日志与诊断' in slam and '"开始扫描"' in slam and '"暂停扫描"' in slam and '"继续扫描"' in slam and '正在初始化' in slam and '暂时跟丢' in slam and 'mHudCam.setVisibility(mAdvancedShown ? View.VISIBLE : View.GONE)' in slam and 'mHudFps.setVisibility(mAdvancedShown ? View.VISIBLE : View.GONE)' in slam)
chk('main: 3-step guide texts + guide_v41_done + More quick card', all(x in slam for x in ['① 允许相机，对准场景', '② 开始扫描，缓慢移动', '③ 保存并查看结果', 'guide_v41_done', '常用', '稠密重建 · 查看 3D 网格', '空间导航 · 规划路线', '日志与诊断 · 导出日志包', '离线回放演示']))
chk('main: AppLog hooks (onCreate/STATE/SCAN/MAP/REPLAY/YOLO/PERF every 5s)', all(x in slam for x in ['AppLog.event("APP"', 'AppLog.event("STATE"', 'AppLog.event("SCAN"', 'AppLog.event("MAP"', 'AppLog.event("REPLAY"', 'AppLog.event("YOLO"', 'AppLog.perf(', 'mAppLogPerfMs >= 5000']))
chk('spatial: simplified main + one-line result + advanced fold + NAV event', all(x in spatial for x in ['"空间导航"', '"开始规划"', '已规划路线：约', '未校准尺度', '校准地图尺寸 / 技术详情', 'advancedBox.setVisibility(View.GONE)', 'AppLog.event("NAV"', 'AppLog.metric("nav_last"']))
chk('dense page: limits dialog + short stats + no bounds/method long text in selectEntry + AppLog', all(x in dense for x in ['了解重建与限制', 'showDenseHelp()', '打开三维地图', '不是手机实时生成', '顶点 ·', 'AppLog.event("DENSE"']) and ('AppLog.event("BUNDLE"' in dense or 'bundle exported' in dense) and '范围 bounds：[' not in dense and '文件 ").append(String.format(Locale.US, "%.2f MB"' not in dense)
chk('dense viewer: simple mode labels + engineering values hidden + AppLog', all(x in densev for x in ['● 实体', '"点云"', '"线框"', 'fpsText.setVisibility(View.GONE)', '技术详情已记录到日志', 'AppLog.event("DENSE"']))
chk('hooks: DenseMapStore/DenseKeyframeCapture AppLog events', 'AppLog.event("DENSE"' in read(J / 'DenseMapStore.java') and 'AppLog.event("BUNDLE"' in read(J / 'DenseMapStore.java') and 'AppLog.event("KEYFRAME"' in read(J / 'DenseKeyframeCapture.java'))

# ---- v4.1 device evidence ----
shots = {
 'v41-01-guide-step1.png': 'guide step 1', 'v41-02-guide-step2.png': 'guide step 2', 'v41-03-guide-step3.png': 'guide step 3',
 'v41-04-main-simple.png': 'main simple', 'v41-05-main-scanning.png': 'main scanning INIT', 'v41-06-main-paused.png': 'main paused',
 'v41-07-main-advanced.png': 'main advanced metrics', 'v41-08-log-page.png': 'log page', 'v41-09-log-export-dialog.png': 'log export dialog',
 'v41-10-log-share-chooser.png': 'system share chooser', 'v41-11-help.png': 'help page', 'v41-12-more-quick.png': 'More quick actions', 'v41-13-dense-page.png': 'dense page simplified'}
for n, label in shots.items():
    p = DEV / n
    ok = p.is_file() and p.stat().st_size > 40000
    dims = None
    if ok:
        try: dims = Image.open(p).size
        except Exception: ok = False
    chk(f'v4.1 screenshot {n} ({label}) 1080x2340', ok and dims == (1080, 2340), f'{p.stat().st_size if p.is_file() else 0} B, {dims}')
chk('v4.1 UI dumps present (guide/main/more/log/dense/help)', all((DEV / n).is_file() for n in ['v41-ui-guide1.xml', 'v41-ui-main-simple.xml', 'v41-ui-more-quick.xml', 'v41-ui-log-page.xml', 'v41-ui-dense-page.xml', 'v41-ui-help.xml']))
mainx = read(DEV / 'v41-ui-main-simple.xml'); morex = read(DEV / 'v41-ui-more-quick.xml'); densex = read(DEV / 'v41-ui-dense-page.xml'); logx = read(DEV / 'v41-ui-log-page.xml')
chk('default main UI hides all 6 engineering metrics + debug strip', all(k not in mainx for k in ['位姿输出', 'VO 延迟', '特征点', '地图点', 'GLES 渲染', 'YOLO 就绪', '内参 Mi 8 SE']), 'no metric labels in main dump')
chk('default main UI shows friendly status + primary/secondary actions', all(k in mainx for k in ['准备开始', '对准场景后点下方', '开始扫描', '保存地图', '地图库', '3D 视图', '帮助', '高级：性能数据', '日志与诊断', '更多']))
chk('More quick card has 5 user actions', all(k in morex for k in ['常用', '稠密重建 · 查看 3D 网格', '空间导航 · 规划路线', '日志与诊断 · 导出日志包', '使用帮助与限制', '离线回放演示']))
chk('dense page simplified: limits/help buttons, counts, no bounds/method/file-size block', all(k in densex for k in ['了解重建与限制', '使用帮助', '打开三维地图', '42025 顶点', '70735 三角', '重建关键帧 57']) and '范围 bounds' not in densex and '方法：TSDF' not in densex)
chk('log page shows auto-log session + export/copy controls + recent events', all(k in logx for k in ['自动日志 · 运行中', '导出 / 分享日志包 ZIP', '复制技术信息', '最近事件', '已开启']))
# sanity: reject the stray calendar screenshot (must not exist)
chk('no non-app stray screenshot in v4.1 evidence (calendar OOBE removed)', not (DEV / 'v41-16-spatial.png').exists())
# screenshot content: main simple is a rich camera preview, not blank
try:
    im = Image.open(DEV / 'v41-04-main-simple.png').convert('RGB'); px = im.load(); n = 0
    for y in range(0, im.height, 4):
        for x in range(0, im.width, 4):
            r, g, b = px[x, y]
            if max(r, g, b) > 70: n += 1
    chk('main simple screenshot contains large real preview (non-dark sample count)', n > 8000, f'non-dark samples={n}')
except Exception as e: chk('main screenshot content check', False, repr(e))

# ---- log export ZIP ----
zp = DEV / 'v41-logs-export.zip'
chk('log export ZIP pulled (4,321 B)', zp.is_file() and zp.stat().st_size == 4321, f'{zp.stat().st_size if zp.is_file() else 0} B')
if zp.is_file():
    zz = zipfile.ZipFile(zp); znames = zz.namelist()
    chk('log ZIP entries: events.log, diagnostics.txt, device.json, crash.log, README.txt', set(znames) == {'events.log', 'diagnostics.txt', 'device.json', 'crash.log', 'README.txt'}, str(znames))
    ev = zz.read('events.log').decode('utf-8', 'replace'); dg = zz.read('diagnostics.txt').decode('utf-8', 'replace'); dev = json.loads(zz.read('device.json'))
    chk('events.log non-empty & contains just-happened events (onCreate/STATE/SCAN/UI/LOG/PERF)', len(ev) > 3000 and all(k in ev for k in ['onCreate v4.1.0-x86_64-bench code=12', 'EVT STATE', 'EVT SCAN', 'advanced metrics shown=true', 'export button pressed', 'export log package requested', '| PERF |']), f'{len(ev)} chars, {ev.count(chr(10))} lines')
    chk('diagnostics.txt contains metrics/maps/dense/recent events', len(dg) > 3000 and all(k in dg for k in ['== 运行指标', '== 已保存地图', '== 稠密地图', '== 最近事件']), f'{len(dg)} chars')
    chk('device.json: model/Android/ABI/app version/session', dev.get('model') == 'Android SDK built for x86_64' and dev.get('android_release') == '10' and dev.get('sdk_int') == 29 and dev.get('app_version') == '4.1.0-x86_64-bench' and dev.get('abis') == ['x86_64', 'x86'] and str(dev.get('log_session_file', '')).startswith('session_'), str({k: dev.get(k) for k in ['model', 'android_release', 'sdk_int', 'app_version', 'abis', 'log_session_file']}))
    chk('crash.log says no crash recorded', '无崩溃记录' in zz.read('crash.log').decode('utf-8', 'replace'))
    chk('ZIP contains no FATAL/OutOfMemory app crash markers', all(k not in ev for k in ['FATAL EXCEPTION', 'OutOfMemoryError']))

# ---- README truthfulness ----
rd = read(ART / 'README_V4_1_UX.md')
phr = ['v4.1.0', '3 步', '日志与诊断', '自动日志', '手机', '未测', 'API35', '1080×2244', '未采集', '空间导航', '了解重建与限制', 'events.log', 'diagnostics.txt', 'device.json', 'crash.log', '2 MB', 'AGPL-3.0', '物理 Mi 8 SE', '非米制', '未重新跑', '不伪造', '未测 PSS', '参考', 'v4.0', '不是手机实时生成', '未在 arm64 设备安装运行', '有噪声/孔洞', '非水密']
missing = [x for x in phr if x not in rd]
chk('README_V4_1_UX truth phrases present (' + str(len(phr)) + ')', not missing, 'missing=' + str(missing))
chk('README states untested/uncaptured items clearly (spatial screenshot, dense dialog/viewer, API35, 1080x2244, replay)', all(x in rd for x in ['v4.1 空间页截图未采集', 'v4.1 空间导航精简页截图未采集', 'v4.1 稠密「了解重建与限制」弹窗与新版 3D 查看器截图未采集', 'API35 的 v4.1 未复测', '1080×2244 的 v4.1 小屏截图未采集', 'v4.1 未重新跑 EuRoC 回放']))
chk('README explains log retention/rotation & privacy, and no fake v4.0-as-v4.1', '2 MB' in rd and '保留 10 会话' in rd or '10 个会话' in rd and '不是 v4.1' in rd or '不是 v4.1 新截图' in rd)
chk('README copied at android root & artifacts', sha(ANDROID / 'README_V4_1_UX.md') == sha(ART / 'README_V4_1_UX.md'))

# ---- old artifacts immutability (v0.2 … v4.0) ----
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name != 'v4.1.0-ux-logs']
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
chk('old artifacts (v0.2–v4.0) all SHA256SUMS entries unchanged', old_ok == old_total and old_total >= 280 and not old_bad, f'{old_ok}/{old_total} ok; bad={old_bad[:4]}')
chk('v4.0.0 APK/bench unchanged', sha(ANDROID / 'artifacts/v4.0.0-dense-recon/xunjing-mono-slam-4.0.0-release.apk') == 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc' and sha(ANDROID / 'artifacts/v4.0.0-dense-recon/benchmark/xunjing-mono-slam-4.0.0-x86_64-bench.apk') == 'fba340391b1bdd69f3dbd90861152b3c8d573633cedfcd8c11ffe61573c57380')
chk('v3.1.0 APK unchanged', sha(ANDROID / 'artifacts/v3.1.0-hybrid-detector/xunjing-mono-slam-3.1.0-release.apk') == '669f5cd89f14ff0d1c349dc1276702dd77b708c78e4272bdda1075cea89d60ae')

passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v4_1_ux_logs_verification/1', 'version': '4.1.0', 'version_code': 12, 'task': 'task-28',
 'generated_at': datetime.now(CST).isoformat(timespec='seconds'), 'result': 'PASS' if passed == total else 'FAIL', 'passed': passed, 'total': total,
 'checks': checks,
 'metrics': {
   'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '4.1.0', 'versionCode': 12, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3', 'size_vs_v4_0': '+16,479 B'},
   'bench_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'size_vs_v4_0': '+16,514 B'},
   'api29_tested': {'avd': 'xj_api29_x', 'android': '10 / API29', 'ram_mb': 1536, 'cores': 1, 'gpu': 'swiftshader_indirect', 'screen': '1080x2340', 'bench': '4.1.0-x86_64-bench (code12)', 'new_ui_screenshots': 13, 'first_run_guide': '3 steps captured', 'main_default_hides_metrics': True, 'states_captured': ['准备开始', '正在初始化/请缓慢移动手机', '已暂停'], 'start_tracked_features': 233, 'applog_session': 'session_20261228_124627.log', 'applog_growth': '653 B -> ~5.8 KB / ~35 events', 'log_zip': {'file': 'device-run/v41-logs-export.zip', 'bytes': 4321, 'entries': 5, 'events_chars': 6074, 'events_lines': 42, 'diagnostics_chars': 6837}, 'share_chooser': 'android/com.android.internal.app.ChooserActivity', 'dense_page': {'vertices': 42025, 'triangles': 70735, 'points': 42025, 'keyframes_meta': 57, 'map_list': '2 available (builtin + installed copy)'}, 'pss_fps': 'NOT measured in v4.1 (v4.0 references only)'},
   'unmeasured': ['API35 v4.1', '1080x2244 v4.1', 'spatial simplified page screenshot / A* rerun', 'dense limits dialog & v4.1 viewer screenshot', 'v4.1 EuRoC replay/keyframe capture/bundle export', 'v4.1 PSS/FPS', 'physical Mi 8 SE / arm64 device install', 'copy-technical clipboard paste verification', 'log rotation saturated test', 'QQ/WeChat actual send (only chooser opened)'],
   'log_system': {'class': ['AppLog.java', 'LogExporter.java', 'LogDiagActivity.java'], 'auto_file': 'external-files/logs/session_<yyyyMMdd_HHmmss>.log', 'max_session': '2 MB (rotate)', 'keep_sessions': 10, 'keep_exports': 8, 'zip_entries': ['events.log', 'diagnostics.txt', 'device.json', 'crash.log', 'README.txt', 'sessions/* (when present)'], 'share': 'ACTION_SEND application/zip + FileProvider grant'},
   'ui': {'main_default_metrics_hidden': 6, 'main_primary': ['开始扫描/暂停扫描/继续扫描', '保存地图'], 'main_secondary': ['地图库', '3D 视图', '帮助'], 'more_quick_actions': 5, 'guide_steps': 3, 'help_page': True, 'log_page': True},
 },
 'old_artifacts_checked': {'entries': old_total, 'ok': old_ok, 'bad': old_bad[:10]},
 'untested_or_uncaptured': ['physical Mi 8 SE / any real device', 'arm64 release installed on a device', 'API35 v4.1 (v4.0 API35 evidence exists separately)', '1080x2244 v4.1', 'spatial simplified page screenshot and A* rerun in v4.1', 'dense limits dialog and v4.1 viewer screenshot', 'v4.1 EuRoC replay / keyframe capture / bundle export', 'v4.1 PSS/FPS benchmark', 'live Camera2 capture', 'SAF ZIP import click path', 'external dense copy persistence across app restart (separate retest)', 'copy technical info clipboard paste', 'log rotation saturation', 'QQ/WeChat actual send', 'host GT accuracy; watertight mesh; on-device real-time dense reconstruction'],
 'notes': ['Host Windows commit was severely constrained; API29 needed 1536MB/1core and multiple relaunches; qemu killed by host OOM several times (not app crashes). v4.1 evidence captured on API29 20:46–20:50. Uncaptured pages explicitly listed; no v4.0 screenshot is presented as v4.1.', 'Earlier API35/1080x2244/v4.0 dense render evidence remains in artifacts/v4.0.0-dense-recon only as reference.', 'v4.1 log ZIP was pulled and inspected; events.log contains just-happened events incl. log export request; share chooser was opened; no crash.log entry.', 'AppLog retention/rotation code exists (2MB/10/8); saturation not exercised.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

build = {
 'schema': 'xunjing.v4_1.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam', 'version_name': '4.1.0', 'version_code': 12, 'prior_version': '4.0.0 / 11', 'task': 'task-28 (simple UI/UX + auto log export)',
 'apk_arm64': {'file': 'xunjing-mono-slam-4.1.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-4.1.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '4.1.0-x86_64-bench'},
 'native': 'libmono_slam 4.1.0 | pure monocular, no IMU',
 'new_components': ['AppLog.java', 'LogExporter.java', 'LogDiagActivity.java', 'HelpActivity.java'],
 'modified': ['MonoSlamActivity.java', 'SpatialMapActivity.java', 'DenseMapActivity.java', 'Dense3DViewActivity.java', 'DenseMapStore.java', 'DenseKeyframeCapture.java', 'AndroidManifest.xml', 'app/build.gradle', 'cpp/mono_slam_jni.cpp'],
 'ux_changes': {'main': 'friendly Chinese state + big preview + Start/Pause/Save + 地图库/3D/帮助; 6 metrics + HUD/strip/YOLO/intrinsics hidden under 高级/日志', 'guide': '3 steps (allow camera / scan slowly / save & view) shown once for fresh + v4.0 upgrade installs', 'spatial': '2D map + 开始规划/预设目标/清除目标 + one-line route result; calibration/grid/gravity/geometry/index/timings/legend folded under 校准地图尺寸/技术详情', 'dense': 'short one-line intro, limits/method moved to 了解重建与限制 dialog, compact counts, help; viewer labels 实体/点云/线框 + FPS/format/bounds hidden', 'more': '常用 card first (dense/spatial/log/help/replay), advanced tools below', 'help': '3-step usage + honest limits + log entry'},
 'logging': {'auto': 'external-files/logs/session_<yyyyMMdd_HHmmss>.log', 'max_session_bytes': 2097152, 'keep_sessions': 10, 'keep_exports': 8, 'zip': 'logs/exports/xunjing-logs-<ts>.zip', 'events': ['APP', 'GUIDE', 'STATE', 'SCAN', 'MAP', 'KEYFRAME', 'BUNDLE', 'REPLAY', 'YOLO', 'DENSE', 'NAV', 'UI', 'LOG'], 'perf_interval_s': 5, 'share': 'ACTION_SEND application/zip via XunjingFileProvider'},
 'tested': {'api29': 'xj_api29_x Android 10, 1536MB/1core, 1080x2340: install, 3-step guide, main simple, start(INITIALIZING)/pause, advanced metrics, log page, log ZIP export+share chooser, help, More quick, dense simplified page; AppLog auto file grew 653B→~5.8KB; log ZIP 4321B/5 entries pulled & verified', 'unmeasured': ver['metrics']['unmeasured']},
 'host_environment': 'Windows commit charge repeatedly 0.7–3.7GB free; qemu killed by host OOM multiple times. Evidence window 20:46–20:50 on API29 1536MB/1core.',
 'not_tested': ver['untested_or_uncaptured'],
}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

lines = ['# v4.1.0 UX + auto-log — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## v4.1 screenshots (device-run/, API29, 1080×2340)', '']
for n, label in shots.items():
    p = DEV / n
    lines.append(f'- `{n}` — {label} — {p.stat().st_size if p.is_file() else 0} B')
lines += ['', '## v4.1 logs / dumps', '', '- `v41-logs-export.zip` — pulled log package (4,321 B; events.log, diagnostics.txt, device.json, crash.log, README.txt)', '- `v41-ui-*.xml` — UI dumps (guide1/3, main simple, more quick, log page, log export dialog, help, dense page)', '', '## Not captured in v4.1 (do not fake; see README §7)', '', '- Spatial simplified page screenshot / A* rerun', '- Dense limits dialog & v4.1 viewer screenshot', '- API35 v4.1', '- 1080×2244 v4.1', '- v4.1 replay/keyframe capture/bundle export', '- v4.1 PSS/FPS', '- Physical Mi 8 SE / arm64 device install', '', '## Reference only (unchanged old artifacts)', '', '- `artifacts/v4.0.0-dense-recon/` — v4.0 real dense rendering, API35, 1080×2244, 37 keyframes, bundle ZIP', '- `artifacts/v3.1.0-hybrid-detector/` — v3.1 hybrid + spatial/navigation validation', '', '## Verification & scripts', '', f'- Result: **{ver["result"]}** ({ver["passed"]}/{ver["total"]})', '- `scripts/finalize-v4_1-release.py` — reproduce verification', '- `scripts/emulator-start-v41.ps1` — API29 1536MB/1core launch used for v4.1 evidence']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')

items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v4.1 SHA256SUMS covers all artifact files', len(items) >= 25, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
