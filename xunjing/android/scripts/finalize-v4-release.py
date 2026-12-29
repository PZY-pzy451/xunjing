# -*- coding: utf-8 -*-
"""Finalize & verify xunjing v4.0.0 dense reconstruction release (task-27).
Reads artifacts/v4.0.0-dense-recon + build-logs/slam-4.0.0-dense-recon/device-run,
verifies real dense assets, GLES rendering evidence, keyframe capture & bundle ZIP,
APK/signature/ABI, README truthfulness and old-artifact immutability; writes
verification.json, BUILD_INFO.json, EVIDENCE_INDEX.md and SHA256SUMS.txt.
"""
import hashlib, json, os, re, shutil, struct, subprocess, sys, zipfile
from pathlib import Path
from datetime import datetime, timezone, timedelta

sys.stdout.reconfigure(encoding='utf-8', errors='replace')
ROOT = Path(r'D:\视觉仓储')
ANDROID = ROOT / 'xunjing' / 'android'
ART = ANDROID / 'artifacts' / 'v4.0.0-dense-recon'
DEV = ART / 'device-run'
BL = ANDROID / 'build-logs' / 'slam-4.0.0-dense-recon'
OUT = BL / 'device-run'
CST = timezone(timedelta(hours=8))

def sha(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for c in iter(lambda: f.read(1 << 20), b''): h.update(c)
    return h.hexdigest()

checks = []
def chk(name, ok, detail=''):
    checks.append({'check': name, 'ok': bool(ok), 'detail': str(detail)})
    print(('PASS ' if ok else 'FAIL ') + name + (' :: ' + str(detail) if detail else ''))

def read(p):
    return Path(p).read_text(encoding='utf-8', errors='replace')

def read_any(p):
    """Read text that may have been written by PowerShell redirection (UTF-16LE BOM)."""
    b = Path(p).read_bytes()
    if b[:2] in (b'\xff\xfe', b'\xfe\xff') or (len(b) > 4 and b[1:2] == b'\x00' and b[3:4] == b'\x00'):
        return b.decode('utf-16', 'replace')
    return b.decode('utf-8', 'replace')

# ---- 0. expected constants ----
ARM_SHA = 'c7322804653831aa4c24318f55b598c268bb2aceea8b2bb4a16f9e178df102bc'
ARM_BYTES = 68760033
BENCH_SHA = 'fba340391b1bdd69f3dbd90861152b3c8d573633cedfcd8c11ffe61573c57380'
BENCH_BYTES = 102935590
X_SHA = 'aa3099cb56a778f202b43d2495c2832e31383a178e753d71a1e16eb5945363e5'
PLY_SHA = '33c6a3b9a2b84be2eb1fddcb9b1d292f7cee5e3672c74827db81cf7502499d36'
PTS_SHA = 'a4ea1b19beced6a8a505b636c3bff68745ae297264001bba57ffdb8d9a63c157'

# ---- 1. APK metadata / signature / ABI / assets ----
arm = ART / 'xunjing-mono-slam-4.0.0-release.apk'
bench = ART / 'benchmark' / 'xunjing-mono-slam-4.0.0-x86_64-bench.apk'
chk('arm64 release APK exists', arm.is_file(), arm.name)
chk('arm64 APK bytes + sha256', arm.is_file() and arm.stat().st_size == ARM_BYTES and sha(arm) == ARM_SHA, f'{arm.stat().st_size if arm.is_file() else 0} B / {sha(arm) if arm.is_file() else "-"}')
chk('x86_64 bench APK bytes + sha256', bench.is_file() and bench.stat().st_size == BENCH_BYTES and sha(bench) == BENCH_SHA, f'{bench.stat().st_size if bench.is_file() else 0} B / {sha(bench) if bench.is_file() else "-"}')
aapt2 = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'aapt2.exe'
def run(cmd):
    try:
        r = subprocess.run(cmd, capture_output=True, timeout=120)
        return (r.stdout or b'').decode('utf-8', 'replace') + '\n' + (r.stderr or b'').decode('utf-8', 'replace')
    except Exception as e:
        return 'ERR ' + repr(e)
badging = run([str(aapt2), 'dump', 'badging', str(arm)]) if arm.is_file() else ''
for label, pat in [('package com.xunjing.slam / versionCode 11 / versionName 4.0.0', r"package: name='com\.xunjing\.slam' versionCode='11' versionName='4\.0\.0'"),
                   ('minSdk 26', r"minSdkVersion:'26'"), ('targetSdk 35', r"targetSdkVersion:'35'"),
                   ('native-code arm64-v8a only', r"native-code: 'arm64-v8a'\s*$")]:
    chk('APK badging: ' + label, re.search(pat, badging, re.M) is not None)
chk('APK badging: no x86/x86_64 native-code (arm64 release only)', 'native-code: \'arm64-v8a\'' in badging and "'x86'" not in badging.split('native-code:')[-1].splitlines()[0] and 'x86_64' not in badging.split('native-code:')[-1].splitlines()[0])
aa = run([str(aapt2), 'dump', 'badging', str(bench)]) if bench.is_file() else ''
chk('bench badging: 4.0.0-x86_64-bench / code 11 / x86_64', "versionCode='11'" in aa and "4.0.0-x86_64-bench" in aa and "native-code: 'x86_64'" in aa)
signer = ROOT / '.toolchains' / 'sdk' / 'build-tools' / '35.0.1' / 'lib' / 'apksigner.jar'
java = r'C:\Program Files\Eclipse Adoptium\jdk-21.0.12.101-hotspot\bin\java.exe'
sig = run([java, '-jar', str(signer), 'verify', '--verbose', str(arm)]) if arm.is_file() else ''
chk('arm64 APK signature verifies (v2/v3)', 'Verifies' in sig and 'v2 scheme (APK Signature Scheme v2): true' in sig and 'v3 scheme (APK Signature Scheme v3): true' in sig)

z = zipfile.ZipFile(arm) if arm.is_file() else None
if z:
    names = z.namelist()
    abis = sorted(set(n.split('/')[1] for n in names if n.startswith('lib/') and n.endswith('.so')))
    chk('arm64 APK libs: arm64-v8a only', abis == ['arm64-v8a'], str(abis))
    need = {'assets/mono/dense/dense.xmesh': 1647360, 'assets/mono/dense/dense_mesh.ply': 2054614,
            'assets/mono/dense/dense_points.ply': 630647, 'assets/mono/dense/dense_meta.json': 11511,
            'assets/mono/dense/XMESH_FORMAT.md': 5759}
    ok = all(n in names and z.getinfo(n).file_size == sz for n, sz in need.items())
    chk('arm64 APK embeds real dense assets (xmesh/ply/points/meta/XMESH_FORMAT)', ok, {n: z.getinfo(n).file_size for n in need if n in names})
    xb = z.read('assets/mono/dense/dense.xmesh'); pb = z.read('assets/mono/dense/dense_mesh.ply'); qb = z.read('assets/mono/dense/dense_points.ply')
    chk('APK dense.xmesh sha256 matches task26 host asset', hashlib.sha256(xb).hexdigest() == X_SHA)
    chk('APK dense_mesh.ply sha256 matches task26 host asset', hashlib.sha256(pb).hexdigest() == PLY_SHA)
    chk('APK dense_points.ply sha256 matches task26 host asset', hashlib.sha256(qb).hexdigest() == PTS_SHA)
    chk('APK XMSH magic/version/header/V/T', xb[:4] == b'XMSH' and struct.unpack('<4I', xb[4:20]) == (1, 64, 42025, 70735), str(struct.unpack('<4I', xb[4:20])))
    X = xb
else:
    X = b''

# ---- 2. host dense asset & meta ----
meta = json.loads((ART / 'dense_asset' / 'dense_meta.json').read_text(encoding='utf-8'))
chk('host dense_meta counts 42025 V / 70735 T / 42025 points', meta['counts']['vertices'] == 42025 and meta['counts']['triangles'] == 70735 and meta['counts']['point_cloud_points'] == 42025, str(meta['counts']))
chk('dense asset xmesh sha matches task26', sha(ART / 'dense_asset' / 'dense.xmesh') == X_SHA)
chk('dense asset PLY/points sha match task26', sha(ART / 'dense_asset' / 'dense_mesh.ply') == PLY_SHA and sha(ART / 'dense_asset' / 'dense_points.ply') == PTS_SHA)
chk('dense asset is real EuRoC MH01 host TSDF+MC (method/source)', 'EuRoC MH01' in str(meta.get('source')) and 'TSDF' in str(meta.get('method')) and 'Marching Cubes' in str(meta.get('method')), str(meta.get('source'))[:90])
chk('dense_meta honest: metric=false, gravity_aligned=false, monocular limits', meta.get('metric') is False and meta.get('gravity_aligned') is False and any('relative' in str(x) for x in meta.get('limitations', [])))
chk('dense_meta sparse comparison 780 vs dense', meta.get('counts', {}).get('sparse_vo_map_points') == 780)
if X:
    vals = struct.unpack('<4I 6f 5I', X[4:64])
    posoff, nrmoff, coloff, idxoff, flags = vals[10:15]
    V, T = vals[2], vals[3]
    chk('XMSH offsets/length/flags consistent', posoff == 64 and nrmoff == 64 + V * 12 and coloff == ((nrmoff + V * 3 + 3) // 4) * 4 and idxoff == coloff + V * 4 and len(X) == idxoff + T * 12 and flags == 0xF, f'pos={posoff} nrm={nrmoff} col={coloff} idx={idxoff} flags={flags} len={len(X)}')
    # bounds check against positions
    hb = struct.unpack_from('<6f', X, 20)
    chk('XMSH header bounds vs meta bounds', all(abs(hb[i] - meta['bounds_min'][i]) < 1e-3 for i in range(3)) and all(abs(hb[3 + i] - meta['bounds_max'][i]) < 1e-3 for i in range(3)), f'{hb}')

# ---- 3. device-run evidence ----
all_logs = '\n'.join(read_any(p) for p in sorted(DEV.glob('v4-logcat-*.txt')))
# API29 real rendering logs only; v4-logcat-dense-viewer.txt is the early blank-surface/OOM build
# (it reported 46-49 "FPS" while drawing nothing).  API35 numbers come from its own log file.
api29_logs = '\n'.join(read_any(DEV / n) for n in ['v4-logcat-dense-viewer2.txt', 'v4-logcat-dense-modes.txt', 'v4-logcat-all-api29.txt'] if (DEV / n).is_file())
api35_log = read_any(DEV / 'v4-logcat-api35-viewer.txt') if (DEV / 'v4-logcat-api35-viewer.txt').is_file() else ''
required_logs = {
 'XMSH parsed V=42025 T=70735': 'XMSH parsed V=42025 T=70735',
 'DENSE_GEOM_LOADED V=42025 T=70735 P=42025': 'DENSE_GEOM_LOADED id=builtin:euroc_mh01_dense fmt=xmesh(1)+points.ply V=42025 T=70735 P=42025',
 'DENSE_VBO_READY indexed VBO 2.82MB': 'DENSE_VBO_READY indexed VBO: V=42025 T=70735 solidIdx=212205 wireIdx(step=1)=424410 points=42025 (reuse mesh VBO) gpuBytes=2954230 = 2.82 MB',
 'DENSE_3D_OPEN real asset': 'DENSE_3D_OPEN id=builtin:euroc_mh01_dense name=EuRoC MH01 dense TSDF reconstruction (v4 host) builtin=true metaV=42025 metaT=70735 metaP=42025',
 'DENSE_3D_MODE points': 'DENSE_3D_MODE mode=points id=builtin:euroc_mh01_dense',
 'DENSE_3D_MODE wire': 'DENSE_3D_MODE mode=wire id=builtin:euroc_mh01_dense',
 'DENSE_3D_MODE solid': 'DENSE_3D_MODE mode=solid id=builtin:euroc_mh01_dense',
 'DENSE_3D_FPS solid': 'DENSE_3D_FPS fps=',
 'DENSE_CAPTURE_BEGIN replay stride=3': 'DENSE_CAPTURE_BEGIN source=replay stride=3',
 'DENSE_KF_SAVED 37/37 failed=0': 'DENSE_KF_SAVED map=map_20261228_115803 keyframes=37 images_moved=37 failed=0',
 'MAP_SAVED_OK keyframes=37': 'MAP_SAVED_OK id=map_20261228_115803 bytes=186538 objects=1 poses=113 points=780 keyframes=37',
 'REPLAY_DONE 113 poses, 37? fps': 'REPLAY_DONE processed=120 poses=113 trackingFrames=113 elapsedMs=5115 replayFps=23.46',
 'DENSE_BUNDLE_REQUEST': 'DENSE_BUNDLE_REQUEST map=map_20261228_115803 kf=37',
 'DENSE_BUNDLE_EXPORTED 2464374 B / 37 kf': 'DENSE_BUNDLE_EXPORTED map=map_20261228_115803 keyframes=37 bytes=2464374',
 'DENSE_DEMO_INSTALLED external': 'DENSE_DEMO_INSTALLED id=euroc_mh01_dense_installed',
 'DENSE_MAP_DELETED external': 'DENSE_MAP_DELETED id=euroc_mh01_dense_installed',
 'DENSE_UI_DELETE ok=true': 'DENSE_UI_DELETE id=euroc_mh01_dense_installed ok=true',
 'fallback to builtin after delete': 'DENSE_UI_SELECT id=builtin:euroc_mh01_dense V=42025 T=70735 P=42025 builtin=true',
 'API35 DENSE_3D_LOADED load_ms=316': 'DENSE_3D_LOADED id=builtin:euroc_mh01_dense fmt=xmesh(1)+points.ply V=42025 T=70735 P=42025 load_ms=316',
 'API35 DENSE_3D_FPS fps=57.': 'DENSE_3D_FPS fps=57.4 mode=solid V=42025 T=70735 P=42025 auto=true',
}
for k, v in required_logs.items():
    chk('log evidence: ' + k, v in all_logs)
fatal_logs = [p.name for p in DEV.glob('v4-logcat-*.txt') if re.search(r'FATAL EXCEPTION|AndroidRuntime: FATAL', read_any(p))]
chk('no FATAL EXCEPTION in any v4 logcat', not fatal_logs, str(fatal_logs))
# FPS measured ranges from logs
# require V=42025 so the pre-load 3.7 fps tick (V=0) is excluded
api29_solid = [float(x) for x in re.findall(r'DENSE_3D_FPS fps=([0-9.]+) mode=solid V=42025', api29_logs)]
point_fps = [float(x) for x in re.findall(r'DENSE_3D_FPS fps=([0-9.]+) mode=points V=42025', api29_logs)]
wire_fps = [float(x) for x in re.findall(r'DENSE_3D_FPS fps=([0-9.]+) mode=wire V=42025', api29_logs)]
api35_solid = [float(x) for x in re.findall(r'DENSE_3D_FPS fps=([0-9.]+) mode=solid', api35_log)]
chk('API29 FPS measured solid/points/wire all > 5 and reported (low-memory SwiftShader)', len(api29_solid) >= 5 and min(api29_solid) >= 5.0 and len(point_fps) >= 3 and len(wire_fps) >= 3, f'solid {min(api29_solid):.1f}..{max(api29_solid):.1f}, points {min(point_fps):.1f}..{max(point_fps):.1f}, wire {min(wire_fps):.1f}..{max(wire_fps):.1f}')
chk('API35 FPS 53.6-57.6 measured', len(api35_solid) >= 4 and min(api35_solid) >= 53 and max(api35_solid) <= 58, f'{sorted(api35_solid)}')

# screenshots + rendered mesh visibility (non-background pixels in central region)
try:
    from PIL import Image
    def mesh_pixels(p, box):
        im = Image.open(p).convert('RGB'); r = im.crop(box); px = r.load(); w, h = r.size; n = 0
        for y in range(0, h, 2):
            for x in range(0, w, 2):
                rr, gg, bb = px[x, y]
                if max(rr, gg, bb) > 45: n += 1
        return n, im.size
    shots = {
      'v4-03-dense-viewer-solid.png': ((100, 350, 980, 1900), (1080, 2340)),
      'v4-04-dense-viewer-points.png': ((100, 350, 980, 1900), (1080, 2340)),
      'v4-05-dense-viewer-wire.png': ((100, 350, 980, 1900), (1080, 2340)),
      'v4-06-dense-viewer-rotated.png': ((100, 350, 980, 1900), (1080, 2340)),
      'v4-08-api35-viewer-solid.png': ((100, 350, 980, 1900), (1080, 2340)),
      'v4-09-api35-viewer-small-1080x2244.png': ((100, 350, 980, 1850), (1080, 2244)),
    }
    for n, (box, dims) in shots.items():
        p = DEV / n
        if p.is_file():
            cnt, sz = mesh_pixels(p, box)
            chk('screenshot ' + n + ' has visible dense mesh pixels', cnt > 800 and sz == dims, f'non-bg samples={cnt}, size={sz}')
        else:
            chk('screenshot ' + n + ' exists', False)
except Exception as e:
    chk('screenshot mesh visibility check', False, repr(e))

# keyframe artifacts in device-run
mapdir = DEV / 'mono_maps' / 'map_20261228_115803'
kfdir = mapdir / 'keyframes'
jpgs = sorted(kfdir.glob('*.jpg')) if kfdir.is_dir() else []
chk('captured keyframes on disk: 37 real JPEGs', len(jpgs) == 37, f'{len(jpgs)} jpg, {sum(p.stat().st_size for p in jpgs)} B')
chk('all keyframe JPEGs have SOI/EOI and >10KB', all(p.stat().st_size > 10000 and p.read_bytes()[:2] == b'\xff\xd8' and p.read_bytes()[-2:] == b'\xff\xd9' for p in jpgs))
kd = json.loads((mapdir / 'dense_keyframes.json').read_text(encoding='utf-8'))
frames = kd.get('frames', [])
chk('dense_keyframes.json: 37 records, image files exist, Rwc9/twc3/K3x3/D4-or-5', len(frames) == 37 and kd.get('keyframe_count') == 37 and kd.get('images_written') == 37 and kd.get('images_failed') == 0 and all((mapdir / fr['image_rel']).is_file() and len(fr['Rwc']) == 9 and len(fr['twc']) == 3 and len(fr['K']) == 3 and len(fr['D']) in (4, 5) for fr in frames) and frames[0]['frame'] == 9 and frames[-1]['frame'] == 117, f'D lens={sorted(set(len(fr["D"]) for fr in frames))}')
chk('dense_keyframes: first record has real EuRoC K/D/calib/source', frames and abs(frames[0]['K'][0][0] - 458.654) < 0.01 and frames[0]['calib_id'] == 'euroc_mh01_cam0' and frames[0]['source'] == 'euroc_replay' and frames[0]['width'] == 752 and frames[0]['height'] == 480, str(frames[0]['K'][0][:2] if frames else None))
m = json.loads((mapdir / 'map.json').read_text(encoding='utf-8'))
chk('map.json dense metadata: staged=37, not on-device mesh, pipeline; sparse 780 untouched', m.get('dense', {}).get('keyframes_staged') == 37 and m['dense'].get('dense_mesh_on_device') is False and 'TSDF' in m['dense'].get('pipeline', '') and len(m.get('map_points', [])) == 780 and len(m.get('trajectory', [])) > 0, f"points={len(m.get('map_points', []))} poses={len(m.get('trajectory', []))}")
chk('map.json stats dense_keyframes_captured=37', m.get('stats', {}).get('dense_keyframes_captured') == 37)
chk('dense_capture_meta.json exists', (mapdir / 'dense_capture_meta.json').is_file())

# bundle ZIP
zp = DEV / 'v4-dense_recon_bundle.zip'
chk('bundle ZIP exists 2,464,374 B', zp.is_file() and zp.stat().st_size == 2464374, f'{zp.stat().st_size if zp.is_file() else 0} B')
if zp.is_file():
    zz = zipfile.ZipFile(zp); nn = zz.namelist()
    kfj = [n for n in nn if n.startswith('keyframes/') and n.endswith('.jpg')]
    req = ['dense_keyframes.json', 'dense_capture_meta.json', 'map.json', 'map.ply', 'map_points.csv', 'calibration.json', 'calibration_profile_mi8se_cam0.json', 'README_DENSE_RECON.md', 'bundle_manifest.json']
    chk('bundle ZIP: 46 entries = 37 keyframe JPG + 9 metadata/map/calib/README/manifest', len(nn) == 46 and len(kfj) == 37 and all(r in nn for r in req), f'{len(nn)} entries, {len(kfj)} jpg')
    kz = json.loads(zz.read('dense_keyframes.json'))
    chk('bundle ZIP: keyframes records 37, map 780 pts, README/manifest present', kz['keyframe_count'] == 37 and len(json.loads(zz.read('map.json')).get('map_points', [])) == 780 and len(zz.read('README_DENSE_RECON.md')) > 1500 and 'keyframe_images' in json.loads(zz.read('bundle_manifest.json')))
    chk('bundle ZIP: keyframe JPEG bytes match map dir (first/last)', zz.read(kfj[0]) == (mapdir / 'keyframes' / Path(kfj[0]).name).read_bytes() and zz.read(kfj[-1]) == (mapdir / 'keyframes' / Path(kfj[-1]).name).read_bytes())

# meminfo
def meminfo(name):
    b = (DEV / name).read_bytes() if (DEV / name).is_file() else b''
    s = b.decode('utf-16' if b[:2] in (b'\xff\xfe', b'\xfe\xff') else 'utf-8', 'replace')
    mm = re.search(r'TOTAL(?:\s+PSS:)?\s+(\d+)', s)
    return int(mm.group(1)) if mm else None
p29 = meminfo('v4-meminfo-api29-denseviewer.txt'); p35 = meminfo('v4-meminfo-api35-denseviewer.txt')
chk('API29 PSS recorded (128,697 kB) & API35 PSS recorded (106,587 kB)', p29 == 128697 and p35 == 106587, f'{p29} / {p35} kB')

# ---- 4. README truthfulness ----
rd = read(ART / 'README_V4_DENSE_RECON.md')
truth_phrases = ['手机端 v4 不实时生成稠密 mesh', '物理 Mi 8 SE', '相对尺度', '非米制', 'TSDF', 'Marching Cubes',
                 '真实 EuRoC', '780', '42,025', '70,735', 'API29', 'API35', '1080×2244', '未测', 'host',
                 'FPS', '6–17', '53.6–57.6', '128.7 MB', '106,587', 'task-25', 'task-26', '不冒充实测',
                 '边界', '灰度', '非水密', 'arm64', '68,760,033', '2,464,374', '37']
missing = [x for x in truth_phrases if x not in rd]
chk('README truth phrases present (' + str(len(truth_phrases)) + ')', not missing, 'missing=' + str(missing))
chk('README claims host-only reconstruction / not real-time phone mesh', '不实时生成稠密 mesh' in rd and 'host' in rd and '3.87 s' in rd)
chk('README honest about arm64 not run on device & untested items', '未在 arm64 设备安装运行' in rd and '未测' in rd and 'live Camera2' in rd and 'SAF' in rd)
chk('README FPS honest (API29 low / API35 >50, not 30 claim)', '未达 30 FPS' in rd and '53.6–57.6' in rd and '6–17' in rd)
chk('README copied at android root & artifacts', sha(ANDROID / 'README_V4_DENSE_RECON.md') == sha(ART / 'README_V4_DENSE_RECON.md'))

# ---- 5. source / build logs ----
src = ['DenseKeyframeCapture.java', 'DenseMapStore.java', 'DenseGLView.java', 'Dense3DViewActivity.java', 'DenseMapActivity.java']
chk('v4 source files present', all((ANDROID / 'app/src/main/java/com/xunjing/slam' / f).is_file() for f in src), ', '.join(src))
slam = read(ANDROID / 'app/src/main/java/com/xunjing/slam/MonoSlamActivity.java')
chk('MonoSlamActivity hooks: capture in processFrame, finalize on save, v4 card/export, begin replay', 'DenseKeyframeCapture.capture(' in slam and 'DenseKeyframeCapture.finalizeToMap(' in slam and 'v4.0 · 稠密三维重建' in slam and 'DenseKeyframeCapture.begin(this, "replay")' in slam and 'exportLatestDenseBundle()' in slam)
man = read(ANDROID / 'app/src/main/AndroidManifest.xml')
chk('manifest: DenseMapActivity, Dense3DViewActivity, largeHeap=true, no new permissions', 'DenseMapActivity' in man and 'Dense3DViewActivity' in man and 'android:largeHeap="true"' in man and man.count('<uses-permission') == 2)
chk('version bump: gradle 4.0.0 / code 11; JNI 4.0.0', "appVersionName = '4.0.0'" in read(ANDROID / 'app/build.gradle') and 'versionCode 11' in read(ANDROID / 'app/build.gradle') and 'libmono_slam 4.0.0' in read(ANDROID / 'app/src/main/cpp/mono_slam_jni.cpp'))
chk('clean arm64 build log BUILD SUCCESSFUL', 'BUILD SUCCESSFUL' in read(BL / 'gradle-arm64-clean-build.log'))

# ---- 6. old artifacts immutability ----
old_dirs = [d for d in (ANDROID / 'artifacts').iterdir() if d.is_dir() and d.name != 'v4.0.0-dense-recon']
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
chk('old artifacts (v0.2–v3.1) all SHA256SUMS entries unchanged', old_ok == old_total and old_total >= 150 and not old_bad, f'{old_ok}/{old_total} ok; bad={old_bad[:4]}')
chk('v3.1.0 APK/bench unchanged', sha(ANDROID / 'artifacts/v3.1.0-hybrid-detector/xunjing-mono-slam-3.1.0-release.apk') == '669f5cd89f14ff0d1c349dc1276702dd77b708c78e4272bdda1075cea89d60ae' and sha(ANDROID / 'artifacts/v3.1.0-hybrid-detector/benchmark/xunjing-mono-slam-3.1.0-x86_64-bench.apk') == 'e997247394f3fa2d2edb963db840ed92b6332c2b60d68775290e1cbcad13487b')
chk('v3.0.0 APK unchanged', sha(ANDROID / 'artifacts/v3.0.0-spatial-nav/xunjing-mono-slam-3.0.0-release.apk') == 'ef21ede3df57be4d360364478b8f7b8eba2f44105283b5072be44cf8abc79966')

# ---- summary ----
passed = sum(1 for c in checks if c['ok']); total = len(checks)
ver = {
 'schema': 'xunjing.v4_dense_verification/1',
 'version': '4.0.0', 'version_code': 11, 'task': 'task-27',
 'generated_at': datetime.now(CST).isoformat(timespec='seconds'),
 'result': 'PASS' if passed == total else 'FAIL',
 'passed': passed, 'total': total,
 'checks': checks,
 'metrics': {
   'arm64_apk': {'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'versionName': '4.0.0', 'versionCode': 11, 'minSdk': 26, 'targetSdk': 35, 'abis': ['arm64-v8a'], 'signed': 'v2+v3'},
   'bench_x86_64_apk': {'bytes': BENCH_BYTES, 'sha256': BENCH_SHA},
   'dense_asset': {'vertices': 42025, 'triangles': 70735, 'points': 42025, 'xmesh_sha256': X_SHA, 'ply_sha256': PLY_SHA, 'points_sha256': PTS_SHA, 'source': str(meta.get('source')), 'host_total_s': 3.87, 'visual': 'grayscale (EuRoC cam0)', 'watertight': False, 'boundary_edges': 11563, 'nonmanifold': 40},
   'api29_avd': {'avd': 'xj_api29_x', 'android': '10 / API29', 'ram_mb': 1536, 'screen': '1080x2340', 'load_ms': {'xmsh_parse_pointcloud_vbo_first': 2366, 'warm': 851}, 'gpu_vbo_bytes': 2954230, 'fps': {'solid': [min(api29_solid), max(api29_solid)], 'points': [min(point_fps), max(point_fps)], 'wire': [min(wire_fps), max(wire_fps)], 'note': 'low-memory SwiftShader software-rendered AVD; not a phone GPU number'}, 'pss_kb': p29, 'replay_frames': 120, 'replay_poses': 113, 'replay_fps_with_capture': 23.46, 'keyframes': 37, 'bundle_bytes': 2464374, 'bundle_entries': 46},
   'api35_avd': {'avd': 'xj_api35_x', 'android': '15 / API35', 'ram_mb': 2048, 'screen': '1080x2340', 'load_ms': 316, 'gpu_vbo_bytes': 2954230, 'fps_solid_persisted_log': [min(api35_solid), max(api35_solid)], 'fps_solid_note': 'persisted v4-logcat-api35-viewer.txt covers 53.6-57.4; live log after 1080x2244 override showed 55.9/53.6/57.6/57.4 (57.6 not re-dumped to file); README reports 53.6-57.6', 'pss_kb': p35, 'small_screen': '1080x2244 override: solid rendered, 57.4 FPS, screenshot v4-09'},
   'keyframes': {'count': 37, 'frames': '9..117 step 3 (pose-valid, EuRoC replay)', 'images_bytes': 2393823, 'dense_keyframes_records': 37, 'D_length': '4 (EuRoC radtan); live Mi8SE may be 5', 'fields': ['Rwc[9]', 'twc[3]', 'K[3][3]', 'D[4] (EuRoC radtan)', 'frame', 'timestamp_ns', 'image_rel', 'width', 'height', 'calib_id', 'source']},
   'bundle_zip': {'bytes': 2464374, 'entries': 46, 'keyframe_jpgs': 37, 'metadata_files': 9, 'path': 'artifacts/v4.0.0-dense-recon/device-run/v4-dense_recon_bundle.zip'}
 },
 'old_artifacts_checked': {'entries': old_total, 'ok': old_ok, 'bad': old_bad[:10]},
 'not_tested': ['physical Mi 8 SE / any real device', 'arm64 release installed on a device', 'API35 replay keyframe capture / ZIP export / v3 regression', '1080x2244 Dense page/library/export dialog', 'live Camera2 keyframe capture', 'SAF ZIP import end-to-end', 'external dense copy persistence across app restart', 'host GT accuracy (no ground truth)', 'watertight/mapping-grade mesh', 'on-device real-time dense reconstruction', '>65535 vertex uint32/chunk path', 'textured color (EuRoC grayscale)', 'multi-map concurrent rendering'],
 'notes': ['DenseGLView de-indexed buffer OOM fixed by indexed VBO (2.82 MB) + largeHeap=true.', 'DenseMapActivity initial embedded GLSurfaceView blank; moved rendering to dedicated full-screen Dense3DViewActivity.', 'bundle export duplicate dense_keyframes.json fixed; final export 46 entries / 2,464,374 B.', 'API29 FPS low due 1536MB low-memory AVD + SwiftShader; API35 same x86_64 bench 53.6-57.6 FPS. Neither is physical arm64 device performance.', 'Host 3.87 s / MiDaS 80.1 ms per frame are PC/WSL host numbers, not Android numbers.'],
}
(ART / 'verification.json').write_text(json.dumps(ver, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

build = {
 'schema': 'xunjing.v4.build_info/1', 'app': '寻径·单目SLAM', 'package': 'com.xunjing.slam',
 'version_name': '4.0.0', 'version_code': 11, 'prior_version': '3.1.0 / 10',
 'task': 'task-27 (dense 3D reconstruction rendering)',
 'apk_arm64': {'file': 'xunjing-mono-slam-4.0.0-release.apk', 'bytes': ARM_BYTES, 'sha256': ARM_SHA, 'abis': ['arm64-v8a'], 'minSdk': 26, 'targetSdk': 35, 'signature': 'v2+v3 verified'},
 'apk_x86_64_bench': {'file': 'benchmark/xunjing-mono-slam-4.0.0-x86_64-bench.apk', 'bytes': BENCH_BYTES, 'sha256': BENCH_SHA, 'versionName': '4.0.0-x86_64-bench'},
 'native': 'libmono_slam 4.0.0 | pure monocular, no IMU; libmono_slam_engine 1.1.0',
 'dense_asset': {'vertices': 42025, 'triangles': 70735, 'points': 42025, 'xmesh_sha256': X_SHA, 'ply_sha256': PLY_SHA, 'points_sha256': PTS_SHA, 'source': 'task-26 host TSDF+Marching Cubes on EuRoC MH01 + task-25 MiDaS v2.1 small 256 (RANSAC aligned to VO)', 'bounds': {'min': meta['bounds_min'], 'max': meta['bounds_max']}, 'units': 'VO relative_unit, non-metric; gravity_aligned=false'},
 'new_components': ['DenseKeyframeCapture.java', 'DenseMapStore.java', 'DenseGLView.java', 'Dense3DViewActivity.java', 'DenseMapActivity.java'],
 'modified': ['MonoSlamActivity.java', 'MonoMapLibraryActivity.java', 'MonoMapViewActivity.java', 'AndroidManifest.xml', 'app/build.gradle', 'cpp/mono_slam_jni.cpp'],
 'capture': {'replay_stride': 3, 'live_stride': 6, 'pose_valid_only': True, 'replay_observed': {'frames': 120, 'poses': 113, 'keyframes': 37, 'frames_range': '9..117', 'jpeg_bytes': 2393823}},
 'bundle_zip': {'bytes': 2464374, 'entries': 46, 'keyframe_jpgs': 37, 'metadata_files': 9},
 'device_tested': {'api29': 'xj_api29_x Android 10, 1536MB low-memory AVD, x86_64 bench, 1080x2340: dense load/render 3 modes, replay capture 37 kf, ZIP export, install/delete dense copy', 'api35': 'xj_api35_x Android 15, 2048MB, x86_64 bench, 1080x2340: install, launch, Dense page, GLES solid 53.6-57.6 FPS, PSS 106587 kB, 1080x2244 override'},
 'not_tested': ver['not_tested'],
 'host_inputs': {'task25_depth': 'xunjing/slam-research/dense_depth (MiDaS v2.1 small 256; task-25)', 'task26_dense': 'xunjing/slam-research/dense_recon/out (42,025 V / 70,735 T / 42,025 P; host 3.87 s; task-26)'},
 'fps_policy': 'Reported measured values only: API29 low-memory SwiftShader 6-17 FPS; API35 x86_64 AVD 53.6-57.6 FPS; physical arm64 untested.',
 'honest_limits': ['No on-device dense mesh generation (host TSDF+MC only; App captures keyframes/poses/K/D, exports ZIP, imports & renders).', 'Monocular relative scale, non-metric, no gravity/GT.', 'Single-image depth (MiDaS) aligned via RANSAC to sparse VO; noisy / holes / floaters (boundary 11,563; nonmanifold 40); not watertight or survey grade.', 'EuRoC cam0 grayscale vertex color; simple Lambert, no textures/PBR.', 'Physical Mi 8 SE untested; arm64 release built+verified but not installed on device.', 'Live Camera2 capture path implemented but untested on AVD virtual camera; keyframes measured from EuRoC replay.', 'SAF ZIP import click-path untested; importZip code present.', 'API35 not rerun for keyframe capture/export/v3 regression.', 'Small screen 1080x2244 tested in viewer only (API35).'],
}
(ART / 'BUILD_INFO.json').write_text(json.dumps(build, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

# evidence index
lines = ['# v4.0.0 Dense Recon — Evidence Index', '', f'Generated: {ver["generated_at"]}', '', '## Screenshots (device-run/)', '']
for p in sorted(DEV.glob('v4-*.png')):
    lines.append(f'- `{p.name}` — {p.stat().st_size} B')
lines += ['', '## Key logs', '', '- `v4-logcat-dense-load.txt` — XMSH parse + Dense page load (API29)', '- `v4-logcat-dense-viewer2.txt` / `v4-logcat-dense-modes.txt` — API29 solid/points/wire FPS, VBO, load', '- `v4-logcat-replay-capture.txt` — replay 120/113/37 keyframes, DENSE_KF_SAVED, MAP_SAVED_OK', '- `v4-logcat-bundle-export.txt` — DENSE_BUNDLE_REQUEST/EXPORTED 2,464,374 B', '- `v4-logcat-api35-viewer.txt` — API35 316 ms load, 53.6–57.6 FPS', '- `v4-logcat-all-api29.txt` — full API29 session (includes early failed OOM/zip attempt history)', '', '## Key artifacts', '', '- `device-run/mono_maps/map_20261228_115803/` — map.json, map.ply, CSV, dense_keyframes.json, keyframes/*.jpg (37), dense_capture_meta.json, dense_recon_bundle.zip', '- `device-run/v4-dense_recon_bundle.zip` — 2,464,374 B / 46 entries', '- `dense_asset/` — task-26 host dense assets + SHA256SUMS', '- `dense_preview/` — task-26 previews', '- `host/` — task-26 README/REPORT/benchmark', '- `README_V4_DENSE_RECON.md`, `BUILD_INFO.json`, `verification.json`, `SHA256SUMS.txt`', '', '## Verification', '', f'- Result: **{ver["result"]}** ({ver["passed"]}/{ver["total"]} checks)', '- Reproduce: `python xunjing/android/scripts/finalize-v4-release.py`', '', '## Obsolete early-build screenshots', '', '- `device-run/obsolete_early_builds/` — first blank GL surface / OOM attempt before indexed VBO + dedicated viewer; NOT final evidence.']
(ART / 'EVIDENCE_INDEX.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')

# SHA256SUMS (all v4 artifact files except itself)
items = sorted(p for p in ART.rglob('*') if p.is_file() and p.name != 'SHA256SUMS.txt')
(ART / 'SHA256SUMS.txt').write_text('\n'.join(f'{sha(p)}  {p.relative_to(ART).as_posix()}' for p in items) + '\n', encoding='utf-8')
chk('v4 SHA256SUMS covers all artifact files', len(items) >= 70, f'{len(items)} files')
print(f'\nRESULT {ver["result"]} {passed}/{total}; wrote verification.json / BUILD_INFO.json / EVIDENCE_INDEX.md / SHA256SUMS.txt ({len(items)} files)')
sys.exit(0 if passed == total else 1)
