"""Retry API29 Camera2 live only; capture XJ20 + Camera2 disconnect evidence."""
import subprocess as sp, sys, time, re, xml.etree.ElementTree as ET
from pathlib import Path
serial='emulator-5560'; root=Path(__file__).resolve().parents[2]; pkg='com.xunjing.slam'
def adb(*a): return sp.check_output([root/'.toolchains/sdk/platform-tools/adb.exe','-s',serial,*a],timeout=90)
def sh(*a): return adb('shell',*a).decode('utf8','replace')
def dump(name):
    sh('uiautomator','dump',f'/sdcard/{name}.xml')
    return ET.fromstring(adb('exec-out','cat',f'/sdcard/{name}.xml'))
def tap_text(name, exact=False):
    nodes=[]
    for attempt in range(4):
        try: nodes=list(dump('xj20live').iter('node'))
        except Exception: time.sleep(1.2); continue
        hits=[n for n in nodes if (n.get('text','')==name if exact else name in n.get('text','')) and n.get('clickable')=='true']
        if not hits: hits=[n for n in nodes if (n.get('text','')==name if exact else name in n.get('text',''))]
        if hits:
            x,y,r,b=map(int,re.findall(r'\d+',hits[0].get('bounds')))
            sh('input','tap',str((x+r)//2),str((y+b)//2)); time.sleep(1.1); return True
        time.sleep(.4)
    print('MISS',name,[n.get('text','')[:24] for n in nodes if n.get('text','')][:16],flush=True); return False
# ensure app alive and main
sh('am','force-stop',pkg); time.sleep(.4)
print(sh('am','start','-W','-n',pkg+'/.MonoSlamActivity').strip()[-200:],flush=True); time.sleep(3)
# open More using the coordinates from device.py for API29
sh('input','tap','920','130'); time.sleep(1.2)
if not tap_text('实时 VIO'):
    sh('input','swipe','540','1800','540','600','300'); time.sleep(.5); tap_text('实时 VIO')
if not tap_text('实时相机'):
    print('could not enter stream',flush=True); sys.exit(2)
sh('logcat','-c')
time.sleep(22)
print('pid',sh('pidof',pkg).strip(),flush=True)
print(sh('dumpsys','activity','activities')[:3000],flush=True)
out=adb('logcat','-d','--pid='+sh('pidof',pkg).strip(),'-v','raw','XJ20:I','AndroidRuntime:E','*:S').decode('utf8','replace')
(root/'docs/v20/live29_retry.txt').write_text(out,encoding='utf8')
print('\n'.join(out.splitlines()[-12:])[-2000:],flush=True)
# camera server errors since logcat clear
full=adb('logcat','-d','-v','time').decode('utf8','replace')
errs=[l for l in full.splitlines() if ('CameraCaptureSession' in l or 'CAMERA_FAIL' in l or 'EmulatedQemuCam' in l or 'CameraService' in l) and ('E/' in l or 'W/' in l or 'onDisconnected' in l or 'CAMERA_ERROR' in l)]
(root/'docs/v20/live29_retry_camera_errors.txt').write_text('\n'.join(errs[-80:]),encoding='utf8')
print('CAMERA ERRS',len(errs)); print('\n'.join(errs[-12:])[:1600],flush=True)
(root/'docs/v20/live29_retry.png').write_bytes(adb('exec-out','screencap','-p'))
