"""Exercise the actual launcher and UI on the dedicated AVD, no injected activity."""
import subprocess as sp,sys,time,re,xml.etree.ElementTree as ET
from pathlib import Path
api=sys.argv[1]
serial='emulator-'+{'29':'5560','35':'5562'}[api]
dst=Path(__file__).resolve().parent
root=dst.parents[1]
pkg='com.xunjing.slam'
apk=root/'视觉仓储_手机采集APK/v20.0.0-stream/xunjing-v20-x86_64.apk'
def adb(*args):return sp.check_output([root/'.toolchains/sdk/platform-tools/adb.exe','-s',serial,*args],timeout=90)
def sh(*args):return adb('shell',*args).decode('utf8','replace')
def tap(name):
    for _ in range(3):
        sh('uiautomator','dump','/sdcard/xj20.xml')
        data=adb('exec-out','cat','/sdcard/xj20.xml')
        if not data.startswith(b'<?xml'):continue
        nodes=list(ET.fromstring(data).iter('node'))
        for el in nodes:
            if name in el.get('text','') and el.get('clickable')=='true':
                x,y,r,b=map(int,re.findall(r'\d+',el.get('bounds')))
                sh('input','tap',str((x+r)//2),str((y+b)//2))
                time.sleep(.8);return
        print([n.get('text','')[:18] for n in nodes if n.get('text')][:10])
    raise ValueError(name)
def logs():
    data=adb('logcat','-d','--pid='+pid,'-v','raw','XJ20:I','AndroidRuntime:E','*:S').decode('utf8','replace')
    data='\n'.join(l.rstrip() for l in data.splitlines() if l.strip())+'\n'
    (dst/f'api{api}.txt').write_bytes(data.encode())
    if 'FATAL EXCEPTION' in data or 'FAIL' in data or 'stream:' in data:raise RuntimeError(data[-800:])
    return data
def capture(name):
    (dst/f'{name}{api}.png').write_bytes(adb('exec-out','screencap','-p'))
assert sh('getprop','ro.build.version.sdk').strip()==api
if 'resume' not in sys.argv:
    assert b'Success' in adb('install','-r','-g',apk)
    sh('am','force-stop',pkg)
    print(sh('am','start','-W','-n',pkg+'/.MonoSlamActivity'),flush=True)
    time.sleep(3)
    sh('input','tap','920','200' if api=='35' else '130')
    time.sleep(1)
    tap('实时 VIO')
    tap('双传感回放')
pid=sh('pidof',pkg).strip()
for i in range(140):
    data=logs()
    if 'RETURN frames=' in data:break
    time.sleep(2)
else:raise TimeoutError('replay')
time.sleep(1);capture('replay')
tap('实时相机')
time.sleep(23)
assert sh('pidof',pkg).strip()==pid and '.StreamActivity' in sh('dumpsys','activity','activities')
capture('live')
sh('input','keyevent','4')
time.sleep(2)
data=logs()
assert sh('pidof',pkg).strip()==pid and data.count('STOP frames=')>=2
assert 'Fatal signal' not in adb('logcat','-b','crash','--pid='+pid,'-d').decode(errors='replace')
print('\n'.join(line for line in data.splitlines() if line.startswith(('STOP','SEM','FORWARD','RETURN','LIVE','STATS')))[:2100])
