import subprocess as sp,sys,time,re,xml.etree.ElementTree as E
from pathlib import Path
api=sys.argv[1]
serial='emulator-'+{'29':'5560','35':'5562'}[api]
dst=Path(__file__).resolve().parent
root=dst.parents[1]
pkg='com.xunjing.slam'
def adb(*args):
 return sp.check_output([root/'.toolchains/sdk/platform-tools/adb.exe','-s',serial,*args],timeout=90)
def shell(*args):return adb('shell',*args).decode('utf8','replace')
def ui():
 shell('uiautomator','dump','/sdcard/bc19.xml')
 return E.fromstring(adb('exec-out','cat','/sdcard/bc19.xml'))
def tap(text):
 for attempt in range(3):
  nodes=list(ui().iter('node'))
  for n in nodes:
   if text in n.get('text','') and n.get('clickable')=='true':
    x,y,r,b=map(int,re.findall(r'\d+',n.get('bounds')))
    shell('input','tap',str((x+r)//2),str((y+b)//2))
    time.sleep(1)
    return
  print([n.get('text','')[:22] for n in nodes if n.get('text')][:22],flush=True)
  if text.startswith('仓库'):shell('input','swipe','525','1700','525','950','400')
 raise RuntimeError(text)
assert shell('getprop','ro.build.version.sdk').strip()==api
