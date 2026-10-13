if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import json,subprocess,time,hashlib
R=Path(__file__).resolve().parents[1];W=R.parent;A=W/'autoaim-p4-tracker-integration-v1';B=A/'build-003';out=R/'build-003'
if out.exists():raise SystemExit('Build exists')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2);f.write('\n')
m=json.loads((B/'BUILD_MANIFEST.json').read_text());c=next(j['command']for j in m['jobs']if j['name']=='main');c=c[:c.index('-c')];c[1:1]=['-I'+str(R/'wrapper')]
l=next(j['command']for j in m['jobs']if j['name']=='link')
jobs=[]
for name,source,defines in [('main',R/'wrapper/main.cpp',[]),('fault_main',R/'wrapper/main.cpp',['-DRMCS_P4_TEST_FAULTS']),('helper',R/'tests/test_init_transaction.cpp',['-fsanitize=address,undefined','-fno-omit-frame-pointer'])]:
 obj=out/(name+'.o');jobs.append({'name':name+'_compile','command':c+defines+['-c',str(source),'-o',str(obj)]})
 link=[str(obj)if x==str(B/'main.o')else x for x in l];link[link.index('-o')+1]=str(out/('actor'if name=='main'else name));
 if name=='helper':link.insert(1,'-fsanitize=address,undefined')
 jobs.append({'name':name+'_link','command':link})
files={}
for folder in [R/'wrapper',R/'tests']:
 for p in folder.rglob('*'):
  if p.is_file()and '__pycache__'not in p.parts:files[str(p)]=sha(p)
for p in [Path(__file__),A/'FINAL_SOURCE_OUTPUT_FREEZE.json',A/'PRERUN_SEAL.json',B/'BUILD_MANIFEST.json']:files[str(p)]=sha(p)
for j in jobs:
 for x in j['command']:
  p=Path(x)
  if p.is_file():files[str(p)]=sha(p)
out.mkdir();dump(out/'PREBUILD_SEAL.json',{'files':files,'jobs':jobs,'scope':'Two wrapper-only TUs (normal/fault), one ASan/UBSan pure helper; all P4/Robot/kernel/PnP original objects unchanged. No actor runtime.'})
results=[]
for j in jobs:
 start=time.monotonic()
 with(out/(j['name']+'.log')).open('x')as log:p=subprocess.run(['nice','-n','10',*j['command']],stdout=log,stderr=subprocess.STDOUT,timeout=180)
 results.append(dict(j,exit=p.returncode,elapsed_s=time.monotonic()-start))
 if p.returncode:dump(out/'BUILD_FAILURE.json',{'jobs':results});raise SystemExit('Failed '+j['name'])
for p,h in files.items():
 if sha(p)!=h:raise RuntimeError('Source drift '+p)
dump(out/'BUILD_MANIFEST.json',{'jobs':results,'outputs':{str(out/n):sha(out/n)for n in ['actor','fault_main','helper']},'prebuild_sha256':sha(out/'PREBUILD_SEAL.json')})
print('Built only; no runtime')
