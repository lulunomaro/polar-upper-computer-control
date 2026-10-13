"""Build only three proxies around unchanged original mechanical fixture bodies."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import argparse,json,subprocess,time,sys
R=Path(__file__).resolve().parents[1];W=R.parent
sys.path.insert(0,str(R/'scripts'))
from build import sha,dump
p=argparse.ArgumentParser();p.add_argument('--build',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
b=a.build.resolve();out=a.out.resolve()
if out.exists():raise SystemExit('Output must not exist')
m=json.loads((b/'BUILD_MANIFEST.json').read_text());base=next(j['command']for j in m['jobs']if j['name']=='main');base=base[:base.index('-c')];base.insert(1,'-I'+str(R/'tests_wrapper'))
link=next(j['command']for j in m['jobs']if j['name']=='link')
sources={'lifecycle':W/'association-shadow-audit/lifecycle_shadow.cpp','recorded':W/'tracking-prediction-review/guarded_source/test/tracker_posterior_readiness_test.cpp','motion':W/'association-shadow-audit/motion_shadow.cpp'}
jobs=[]
for n in sources:
 src=R/'tests_wrapper'/(n+'_cache_main.cpp');obj=out/(n+'.o')
 jobs.append({'name':n+'_compile','command':base+['-c',str(src),'-o',str(obj)]})
 c=[str(obj)if x==str(b/'main.o')else x for x in link];c[c.index('-o')+1]=str(out/n);jobs.append({'name':n+'_link','command':c})
files={str(f):sha(f)for f in [*sources.values(),R/'tests_wrapper/cache_model.hpp',Path(__file__),b/'BUILD_MANIFEST.json']}
for j in jobs:
 for x in j['command']:
  f=Path(x)
  if f.is_file():files[str(f)]=sha(f)
out.mkdir();dump(out/'PREBUILD_SEAL.json',{'files':files,'jobs':jobs,'original_bodies':{k:str(v)for k,v in sources.items()},'scope':'Same O2 actual integrated Robot/PnP objects, unchanged fixture bodies; direct versus cache independent process. No inference.'})
results=[]
for j in jobs:
 t=time.monotonic()
 with(out/(j['name']+'.log')).open('x')as log:q=subprocess.run(['nice','-n','10',*j['command']],stdout=log,stderr=subprocess.STDOUT,timeout=180)
 results.append(dict(j,exit=q.returncode,elapsed_s=time.monotonic()-t))
 if q.returncode:dump(out/'BUILD_FAILURE.json',{'jobs':results});raise SystemExit('Failed '+j['name'])
for f,h in files.items():
 if sha(f)!=h:raise RuntimeError('Changed '+f)
dump(out/'BUILD_MANIFEST.json',{'jobs':results,'input_seal':sha(out/'PREBUILD_SEAL.json'),'outputs':{str(out/n):sha(out/n)for n in sources}})
print('Built3 mechanical proxies; not run')
