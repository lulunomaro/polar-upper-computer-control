if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import json,hashlib,time,subprocess
R=Path(__file__).resolve().parents[1];W=R.parent;OLD=W/'autoaim-p4-tracker-rc-v1';out=R/'build-001'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2);f.write('\n')
if out.exists():raise SystemExit('Existing build; no overwrite/retry')
m=json.loads((OLD/'build-003/BUILD_MANIFEST.json').read_text());c=next(j['command']for j in m['jobs']if j['name']=='main_compile');l=next(j['command']for j in m['jobs']if j['name']=='main_link')
c=[str(R/'wrapper/main.cpp')if x==str(OLD/'wrapper/main.cpp')else str(out/'main.o')if x==str(OLD/'build-003/main.o')else x for x in c];c.insert(1,'-DRMCS_P4_FIXED_PROBE')
l=[str(out/'main.o')if x==str(OLD/'build-003/main.o')else x for x in l];l[l.index('-o')+1]=str(out/'actor')
files={str(p):sha(p)for p in [Path(__file__),R/'wrapper/main.cpp',R/'MAIN_ONLY.patch',OLD/'wrapper/main.cpp',OLD/'build-003/BUILD_MANIFEST.json']}
for command in [c,l]:
 for x in command:
  if Path(x).is_file():files[x]=sha(x)
out.mkdir();dump(out/'PREBUILD_SEAL.json',{'files':files,'commands':[c,l],'scope':'One wrapper main TU and link only; all prior algorithm/config objects unchanged; zero actor execution'})
results=[]
for name,command in [('compile',c),('link',l)]:
 t=time.monotonic()
 with(out/(name+'.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*command],stdout=f,stderr=subprocess.STDOUT,timeout=180)
 results.append({'name':name,'command':command,'elapsed_s':time.monotonic()-t,'exit':p.returncode})
 if p.returncode:dump(out/'BUILD_FAILURE.json',results);raise SystemExit('Build failed')
for p,h in files.items():
 if sha(p)!=h:raise RuntimeError('Build input drift '+p)
dump(out/'BUILD_MANIFEST.json',{'jobs':results,'files':files,'outputs':{str(out/n):sha(out/n)for n in ['main.o','actor']}})
print('BUILT, not run',flush=True)
