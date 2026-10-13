from pathlib import Path
import json,subprocess,hashlib,time,os
R=Path(__file__).resolve().parent;W=R.parent;O=W/'autoaim-adjacent-visibility-recovery-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((O/'BUILD_MANIFEST.json').read_text());commands=[]
final=json.loads((O/'SOURCE_FREEZE.json').read_text())
for p,h in list(m['files'].items()):
 rel=str(Path(p).relative_to(O)) if Path(p).is_relative_to(O) else None
 expected=final['files'].get(rel,h)
 if sha(p)!=expected:raise RuntimeError('Final baseline file changed: '+p)
 m['files'][p]=expected

for s,h in json.loads((R/'PROPOSAL_SEAL.json').read_text())['files'].items():
 if sha(W/s)!=h:raise RuntimeError('Proposal changed: '+s)
files={str(p):sha(p)for p in R.rglob('*')if p.is_file()};files.update(m['files'])
(R/'PREBUILD_SEAL.json').open('x').write(json.dumps({'scope':'Before new compilation or model execution; old T2 objects/config source unchanged','files':files},indent=2)+'\n')
(R/'bin').mkdir()
def run(name,cmd,env=None):
 t=time.monotonic()
 with(R/(name+'.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,env=env,timeout=180)
 commands.append({'name':name,'command':cmd,'exit':p.returncode,'seconds':time.monotonic()-t});(R/'BUILD_PROGRESS.json').write_text(json.dumps(commands,indent=2)+'\n');print(name,p.returncode,flush=True)
 if p.returncode:raise RuntimeError('Failed '+name)
c=next(x['command']for x in m['commands']if x['name']=='baseline_compile');incs=[];i=0
while i<len(c):
 if c[i].startswith('-I'):incs.append('-I'+str(R/'source') if c[i]=='-I'+str(O/'baseline_source')else c[i]);i+=1
 elif c[i]=='-isystem':incs+=c[i:i+2];i+=2
 else:i+=1
run('helper_compile',['/usr/bin/g++','-std=c++23','-O1','-g0','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-fno-omit-frame-pointer',*incs,str(R/'test_horizontal.cpp'),'-o',str(R/'bin/helper')])
run('helper_unit',[str(R/'bin/helper')],dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1'))
run('focus_compile',['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror',*incs,'-c',str(R/'focus_main.cpp'),'-o',str(R/'focus_main.o')])
for name,defs in [('isolation',['-DRMCS_HORIZONTAL_INIT_PRESERVE_ORIGINAL']),('candidate',[])]:
 cmd=[('-I'+str(R/'source'))if x=='-I'+str(O/'baseline_source')else x for x in c];cmd[1:1]=defs;cmd[cmd.index('-c')+1]=str(R/'source/module/tracker/model/robot.cpp');cmd[cmd.index('-o')+1]=str(R/(name+'.o'));run(name+'_compile',cmd)
 for kind in ['native','focus','motion','recorded','lifecycle']:
  oldkind='micro'if kind=='focus'else kind
  link=next(x['command'].copy()for x in m['commands']if x['name']=='baseline_'+kind+'_link')if kind=='native'else next(x['command'].copy()for x in m['commands']if x['name']==oldkind+'_baseline_link')
  link=[str(R/(name+'.o'))if x==str(O/'baseline.o')else str(R/'focus_main.o')if x in (str(O/'micro_main.o'),str(O/'micro_main_rev02.o'))else x for x in link]
  link[link.index('-o')+1]=str(R/'bin'/((kind+'_' if kind!='native'else '')+name));run(kind+'_'+name+'_link',link)
  for x in link:
   p=Path(x)
   if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
# Independent baseline focus, original T2 model object; no new helper in this binary.
link=next(x['command'].copy()for x in m['commands']if x['name']=='micro_baseline_link');link=[str(R/'focus_main.o')if x==str(O/'micro_main.o')else x for x in link];link[link.index('-o')+1]=str(R/'bin/focus_baseline');run('focus_baseline_link',link)
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps({'scope':'Two RobotModel TUs only; original T2 other native objects and fixture objects reused, not full clean rebuild','commands':commands,'files':files,'binaries':{str(p):sha(p)for p in (R/'bin').iterdir()}},indent=2)+'\n')
