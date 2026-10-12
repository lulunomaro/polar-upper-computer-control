from pathlib import Path
import json,subprocess,hashlib,time,os
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((R/'PROPOSAL_SEAL_REV02.json').read_text())
for p,h in seal['files'].items():assert sha(p)==h,p
old=W/'autoaim-causal-state-diagnostics-v1';m=json.loads((old/'BUILD_MANIFEST.json').read_text());base=m['builds'][0]
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';config=head/'configs/candidate.yaml';bin=R/'bin';bin.mkdir()
files={str(p):sha(p)for d in ['source','baseline_source']for p in (R/d).rglob('*')if p.is_file()}
for p in [Path(__file__),R/'test_adjacent.cpp',R/'micro_main.cpp',R/'PROPOSAL_SEAL_REV02.json',config]:files[str(p)]=sha(p)
(R/'SOURCE_BUILD_SEAL.json').open('x').write(json.dumps({'status':'Before compilation or candidate output; 3 model TUs including separately approved log-only baseline, pure helper+micro fixture TUs','files':files},indent=2)+'\n')
commands=[]
def run(name,cmd):
 start=time.monotonic()
 with(R/(name+'.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f)
 item={'name':name,'command':cmd,'elapsed_s':time.monotonic()-start,'exit':p.returncode};commands.append(item)
 (R/'BUILD_PROGRESS.json').write_text(json.dumps(commands,indent=2)+'\n')
 if p.returncode:raise RuntimeError(name)
 return item
includes=[];c=base['compile'];i=0
while i<len(c):
 if c[i].startswith('-I'):includes.append(c[i]);i+=1
 elif c[i]=='-isystem':includes+=c[i:i+2];i+=2
 else:i+=1
includes=['-I'+str(R/'source')]+includes
for name,source in [('helper',R/'test_adjacent.cpp'),('old_helper',W/'association-trusted-prior-candidate/tests/association_transaction_test.cpp')]:
 run(name+'_compile',['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror',*includes,str(source),'-o',str(bin/name)])
 run(name+'_unit',[str(bin/name)])
run('micro_compile',['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror',*includes,'-c',str(R/'micro_main.cpp'),'-o',str(R/'micro_main.o')])
for name,directory,defs in [('baseline','baseline_source',[]),('candidate','source',[]),('isolation','source',['-DRMCS_ADJACENT_RECOVERY_PRESERVE_T2'])]:
 cmd=base['compile'].copy();cmd[1:1]=['-DRMCS_CAUSAL_STATE_TRACE','-DRMCS_ASSOCIATION_TRANSACTION_TRACE','-DRMCS_FULL_MODEL_STATE_TRACE',*defs];cmd=[('-I'+str(R/directory))if x=='-I'+str(old/'source')else x for x in cmd];cmd[cmd.index('-c')+1]=str(R/directory/'module/tracker/model/robot.cpp');cmd[cmd.index('-o')+1]=str(R/(name+'.o'))
 run(name+'_compile',cmd)
 link=json.loads((W/'autoaim-angular-continuous-q-candidate-v1/BUILD_MANIFEST.json').read_text())['links'][0]['command'];link=[str(R/(name+'.o'))if x==str(old/'on.o')else x for x in link];link[link.index('-o')+1]=str(bin/name);run(name+'_native_link',link)
 for x in link:
  p=Path(x)
  if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
 for fixture in ['micro','motion','recorded','lifecycle']:
  link=json.loads((old/'LIFECYCLE_RESULT.json').read_text())['variants'][0]['link'];link=[str(R/(name+'.o'))if x==str(old/'off.o')else(str(R/'micro_main.o')if fixture=='micro'else str(W/'association-shadow-audit'/(fixture+'_main.o')))if x==str(W/'association-shadow-audit/lifecycle_main.o')else x for x in link];link[link.index('-o')+1]=str(bin/(fixture+'_'+name));run(fixture+'_'+name+'_link',link)
  for x in link:
   p=Path(x)
   if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps({'commands':commands,'files':files,'binaries':{str(p):sha(p)for p in bin.iterdir()},'sanitizer_scope':'Reused fixture/geometry objects instrumented; three native RobotModel objects are O2 non-sanitized. Not full sanitizer coverage.'},indent=2)+'\n')
