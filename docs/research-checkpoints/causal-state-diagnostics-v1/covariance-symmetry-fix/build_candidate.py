from pathlib import Path
import hashlib,json,difflib,subprocess,time
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
base=W/'association-trusted-prior-candidate/source/module/tracker/model/robot.cpp';old=base.read_text();line='posterior_covariance = 0.5 * (posterior_covariance + posterior_covariance.transpose());'
if old.count(line)!=1 or sha(base)!='4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e':raise RuntimeError('Unexpected baseline source')
src=R/'source/module/tracker/model/robot.cpp';src.open('x').write(old.replace(line,'posterior_covariance = (0.5 * (posterior_covariance + posterior_covariance.transpose())).eval();'))
header=R/'source/module/tracker/association_transaction.hpp';header.open('xb').write((base.parent.parent/'association_transaction.hpp').read_bytes())
(R/'SOURCE_ONLY.patch').open('x').write(''.join(difflib.unified_diff(old.splitlines(True),src.read_text().splitlines(True),fromfile='a/src/module/tracker/model/robot.cpp',tofile='b/src/module/tracker/model/robot.cpp')))
m=json.loads((W/'autoaim-causal-state-diagnostics-v1/BUILD_MANIFEST.json').read_text());b=m['builds'][0];baseline_obj=W/'autoaim-causal-state-diagnostics-v1/off.o';original_obj=W/'association-trusted-prior-candidate/formal_actor/candidate.o'
if sha(baseline_obj)!=sha(original_obj) or sha(baseline_obj)!=b['object_sha256']:raise RuntimeError('Baseline object mismatch')
for p,h in m['input_files'].items():
 p=Path(p);p=p if p.is_absolute()else W/p
 if sha(p)!=h:raise RuntimeError('Original input drift '+str(p))
cmd=b['compile'].copy();cmd=[('-I'+str(R/'source'))if x=='-I'+str(W/'autoaim-causal-state-diagnostics-v1/source')else x for x in cmd];obj=R/'candidate.o';cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
pre={'contract_sha256':sha(R/'CONTRACT.md'),'baseline_robot_sha256':sha(base),'candidate_robot_sha256':sha(src),'unchanged_association_header_sha256':sha(header),'baseline_object_sha256':sha(baseline_obj),'compile':cmd}
(R/'PRECOMPILE_SEAL.json').open('x').write(json.dumps(pre,indent=2)+'\n');start=time.monotonic()
with(R/'compile.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
build_seconds=time.monotonic()-start
(R/'COMPILE_RESULT.json').open('x').write(json.dumps({'elapsed_s':build_seconds,'object_sha256':sha(obj),'command':cmd},indent=2)+'\n')
links=[]
for name,original in [('numeric',b['link']),('lifecycle',json.loads((W/'autoaim-causal-state-diagnostics-v1/LIFECYCLE_RESULT.json').read_text())['variants'][0]['link'])]:
 link=[str(obj)if x==str(baseline_obj)else x for x in original];binary=R/'bin'/('candidate_'+name);link[link.index('-o')+1]=str(binary);start=time.monotonic()
 with(R/(name+'_link.log')).open('x')as f:subprocess.run(link,stdout=f,stderr=f,check=True)
 links.append({'name':name,'command':link,'elapsed_s':time.monotonic()-start,'binary_sha256':sha(binary)})
files={str(p):sha(p)for p in [base,src,header,baseline_obj,original_obj,Path(__file__),R/'CONTRACT.md',W/'reversal-tracking-diagnosis/numeric_trace_main.cpp']}
for rec in links:
 for x in rec['command']:
  p=Path(x)
  if p.is_file() and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
manifest={'scope':'One RobotModel TU, one-line eval only; fixed T3B numeric combination; two links reusing all other objects','compile':cmd,'compile_elapsed_s':build_seconds,'candidate_object_sha256':sha(obj),'links':links,'files':files,'baseline_numeric_binary':{'path':str(W/'autoaim-causal-state-diagnostics-v1/bin/numeric_off'),'sha256':sha(W/'autoaim-causal-state-diagnostics-v1/bin/numeric_off')},'baseline_lifecycle_binary':{'path':str(W/'autoaim-causal-state-diagnostics-v1/bin/lifecycle_off'),'sha256':sha(W/'autoaim-causal-state-diagnostics-v1/bin/lifecycle_off')}}
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps(manifest,indent=2)+'\n');print(json.dumps({k:v for k,v in manifest.items()if k not in ['compile','files','links']},indent=2))
