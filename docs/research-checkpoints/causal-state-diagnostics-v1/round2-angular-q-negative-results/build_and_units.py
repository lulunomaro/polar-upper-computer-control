from pathlib import Path
import json,hashlib,subprocess,time,os,re
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((R/'PREREGISTRATION_SEAL.json').read_text())
for p,h in seal['files'].items():
 if sha(R/p)!=h:raise RuntimeError('Preregistration drift '+p)
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
config=head/'configs/candidate.yaml'
# Whitelist the already used exact frozen YAML identity; no variable config prototype.
expected_config=''
original=json.loads((W/'autoaim-covariance-symmetry-fix-v1/PRE_REPLAY_SEAL.json').read_text())['files']
if sha(config)!=original[str(config)]:raise RuntimeError('Fixed config differs')
text=config.read_text()
if float(re.search(r'noise_rotation_angle:\s*(\S+)',text)[1])!=1e-4:raise RuntimeError('Angle reference differs')
if float(re.search(r'noise_rotation_speed:\s*(\S+)',text)[1])!=.2:raise RuntimeError('Rate reference differs')
cmd=['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror','-I'+str(R/'source'),str(R/'test_angular_q.cpp'),'-o',str(R/'bin/q_unit')]
start=time.monotonic()
with(R/'q_unit_compile.log').open('x')as f:subprocess.run(cmd,stdout=f,stderr=f,check=True)
unit_compile_s=time.monotonic()-start
with(R/'q_unit.log').open('x')as f:subprocess.run([str(R/'bin/q_unit')],stdout=f,stderr=f,check=True)
old=W/'autoaim-causal-state-diagnostics-v1';m=json.loads((old/'BUILD_MANIFEST.json').read_text());base=m['builds'][0];obj=R/'candidate.o';src=R/'source/module/tracker/model/robot.cpp'
cmd=base['compile'].copy();cmd[1:1]=['-DRMCS_CAUSAL_STATE_TRACE'];cmd=[('-I'+str(R/'source'))if x=='-I'+str(old/'source')else x for x in cmd];cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
(R/'PRECOMPILE_SEAL.json').open('x').write(json.dumps({'compile':cmd,'files':{str(p):sha(p)for p in[config,src,R/'source/module/tracker/angular_process_noise.hpp',R/'PREREGISTRATION_SEAL.json',Path(__file__)]}},indent=2)+'\n')
start=time.monotonic()
with(R/'compile.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
elapsed=time.monotonic()-start
(R/'COMPILE_RESULT.json').open('x').write(json.dumps({'elapsed_s':elapsed,'object_sha256':sha(obj)},indent=2)+'\n')
links=[];files={str(p):sha(p)for p in[src,R/'source/module/tracker/angular_process_noise.hpp',config,R/'PREREGISTRATION_SEAL.json',Path(__file__),old/'source/module/tracker/model/robot.cpp',W/'reversal-tracking-diagnosis/numeric_trace_main.cpp']}
# Original T2 trajectory object is from its frozen trace build, not the T3B numerical cleanup.
t2=json.loads((W/'fire-horizon-consistency-candidate/TRACE_BUILD_MANIFEST.json').read_text())['link']
t2traj=next(x for x in t2 if x.endswith('candidate__src__module__fire_control__trajectory_solution.cpp.o'))
for name in ['t2','t3b','candidate','lifecycle']:
 if name=='lifecycle':
  link=json.loads((old/'LIFECYCLE_RESULT.json').read_text())['variants'][0]['link'];link=[str(obj)if x==str(old/'off.o')else x for x in link]
 else:
  link=base['link'].copy();link=[str(obj if name=='candidate'else old/'on.o')if x==str(old/'off.o')else x for x in link]
  if name!='t3b':
   link=[str(W/'fire-horizon-consistency-candidate/fire_trace.o')if x==str(W/'t3b-postformal-diagnosis-v1/fire_trace.o')else(t2traj if x==str(W/'fire-horizon-consistency-candidate/t3b/trajectory.o')else x)for x in link]
 binary=R/'bin'/name;link[link.index('-o')+1]=str(binary)
 with(R/(name+'_link.log')).open('x')as f:subprocess.run(link,stdout=f,stderr=f,check=True)
 links.append({'name':name,'command':link,'binary_sha256':sha(binary)})
 for x in link:
  p=Path(x)
  if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps({'scope':'One candidate RobotModel TU plus pure helper microtest TU; original native other objects reused; T2/T3B original mean/filter and candidate=T2+Q only','model_compile':cmd,'model_compile_elapsed_s':elapsed,'helper_compile_elapsed_s':unit_compile_s,'helper_binary_sha256':sha(R/'bin/q_unit'),'links':links,'files':files},indent=2)+'\n')
out=R/'lifecycle';out.mkdir()
with(out/'stdout.log').open('x')as so,(out/'stderr.jsonl').open('x')as se:proc=subprocess.run([str(R/'bin/lifecycle'),str(config),str(out)],stdout=so,stderr=se,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'),timeout=20)
unit_result={'property_stdout':(R/'q_unit.log').read_text(),'model_lifecycle_exit':proc.returncode,'model_lifecycle_stdout':(out/'stdout.log').read_text(),'scope':'Existing fixture/geometry has old sanitizer instrumentation; candidate model is native non-sanitized object, not full sanitizer coverage'}
(R/'UNIT_RESULT.json').open('x').write(json.dumps(unit_result,indent=2)+'\n');print(json.dumps(unit_result,indent=2))
if proc.returncode!=0 or 'checks=90'not in unit_result['model_lifecycle_stdout']:raise RuntimeError('Existing lifecycle failed; stop performance')
