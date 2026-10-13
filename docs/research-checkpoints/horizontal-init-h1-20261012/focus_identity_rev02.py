from pathlib import Path
import json,subprocess,hashlib,os
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();m=json.loads((R/'BUILD_MANIFEST_REV02.json').read_text())
old=R/'focus_main.cpp';new=R/'focus_main_rev02.cpp';text=old.read_text();assert text.count('DeviceId::INFANTRY_4')==2
new.open('x').write(text.replace('DeviceId::INFANTRY_4','static_cast<DeviceId>(4)'))
commands=[];cmd=next(x['command'].copy()for x in m['commands']if x['name']=='focus_compile');cmd=[str(new)if x==str(old)else str(R/'focus_main_rev02.o')if x==str(R/'focus_main.o')else x for x in cmd]
commands.append(('focus_compile_rev02',cmd))
for v in ['baseline','isolation','candidate']:
 cmd=next(x['command'].copy()for x in m['commands']if x['name']==('focus_baseline_link'if v=='baseline'else'focus_'+v+'_link'));cmd=[str(R/'focus_main_rev02.o')if x==str(R/'focus_main.o')else x for x in cmd];cmd[cmd.index('-o')+1]=str(R/'bin'/('focus_rev02_'+v));commands.append(('focus_rev02_'+v+'_link',cmd))
(R/'FOCUS_REV02_PRECOMPILE_SEAL.json').open('x').write(json.dumps({'reason':'Original test named INFANTRY_4 has raw enum8; now exact archived genre4. Same small geometry before, but exact category fidelity required. No actor source change or performance run.','sources':{str(p):sha(p)for p in [old,new,Path(__file__),R/'BUILD_MANIFEST_REV02.json']},'commands':commands},indent=2)+'\n')
for name,cmd in commands:
 with (R/(name+'.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,timeout=120)
 if p.returncode:raise RuntimeError(name)
spec=json.loads((W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1','OMP_NUM_THREADS':'1'};results={}
for v in ['baseline','isolation','candidate']:
 out=R/'focus_rev02'/v;out.mkdir(parents=True)
 with (out/'stderr.jsonl').open('x')as se,(out/'stdout.json').open('x')as so:p=subprocess.run(['nice','-n','10',str(R/'bin'/('focus_rev02_'+v))],stdout=so,stderr=se,cwd=out,env=env,timeout=30)
 if p.returncode:raise RuntimeError(v)
 results[v]=json.loads((out/'stdout.json').read_text());events=[json.loads(l)for l in (out/'stderr.jsonl').read_text().splitlines()if l.startswith('{')];assert all(e.get('genre',4)==4 for e in events)
original=json.loads((R/'FOCUS_RESULT.json').read_text());assert results==original['results']
(R/'FOCUS_RESULT_REV02.json').open('x').write(json.dumps({'passed':True,'actual_recorded_genre':4,'same_numerical_geometry_as_initial_fixture':True,'checks':original['checks'],'results':results,'binary_hashes':{v:sha(R/'bin'/('focus_rev02_'+v))for v in results}},indent=2)+'\n');print(json.dumps({'passed':True,'genre':4,'same':True}))
