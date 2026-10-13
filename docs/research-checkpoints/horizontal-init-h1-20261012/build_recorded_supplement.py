from pathlib import Path
import json,hashlib,subprocess,time,os,difflib
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
old=W/'tracking-prediction-review/guarded_source/test/tracker_posterior_readiness_test.cpp';s=old.read_text();needle='                check(a->state().rotation_speed < -10, "recorded wrong-direction model actually reproduced");'
replacement='                std::cerr << "{\\"event\\":\\"historical_wrong_trajectory_precondition\\",\\"expected_omega_below_minus10\\":" << (a->state().rotation_speed < -10 ? "true" : "false") << ",\\"actual_omega\\":" << a->state().rotation_speed << "}\\n";'
if s.count(needle)!=1:raise RuntimeError('Historical assertion not unique')
t=s.replace(needle,replacement);src=R/'recorded_supplement.cpp';src.open('x').write(t);(R/'RECORDED_SUPPLEMENT_ONLY.patch').open('x').write(''.join(difflib.unified_diff(s.splitlines(True),t.splitlines(True),fromfile='original_recorded_fixture',tofile='supplement_historical_precondition_as_data')))
m=json.loads((R/'BUILD_MANIFEST_REV02.json').read_text());oldm=json.loads((W/'autoaim-adjacent-visibility-recovery-v1/BUILD_MANIFEST.json').read_text());cmd=next(x['command'].copy()for x in m['commands']if x['name']=='focus_compile');cmd=[str(src)if x==str(R/'focus_main.cpp')else str(R/'recorded_supplement.o')if x==str(R/'focus_main.o')else '-O1'if x=='-O2'else x for x in cmd];cmd[1:1]=['-fsanitize=address,undefined','-fno-omit-frame-pointer'];commands=[('recorded_supplement_compile',cmd)]
for v in ['baseline','isolation','candidate']:
 link=next(x['command'].copy()for x in (oldm if v=='baseline'else m)['commands']if x['name']==('recorded_baseline_link'if v=='baseline'else'recorded_'+v+'_link'));link=[str(R/'recorded_supplement.o')if x==str(W/'association-shadow-audit/recorded_main.o')else x for x in link];link[link.index('-o')+1]=str(R/'bin'/('recorded_supplement_'+v));commands.append(('recorded_supplement_'+v+'_link',link))
files={str(p):sha(p)for p in [old,src,R/'RECORDED_SUPPLEMENT_ONLY.patch',Path(__file__),R/'BUILD_MANIFEST_REV02.json',R/'FOCUS_IDENTITY_AMENDMENT.json',W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json']}
(R/'RECORDED_SUPPLEMENT_PREBUILD_SEAL.json').open('x').write(json.dumps({'scope':'Root-approved separate diagnostic. Exactly one old-bad-trajectory identity assertion becomes logging; every other assertion unmodified. Original17 fixture remains failed.','files':files,'commands':commands},indent=2)+'\n')
for name,cmd in commands:
 with(R/(name+'.log')).open('x')as f:p=subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,timeout=120)
 if p.returncode:raise RuntimeError(name)
spec=json.loads((W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1','OMP_NUM_THREADS':'1'};records=[]
for v in ['baseline','isolation','candidate']:
 out=R/'recorded_supplement'/v;out.mkdir(parents=True);cmd=[str(R/'bin'/('recorded_supplement_'+v)),str(W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json')]
 with(out/'stdout.log').open('x')as so,(out/'events.jsonl').open('x')as se:p=subprocess.run(['nice','-n','10',*cmd],stdout=so,stderr=se,env=env,cwd=out,timeout=30)
 events=[json.loads(l)for l in (out/'events.jsonl').open()if l.startswith('{')];records.append({'variant':v,'exit':p.returncode,'binary_sha256':sha(R/'bin'/('recorded_supplement_'+v)),'stdout':(out/'stdout.log').read_text(),'historical_identity_precondition':[e for e in events if e['event']=='historical_wrong_trajectory_precondition'],'actual_lifecycle':[e for e in events if e['event']in ('model_initialization','model_correction_commit')and not e.get('speculative')and e.get('accepted')],'stderr_sha256':sha(out/'events.jsonl')})
 print(v,p.returncode,records[-1]['stdout'],flush=True)
(R/'RECORDED_SUPPLEMENT_RESULT.json').open('x').write(json.dumps({'scope':'Supplemental retained safety assertions only; original17 result NOT overwritten or called passed','runs':records},indent=2)+'\n')
