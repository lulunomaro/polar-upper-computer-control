from pathlib import Path
import json,hashlib,subprocess,time,os
from compare_trace import summarize
R=Path(__file__).resolve().parent;W=R.parent;Q=W/'autoaim-angular-continuous-q-candidate-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert json.loads((R/'MOTION_RESULT.json').read_text())['passed']
assert json.loads((R/'PREREQUISITE_RESULT.json').read_text())['passed']
inputs=json.loads((Q/'INPUTS.json').read_text());m=json.loads((R/'BUILD_MANIFEST.json').read_text());fixture=json.loads((R/'MICRO_FIXTURE_REV02.json').read_text())
for source in [inputs['files'],m['files']]:
 for p,h in source.items():
  if p==str(R/'micro_main.cpp'):h=fixture['source_sha']
  assert sha(p)==h,p
for p,h in m['binaries'].items():assert sha(p)==h,p
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
sealpaths=[R/'ISOLATION_COMPARISON_CONTRACT.md',R/'MOTION_RESULT.json',R/'PREREQUISITE_RESULT.json',R/'compare_trace.py',Path(__file__),Q/'INPUTS.json',head/'configs/candidate_spec.json',head/'configs/candidate_executor.yaml']+[Path(p)for p in m['binaries']]
(R/'PRERUN_IDENTITY_SEAL.json').open('x').write(json.dumps({'purpose':'Baseline+isolation qualification, seven frozen inputs. Stop on any native or complete-state unknown difference. Development2.34 mechanism checked first; if failed, no performance runs.','files':{str(p):sha(p)for p in sealpaths},'input_inventory_sha256':sha(Q/'INPUTS.json')},indent=2)+'\n')
reports=[]
for stream in inputs['streams']:
 summaries={}
 for name in ['baseline','isolation']:
  binary=R/'bin'/name;out=R/'runs'/stream['name']/name;out.mkdir(parents=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents']);t=time.monotonic()
  with(out/'events.jsonl').open('x')as err:proc=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=Path(stream['requests']).read_bytes(),stdout=subprocess.PIPE,stderr=err,cwd=out,env=env,timeout=90)
  (out/'responses.jsonl').open('x').write(proc.stdout.decode());rows=[json.loads(l)for l in proc.stdout.splitlines()];expected=(Q/'runs'/stream['name']/'t2/responses.jsonl').read_bytes();fields=set(json.loads(expected.splitlines()[0]));assert proc.returncode==0 and len(rows)==2501 and len(fields)==21 and all(set(x)==fields and x['inference_calls']==0 and not x['detector_executed']for x in rows),'Native protocol failure'
  assert proc.stdout==expected,'Original T2 all21 native bytes differ: '+stream['name']+' '+name
  s=summarize(out/'events.jsonl',name=='isolation');summaries[name]=s
  if name=='baseline':assert s['hashes']['causal_original']==summarize(Q/'runs'/stream['name']/'t2/events.jsonl')['hashes']['causal_original'],'Log-only baseline causal drift'
  else:
   assert s['hashes']['full']==summaries['baseline']['hashes']['full'],'Independent full P/state drift'
   assert s['hashes']['causal']==summaries['baseline']['hashes']['causal'],'Unknown causal drift'
   assert s['whole_commit_exact']and s['t2_copy_commit_exact']and s['truthful_pool_counts'],'Atomicity/pool count failure'
  result={'stream':stream['name'],'variant':name,'requests':2501,'native_fields':21,'zero_inference':True,'full21_original_t2_bytes_exact':True,'elapsed_s':time.monotonic()-t,'responses_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl'),'summary':s}
  (out/'RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');reports.append({k:v for k,v in result.items()if k!='summary'});(R/'ISOLATION_PROGRESS.json').write_text(json.dumps(reports,indent=2)+'\n');print(stream['name'],name,'PASS',flush=True)
 if stream['name']=='development03':
  focus=summaries['isolation']['focused_transactions'];assert len(focus)==1
  decision=next(x for x in summaries['isolation']['recovery']if x['control_ns']==2340000000)
  target={'rule':'Registration E mechanism must actually help case03 2.34; no unrelated later metric can rescue failure','recovery':decision,'transaction':focus[0],'new_unique_winner':decision['suggested']>=decision['t2_count']}
  (R/'MECHANISM_234.json').open('x').write(json.dumps(target,indent=2)+'\n')
  if not target['new_unique_winner']:
   (R/'EARLY_STOP.json').open('x').write(json.dumps({'status':'REJECTED_RULE_AS_REGISTERED','reason':'2.34 extra neighbor not eligible unique winner; mechanism E fails. No behavioral candidate performance run or threshold adjustment.','completed_baseline_isolation_streams':1,'unrun_remaining_isolation_streams':6,'candidate_performance_runs':0},indent=2)+'\n');print('MECHANISM FAILED; STOP',flush=True);raise SystemExit(2)
(R/'ISOLATION_GATE.json').open('x').write(json.dumps({'status':'PASS_ALL7','reports':reports},indent=2)+'\n')
