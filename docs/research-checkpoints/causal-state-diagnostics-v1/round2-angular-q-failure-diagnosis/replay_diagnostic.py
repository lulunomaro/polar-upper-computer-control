from pathlib import Path
import json,hashlib,subprocess,os,time,collections
R=Path(__file__).resolve().parent;W=R.parent;Q=W/'autoaim-angular-continuous-q-candidate-v1';I=W/'autoaim-ekf-angular-observability-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'BUILD_MANIFEST.json').read_text());binary=R/'bin/diagnostic'
for p,h in m['files'].items():
 if sha(p)!=h:raise RuntimeError('Build input drift '+p)
if sha(binary)!=m['binary_sha256']:raise RuntimeError('Binary drift')
requests=Q/'inputs/development03.jsonl';expected=Q/'runs/development03/candidate/responses.jsonl';inputs=json.loads((Q/'PRERUN_SEAL.json').read_text())
for p,h in inputs['files'].items():
 if sha(p)!=h:raise RuntimeError('Frozen replay drift '+p)
# Check baseline model event identity independently across the fire-policy swap.
def model_events(p):
 return [x for l in p.open()if l.startswith('{')and(x:=json.loads(l))['event']in ['model_initialization','model_prediction','model_correction_trial','model_association_candidate','model_correction_commit']]
baseline_equal=model_events(I/'replay/events.jsonl')==model_events(Q/'runs/development03/t2/events.jsonl')
if not baseline_equal:raise RuntimeError('Baseline detailed trace model-event identity does not match T2')
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
(R/'PREREPLAY_SEAL.json').open('x').write(json.dumps({'files':{str(p):sha(p)for p in[requests,expected,binary,R/'BUILD_MANIFEST.json',R/'CONTRACT.md',Path(__file__),I/'replay/events.jsonl',Q/'runs/development03/t2/events.jsonl']},'baseline_model_events_equal':baseline_equal,'scope':'One unchanged failed-candidate replay, extra default-off diagnostics only, no detector inference'},indent=2)+'\n')
out=R/'replay';out.mkdir();(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic()
with(out/'events.jsonl').open('x')as err:proc=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=requests.read_text(),stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env,timeout=90)
(out/'responses.jsonl').open('x').write(proc.stdout);rows=[json.loads(x)for x in proc.stdout.splitlines()];counts=collections.Counter()
for l in(out/'events.jsonl').open():
 if l.startswith('{'):counts[json.loads(l)['event']]+=1
ok=proc.returncode==0 and len(rows)==2501 and sha(out/'responses.jsonl')==sha(expected)and all(x['inference_calls']==0 and not x['detector_executed']for x in rows)
result={'status':'PASS_2501_X_21_BYTE_EXACT_FROZEN_FAILED_CANDIDATE'if ok else'FAIL_STOP_CAUSAL_ATTRIBUTION','responses':len(rows),'native_fields':len(rows[0])if rows else 0,'exit':proc.returncode,'elapsed_s':time.monotonic()-start,'inference_calls':max(x['inference_calls']for x in rows),'baseline_model_events_equal':baseline_equal,'event_counts':dict(counts),'response_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl')}
(R/'RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if not ok:raise SystemExit(1)
