from pathlib import Path
import json,gzip,hashlib,subprocess,os,time,copy,collections,selectors
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
run=W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071';head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
m=json.loads((R/'BUILD_MANIFEST.json').read_text());binary=R/'capture_actor'
for p,h in m['files'].items():
 if sha(p)!=h:raise RuntimeError('Build input drift '+p)
if sha(binary)!=m['binary_sha256']:raise RuntimeError('Binary drift')
originals=[json.loads(l)for l in gzip.open(run/'actor.jsonl.gz','rt')]
if len(originals)!=2501:raise RuntimeError('Wrong original request count')
requests=[];expected=[];native=None
for row in originals:
 req=copy.deepcopy(row['request']);req['time_s']=row['time_s'];frame=req.get('frame')
 if 'observation_replay'in req:raise RuntimeError('Unexpected bypass')
 if frame:frame['image']['path']=str(run/'input_frames'/f'{frame["frame_id"]:06}.png')
 exp={k:v for k,v in row['response'].items()if k not in ['episode','control_time_ns','should_control']}
 if len(exp)!=21:raise RuntimeError('Original native schema mismatch')
 if native is None:native=list(exp)
 elif set(exp)!=set(native):raise RuntimeError('Original native schema changed')
 requests.append(req);expected.append(exp)
(R/'REQUESTS.jsonl').open('x').write(''.join(json.dumps(q,allow_nan=False)+'\n'for q in requests))
spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')}
images=sorted((run/'input_frames').glob('*.png'))
if len(images)!=901:raise RuntimeError('Original image inventory mismatch')
files=[run/'actor.jsonl.gz',run/'provenance.json',head/'configs/candidate.yaml',head/'configs/candidate_executor.yaml',head/'configs/candidate_spec.json',R/'BUILD_MANIFEST.json',R/'REQUESTS.jsonl',R/'CONTRACT.md',Path(__file__),binary]
# Verify the exact model identity given by the qualified source spec.
import re
cfg=(head/'configs/candidate.yaml').read_text();model_line=next(l for l in cfg.splitlines()if 'model_location:'in l);model_path=model_line.split('model_location:',1)[1].strip().strip('"\'')
model=Path(model_path) if Path(model_path).is_absolute() else(head/'configs'/model_path).resolve()
if sha(model)!=spec['model_sha256']:raise RuntimeError('Original model identity mismatch')
files.append(model)
seal={'scope':'Exactly one original PNG inference pass; 2501x21 unchanged-output gate before causal attribution','files':{str(p):sha(p)for p in files},'original_pngs':{str(p):sha(p)for p in images},'native_fields':native,'original_spec_environment':spec['environment']}
(R/'PRE_RUN_SEAL.json').open('x').write(json.dumps(seal,indent=2)+'\n')
out=R/'capture';out.mkdir();(out/'tracking_mode').write_text(spec['runtime_mode_contents'])
command=['nice','-n','15',str(binary),str(head/'configs/candidate_executor.yaml')];start=time.monotonic();count=0;differences=[];code=None;error=None;last={}
def eq(a,b):
 if type(a)is not type(b):return False
 if isinstance(a,dict):return a.keys()==b.keys() and all(eq(a[k],b[k])for k in a)
 if isinstance(a,list):return len(a)==len(b) and all(eq(x,y)for x,y in zip(a,b))
 return a==b
with(out/'events.jsonl').open('x')as err,(out/'responses.jsonl').open('x')as saved:
 proc=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env)
 sel=selectors.DefaultSelector();sel.register(proc.stdout,selectors.EVENT_READ)
 try:
  for req,exp in zip(requests,expected):
   if time.monotonic()-start>120:raise RuntimeError('Local bounded replay exceeded 120 s')
   proc.stdin.write(json.dumps(req)+'\n');proc.stdin.flush()
   if not sel.select(timeout=30):raise RuntimeError('No response for 30 s')
   line=proc.stdout.readline()
   if not line:raise RuntimeError('Early actor EOF')
   saved.write(line);saved.flush();actual=json.loads(line);last=actual
   if not eq(actual,exp):
    differences.append({'request_index':count,'control_time_ns':req['control_time_ns'],'missing_fields':sorted(set(exp)-set(actual)),'extra_fields':sorted(set(actual)-set(exp)),'values':{k:{'expected':exp.get(k),'actual':actual.get(k)}for k in set(exp)|set(actual)if not eq(exp.get(k),actual.get(k))}})
   count+=1
   if differences:break
  proc.stdin.close();code=proc.wait(timeout=30)
 except Exception as e:error=type(e).__name__+': '+str(e)
 finally:
  sel.close()
  if proc.poll()is None:proc.terminate();proc.wait(timeout=10)
  code=proc.returncode
elapsed=time.monotonic()-start;counts=collections.Counter();observations=[]
for line in(out/'events.jsonl').open():
 if line.startswith('{'):
  row=json.loads(line);counts[row.get('event')]+=1
  if row.get('event')=='tracker_frame':observations.append({k:row[k]for k in ['exposure_ns','control_ns','own_q','armors2d','armors3d','lightbars']})
(R/'MEASURED_OBSERVATIONS.jsonl').open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in observations))
input_drift=[p for p,h in seal['files'].items()if sha(p)!=h]+[p for p,h in seal['original_pngs'].items()if sha(p)!=h]
result={'status':'PASS_ALL_2501_X_21_TYPED_EXACT'if count==2501 and not differences and code==0 and error is None and not input_drift else 'FAIL_STOP_CAUSAL_ATTRIBUTION','requests_checked':count,'native_fields':21,'differences':differences,'exception':error,'exit_code':code,'elapsed_s':elapsed,'inference_calls':last.get('inference_calls'),'measured_observation_frames':len(observations),'nonempty_untyped_lightbars':sum(bool(x['lightbars'])for x in observations),'event_counts':dict(counts),'input_drift':input_drift,'response_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl'),'measured_observations_sha256':sha(R/'MEASURED_OBSERVATIONS.jsonl'),'command':command,'scope':'Single original-image local CPU offline diagnostic; no new closed-loop physics or score'}
(R/'RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if not result['status'].startswith('PASS'):raise SystemExit(1)
