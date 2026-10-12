from pathlib import Path
import json,hashlib,subprocess,time,os,collections,struct
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:[json.loads(l)for l in Path(p).open()if l.startswith('{')]
seal=json.loads((R/'PRERUN_SEAL.json').read_text())
for p,h in seal['files'].items():
 if sha(p)!=h:raise RuntimeError('Pre-run identity drift '+p)
inputs=json.loads((R/'INPUTS.json').read_text());m=json.loads((R/'BUILD_MANIFEST.json').read_text())
for source in [inputs['files'],m['files']]:
 for p,h in source.items():
  if sha(p)!=h:raise RuntimeError('Dependency drift '+p)
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
expected_path=W/'autoaim-covariance-symmetry-fix-v1/replay_baseline/responses.jsonl';expected=read(expected_path);fieldset=set(expected[0]);reports=[]
for stream in inputs['streams']:
 for name in ['t3b','t2','candidate']:
  binary=R/'bin'/name;build=next(x for x in m['links']if x['name']==name)
  if sha(binary)!=build['binary_sha256']:raise RuntimeError('Actor drift')
  out=R/'runs'/stream['name']/name;out.mkdir(parents=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic()
  with(out/'events.jsonl').open('x')as err:proc=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=Path(stream['requests']).read_text(),stdout=subprocess.PIPE,stderr=err,cwd=out,env=env,text=True,timeout=90)
  (out/'responses.jsonl').open('x').write(proc.stdout);rows=[json.loads(l)for l in proc.stdout.splitlines()]
  if proc.returncode!=0 or len(rows)!=2501 or any(set(x)!=fieldset or x['inference_calls']!=0 or x['detector_executed']for x in rows):raise RuntimeError('Response/inference contract violation')
  if stream['name']=='development03'and name=='t3b'and sha(out/'responses.jsonl')!=sha(expected_path):raise RuntimeError('Original T3B development full21 identity gate failed; STOP')
  counts=collections.Counter(x['event']for x in read(out/'events.jsonl'))
  report={'stream':stream['name'],'variant':name,'requests':len(rows),'native_fields':len(fieldset),'zero_detector_inference':True,'exit_code':proc.returncode,'elapsed_s':time.monotonic()-start,'tracking_outputs':sum(x['tracking']for x in rows),'shoot_intent_outputs':sum(x['should_shoot']for x in rows),'event_counts':dict(counts),'binary_sha256':sha(binary),'responses_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl'),'development_t3b_full21_exact_gate':stream['name']=='development03'and name=='t3b'}
  (out/'RESULT.json').open('x').write(json.dumps(report,indent=2)+'\n');reports.append(report);print(json.dumps(report),flush=True)
(R/'REPLAY_RESULT.json').open('x').write(json.dumps({'status':'COMPLETED_ALL_FIXED_THREE_WAY_NUMERIC_REPLAYS_NOT_PERFORMANCE_QUALIFICATION','runs':reports,'input_drift':[p for p,h in inputs['files'].items()if sha(p)!=h]},indent=2)+'\n')
