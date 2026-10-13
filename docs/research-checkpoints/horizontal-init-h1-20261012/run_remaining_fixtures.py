from pathlib import Path
import argparse,json,hashlib,subprocess,time,os
R=Path(__file__).resolve().parent;W=R.parent;O=W/'autoaim-adjacent-visibility-recovery-v1';N=W/'autoaim-observation-conditioned-numeric-v1';Q=W/'autoaim-angular-continuous-q-candidate-v1'
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb')as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def json_event_digest(path):
 h=hashlib.sha256();counts={}
 for l in Path(path).open():
  if not l.startswith('{'):continue
  e=json.loads(l);n=e['event'];counts[n]=counts.get(n,0)+1
  if n!='init_geometry':h.update(l.encode())
 return {'original_event_sha256':h.hexdigest(),'counts':counts}
def gate():
 seal=json.loads((R/'EVALUATION_PRE_RUN_SEAL.json').read_text())
 for p,h in seal['files'].items():
  if sha(p)!=h:raise RuntimeError('Frozen input drift: '+p)
 return seal
ap=argparse.ArgumentParser();ap.add_argument('stage',choices=['isolation','candidate','fixtures']);a=ap.parse_args();gate()
if not json.loads((R/'FOCUS_RESULT.json').read_text())['passed']:raise RuntimeError('Mechanism not established')
m=json.loads((R/'BUILD_MANIFEST_REV02.json').read_text());head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml'),'ASAN_OPTIONS':'detect_leaks=0','UBSAN_OPTIONS':'halt_on_error=1','OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1'}
streams=json.loads((Q/'INPUTS.json').read_text())['streams'];records=[json.loads((R/'fixtures'/('recorded_'+v)/'RESULT.json').read_text()) for v in ['isolation','candidate']]
if a.stage=='candidate':
 if not json.loads((R/'ISOLATION_RESULT.json').read_text())['passed']:raise RuntimeError('isolation failed')
if a.stage in ('isolation','candidate'):
 for s in streams:
  v=a.stage;b=O/'runs'/s['name']/'baseline'if s['name']=='development03'else N/'runs'/s['name']/'baseline';out=R/'runs'/s['name']/v;out.mkdir(parents=True)
  (out/'tracking_mode').write_text(spec['runtime_mode_contents']);binary=R/'bin'/v;t=time.monotonic()
  if sha(binary)!=m['binaries'][str(binary)]:raise RuntimeError('Binary identity drift')
  with (out/'events.jsonl').open('x')as se,(out/'responses.jsonl').open('x')as so:p=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=Path(s['requests']).read_bytes(),stdout=so,stderr=se,cwd=out,env=env,timeout=90)
  raw=(out/'responses.jsonl').read_bytes();rows=[json.loads(l)for l in raw.splitlines()];base=(b/'responses.jsonl').read_bytes();fields=set(json.loads(base.splitlines()[0]));event=json_event_digest(out/'events.jsonl');baseevent=json_event_digest(b/'events.jsonl')
  ok=p.returncode==0 and len(rows)==2501 and len(fields)==21 and all(set(x)==fields and x['inference_calls']==0 and not x['detector_executed']for x in rows)
  if v=='isolation':ok &= raw==base and event['original_event_sha256']==baseevent['original_event_sha256']
  rec={'stream':s['name'],'variant':v,'exit':p.returncode,'passed':ok,'elapsed_s':time.monotonic()-t,'responses':len(rows),'response_fields':len(fields),'responses_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl'),'event_checks':event,'baseline_event_checks':baseevent,'output_byte_equal':raw==base,'binary_sha256':sha(binary)};dump(out/'RESULT.json',rec);records.append(rec);print(s['name'],v,ok,flush=True)
  if not ok:raise RuntimeError('Failed fixed stream; stop attribution')
 dump(R/(a.stage.upper()+'_RESULT.json'),{'passed':all(x['passed']for x in records),'runs':records})
else:
 for kind in ['lifecycle','motion']:
  for v in ['isolation','candidate']:
   out=R/'fixtures'/(kind+'_'+v);out.mkdir(parents=True);args=[]
   if kind=='recorded':args=[str(W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json')]
   if kind=='lifecycle':args=[str(head/'configs/candidate.yaml'),str(out)]
   cmd=[str(R/'bin'/(kind+'_'+v)),*args];t=time.monotonic()
   with (out/'stdout.log').open('x')as so,(out/'events.jsonl').open('x')as se:p=subprocess.run(['nice','-n','10',*cmd],stdout=so,stderr=se,cwd=out,env=env,timeout=90)
   base=O/'prerequisites_rev02'/(kind+'_baseline');event=json_event_digest(out/'events.jsonl');baseevent=json_event_digest(base/'events.jsonl');same=(out/'stdout.log').read_bytes()==(base/'stdout.log').read_bytes()and event['original_event_sha256']==baseevent['original_event_sha256']
   rec={'fixture':kind,'variant':v,'exit':p.returncode,'elapsed_s':time.monotonic()-t,'stdout':(out/'stdout.log').read_text(),'original_event_equal':event['original_event_sha256']==baseevent['original_event_sha256'],'baseline_exact':same,'event_checks':event};dump(out/'RESULT.json',rec);records.append(rec);print(kind,v,p.returncode,same,flush=True)
   if p.returncode or (v=='isolation' and not same):raise RuntimeError('Fixture process or isolation failure; stop')
 dump(R/'FIXTURE_RUNS.json',{'scope':'Original motion accuracy assertion failures must remain visible; exit0 not accuracy qualification','runs':records})
gate()
