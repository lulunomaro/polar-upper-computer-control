from pathlib import Path
import json,hashlib,subprocess,os,time,collections
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((R/'BUILD_MANIFEST.json').read_text());binary=R/'bin/innovation_actor'
for p,h in m['files'].items():
 if sha(p)!=h:raise RuntimeError('Build input drift '+p)
if sha(binary)!=m['binary_sha256']:raise RuntimeError('Binary drift')
base=W/'autoaim-covariance-symmetry-fix-v1';requests=base/'REQUESTS.jsonl';expected=base/'replay_baseline/responses.jsonl';seal=json.loads((base/'PRE_REPLAY_SEAL.json').read_text())
for p,h in seal['files'].items():
 if sha(p)!=h:raise RuntimeError('Source drift '+p)
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')}
(R/'PREREPLAY_SEAL.json').open('x').write(json.dumps({'files':{str(p):sha(p)for p in[requests,expected,binary,R/'BUILD_MANIFEST.json',R/'CONTRACT.md',Path(__file__)]},'scope':'One existing measured-input numeric replay; no detector inference'},indent=2)+'\n')
out=R/'replay';out.mkdir();(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic()
with(out/'events.jsonl').open('x')as err:proc=subprocess.run([str(binary),str(head/'configs/candidate_executor.yaml')],input=requests.read_text(),stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env,timeout=90)
(out/'responses.jsonl').open('x').write(proc.stdout);rows=[json.loads(x)for x in proc.stdout.splitlines()];counts=collections.Counter()
for l in(out/'events.jsonl').open():
 if l.startswith('{'):counts[json.loads(l)['event']]+=1
ok=proc.returncode==0 and len(rows)==2501 and sha(out/'responses.jsonl')==sha(expected) and all(x['inference_calls']==0 and not x['detector_executed']for x in rows)
result={'status':'PASS_2501_X_21_BYTE_EXACT_NUMERIC_BASELINE'if ok else'FAIL_STOP_CAUSAL_ATTRIBUTION','responses':len(rows),'native_fields':len(rows[0])if rows else 0,'exit':proc.returncode,'elapsed_s':time.monotonic()-start,'inference_calls':max(x['inference_calls']for x in rows),'event_counts':dict(counts),'response_sha256':sha(out/'responses.jsonl'),'events_sha256':sha(out/'events.jsonl')}
(R/'RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if not ok:raise SystemExit(1)
