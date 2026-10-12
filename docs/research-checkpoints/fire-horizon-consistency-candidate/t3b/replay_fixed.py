from pathlib import Path
import json,gzip,hashlib,subprocess,os,time
r=Path(__file__).resolve().parent;stage=r.parent;w=stage.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
manifest=json.loads((r/'REPLAY_BUILD_MANIFEST.json').read_text());oldseal=json.loads((stage/'PRETRACE_SEAL.json').read_text());review=json.loads((stage/'independent_review/TRACE_SIGNOFF.json').read_text());inputs=oldseal['inputs'];mechanism=json.loads((r/'MECHANISM_RESULT.json').read_text());assert mechanism['status'].startswith('PASS_')
for row in manifest['variants']:
 assert sha(r/'bin'/row['name'])==row['binary_sha256']
 for p,h in row['files'].items():assert sha(p)==h,p
for s in inputs:
 run=Path(s['run']);assert sha(run/'actor.jsonl.gz')==s['actor_sha256']
 for p,h in s['pngs'].items():assert sha(run/'input_frames'/p)==h
seal={'scope':'First T3B behavior replay, fixed signed T2 inputs only. No renderer/GT input. Candidate outputs are conditional on original camera feedback.','files':{str(p):sha(p) for p in [r/'REPLAY_BUILD_MANIFEST.json',r/'MECHANISM_RESULT.json',r/'replay_fixed.py',stage/'PRETRACE_SEAL.json',stage/'independent_review/TRACE_SIGNOFF.json',stage/'T3B_CONTRACT.md',stage/'T3B_PREREGISTRATION.json']},'inputs':inputs}
with (r/'PREREPLAY_SEAL.json').open('x') as f:json.dump(seal,f,indent=2);f.write('\n')
spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')};results=[]
for s in inputs:
 for variant in ['baseline','isolation','candidate']:
  run=Path(s['run']);out=r/'replay'/s['name']/variant;out.mkdir(parents=True,exist_ok=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic();differences=[];count=0
  with (out/'events.jsonl').open('w') as stderr,(out/'responses.jsonl').open('w') as stdout:
   proc=subprocess.Popen(['nice','-n','10',str(r/'bin'/variant),str(head/'configs/candidate_executor.yaml')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,text=True,cwd=out,env=env)
   for line in gzip.open(run/'actor.jsonl.gz','rt'):
    original=json.loads(line);req=original['request'];req['time_s']=original['time_s'];f=req.get('frame')
    if f:f['image']['path']=str(run/'input_frames'/f'{f["frame_id"]:06}.png')
    assert 'observation_replay' not in req
    proc.stdin.write(json.dumps(req)+'\n');proc.stdin.flush();line=proc.stdout.readline();assert line,(s['name'],variant,'early exit');actual=json.loads(line);stdout.write(line)
    expected={k:v for k,v in original['response'].items() if k not in ['episode','control_time_ns','should_control']};assert set(actual)==set(expected) and len(expected)==21
    changed=[k for k in actual if actual[k]!=expected[k]]
    if changed:differences.append({'tick':count,'time_s':original['time_s'],'fields':changed})
    if variant=='candidate':assert set(changed)<={'direction','robot_center','should_shoot'},changed
    else:assert not changed,(variant,count,changed)
    count+=1
   proc.stdin.close();exit_code=proc.wait()
  result={'name':s['name'],'variant':variant,'ticks':count,'exit_code':exit_code,'all21_fields_exact':not differences,'differences':differences,'response_sha256':sha(out/'responses.jsonl'),'trace_sha256':sha(out/'events.jsonl'),'elapsed_s':time.monotonic()-start};results.append(result)
  (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(s['name'],variant,count,len(differences),'differences',flush=True)
  assert exit_code==0 and count==2501,result
(r/'REPLAY_RESULTS.json').write_text(json.dumps(results,indent=2)+'\n')
