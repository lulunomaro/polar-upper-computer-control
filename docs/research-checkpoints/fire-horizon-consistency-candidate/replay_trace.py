from pathlib import Path
import json,gzip,hashlib,subprocess,os,time
r=Path(__file__).resolve().parent;w=r.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';base=w/'autoaim-t2-stage1-regression/formal_results';audit=w/'autoaim-t2-stage1-analysis/independent_review';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
signed=json.loads((audit/'FINAL_REVIEW_SIGNOFF.json').read_text());manifest=json.loads((r/'TRACE_BUILD_MANIFEST.json').read_text());binary=r/'bin/fire_trace_t2';assert sha(binary)==manifest['binary_sha256']
for p,h in manifest['files'].items():assert sha(p)==h,p
inputs=[]
for index,mechanism in [(3,'sine_reversing'),(5,'whole_target_vertical_sine'),(6,'combined')]:
 name=f'dynamic_stage1_{index:02d}_{mechanism}_3.5m_s131071';run=base/name;review=audit/f'FORMAL_CASE{index:02d}_RAW_REVIEW.json'
 assert sha(review)==signed['review_files']['independent_review/'+review.name]
 data=json.loads(review.read_text());assert data['episode']==str(run)
 for p,h in data['raw_files'].items():assert sha(run/p)==h,(name,p)
 for p,h in data['png_files'].items():assert sha(run/'input_frames'/p)==h,(name,p)
 inputs.append({'name':name,'run':str(run),'actor_sha256':data['raw_files']['actor.jsonl.gz'],'review_sha256':sha(review),'pngs':data['png_files']})
seal={'purpose':'First read-only trace run on exact signed T2 fixed inputs','files':{str(p):sha(p) for p in [r/'TRACE_CONTRACT.md',r/'TRACE_BUILD_MANIFEST.json',r/'replay_trace.py',audit/'FINAL_REVIEW_SIGNOFF.json',r/'instrument_fire.py']},'inputs':inputs,'binary_sha256':sha(binary)}
with (r/'PRETRACE_SEAL.json').open('x') as f:json.dump(seal,f,indent=2);f.write('\n')
spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')};results=[]
for s in inputs:
 run=Path(s['run']);out=r/'trace'/s['name'];out.mkdir(exist_ok=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic();differences=[];count=0
 with (out/'events.jsonl').open('w') as stderr,(out/'responses.jsonl').open('w') as stdout:
  proc=subprocess.Popen(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,text=True,cwd=out,env=env)
  for line in gzip.open(run/'actor.jsonl.gz','rt'):
   original=json.loads(line);req=original['request'];req['time_s']=original['time_s'];f=req.get('frame')
   if f:f['image']['path']=str(run/'input_frames'/f'{f["frame_id"]:06}.png')
   assert 'observation_replay' not in req
   proc.stdin.write(json.dumps(req)+'\n');proc.stdin.flush();line=proc.stdout.readline();assert line,(s['name'],'early exit');actual=json.loads(line);stdout.write(line)
   expected={k:v for k,v in original['response'].items() if k not in ['episode','control_time_ns','should_control']};assert len(expected)==21
   changed=[k for k in set(actual)|set(expected) if actual.get(k)!=expected.get(k)]
   if changed:differences.append({'tick':count,'time_s':original['time_s'],'fields':changed})
   count+=1
  proc.stdin.close();exit_code=proc.wait()
 result={'name':s['name'],'ticks':count,'exit_code':exit_code,'all21_fields_exact':not differences,'differences':differences,'response_sha256':sha(out/'responses.jsonl'),'trace_sha256':sha(out/'events.jsonl'),'elapsed_s':time.monotonic()-start};results.append(result)
 (out/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(s['name'],count,len(differences),'differences',flush=True)
 assert exit_code==0 and count==2501 and not differences,result
(r/'TRACE_REPLAY_RESULTS.json').write_text(json.dumps(results,indent=2)+'\n')
