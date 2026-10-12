from pathlib import Path
import gzip,json,subprocess,os,hashlib,time,sys
r=Path(__file__).resolve().parent;w=r.parent
negative=w/'association-shadow-audit';frozen=json.loads((negative/'INPUT_IDENTITIES.json').read_text());streams=[]
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
signoff=json.loads((negative/'independent_review/FINAL_REVIEW_SIGNOFF.json').read_text())
review=negative/'independent_review/DYNAMIC_REVIEW.json'
assert sha(review)==signoff['review_files']['DYNAMIC_REVIEW.json']
trace_hashes={x['name']:x['trace_sha256'] for x in json.loads(review.read_text())['rows']}
for e in frozen['runs']:
 run=w/e['run'];source='old' if 'baseline' in run.name else 'combined';name=run.parent.name+'__'+source
 trace=negative/'runs'/name/'trace.jsonl';assert sha(trace)==trace_hashes[name];obs={}
 for line in trace.open():
  if not line.startswith('{'):continue
  x=json.loads(line)
  if x['event']=='tracker_frame':
   assert not x['lightbars'],(name,'nonempty untyped bars unsupported by inherited numeric adapter')
   obs[x['exposure_ns']]={k:x[k] for k in ['exposure_ns','armors2d','armors3d','lightbars']}
 streams.append({'name':name,'run':str(run),'actor_sha256':sha(run/'actor.jsonl.gz'),'trace_sha256':sha(trace),'observation_count':len(obs),'observations':obs})
streams.sort(key=lambda e: e['name']!='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined')
identity=[{k:v for k,v in e.items() if k!='observations'} for e in streams]
input_bytes=json.dumps(identity,indent=2)+'\n'
if '--prepare-only' in sys.argv:
 (r/'INPUT_STREAMS.json').write_text(input_bytes);print('prepared',len(streams),'signed fixed observation streams');raise SystemExit(0)
assert (r/'INPUT_STREAMS.json').read_text()==input_bytes
seal=json.loads((r/'PREREPLAY_SEAL.json').read_text())
for file,digest in seal['files'].items():assert sha(Path(file))==digest,file
head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';env=dict(os.environ,AUTOAIM_CONFIG=str(head/'configs/candidate.yaml'),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
binaries={'baseline':negative/'shadow_combined','isolation':r/'isolation','candidate':r/'candidate'}
reports=[]
for stream in streams:
 if len(sys.argv)>1 and sys.argv[1] not in stream['name']:continue
 run=Path(stream['run']);assert sha(run/'actor.jsonl.gz')==stream['actor_sha256']
 # All variants use the current combined079a algorithm, except the new association policy.
 # Input_source old/combined identifies a frozen camera stream, not a different tested algorithm.
 for variant,binary in binaries.items():
  out=r/'runs'/stream['name']/variant;out.mkdir(parents=True,exist_ok=True)
  if (out/'check.json').exists():
   cached=json.loads((out/'check.json').read_text())
   assert cached['binary_sha256']==sha(binary) and cached['actor_sha256']==stream['actor_sha256'] and cached['input_trace_sha256']==stream['trace_sha256']
   assert cached['responses_sha256']==sha(out/'responses.jsonl') and cached['output_trace_sha256']==sha(out/'trace.jsonl')
   reports.append(cached);continue
  (out/'tracking_mode').write_text('multi_ekf\n');start=time.monotonic();ticks=frames=0
  with (out/'trace.jsonl').open('w') as err,(out/'responses.jsonl').open('w') as res:
   p=subprocess.Popen(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env)
   for line in gzip.open(run/'actor.jsonl.gz','rt'):
    x=json.loads(line);req=x['request'];req['time_s']=x['time_s'];f=req.get('frame')
    if f:
     f['image']['path']=str(run/'input_frames'/f'{f["frame_id"]:06}.png');exp=f['exposure_timestamp_ns']
     if exp!=0:req['observation_replay']=stream['observations'][exp];frames+=1
    p.stdin.write(json.dumps(req)+'\n');p.stdin.flush();line=p.stdout.readline()
    if not line:raise RuntimeError((stream['name'],variant,'early exit'))
    got=json.loads(line);assert got['status']=='ok',got;res.write(line);ticks+=1
   p.stdin.close();assert p.wait()==0
  report={'input':stream['name'],'variant':variant,'ticks':ticks,'numeric_observation_frames':frames,'binary_sha256':sha(binary),'elapsed_s':time.monotonic()-start,'actor_sha256':stream['actor_sha256'],'input_trace_sha256':stream['trace_sha256'],'responses_sha256':sha(out/'responses.jsonl'),'output_trace_sha256':sha(out/'trace.jsonl')}
  (out/'check.json').write_text(json.dumps(report,indent=2)+'\n');reports.append(report);print(stream['name'],variant,ticks,frames,round(report['elapsed_s'],2),flush=True)
(r/'REPLAY_RUNS.json').write_text(json.dumps(reports,indent=2)+'\n')
