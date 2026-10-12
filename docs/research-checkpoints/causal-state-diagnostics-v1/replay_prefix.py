from pathlib import Path
import json,gzip,copy,hashlib,subprocess,os,time,collections
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
stream=json.loads((W/'association-trusted-prior-candidate/INPUT_STREAMS.json').read_text())[0]
if stream['name']!='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined':raise RuntimeError('Unexpected stream selection')
run=Path(stream['run']);trace=W/'association-shadow-audit/runs'/stream['name']/'trace.jsonl'
if sha(run/'actor.jsonl.gz')!=stream['actor_sha256']or sha(trace)!=stream['trace_sha256']:raise RuntimeError('Original input identity changed')
obs={}
for line in trace.open():
 if not line.startswith('{'):continue
 r=json.loads(line)
 if r.get('event')=='tracker_frame':
  if r['lightbars']:raise RuntimeError('Unsupported numeric lightbar payload')
  obs[r['exposure_ns']]={k:r[k]for k in ('exposure_ns','armors2d','armors3d','lightbars')}
requests=[];images={};observation_count=0
for i,line in enumerate(gzip.open(run/'actor.jsonl.gz','rt')):
 if i>=501:break
 original=json.loads(line);req=copy.deepcopy(original['request']);req['time_s']=original['time_s'];f=req.get('frame')
 if f:
  image=run/'input_frames'/f'{f["frame_id"]:06}.png'
  if not image.is_file():raise RuntimeError('Missing original image')
  f['image']['path']=str(image);images[str(image)]=sha(image);ns=f['exposure_timestamp_ns']
  req['observation_replay']=obs[ns] if ns else {'exposure_ns':0,'armors2d':[],'armors3d':[],'lightbars':[]}
  if ns:observation_count+=1
 requests.append(req)
if len(requests)!=501 or requests[0]['control_time_ns']!=0 or requests[-1]['control_time_ns']!=5_000_000_000:raise RuntimeError('Wrong prefix')
requestpath=R/'PREFIX_REQUESTS.jsonl';requestpath.open('x').write(''.join(json.dumps(q,allow_nan=False)+'\n'for q in requests))
head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';env=dict(os.environ,AUTOAIM_CONFIG=str(head/'configs/candidate.yaml'),OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
fields=json.loads((W/'t3-portable-replay-entry-v2/INPUT_MANIFEST.json').read_text())['native_response_fields']
inputs={str(p):sha(p)for p in [Path(__file__),R/'PRE_REPLAY_CONTRACT.md',R/'BUILD_MANIFEST.json',requestpath,run/'actor.jsonl.gz',trace,head/'configs/candidate.yaml',head/'configs/candidate_executor.yaml',R/'bin/numeric_off',R/'bin/numeric_on']}
seal={'scope':'501 existing numeric-observation requests only; zero new detector inference/render/physics','inputs':inputs,'original_pngs_read_only':images,'numeric_observation_frames':observation_count,'native_fields':fields}
(R/'PREREPLAY_SEAL.json').open('x').write(json.dumps(seal,indent=2)+'\n')
results={};counts={}
for variant in ('off','on'):
 out=R/('replay_'+variant);out.mkdir(exist_ok=False);(out/'tracking_mode').write_text('multi_ekf\n')
 command=[str(R/'bin'/('numeric_'+variant)),str(head/'configs/candidate_executor.yaml')];start=time.monotonic()
 with (out/'stderr.jsonl').open('x')as err:
  proc=subprocess.run(command,input=requestpath.read_text(),stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env,timeout=60)
 (out/'responses.jsonl').open('x').write(proc.stdout)
 if proc.returncode!=0:raise RuntimeError('Actor '+variant+' failed '+str(proc.returncode))
 responses=[json.loads(l)for l in proc.stdout.splitlines()]
 if len(responses)!=501 or any(set(x)!=set(fields)for x in responses):raise RuntimeError('Invalid native response contract')
 if any(x['detector_executed']or x['inference_calls']!=0 for x in responses):raise RuntimeError('Inference unexpectedly executed')
 if responses[0]['frame_accepted']:raise RuntimeError('Exposure zero unexpectedly accepted')
 events=[]
 for l in (out/'stderr.jsonl').read_text().splitlines():
  if l.startswith('{'):
   try:events.append(json.loads(l))
   except ValueError:raise RuntimeError('Malformed diagnostic JSON')
 results[variant]=responses;counts[variant]={'exit_code':proc.returncode,'elapsed_s':time.monotonic()-start,'responses':len(responses),'tracking_responses':sum(x['tracking']for x in responses),'shoot_responses':sum(x['should_shoot']for x in responses),'completed_observations':sum(x['completed_result_observed_now']for x in responses),'inference_calls_max':max(x['inference_calls']for x in responses),'event_counts':dict(collections.Counter(x.get('event')for x in events)),'responses_sha256':sha(out/'responses.jsonl'),'stderr_sha256':sha(out/'stderr.jsonl')}
 if variant=='on':on_events=events

def typed(a,b):
 if type(a)is not type(b):return False
 if isinstance(a,dict):return a.keys()==b.keys() and all(typed(a[k],b[k])for k in a)
 if isinstance(a,list):return len(a)==len(b)and all(typed(x,y)for x,y in zip(a,b))
 return a==b
exact=all(typed(a,b)for a,b in zip(results['off'],results['on']));raw=counts['off']['responses_sha256']==counts['on']['responses_sha256']
if not exact or not raw:raise RuntimeError('Diagnostics changed control fields')
commits=[x for x in on_events if x.get('event')=='model_correction_commit'];inits=[x for x in on_events if x.get('event')=='model_initialization'];trials=[x for x in on_events if x.get('event')=='model_association_candidate']
coverage={'committed_reasons':dict(collections.Counter(x['reason']for x in commits)),'initialization_reasons':dict(collections.Counter(x['reason']for x in inits)),'committed_success':sum(x['accepted']for x in commits),'committed_failure':sum(not x['accepted']for x in commits),'nonzero_selected_commits':sum(x['selected']>0 for x in commits),'multiple_candidate_commits':sum(x['candidate_count']>1 for x in commits),'model_instances':sorted({x['instance_epoch']for x in inits+commits}),'basis_epochs':sorted({(x['instance_epoch'],x['basis_epoch'])for x in inits+commits}),'model_output_topologies_from_fire_trace':dict(collections.Counter(len(x['input_points'])for x in on_events if x.get('event')=='fire_horizon'))}
report={'status':'PASS_PREFIX_ONLY_ALL21_NATIVE_FIELDS_BYTE_AND_TYPED_EXACT','control_requests':501,'numeric_observation_frames':observation_count,'all_native_fields':21,'new_inferences':0,'new_rendering':0,'new_physics':0,'byte_identical_stdout':raw,'typed_exact':exact,'variants':counts,'diagnostic_event_coverage':coverage,'limits':['Known same-host numeric observation prefix; no new image inference or closed-loop qualification.','Observation replay is explicitly an existing diagnostic API, never substituted into formal image-only benchmark results.','Only observed event branches are covered by this prefix; helper unit tests do not prove unobserved actual-model branches.','Log-enabled runtime cost is not real-time qualification; default-off source statements are unchanged.']}
(R/'PREFIX_RESULT.json').open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
