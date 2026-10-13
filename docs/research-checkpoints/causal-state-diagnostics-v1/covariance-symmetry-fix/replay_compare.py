from pathlib import Path
import hashlib,json,copy,os,subprocess,time,collections,struct,math
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:[json.loads(l)for l in p.open()if l.startswith('{')]
capture=W/'autoaim-causal-t3b-diagnostic-replay-v1';qualified=json.loads((capture/'RESULT.json').read_text())
if qualified['status']!='PASS_ALL_2501_X_21_TYPED_EXACT':raise RuntimeError('Unqualified source capture')
if sha(capture/'MEASURED_OBSERVATIONS.jsonl')!=qualified['measured_observations_sha256']:raise RuntimeError('Measurement capture drift')
original=read(capture/'REQUESTS.jsonl');expected=read(capture/'capture/responses.jsonl');observations={r['exposure_ns']:r for r in read(capture/'MEASURED_OBSERVATIONS.jsonl')}
if len(original)!=2501 or len(expected)!=2501 or len(observations)!=900:raise RuntimeError('Wrong qualified stream sizes')
requests=copy.deepcopy(original)
for req in requests:
 f=req.get('frame')
 if not f:continue
 ns=f['exposure_timestamp_ns']
 if ns:
  obs=observations[ns]
  if obs['control_ns']!=req['control_time_ns'] or obs['lightbars']:raise RuntimeError('Capture alignment/schema mismatch')
  if obs['own_q']!=f['own']['pitchlink_to_world_quaternion_wxyz']:raise RuntimeError('Exposure pose mismatch')
  req['observation_replay']={k:obs[k]for k in ['exposure_ns','armors2d','armors3d','lightbars']}
 else:req['observation_replay']={'exposure_ns':0,'armors2d':[],'armors3d':[],'lightbars':[]}
(R/'REQUESTS.jsonl').open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in requests))
m=json.loads((R/'BUILD_MANIFEST.json').read_text());head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')};fields=list(expected[0])
for p,h in m['files'].items():
 if sha(p)!=h:raise RuntimeError('Build input drift '+p)
source_seal=json.loads((capture/'PRE_RUN_SEAL.json').read_text());images=source_seal['original_pngs']
for p,h in images.items():
 if sha(p)!=h:raise RuntimeError('Original PNG changed')
files=[R/'REQUESTS.jsonl',R/'BUILD_MANIFEST.json',R/'CONTRACT.md',Path(__file__),capture/'REQUESTS.jsonl',capture/'MEASURED_OBSERVATIONS.jsonl',capture/'capture/responses.jsonl',capture/'RESULT.json',head/'configs/candidate.yaml',head/'configs/candidate_executor.yaml']
seal={'scope':'Captured T3B measured observations only; no detector inference; all21 fields and low-bit changes preserved','files':{str(p):sha(p)for p in files},'original_pngs_read_for_shape_only':images,'native_fields':fields,'baseline_original_expected_protocol_differences':['runner_identity','detector_executed','inference_calls']}
(R/'PRE_REPLAY_SEAL.json').open('x').write(json.dumps(seal,indent=2)+'\n')
variants=[];outputs={}
for name,binary,expectedhash in [('baseline',Path(m['baseline_numeric_binary']['path']),m['baseline_numeric_binary']['sha256']),('candidate',R/'bin/candidate_numeric',next(x['binary_sha256']for x in m['links']if x['name']=='numeric'))]:
 if sha(binary)!=expectedhash:raise RuntimeError('Actor identity drift')
 out=R/('replay_'+name);out.mkdir();(out/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic();cmd=[str(binary),str(head/'configs/candidate_executor.yaml')]
 with(out/'stderr.jsonl').open('x')as err:p=subprocess.run(cmd,input=(R/'REQUESTS.jsonl').read_text(),stdout=subprocess.PIPE,stderr=err,text=True,cwd=out,env=env,timeout=120)
 (out/'responses.jsonl').open('x').write(p.stdout);rows=[json.loads(l)for l in p.stdout.splitlines()];outputs[name]=rows
 if p.returncode!=0 or len(rows)!=2501 or any(set(x)!=set(fields)or x['detector_executed']or x['inference_calls']!=0 for x in rows)or rows[0]['frame_accepted']:raise RuntimeError('Run/inference/native contract failed '+name)
 variants.append({'name':name,'elapsed_s':time.monotonic()-start,'exit_code':p.returncode,'responses':len(rows),'inference_calls':0,'binary_sha256':sha(binary),'responses_sha256':sha(out/'responses.jsonl'),'stderr_sha256':sha(out/'stderr.jsonl'),'tracking_outputs':sum(x['tracking']for x in rows),'shoot_outputs':sum(x['should_shoot']for x in rows),'command':cmd})
# Compare IEEE bits too, so signed-zero and last-bit changes cannot be hidden.
def leafdiff(a,b,path=''):
 if type(a)is not type(b):return [{'path':path,'baseline':a,'candidate':b,'type_change':True}]
 if isinstance(a,dict):
  out=[]
  for k in sorted(set(a)|set(b)):
   out.extend(leafdiff(a.get(k),b.get(k),path+'.'+k if path else k))
  return out
 if isinstance(a,list):
  if len(a)!=len(b):return [{'path':path,'baseline':a,'candidate':b,'length_change':True}]
  return [d for i,(x,y)in enumerate(zip(a,b))for d in leafdiff(x,y,f'{path}[{i}]')]
 same=struct.pack('>d',a)==struct.pack('>d',b)if isinstance(a,float)else a==b
 if same:return []
 d={'path':path,'baseline':a,'candidate':b}
 if isinstance(a,float):d.update(baseline_hex=a.hex(),candidate_hex=b.hex(),abs_difference=abs(a-b))
 return[d]
all_diffs=[];byfield=collections.Counter();maxabs={};transitions=collections.Counter();structured_diffs=0
for i,(a,b)in enumerate(zip(outputs['baseline'],outputs['candidate'])):
 differences=leafdiff(a,b);transitions[f"{int(a['should_shoot'])}->{int(b['should_shoot'])}"]+=1
 if differences:all_diffs.append({'request_index':i,'control_ns':requests[i]['control_time_ns'],'leaf_differences':differences})
 for d in differences:
  top=d['path'].split('.')[0].split('[')[0];byfield[top]+=1
  if 'abs_difference'in d:maxabs[top]=max(maxabs.get(top,0.),d['abs_difference'])
(R/'ALL_NATIVE_DIFFERENCES.jsonl').open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in all_diffs))
# Keep all structured diagnostic differences too; raw stderr is retained verbatim.
structured=[];da=read(R/'replay_baseline/stderr.jsonl');db=read(R/'replay_candidate/stderr.jsonl')
for i,(a,b)in enumerate(zip(da,db)):
 d=leafdiff(a,b)
 if d:structured.append({'event_index':i,'baseline_event':a.get('event'),'candidate_event':b.get('event'),'baseline_control_ns':a.get('control_ns'),'candidate_control_ns':b.get('control_ns'),'leaf_differences':d})
(R/'ALL_DIAGNOSTIC_DIFFERENCES.jsonl').open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in structured))
base_image_diffs=[];protocol=collections.Counter()
for i,(a,b)in enumerate(zip(expected,outputs['baseline'])):
 ds=leafdiff(a,b)
 unexpected=[]
 for d in ds:
  top=d['path'].split('.')[0].split('[')[0]
  if top in seal['baseline_original_expected_protocol_differences']:protocol[top]+=1
  else:unexpected.append(d)
 if unexpected:base_image_diffs.append({'request_index':i,'control_ns':requests[i]['control_time_ns'],'leaf_differences':unexpected})
(R/'BASELINE_VS_IMAGE_UNEXPECTED_DIFFERENCES.jsonl').open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in base_image_diffs))
input_drift=[p for p,h in seal['files'].items()if sha(p)!=h]+[p for p,h in images.items()if sha(p)!=h]
report={'status':'COMPLETED_NUMERIC_REPAIR_COMPARISON_NOT_PERFORMANCE_QUALIFICATION','requests_per_variant':2501,'native_fields_compared':21,'new_inference_calls':0,'new_renderer_or_physics_runs':0,'variants':variants,'baseline_vs_original_t3b_image':{'declared_protocol_differences_counts':dict(protocol),'unexpected_different_response_count':len(base_image_diffs),'remaining_18_fields_bitwise_typed_exact':not base_image_diffs},'baseline_vs_candidate':{'responses_with_any_difference':len(all_diffs),'native_field_leaf_difference_counts':dict(byfield),'maximum_absolute_numeric_difference_by_field':maxabs,'should_shoot_transitions':dict(transitions),'raw_stdout_identical':variants[0]['responses_sha256']==variants[1]['responses_sha256']},'structured_stderr_comparison':{'baseline_events':len(da),'candidate_events':len(db),'differing_event_pairs':len(structured),'unpaired_baseline_events':len(da)-min(len(da),len(db)),'unpaired_candidate_events':len(db)-min(len(da),len(db))},'input_drift':input_drift,'limits':['Numerical low-bit differences are preserved, not rounded away.','Any unchanged shoot decisions describe fixed requests, not actual physical projectile/hit results.','T2 RobotModel repair tested with unchanged T3B fire/trajectory object set on the original T3B measurement stream.','No production deployment or global zero-difference guarantee.']}
(R/'RESULT.json').open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
if input_drift:raise SystemExit(1)
