from pathlib import Path
import json,gzip,hashlib
R=Path('autoaim-causal-t3b-diagnostic-replay-v1');O=Path('autoaim-causal-t3b-independent-review-v1')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((R/'PRE_RUN_SEAL.json').read_text());checked=0
for group in ('files','original_pngs'):
 for p,h in seal[group].items():assert sha(p)==h,p;checked+=1
origpath=next(p for p in seal['files']if p.endswith('/actor.jsonl.gz'));orig=[json.loads(x)for x in gzip.open(origpath,'rt')];out=[json.loads(x)for x in (R/'capture/responses.jsonl').read_text().splitlines()];reqs=[json.loads(x)for x in (R/'REQUESTS.jsonl').read_text().splitlines()]
def eq(a,b):
 if type(a)!=type(b):return False
 if isinstance(a,dict):return a.keys()==b.keys() and all(eq(a[k],b[k]) for k in a)
 if isinstance(a,list):return len(a)==len(b) and all(eq(x,y)for x,y in zip(a,b))
 return a==b
assert len(orig)==len(out)==len(reqs)==2501
for i,(a,b,q) in enumerate(zip(orig,out,reqs)):
 exp={k:v for k,v in a['response'].items()if k not in ('episode','control_time_ns','should_control')};assert len(exp)==21 and eq(exp,b),i
 original=a['request'];cur=dict(q);cur.pop('time_s');assert q['time_s']==a['time_s']
 if cur.get('frame'):
  cur=json.loads(json.dumps(cur));cur['frame']['image']['path']=original['frame']['image']['path']
 assert eq(cur,original),(i,'request mutation')
 assert 'observation_replay'not in q
es=[json.loads(x)for x in (R/'capture/events.jsonl').read_text().splitlines()if x.startswith('{')];obs=[x for x in es if x.get('event')=='tracker_frame'];commits=[x for x in es if x.get('event')=='model_correction_commit']
assert len(obs)==900 and out[-1]['inference_calls']==900
assert all(e['exposure_ns']>0 and e['exposure_ns']<=e['control_ns'] for e in obs)
pending=[];n=0
for e in es:
 if e.get('event')=='model_correction_trial':pending.append(e)
 if e.get('event')=='model_correction_commit':
  assert len(pending)==e['candidate_count'];s=pending[e['selected']]
  for k in ('instance_epoch','basis_epoch','theta_after','omega_after','accepted'):assert s[k]==e[k]
  assert s['speculative'] and not e['speculative'];pending=[];n+=1
assert not pending
result={'status':'PASS_EXACT_ORIGINAL_T3B_OUTPUT_GATE','requests':2501,'native_fields':21,'responses_typed_exact':True,'requests_unchanged_except_local_image_path_and_saved_time':True,'input_hashes_verified':checked,'original_pngs':len(seal['original_pngs']),'inference_calls':out[-1]['inference_calls'],'measured_frames':len(obs),'selected_trial_commit_matches':n,'response_sha256':sha(R/'capture/responses.jsonl'),'events_sha256':sha(R/'capture/events.jsonl'),'new_inference_run_by_reviewer':False,'new_physics_or_score':False}
(O/'OUTPUT_GATE.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
