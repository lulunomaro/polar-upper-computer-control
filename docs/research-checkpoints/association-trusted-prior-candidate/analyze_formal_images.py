from pathlib import Path
import json,gzip,hashlib,collections
r=Path(__file__).resolve().parent;w=r.parent;out=r/'formal_actor';name='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
s=next(x for x in json.loads((r/'INPUT_STREAMS.json').read_text()) if x['name']==name);run=Path(s['run']);archived=[json.loads(l) for l in gzip.open(run/'actor.jsonl.gz','rt')];assert len(archived)==2501
summaries={};formal={};pngs={}
for x in archived:
 f=x['request'].get('frame')
 if f:
  p=run/'input_frames'/f'{f["frame_id"]:06}.png';pngs[str(p)]=sha(p)
for variant in ['baseline','isolation','candidate']:
 p=out/'image_replay'/variant/'responses.jsonl';a=[json.loads(l) for l in p.open()];formal[variant]=a;b=[json.loads(l) for l in (r/'runs'/name/variant/'responses.jsonl').open()];assert len(a)==len(b)==2501
 assert set(a[0])==set(b[0]);fields=sorted(set(a[0])-{'runner_identity','detector_executed','inference_calls'});assert len(fields)==18
 counters=collections.Counter();count=0
 for i,(x,y,original) in enumerate(zip(a,b,archived)):
  assert set(x)==set(a[0]);assert x['runner_identity']=='rmcs-sync-rebuild-v2';assert y['runner_identity']=='rmcs-numeric-tracker-replay-diagnostic'
  assert {k:x[k] for k in fields}=={k:y[k] for k in fields},(variant,i,'functional difference')
  for k in x:
   if x[k]!=y[k]:counters[k]+=1
  count+=x['detector_executed'];assert x['inference_calls']==count
  assert not y['detector_executed'] and y['inference_calls']==0
  assert x['clock_time_ns']==original['request']['control_time_ns']
 assert count==900
 summaries[variant]={'ticks':len(a),'native_fields':len(a[0]),'exact_numeric_functional_fields':fields,'exact_numeric_functional_rows':len(a),'intentional_diagnostic_different_fields_and_rows':dict(counters),'real_inference_calls':count,'responses_sha256':sha(p)}
assert formal['baseline']==formal['isolation']
for i,(native,arch) in enumerate(zip(formal['baseline'],archived)):
 assert all(native[k]==arch['response'][k] for k in native),(i,'original archive native difference')
 req=arch['request'];resp=arch['response'];assert resp['episode']==req['episode'] and resp['control_time_ns']==req['control_time_ns'] and resp['should_control']==native['tracking']
result={'status':'PASS_CORRECTED_FORMAL_FIXED_PNG_INTERFACE','first_run_status':'All3 native processes completed successfully; original comparison script failed on overbroad telemetry equality and missing outer-envelope key. No rerun; failed script/log retained.','actor_sha256':s['actor_sha256'],'input_pngs':pngs,'image_requests':len(pngs),'nonzero_exposure_inferences_per_variant':900,'baseline_isolation_exact_native_response_objects':2501,'baseline_original_archive_native_response_objects':2501,'original_outer_envelope_mapping_rows':2501,'variants':summaries,'scope_correction_sha256':sha(r/'FORMAL_INTERFACE_SCOPE_CORRECTION.md'),'limits':['Only one known complete frozen camera stream; no renderer or feedback.','Native wrapper/real detector behavior checked, not hit rate or real-time deadline.','Original outer Python actor fields are archive/source contract checks, not execution of a newly modified outer adapter. Validator must preserve that layer.']}
(out/'FORMAL_IMAGE_RESULT.json').write_text(json.dumps(result,indent=2)+'\n');print(result['status']);print('native baseline/isolation and original archive exact',2501,'numeric functional fields',18,'real inferences each',900)
