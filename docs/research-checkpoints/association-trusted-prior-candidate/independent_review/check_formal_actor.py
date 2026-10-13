"""Read-only audit of saved real-detector/formal-wrapper output. Never reruns actor."""
from pathlib import Path
import json,gzip,hashlib,collections
r=Path(__file__).resolve().parents[1];w=r.parent;out=r/'formal_actor';name='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
manifest=json.loads((out/'FORMAL_BUILD_MANIFEST.json').read_text())
for p,h in manifest['input_files'].items():assert sha(p)==h,p
for v in manifest['variants']:
 assert sha(out/('rmcs_formal_'+v['name']))==v['binary_sha256'] and sha(out/(v['name']+'.o'))==v['object_sha256']
 assert not v['diagnostic_trace_macro'] and not any('TRANSACTION_TRACE' in x for x in v['compile'])
 assert any('TRANSACTION_PRESERVE_ORIGINAL' in x for x in v['compile'])==(v['name']=='isolation')
 assert all('numeric_trace_main.o' not in x for x in v['link'])
 assert any(x.endswith('/main.cpp.o') for x in v['link'])
entry=next(e for e in json.loads((r/'INPUT_STREAMS.json').read_text()) if e['name']==name);run=Path(entry['run']);assert sha(run/'actor.jsonl.gz')==entry['actor_sha256'];actor=[json.loads(s) for s in gzip.open(run/'actor.jsonl.gz','rt')]
frozen=json.loads((w/'association-shadow-audit/INPUT_IDENTITIES.json').read_text());f=next(x for x in frozen['runs'] if (w/x['run']).resolve()==run.resolve());pngs={}
for x in actor:
 frame=x['request'].get('frame')
 if frame:
  p=run/'input_frames'/f'{frame["frame_id"]:06}.png';rel=str(p.relative_to(w));assert sha(p)==f['files'][rel];pngs[rel]=sha(p)
assert len(pngs)==901
allrows={};reports={}
for v in ['baseline','isolation','candidate']:
 path=out/'image_replay'/v/'responses.jsonl';a=[json.loads(s) for s in path.open()];b=[json.loads(s) for s in (r/'runs'/name/v/'responses.jsonl').open()];assert len(a)==len(b)==len(actor)==2501;counter=0;diff=collections.Counter()
 for j,(actual,numeric,input_) in enumerate(zip(a,b,actor)):
  assert set(actual)==set(numeric) and len(actual)==21
  for k in actual:
   if actual[k]!=numeric[k]:diff[k]+=1
   if k not in ['runner_identity','detector_executed','inference_calls']:assert actual[k]==numeric[k],(v,j,k)
  assert actual['runner_identity']=='rmcs-sync-rebuild-v2' and numeric['runner_identity']=='rmcs-numeric-tracker-replay-diagnostic'
  assert actual['clock_time_ns']==input_['request']['control_time_ns'] and actual['time_s']==input_['time_s']
  assert actual['status']=='ok' and actual['detector_executed']==actual['frame_accepted']
  counter+=int(actual['detector_executed']);assert actual['inference_calls']==counter
  assert numeric['detector_executed'] is False and numeric['inference_calls']==0
  if v=='baseline':
   assert all(actual[k]==input_['response'][k] for k in actual)
   assert input_['response']['episode']==input_['request']['episode']==0
   assert input_['response']['control_time_ns']==input_['request']['control_time_ns']==actual['clock_time_ns']
   assert input_['response']['should_control']==actual['tracking']
 assert counter==900
 allrows[v]=a;reports[v]={'responses':2501,'shared_fields':21,'equal_functional_fields':18,'expected_difference_counts':dict(diff),'real_detector_calls':counter,'responses_sha256':sha(path)}
assert allrows['baseline']==allrows['isolation']
proto=json.loads((out/'FORMAL_PROTOCOL_RESULT.json').read_text())
for v,s in proto['variants'].items():assert s['requests']==15
protocol_rows={v:[json.loads(s) for s in (out/'protocol'/v/'responses.jsonl').open()] for v in ['baseline','isolation','candidate']}
assert protocol_rows['baseline']==protocol_rows['isolation']==protocol_rows['candidate'];assert len(protocol_rows['baseline'])==15
result={'status':'PASS_FORMAL_INTERFACE_WITH_EXPLICIT_COMPARATOR_CORRECTION','candidate_binary_sha256':sha(out/'rmcs_formal_candidate'),'formal_build_manifest_sha256':sha(out/'FORMAL_BUILD_MANIFEST.json'),'bound_build_inputs_rehashed':len(manifest['input_files']),'preregistered_input_pngs_rehashed':len(pngs),'input_actor_sha256':entry['actor_sha256'],'baseline_isolation_full_response_pairs':2501,'baseline_matches_all_21_original_actor_fields':True,'variant_reports':reports,'protocol_smoke_requests_per_variant':15,'protocol_smoke_is_not_15_seconds':True,'dependency_layout_link':str(r/'deps'),'dependency_literal_target':str((r/'deps').readlink()),'dependency_resolved_target':str((r/'deps').resolve()),'initial_entry_failure_sha256':sha(r/'FORMAL_IMAGE.log'),'initial_entry_script_sha256':sha(r/'qualify_formal_images.py'),'required_deviation':['Initial script incorrectly demanded detector execution telemetry equal injected numeric playback. Actual real-detector900calls and injected0calls independently verified for every tick.','Initial script also assumed episode/control_time_ns/should_control in raw responses and raised KeyError before writing a result JSON. Failed script/log and original outputs retained.','Raw formal and numeric wrappers both omit the three outer-driver envelope fields; their historical baseline mapping verified separately. Future closed-loop driver must separately preserve its own envelope/UID contract.'],'scope':['One fixed archived900-observation/901-image stream through actual detector. No renderer, feedback or native rerun by reviewer.','18 functional fields equal across formal and numeric; do not call entire formal/numeric responses equal. Baseline and isolation formal responses ARE fully equal.','Algorithm qualification and integration checks allow preparing bounded closed-loop only after exact source-role/runner lock/plan review. No production or hit-rate qualification.','Minimal T2 module recompile and link of frozen079a objects, not an independently rebuilt full dependency stack.'],'png_hashes':pngs}
(r/'independent_review/FORMAL_ACTOR_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print('PASS formal actor',result['candidate_binary_sha256'],reports)
