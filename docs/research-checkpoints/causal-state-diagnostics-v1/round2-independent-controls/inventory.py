from pathlib import Path
import json,gzip,hashlib,collections
W=Path.cwd();O=W/'autoaim-round2-independent-controls-v1';manifest=W/'association-trusted-prior-candidate/INPUT_STREAMS.json';streams=json.loads(manifest.read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();inventory=[]
selected=('01_constant','02_sine_nonreversing','04_alternating_plate_heights')
for s in streams:
 if not any(tag in s['name'] for tag in selected):continue
 run=Path(s['run']);trace=W/'association-shadow-audit/runs'/s['name']/'trace.jsonl';assert sha(run/'actor.jsonl.gz')==s['actor_sha256'];assert sha(trace)==s['trace_sha256']
 actors=[json.loads(x)for x in gzip.open(run/'actor.jsonl.gz','rt')];events=[json.loads(x)for x in trace.read_text().splitlines()if x.startswith('{')];frames=[x for x in events if x.get('event')=='tracker_frame'];assert len(actors)==2501 and len(frames)==900
 byex={x['exposure_ns']:x for x in frames};assert len(byex)==900
 matched=0;keys=set();nonempty=0;requests={}
 for row in actors:
  req=row['request'];assert 'observation_replay'not in req;f=req.get('frame')
  if not f or not f['exposure_timestamp_ns']:continue
  e=byex[f['exposure_timestamp_ns']];assert e['control_ns']==req['control_time_ns'];assert e['own_q']==f['own']['pitchlink_to_world_quaternion_wxyz'];assert e['exposure_ns']<=e['control_ns'];keys.update(e);nonempty+=bool(e['lightbars']);matched+=1
 assert matched==900
 provenance=json.loads((run/'provenance.json').read_text());pinnedcheck=W/'association-shadow-audit/runs'/s['name']/'check.json';check=json.loads(pinnedcheck.read_text());assert not check['mismatches']
 inventory.append({'name':s['name'],'use':'round2_unfitted_regression_control_not_globally_unseen','original_trajectory_variant':run.name,'source_run':str(run.relative_to(W)),'actor_sha256':s['actor_sha256'],'measurement_trace':str(trace.relative_to(W)),'measurement_trace_sha256':s['trace_sha256'],'provenance_sha256':sha(run/'provenance.json'),'requests':2501,'measured_frames':900,'unique_exposures':900,'pose_and_control_timestamp_matches':900,'nonempty_untyped_lightbars':nonempty,'measurement_fields_allowed':['exposure_ns','armors2d','armors3d','lightbars'],'own_pose_source':'original_request.frame.own','prior_validation_fields':check['fields'],'prior_validation_limit':'Historical original replay compared only the listed15fields, not the complete21field native contract','prior_validation_sha256':sha(pinnedcheck),'asset_identity':provenance['asset_hashes'],'identity_gate':'Requires current baseline/candidate same wrapper, same config and objects except preregistered candidate delta. Original40f7/079a response is not expected to equal T2. Do not equate different trajectory clocks or prior15field checks with current21field qualification.'})
assert len(inventory)==6
# Formal T2 trajectories have requests/images for all six but only03/05/06diagnostic fire traces; no rawmeasurement claim.
formal=[]
for run in sorted((W/'autoaim-t2-stage1-regression/formal_results').glob('dynamic_*')):
 p=run/'actor.jsonl.gz'
 if p.exists():formal.append({'name':run.name,'actor_sha256':sha(p),'source_run':str(run.relative_to(W)),'actual_t2_raw_measurements_qualified_here':False,'purpose':'Archived request/image evidence only; no new inference authorized by this inventory'})
report={'scope':'Read-only input identity inventory; no candidate runs, no held-out outcome scoring','manifest_sha256':sha(manifest),'regression_controls':inventory,'formal_t2_inventory':formal,'development_stream':'autoaim-causal-t3b-diagnostic-replay-v1/MEASURED_OBSERVATIONS.jsonl','development_stream_sha256':sha(W/'autoaim-causal-t3b-diagnostic-replay-v1/MEASURED_OBSERVATIONS.jsonl'),'development_case':'actualT3B03reversal already fully inspected','historical_exposure_warning':'All source datasets were previously used or inspected in earlier project stages. They are withheld only from this round candidate tuning; no global unseen/generalization claim.05vertical and06combined remain known secondary checks, never newly heldout.'}
(O/'INPUT_INVENTORY.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({'controls':len(inventory),'requests_each':2501,'measured_each':900,'formal_t2_archives':len(formal),'nonempty_lightbars':[x['nonempty_untyped_lightbars']for x in inventory],'no_execution':True},indent=2))
