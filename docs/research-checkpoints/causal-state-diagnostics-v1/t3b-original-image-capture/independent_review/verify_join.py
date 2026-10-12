from pathlib import Path
import json,hashlib,collections
R=Path('autoaim-causal-t3b-diagnostic-replay-v1');O=Path('autoaim-causal-t3b-independent-review-v1');sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
f=R/'SOURCE_FREEZE.json';assert sha(f)=='9dd241bda409a45a85aaa83f9ba0e1e8bbe8b174a3438d02390eaa03199abab8'
m=json.loads(f.read_text());assert len(m['files'])==24
for item in m['files']:assert sha(R/item['path'])==item['sha256'];assert (R/item['path']).stat().st_size==item['bytes']
read=lambda p:[json.loads(x)for x in Path(p).read_text().splitlines()if x.startswith('{')]
es=read(R/'capture/events.jsonl');old=read('t3b-postformal-diagnosis-v1/replay_retry1/events.jsonl');fire=[x for x in es if x.get('event')=='fire_horizon'];assert fire==[x for x in old if x.get('event')=='fire_horizon'];assert len(fire)==2389
joined=json.loads((R/'TEN_FAILURE_CAUSAL_JOIN.json').read_text());bad=json.loads(Path('autoaim-independent-causal-review-v1/TEN_COUNTEREXAMPLES.json').read_text());assert len(joined['counterexamples'])==len(bad['counterexamples'])==10
for p,h in joined['summary']['files'].items():assert sha(p)==h
cases={x['uid']:x for x in bad['counterexamples']};anchor=bars=0
for x in joined['counterexamples']:
 b=cases[x['uid']];a=x['previous'];c=x['current'];assert a['commit'] in es and c['commit'] in es and c['prediction'] in es
 assert a['instance_epoch']==c['instance_epoch']==1 and a['basis_epoch']==c['basis_epoch']==1
 assert a['commit_counter']+1==c['commit_counter'];assert a['commit']['selected']==c['commit']['selected']==0
 assert c['prediction']['omega_before']==a['commit']['omega_after'];assert c['prediction']['omega_before']==c['prediction']['omega_after']==c['commit']['omega_before']
 dt=(c['exposure_ns']-a['exposure_ns'])/1e9;alpha=(c['commit']['omega_after']-c['commit']['omega_before'])/dt;assert alpha==b['estimated_acceleration_rad_s2']==x['original_estimated_acceleration_rad_s2']
 for endpoint in (a,c):
  candidates=[e for e in es if e.get('event')=='model_association_candidate' and e['control_ns']==endpoint['observed_control_ns'] and e['instance_epoch']==endpoint['instance_epoch']];assert candidates==endpoint['candidates']
  assert endpoint['selected_candidate'] in candidates and endpoint['selected_candidate']['selected']
  frame=[e for e in es if e.get('event')=='tracker_frame' and e['exposure_ns']==endpoint['exposure_ns']];assert len(frame)==1
  assert frame[0]['armors2d']==endpoint['measured_armors2d'] and frame[0]['armors3d']==endpoint['measured_armors3d']
 shot=[e for e in fire if e['control_ns']==round(x['decision_s']*1e9)];assert len(shot)==1 and shot[0]['model_ns']==c['exposure_ns'] and shot[0]['omega']==c['commit']['omega_after']
 anchor+=a['selected_candidate']['anchor']!=c['selected_candidate']['anchor']
 barset=lambda ep:{v['model_lightbar'] for v in ep['selected_candidate']['assigned_lightbars']if v['accepted']}
 bars+=barset(a)!=barset(c)
assert anchor==3 and bars==6
res={'status':'PASS_BOUNDED_TEN_FAILURE_ATTRIBUTION','source_freeze_sha256':sha(f),'frozen_files':24,'identical_fire_horizon':2389,'failures':10,'all_same_instance_basis':True,'all_consecutive_commits':True,'all_selected_original_candidate_zero':True,'all_alpha_equals_current_correction_jump_over_dt':True,'anchor_changes':anchor,'accepted_model_bar_changes':bars,'physical_wrong_plate_proven':False,'new_hitrate_or_algorithm_fix':False}
(O/'CAUSAL_JOIN_AUDIT.json').write_text(json.dumps(res,indent=2)+'\n');print(json.dumps(res,indent=2))
