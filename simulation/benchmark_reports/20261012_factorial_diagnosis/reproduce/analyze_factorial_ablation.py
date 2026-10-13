"""Read-only 2x2 analysis of four registered new runs plus four fixed references."""
import argparse,hashlib,json,pathlib,csv,importlib.util
H=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def write(p,j):p.write_text(json.dumps(j,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def main():
 p=argparse.ArgumentParser();p.add_argument('root',type=pathlib.Path);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--baseline-root',type=pathlib.Path);p.add_argument('--combined-root',type=pathlib.Path);p.add_argument('--regression-results',type=pathlib.Path);a=p.parse_args();r=a.root.resolve();out=a.out.resolve()
 if out.exists():raise RuntimeError('Refuse to replace prior analysis')
 c=read(r/'COMPLETED.json');assert c['new_runs']==4 and c['known_cases']==2
 plan=read(r/'ABLATION_REGISTRATION.json');bridge=read(r/'EXECUTION_BRIDGE.json');refs=read(r/'REFERENCE_ENDPOINT_LOCK.json');records=[];audits=[]
 script=pathlib.Path(__file__).parent/'independent_auditors/verify_uid_lifecycle_evidence_v3.py';assert H(script)=='1c601392b36fbf455e5f5049a3dda02436d729f032f16b99f2e41bbb55e47c27'
 sp=importlib.util.spec_from_file_location('uid_audit',script);mod=importlib.util.module_from_spec(sp);sp.loader.exec_module(mod)
 for case in plan['cases']:
  cid=case['pair_id'];scenes=set()
  for role,m,g in [('baseline',0,0),('muzzle_only',1,0),('guarded_only',0,1),('combined',1,1)]:
   if role in ('baseline','combined'):
    d=pathlib.Path(bridge['reference_endpoints'][cid][role]['path'])
    if cid.endswith('s1729'):
     source_root=a.baseline_root if role=='baseline' else a.combined_root
     if source_root:d=source_root/'runs/formal'/cid/refs['endpoints'][cid][role]['variant']
    elif a.regression_results:d=a.regression_results/'runs'/cid/refs['endpoints'][cid][role]['variant']
    e=refs['endpoints'][cid][role];assert all(H(d/k)==h for k,h in e['files'].items())
   else:d=r/'runs'/cid/('candidate_'+role)
   s=read(d/'summary.json');assert s['status']=='completed' and not (d/'failure.json').exists();audit=mod.audit(d)
   for ak,sk in [('full_window','full_registered'),('first_life','own_first_life')]:
    for x,y in [('launched','launched'),('resolved','resolved'),('armor_contacts','geometric_armor_contacts'),('effective_hits','valid_damage_hits'),('hp_removed','valid_hp_removed')]:assert audit[ak][x]==s['windows'][sk][y]
   assert audit['first_death_from_scoring_start_s']==s['first_kill']['time_s']
   scenes.add(H(d/'scene.xml'))
   files={x.name:H(x) for x in sorted(d.iterdir()) if x.is_file()}
   rec={'case_id':cid,'distance_m':case['distance_m'],'motion':case['motion'],'seed':case['seed'],'role':role,'muzzle_factor':m,'guarded_factor':g,'actual_variant':s['variant'],'protocol_id':s['protocol_id'],'first_kill':s['first_kill'],'first_life':s['windows']['own_first_life'],'full_window':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'counts':s['counts'],'asset_hashes':s['asset_hashes'],'record_hashes':files}
   records.append(rec);audits.append({'case_id':cid,'role':role,'uid_audit_passed':True,'summary_sha256':files['summary.json'],'auditor_sha256':H(script)})
  assert len(scenes)==1
 contrasts=[]
 for case in plan['cases']:
  cells={x['role']:x for x in records if x['case_id']==case['pair_id']};allobserved=all(x['first_kill']['event'] for x in cells.values());metrics={}
  for name,extract in [('restricted_first_kill_s',lambda x:x['first_kill']['restricted_time_s']),('first_life_shots',lambda x:x['first_life']['launched']),('tracking_fraction',lambda x:x['tracking_fraction'])]:
   v={k:extract(x) for k,x in cells.items()};z,m,g,mg=(v[k] for k in ('baseline','muzzle_only','guarded_only','combined'))
   metrics[name]={'values':v,'muzzle_effect_without_guarded':m-z,'guarded_effect_without_muzzle':g-z,'muzzle_effect_with_guarded':mg-g,'guarded_effect_with_muzzle':mg-m,'interaction':mg-m-g+z}
  contrasts.append({'case_id':case['pair_id'],'all_first_kills_observed':allobserved,'metrics':metrics})
 out.mkdir(parents=True)
 write(out/'factorial_results.json',{'schema':'known-case-factorial-analysis-v1','planned_new_runs':4,'completed_new_runs':4,'reused_reference_runs':4,'records':records,'contrasts':contrasts,'scope':'Two previously observed synthetic cases, one deterministic episode per factor cell. Development diagnosis only; no general ranking, statistical significance, physical-hardware or perception qualification.'})
 write(out/'audit_status.json',{'records':audits,'uid_auditor_sha256':H(script),'checks':'UID, first-life and full-window cohorts, first-kill times, preserved reference hashes and scene identity checked from raw records. Does not certify image-domain realism.'})
 with (out/'factorial_results.csv').open('w',newline='') as f:
  columns=['case_id','role','muzzle_factor','guarded_factor','first_kill_event','first_kill_score_s','first_kill_absolute_s','first_life_shots','first_life_armor','first_life_valid','full_shots','full_armor','full_valid','tracking_fraction'];w=csv.DictWriter(f,fieldnames=columns);w.writeheader()
  for x in records:w.writerow(dict(zip(columns,[x['case_id'],x['role'],x['muzzle_factor'],x['guarded_factor'],x['first_kill']['event'],x['first_kill']['time_s'],x['first_kill']['absolute_first_death_s'],x['first_life']['launched'],x['first_life']['geometric_armor_contacts'],x['first_life']['valid_damage_hits'],x['full_window']['launched'],x['full_window']['geometric_armor_contacts'],x['full_window']['valid_damage_hits'],x['tracking_fraction']])))
 print(json.dumps(contrasts,indent=2))
if __name__=='__main__':main()
