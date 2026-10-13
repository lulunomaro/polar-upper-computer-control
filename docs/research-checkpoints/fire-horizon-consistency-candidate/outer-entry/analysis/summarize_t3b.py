"""Compare only the two registered T3B cases against the exact frozen T2 result objects."""
from pathlib import Path
import argparse,copy,hashlib,json
P=Path(__file__).resolve().parent;S=P.parent/'autoaim-t3b-stage1-regression';OLD=P.parent/'autoaim-t2-stage1-analysis/RESULTS_FINAL.json';H=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def require(ok,message):
 if not ok:raise ValueError(message)
def validate_terminal(d,s,a,case,progress,lockpath):
 require(not (d/'failure.json').exists(),'Failure takes priority over summary')
 record=[r for r in progress.get('records',[]) if r['pair_id']==case['pair_id']]
 require(len(record)==1 and record[0]['summary_sha256']==H(d/'summary.json'),'Missing/duplicate/changed terminal record')
 lock=read(lockpath);require(s['execution_lock_sha256']==H(lockpath),'Wrong execution lock')
 require(s['asset_hashes']==lock['variants']['dynamic_t3b_incoming_intercept'],'Wrong source/model/config assets')
 require(s['case_sha256']==case['case_sha256'] and s['variant']=='dynamic_t3b_incoming_intercept' and s['status']=='completed','Wrong terminal identity')
 require(a['record_integrity']['decoded_and_hashed_input_frames']==901 and a['record_integrity']['validated_control_ticks']==2501,'Incomplete pixel/control evidence')
 require(a['record_integrity']['provenance_sha256']==H(d/'provenance.json'),'Changed provenance')
 for name in ('independent_uid','complete_fire_archive'):
  for rel,h in a[name]['file_sha256'].items():require(H(d/rel)==h,'Changed raw/audited file: '+rel)
 require(s['source_calls']==2501,'Wrong source call count')
 for key,value in a['record_integrity']['recomputed_counts'].items():require(s['counts'][key]==value,'Summary counter mismatch: '+key)
 require(s['tracking_fraction']==s['counts']['tracking_ticks']/s['counts']['scoring_ticks'],'Tracking fraction mismatch')
 k=s['first_kill'];death=k['absolute_first_death_s'];require(death==a['independent_uid']['first_death_absolute_s'],'Raw first-death mismatch');start,end=case['warmup_s'],case['scoring_end_s'];event=death is not None and death<=end
 require(k['event']==event and k['time_s']==(death-start if event else None) and k['censor_time_s']==end-start and k['restricted_time_s']==(min(death,end)-start if death is not None else end-start),'First-kill/censoring mismatch')
 for x,y in (('full_window','full_registered'),('first_life','own_first_life')):
  for l,r in (('launched','launched'),('resolved','resolved'),('armor_contacts','geometric_armor_contacts'),('effective_hits','valid_damage_hits'),('hp_removed','valid_hp_removed')):require(a['independent_uid'][x][l]==s['windows'][y][r],'Raw UID/window mismatch')
  c=s['windows'][y];require(c['resolved']==c['launched'],'Unsettled cohort');require(c['valid_hits_per_launched']==(c['valid_damage_hits']/c['launched'] if c['launched'] else None),'Invalid zero-shot rate')
 require(not any(s['counts'][k] for k in ('fire_without_tracking','fire_with_stale_target')),'Source safety anomaly')

def build():
 plan=read(S/'registration/T3B_REGRESSION_PLAN.json');require(H(OLD)==plan['original_t2_results_sha256'],'Frozen T2 result changed');old=read(OLD);oldrows={r['pair_id']:r for r in old['rows']};progress=read(S/'formal_results/PROGRESS.json') if (S/'formal_results/PROGRESS.json').exists() else {'records':[]};require(len({r['pair_id'] for r in progress['records']})==len(progress['records']),'Duplicate terminal records');rows=[];count=0
 for case in plan['formal_cases_unchanged']:
  base=copy.deepcopy(oldrows[case['pair_id']]['variants']['t2_trusted_prior']);require(base['status']=='completed_audited','Invalid T2 baseline');d=S/'formal_results'/case['pair_id'];ap=d.parent/(d.name+'_audit.json')
  if (d/'failure.json').exists():candidate={'status':'failed_preserved','failure_sha256':H(d/'failure.json')}
  elif not (d/'summary.json').exists():candidate={'status':'not_run'}
  elif not ap.exists() or not any(r['pair_id']==case['pair_id'] for r in progress['records']):candidate={'status':'raw_episode_preserved_not_audited','summary_sha256':H(d/'summary.json')}
  else:
   s=read(d/'summary.json');a=read(ap);validate_terminal(d,s,a,case,progress,S/'runtime/registration/EXECUTION_LOCK.json');candidate={'status':'completed_audited','summary_sha256':H(d/'summary.json'),'first_kill':s['first_kill'],'first_life_launch_cohort':s['windows']['own_first_life'],'full_launch_cohort':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'detector_positive_fraction':s['detector_positive_fraction'],'counts':s['counts'],'source_calls':s['source_calls'],'wall_seconds':s['wall_seconds'],'asset_hashes':s['asset_hashes'],'execution_lock_sha256':s['execution_lock_sha256'],'audit_sha256':H(ap),'contact_threshold_sensitivity':a['contact_threshold_sensitivity'],'complete_fire_archive':a['complete_fire_archive']};count+=1
  row={'pair_id':case['pair_id'],'mechanism':case['mechanism'],'case_sha256':case['case_sha256'],'variants':{'t2_trusted_prior':base,'t3b_incoming_intercept':candidate}}
  if candidate['status']=='completed_audited':
   row['descriptive_t3b_minus_t2']={'restricted_first_kill_time_s':candidate['first_kill']['restricted_time_s']-base['first_kill']['restricted_time_s'],'both_kills_observed':candidate['first_kill']['event'] and base['first_kill']['event'],'first_life_launches':candidate['first_life_launch_cohort']['launched']-base['first_life_launch_cohort']['launched'],'first_life_effective_hits':candidate['first_life_launch_cohort']['valid_damage_hits']-base['first_life_launch_cohort']['valid_damage_hits'],'full_window_launches':candidate['full_launch_cohort']['launched']-base['full_launch_cohort']['launched'],'full_window_effective_hits':candidate['full_launch_cohort']['valid_damage_hits']-base['full_launch_cohort']['valid_damage_hits'],'tracking_fraction':candidate['tracking_fraction']-base['tracking_fraction']}
  rows.append(row)
 return {'schema':'t3b-two-known-case-development-comparison-v1','registered_cases':2,'completed_audited_cases':count,'order':plan['formal_order'],'t2_original_result_sha256':H(OLD),'new_plan_sha256':H(S/'registration/T3B_REGRESSION_PLAN.json'),'source_snapshot_sha256':H(S/'SOURCE_SNAPSHOT.json'),'execution_lock_sha256':H(S/'runtime/registration/EXECUTION_LOCK.json'),'analysis_script_sha256':H(Path(__file__)),'scope':['Exactly two original known-seed development cases, case03 then05, at3.5m/seed131071, complete25.01s run and2–22s scoring window.','Frozen T2 baseline objects are copied exactly. No old079a baseline substitution and no T3A mixing.','TTK, first-life launch counts and full-window launch counts are separate outcomes. UID cohorts fully settle; non-armor contacts are not identical to free-flight misses.','No online target truth; original RGB/own pose/control clock only. GT is used only in archived offline scoring.','No tuning, reseeding, favorable clipping or expanded six-case test.','CPU/offline configured simulation cadence80/36/100/2000Hz is not wall-clock throughput or hardware qualification.','No generalization, confidence interval, production/deployment superiority or150ms real-time claim.'],'prior_adverse_evidence':plan['prior_adverse_evidence'],'rows':rows}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args();j=build();require(not a.out.exists(),'Refuse to overwrite previous results');a.out.write_text(json.dumps(j,indent=2,allow_nan=False)+'\n')
 for row in j['rows']:
  print(row['mechanism'],json.dumps(row['descriptive_t3b_minus_t2']) if 'descriptive_t3b_minus_t2' in row else row['variants']['t3b_incoming_intercept']['status'])
 print('audited',j['completed_audited_cases'],'/2; frozen T2 column preserved exactly')
