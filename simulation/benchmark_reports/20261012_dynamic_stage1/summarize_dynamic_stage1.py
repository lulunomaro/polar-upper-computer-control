"""Describe every registered dynamic case without dropping missing or bad rows."""
from pathlib import Path
import argparse,hashlib,json
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
PLAN_SHA='5c7922c402bfe0970f64a374bff399768abe237b2f3087eb3133e69a11dfc674'
def require(x,m):
 if not x:raise ValueError(m)
def read(p):return json.loads(Path(p).read_text())
def summarize(stage,results):
 lock_path=stage/'runtime/registration/EXECUTION_LOCK.json';lock=read(lock_path);lock_sha=H(lock_path)
 plan=read(stage/'registration/DYNAMIC_STAGE1_PLAN.json');require(H(stage/'registration/DYNAMIC_STAGE1_PLAN.json')==PLAN_SHA,'Wrong registered plan');rows=[]
 progress=read(results/'PROGRESS.json') if (results/'PROGRESS.json').exists() else {'completed_runs':0,'records':[]}
 terminal={(x['case'],x['role']):x for x in progress['records']}
 require(len(terminal)==len(progress['records'])==progress['completed_runs'],'Duplicate/inconsistent terminal progress')
 allowed={(c['pair_id'],role) for c in plan['cases'] for role in ('baseline_40f7','combined_079a')}
 require(set(terminal)<=allowed,'Unregistered terminal progress record')
 for c in plan['cases']:
  row={k:c[k] for k in ('pair_id','mechanism','distance_m','seed','dr_label','trajectory','initial_target_yaw_rad','dynamic_phase_rad')};row['variants']={}
  for role in ('baseline_40f7','combined_079a'):
   d=results/'runs'/c['pair_id']/('dynamic_'+role);ap=results/(c['pair_id']+'_'+role+'_audit.json');finished=terminal.get((c['pair_id'],role))
   if finished is not None:require(ap.is_file() and (d/'summary.json').is_file() and not (d/'failure.json').exists(),'Terminal progress lacks intact completed archive/audit')
   if (d/'failure.json').exists():r={'status':'failed','failure_sha256':H(d/'failure.json'),'failure':read(d/'failure.json')}
   elif (d/'summary.json').exists():
    s=read(d/'summary.json');require(s['status']=='completed' and s['protocol_id']==plan['protocol_id'] and s['execution_lock_sha256']==lock_sha and s['asset_hashes']==lock['variants']['dynamic_'+role],'Wrong completion/protocol/source-lock/assets');require(s['case_sha256']==c['case_sha256'] and s['variant']=='dynamic_'+role,'Mixed source/case');k=s['first_kill'];require(k['event'] is (k['time_s'] is not None),'Inconsistent censoring')
    if k['event']:require(abs(k['absolute_first_death_s']-c['warmup_s']-k['time_s'])<1e-8,'Absolute/elapsed kill confusion')
    r={'status':'completed_audited' if ap.is_file() and finished is not None else 'summary_present_audit_pending','summary_sha256':H(d/'summary.json'),'first_kill':k,'first_life_launch_cohort':s['windows']['own_first_life'],'full_launch_cohort':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'detector_positive_fraction':s['detector_positive_fraction'],'counts':s['counts'],'source_calls':s['source_calls'],'wall_seconds':s['wall_seconds'],'asset_hashes':s['asset_hashes'],'execution_lock_sha256':s['execution_lock_sha256']}
    if finished is not None:
     require(finished['summary_sha256']==H(d/'summary.json') and finished['variant']==s['variant'],'Terminal summary identity differs')
     for pk,sv in [('first_kill',s['first_kill']),('first_life',s['windows']['own_first_life']),('full_window',s['windows']['full_registered']),('counts',s['counts']),('tracking_fraction',s['tracking_fraction']),('detector_positive_fraction',s['detector_positive_fraction'])]:require(finished[pk]==sv,'Terminal metric differs: '+pk)
    if ap.is_file():
     a=read(ap)
     require(a['independent_uid']['status']=='independent_saved_record_checks_passed' and a['complete_fire_archive']['status']=='complete_declared_fire_archive_checks_passed','Unpassed audit')
     for section in ('independent_uid','complete_fire_archive'):
      for name,value in a[section]['file_sha256'].items():require(H(d/name)==value,'Audited raw bytes changed: '+name)
     require(a['record_integrity']['scene_sha256']==H(d/'scene.xml') and a['record_integrity']['provenance_sha256']==H(d/'provenance.json'),'Audited provenance changed')
     r['audit_sha256']=H(ap);r['contact_threshold_sensitivity']=a['contact_threshold_sensitivity'];r['complete_fire_archive']=a['complete_fire_archive']
   else:r={'status':'incomplete' if d.exists() else 'not_run'}
   row['variants'][role]=r
  b,n=(row['variants'][x] for x in ('baseline_40f7','combined_079a'))
  if all(x['status']=='completed_audited' for x in (b,n)):
   row['paired_descriptive_difference_combined_minus_baseline']={'restricted_first_kill_time_s':n['first_kill']['restricted_time_s']-b['first_kill']['restricted_time_s'],'both_kills_observed':b['first_kill']['event'] and n['first_kill']['event'],'first_life_launches':n['first_life_launch_cohort']['launched']-b['first_life_launch_cohort']['launched'],'tracking_fraction':n['tracking_fraction']-b['tracking_fraction']}
  rows.append(row)
 return {'schema':'dynamic-stage1-all-registered-results-v1','protocol_id':plan['protocol_id'],'plan_sha256':PLAN_SHA,'analysis_script_sha256':H(__file__),'sources':plan['source_commits'],'planned_pairs':6,'planned_runs':12,'completed_audited_pairs':sum('paired_descriptive_difference_combined_minus_baseline' in x for x in rows),'score_window_absolute_seconds':[2,22],'scope':['One fixed seed per mechanism; no variance estimate, significance test or universal ranking.','New exogenous analytic fixture; do not pool with earlier torque-servo v4 scores.','Nominal synthetic images only; perception domain and real hardware remain unqualified.','First kill uses elapsed time since scoring start; no kill remains right-censored at20s.','All first-life launch UIDs are settled, including contacts after target death.','No new upstream Nanjing comparison in this stage; paired sources are old40f7 and combined079a.'],'rows':rows}
def main():
 p=argparse.ArgumentParser();p.add_argument('--stage',type=Path,required=True);p.add_argument('--results',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();require(not a.out.exists(),'Use a new derived aggregate path');j=summarize(a.stage,a.results);a.out.write_text(json.dumps(j,indent=2,allow_nan=False)+'\n');print(json.dumps({'completed_audited_pairs':j['completed_audited_pairs']}))
if __name__=='__main__':main()
