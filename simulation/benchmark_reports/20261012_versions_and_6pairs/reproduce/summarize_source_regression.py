"""Read all preregistered rows, retaining missing/failure/censored outcomes."""
import argparse,collections,hashlib,json,pathlib,statistics
H=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
p=argparse.ArgumentParser();p.add_argument('--root',type=pathlib.Path,required=True);p.add_argument('--plan',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--replace-analysis',action='store_true',help='Explicitly update only this derived aggregate, never episode evidence');a=p.parse_args()
if a.out.exists() and not a.replace_analysis:raise SystemExit('Refuse to overwrite analysis; choose a new path')
plan=json.loads(a.plan.read_text());assert H(a.plan)=='b5f19c89239f3fcb803e5741a7e5f351a6b892ce8e1281442142e009defa3320'
rows=[];groups=collections.defaultdict(list)
for c in plan['cases']:
 row={k:c[k] for k in ['pair_id','distance_m','motion','seed','dr_label']};row['variants']={}
 for role,v in [('baseline','user_07pitch_rebuilt'),('latest','candidate_latest_079a7fe')]:
  d=a.root/'runs'/c['pair_id']/v
  if (d/'summary.json').exists():
   s=json.loads((d/'summary.json').read_text());assert s['status']=='completed' and s['variant']==v
   k=s['first_kill'];assert k['event'] is (k['time_s'] is not None)
   if k['event']:assert abs(k['absolute_first_death_s']-c['warmup_s']-k['time_s'])<1e-9
   row['variants'][role]={'status':'completed','summary_sha256':H(d/'summary.json'),'first_kill':k,'first_life_launch_cohort':s['windows']['own_first_life'],'full_launch_cohort':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'detector_positive_fraction':s['detector_positive_fraction'],'counts':s['counts'],'asset_hashes':s['asset_hashes'],'wall_seconds':s['wall_seconds']}
  elif (d/'failure.json').exists():row['variants'][role]={'status':'failed','failure':json.loads((d/'failure.json').read_text()),'failure_sha256':H(d/'failure.json')}
  else:row['variants'][role]={'status':'incomplete' if d.exists() else 'not_run'}
 b,n=[row['variants'][k] for k in ('baseline','latest')]
 if all(x['status']=='completed' for x in (b,n)):
  row['paired_changes_latest_minus_baseline']={'restricted_first_kill_time_s':n['first_kill']['restricted_time_s']-b['first_kill']['restricted_time_s'],'both_kills_observed':b['first_kill']['event'] and n['first_kill']['event'],'first_life_launched':n['first_life_launch_cohort']['launched']-b['first_life_launch_cohort']['launched'],'tracking_fraction':n['tracking_fraction']-b['tracking_fraction']}
  groups[(c['distance_m'],c['motion'])].append(row)
 rows.append(row)
strata=[]
for (dist,motion),rs in groups.items():
 st={'distance_m':dist,'motion':motion,'completed_pairs':len(rs),'variants':{}}
 for role in ('baseline','latest'):
  xs=[r['variants'][role] for r in rs];ts=[x['first_kill']['restricted_time_s'] for x in xs]
  st['variants'][role]={'observed_kills':sum(x['first_kill']['event'] for x in xs),'right_censored_at_20s':sum(not x['first_kill']['event'] for x in xs),'restricted_first_kill_seconds_min_median_max':[min(ts),statistics.median(ts),max(ts)],'first_life_shots_min_max':[min(x['first_life_launch_cohort']['launched'] for x in xs),max(x['first_life_launch_cohort']['launched'] for x in xs)]}
 ds=[r['paired_changes_latest_minus_baseline']['restricted_first_kill_time_s'] for r in rs];st['paired_restricted_time_change_min_median_max']=[min(ds),statistics.median(ds),max(ds)];strata.append(st)
out={'schema':'source-regression-all-registered-results-v1','plan_sha256':H(a.plan),'analysis_script_sha256':H(pathlib.Path(__file__)),'sources':plan['sources'],'completed_pairs':sum('paired_changes_latest_minus_baseline' in x for x in rows),'planned_pairs':6,'score_window_absolute_seconds':[2,22],'perception_validity':'unqualified','interpretation':['Each seed is one paired episode, not each bullet an independent trial.','Death absolute timestamp and elapsed score time are separate fields.','No kill remains right censored at20s; restricted times are capped observations, not imputed death times.','First-life fields include all launches before death; their later resolutions stay tied to launch UID.','Only2seeds per distance/motion stratum; descriptive ranges, no significance or universal superiority claim.','Nominal synthetic domain only; no DR or new official-CAD result mixed.'],'rows':rows,'strata':strata}
a.out.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps({'completed_pairs':out['completed_pairs'],'output':str(a.out)}))
