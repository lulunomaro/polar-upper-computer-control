"""Run the fixed six-pair source regression using two immutable source runners.

This does not rewrite either runner or re-label its source/protocol identity.
Saved summaries remain diagnostic; this bridge explicitly verifies common plant,
resolved configuration, and scenario fields before comparing source variants.
"""
from pathlib import Path
from source_identity_preflight import check_distinct_source_pair
import argparse,hashlib,json,subprocess,sys,datetime

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def scenario(c):return {k:v for k,v in c.items() if k not in ('variant_order','case_sha256')}
def check_root(root):
 lock=read(root/'registration/EXECUTION_LOCK.json')
 assert lock['qualification_status'] in ('timing_isolation_qualified','known_case_source_diagnostic_qualified')
 assert all(sha(root/p)==h for p,h in lock['files'].items()),'Execution source freeze changed'
 assert all(sha(p)==h for p,h in lock['external_runtime_files'].items()),'Runtime library changed'
 return lock

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--baseline',type=Path,required=True);ap.add_argument('--latest',type=Path,required=True);ap.add_argument('--plan',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);a=ap.parse_args()
 roots={'baseline':a.baseline.resolve(),'latest':a.latest.resolve()};check_distinct_source_pair(**roots);a.out=a.out.resolve();a.out.mkdir(exist_ok=True,parents=True)
 plan=read(a.plan);assert plan['schema']=='portable-source-regression-heldout-plan-v1' and len(plan['cases'])==6
 assert sha(a.plan)=='b5f19c89239f3fcb803e5741a7e5f351a6b892ce8e1281442142e009defa3320','Pre-registration changed'
 common=['benchmark/plant.py','benchmark/scene.py','benchmark/scoring.py','benchmark/fire_transport.py','benchmark/transport.py','headless_rebuild/main.cpp','headless_rebuild/adapter_clock.hpp','timing_revision/fire_level_delay.py','geometry_revision/nominal_armor.py']
 for p in (roots['baseline']/'vendor').rglob('*'):
  if p.is_file() and p.suffix in ('.py','.xml'):common.append(str(p.relative_to(roots['baseline'])))
 assert all(sha(roots['baseline']/p)==sha(roots['latest']/p) for p in common),'Public physical/adapter change'
 root_locks={k:check_root(v) for k,v in roots.items()}
 specs={k:read(v/'headless_rebuild/configs/candidate_spec.json') for k,v in roots.items()}
 for key in ('executor_yaml','autoaim_config','runtime_mode'):
  assert specs['baseline']['sha256'][key]==specs['latest']['sha256'][key],key+' changed'
 matrices={k:{c['pair_id']:c for c in read(v/'registration/matrix.json')} for k,v in roots.items()}
 registration={'schema':'source-regression-execution-bridge-v2','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'plan_sha256':sha(a.plan),'runner_sha256':sha(__file__),'role_preflight_sha256':sha(Path(__file__).with_name('source_identity_preflight.py')),'roots':{k:{'root':str(v),'execution_lock_sha256':sha(v/'registration/EXECUTION_LOCK.json'),'variant':specs[k]['id'],'protocol':specs[k]['protocol_id'],'asset_hashes':specs[k]['sha256']} for k,v in roots.items()},'common_file_sha256':{p:sha(roots['baseline']/p) for p in common},'scope':'synthetic-domain old/new source regression only; common perception remains unqualified; no new CAD or texture','scoring':'full20s launch UID window, first kill right-censored20s; all results retained'}
 frozen=a.out/'EXECUTION_BRIDGE.json'
 if frozen.exists():
  old=read(frozen);assert {k:v for k,v in old.items() if k!='created_utc'}=={k:v for k,v in registration.items() if k!='created_utc'}
 else:write(frozen,registration)
 records=[]
 for index,registered_case in enumerate(plan['cases']):
  caseid=registered_case['pair_id'];cases={k:matrices[k][caseid] for k in roots}
  assert scenario(cases['baseline'])==scenario(cases['latest'])==scenario(registered_case),'Scenario differs'
  order=['baseline','latest'] if index%2==0 else ['latest','baseline']
  pair={}
  for role in order:
   root=roots[role];check_root(root);dest=a.out/'runs'/caseid/specs[role]['id'];dest.parent.mkdir(parents=True,exist_ok=True)
   casefile=a.out/(f'case_{index}_{role}.json')
   if not casefile.exists():write(casefile,cases[role])
   assert read(casefile)==cases[role]
   if not (dest/'summary.json').exists():
    if dest.exists():raise RuntimeError('Incomplete existing run retained; investigate before resuming '+str(dest))
    code="import sys,json;from pathlib import Path;sys.path.insert(0,sys.argv[1]);from benchmark.runner import run;run(json.loads(Path(sys.argv[2]).read_text()),Path(sys.argv[3]),Path(sys.argv[4]),diagnostic=True,archive_inputs=True)"
    with (a.out/f'run_{index}_{role}.log').open('x') as log:
     result=subprocess.run([str(root/'.venv/bin/python'),'-c',code,str(root),str(casefile),str(root/'headless_rebuild/configs/candidate_spec.json'),str(dest)],stdout=log,stderr=subprocess.STDOUT)
    if result.returncode:raise RuntimeError('Run failed; original failure retained: '+str(dest))
   check_root(root);s=read(dest/'summary.json');assert s['status']=='completed' and s['diagnostic'] is True
   assert s['case_sha256']==cases[role]['case_sha256'] and s['variant']==specs[role]['id']
   assert all(s['asset_hashes'][k]==specs[role]['sha256'][k] for k in ('binary','executor_yaml','autoaim_config'))
   if any(s['counts'].get(k,0) for k in ('fire_without_tracking','fire_with_stale_target')):raise RuntimeError('Source fire safety anomaly; stop extension')
   if s['counts']['scoring_detector_calls']!=720:raise RuntimeError('Unexpected nominal detector scheduling loss; stop extension')
   pair[role]=s
   records.append({'case':caseid,'role':role,'path':str(dest),'summary_sha256':sha(dest/'summary.json'),'full':s['windows']['full_registered'],'first_kill':s['first_kill'],'tracking_fraction':s['tracking_fraction'],'wall_seconds':s['wall_seconds']})
   write(a.out/'PROGRESS.json',{'completed_runs':len(records),'planned_runs':12,'records':records})
   print(json.dumps(records[-1]),flush=True)
  if pair['baseline']['tracking_fraction']>.8 and pair['latest']['tracking_fraction']==0:raise RuntimeError('New source complete tracking loss against strong baseline; pause diagnosis')
  print(json.dumps({'completed_pair':index+1,'pair_id':caseid}),flush=True)
 write(a.out/'COMPLETED.json',{'status':'completed','pairs':6,'runs':12,'perception_validity':'unqualified','no_global_rank':True})
if __name__=='__main__':main()
