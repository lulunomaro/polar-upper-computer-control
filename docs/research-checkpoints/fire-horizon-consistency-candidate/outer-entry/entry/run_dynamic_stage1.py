"""Execute only the six pre-registered dynamic source pairs after qualification."""
from pathlib import Path
import argparse,datetime,gzip,hashlib,importlib.util,json,subprocess,sys
if sys.flags.optimize:raise RuntimeError('Run without -O; integrity assertions are required')
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from python_runtime_identity import command as python_command,require_current
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,j):Path(p).write_text(json.dumps(j,indent=2,allow_nan=False)+'\n')
def check(root,expected):
 from freeze_integrity import verify_execution
 return verify_execution(root,expected)

def audit_archive(d,s,*,expected_source_calls=2501,expected_inputs=901):
 if (d/'failure.json').exists():raise RuntimeError('Failure artifact exists; summary alone is insufficient')
 for name in ['launches','resolutions','contacts','referee_events','fire_transport','fire_attempts']:
  with gzip.open(d/(name+'.json.gz'),'rt') as f:json.load(f)
 from validate_saved_dynamic_episode import validate
 integrity=validate(d,s,expected_source_calls=expected_source_calls,expected_inputs=expected_inputs)
 from fire_archive_review import audit as audit_fire_archive
 complete_fire=audit_fire_archive(d)
 auditor=HERE/'independent_auditors/verify_uid_lifecycle_evidence_v3.py'
 if H(auditor)!='1c601392b36fbf455e5f5049a3dda02436d729f032f16b99f2e41bbb55e47c27':raise RuntimeError('Auditor changed')
 spec=importlib.util.spec_from_file_location('dynamic_uid_auditor',auditor);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod);a=mod.audit(d)
 for x,y in [('full_window','full_registered'),('first_life','own_first_life')]:
  for l,r in [('launched','launched'),('resolved','resolved'),('armor_contacts','geometric_armor_contacts'),('effective_hits','valid_damage_hits'),('hp_removed','valid_hp_removed')]:
   if a[x][l]!=s['windows'][y][r]:raise RuntimeError('Summary and raw UID reconstruction differ')
 if a['first_death_from_scoring_start_s']!=s['first_kill']['time_s']:raise RuntimeError('First-kill mismatch')
 from audit_dynamic_contact_sensitivity import audit as sensitivity_audit
 sensitivity=sensitivity_audit(d,HERE/'registration/CONTACT_VELOCITY_ERROR_BOUNDS.json')
 return {'independent_uid':a,'record_integrity':integrity,'complete_fire_archive':complete_fire,'contact_threshold_sensitivity':sensitivity}

def main():
 require_current()
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=HERE/'runtime');ap.add_argument('--expected-lock-sha256',required=True);ap.add_argument('--out',type=Path,required=True);args=ap.parse_args();root=args.root.resolve();out=args.out.resolve();lock=check(root,args.expected_lock_sha256);plan=read(HERE/'registration/DYNAMIC_STAGE1_PLAN.json');cases=read(root/'registration/matrix.json')
 if cases!=plan['cases']:raise RuntimeError('Runtime cases differ from preregistration')
 out.mkdir(parents=True,exist_ok=True);registration={'schema':'dynamic-stage1-execution-v1','plan_sha256':H(HERE/'registration/DYNAMIC_STAGE1_PLAN.json'),'execution_lock_sha256':args.expected_lock_sha256,'driver_sha256':H(__file__),'source_roles':plan['source_commits'],'planned_pairs':6,'planned_runs':12,'scope':'controlled dynamic kinematic diagnostic, perception not hardware-qualified'}
 bridge=out/'EXECUTION_BRIDGE.json'
 if bridge.exists():
  if read(bridge)!=registration:raise RuntimeError('Output directory belongs to different execution')
 else:write(bridge,registration)
 records=[]
 for c in cases:
  for role in c['variant_order']:
   check(root,args.expected_lock_sha256);spec=root/'configs'/(role+'_spec.json');vid='dynamic_'+role;d=out/'runs'/c['pair_id']/vid;s=None
   if d.exists():
    if not (d/'summary.json').is_file():raise RuntimeError('Prior incomplete run preserved; no automatic rerun')
    s=read(d/'summary.json');audit_archive(d,s)
   else:
    d.parent.mkdir(parents=True,exist_ok=True);casefile=out/(c['pair_id']+'.json')
    if casefile.exists():
     if read(casefile)!=c:raise RuntimeError('Runtime case changed')
    else:write(casefile,c)
    command="import json,sys;from pathlib import Path;sys.path.insert(0,sys.argv[1]);from benchmark.runner import run;run(json.loads(Path(sys.argv[2]).read_text()),Path(sys.argv[3]),Path(sys.argv[4]),diagnostic=False,archive_inputs=True)"
    with (out/(c['pair_id']+'_'+role+'.log')).open('x') as f:p=subprocess.run(python_command(root)+['-c',command,str(root),str(casefile),str(spec),str(d)],stdout=f,stderr=subprocess.STDOUT)
    if p.returncode:raise RuntimeError('Source or fixture failure preserved: '+str(d))
    s=read(d/'summary.json')
   check(root,args.expected_lock_sha256)
   if s['status']!='completed' or s['variant']!=vid or s['case_sha256']!=c['case_sha256']:raise RuntimeError('Wrong run identity')
   if s['execution_lock_sha256']!=args.expected_lock_sha256 or s['asset_hashes']!=lock['variants'][vid]:raise RuntimeError('Source or execution assets mismatch')
   if s['counts']['scoring_detector_calls']!=720 or any(s['counts'][k] for k in ['fire_without_tracking','fire_with_stale_target']):raise RuntimeError('Source safety or schedule anomaly; preserve and stop')
   a=audit_archive(d,s);auditpath=out/(c['pair_id']+'_'+role+'_audit.json')
   if auditpath.exists():
    if read(auditpath)!=a:raise RuntimeError('Existing audit disagrees')
   else:write(auditpath,a)
   records.append({'case':c['pair_id'],'role':role,'variant':vid,'summary_sha256':H(d/'summary.json'),'first_kill':s['first_kill'],'first_life':s['windows']['own_first_life'],'full_window':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'detector_positive_fraction':s['detector_positive_fraction'],'counts':s['counts'],'wall_seconds':s['wall_seconds']})
   write(out/'PROGRESS.json',{'planned_runs':12,'completed_runs':len(records),'records':records});print(json.dumps(records[-1]),flush=True)
 write(out/'COMPLETED.json',{'status':'completed','pairs':6,'runs':12,'scope':'single-seed dynamic synthetic diagnostics; not general ranking or hardware qualification'})
if __name__=='__main__':main()
