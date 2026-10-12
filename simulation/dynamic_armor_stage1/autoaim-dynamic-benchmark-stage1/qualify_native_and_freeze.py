"""Run the registered native smoke repeats only after renderer resource release.

Requires an immutable pre-smoke source snapshot; does not install or download.
No scores are optimized and no minimum hit/kill gate is used.
"""
from pathlib import Path
import argparse,hashlib,json,subprocess,sys,gzip
if sys.flags.optimize:raise RuntimeError('Run without Python optimization')
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from python_runtime_identity import command as python_command,require_current
from run_dynamic_stage1 import audit_archive
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,j):Path(p).write_text(json.dumps(j,indent=2,allow_nan=False)+'\n')
def check_snapshot(root,expected):
 from freeze_integrity import verify_snapshot
 if Path(root).resolve()!=(HERE/'runtime').resolve():raise RuntimeError('Wrong prepared runtime root')
 return verify_snapshot(expected)

def main():
 require_current()
 p=argparse.ArgumentParser();p.add_argument('--expected-snapshot-sha256',required=True);p.add_argument('--render-resource-released',action='store_true');a=p.parse_args()
 if not a.render_resource_released:raise RuntimeError('Obtain explicit renderer release from the running complete-match task first')
 root=HERE/'runtime';snapshot=check_snapshot(root,a.expected_snapshot_sha256);plan=read(HERE/'registration/NATIVE_QUALIFICATION_PLAN.json');case=plan['case'];out=HERE/'native_qualification'
 if out.exists():raise RuntimeError('Preserve earlier attempt; do not overwrite or silently resume qualification')
 if (root/'registration/EXECUTION_LOCK.json').exists():raise RuntimeError('Already frozen; do not re-qualify in place')
 out.mkdir();casepath=out/'case.json';write(casepath,case);paths={};summaries=[]
 for x in plan['execution_order']:
  check_snapshot(root,a.expected_snapshot_sha256);role=x['role'];dest=out/(role+'_repeat'+str(x['repeat']));spec=root/'configs'/(role+'_spec.json')
  code="import json,sys;from pathlib import Path;sys.path.insert(0,sys.argv[1]);from benchmark.runner import run;run(json.loads(Path(sys.argv[2]).read_text()),Path(sys.argv[3]),Path(sys.argv[4]),diagnostic=True,archive_inputs=True)"
  with (out/(dest.name+'.log')).open('x') as f:r=subprocess.run(python_command(root)+['-c',code,str(root),str(casepath),str(spec),str(dest)],stdout=f,stderr=subprocess.STDOUT)
  if r.returncode:raise RuntimeError('Failed native qualifier preserved: '+dest.name)
  check_snapshot(root,a.expected_snapshot_sha256);s=read(dest/'summary.json')
  if s['status']!='completed' or s['variant']!='dynamic_'+role or s['case_sha256']!=case['case_sha256']:raise RuntimeError('Native smoke identity mismatch')
  if s['counts']['scoring_detector_calls']!=90 or any(s['counts'][k] for k in ('fire_without_tracking','fire_with_stale_target')):raise RuntimeError('Native source safety/schedule gate failed')
  audit=audit_archive(dest,s,expected_source_calls=601,expected_inputs=217);write(out/(dest.name+'_audit.json'),audit);paths[(role,x['repeat'])]=dest;summaries.append({'role':role,'repeat':x['repeat'],'summary_sha256':H(dest/'summary.json'),'counts':s['counts'],'tracking_fraction':s['tracking_fraction'],'first_kill':s['first_kill'],'wall_seconds':s['wall_seconds']})
  write(out/'PROGRESS.json',{'completed':len(summaries),'planned':4,'runs':summaries});print(json.dumps(summaries[-1]),flush=True)
 sys.path.insert(0,str(root));from benchmark.compare_repeats import compare;from benchmark.runner import resolve_spec
 comparisons={}
 for role in ('baseline_40f7','combined_079a'):
  c=compare(paths[(role,1)],paths[(role,2)]);write(out/(role+'_exact_repeat.json'),c)
  if not c['equal']:raise RuntimeError('Functional repeat mismatch; preserve before investigating')
  comparisons[role]=H(out/(role+'_exact_repeat.json'))
 check_snapshot(root,a.expected_snapshot_sha256)
 write(out/'QUALIFICATION_PASSED.json',{'status':'passed','native_episodes':4,'repeat_pairs':2,'source_snapshot_sha256':a.expected_snapshot_sha256,'exact_repeat_result_sha256':comparisons,'gate_scope':'Source calls, complete decoded-pixel/UID/geometry archives and exact same-source repeats; no minimum hit or kill requirement'})
 from freeze_integrity import native_evidence_files,verify_execution
 evidence=native_evidence_files();write(out/'EVIDENCE_MANIFEST_SHA256.json',evidence)
 files={k.removeprefix('runtime/'):v for k,v in snapshot['files'].items() if k.startswith('runtime/')}
 extra={str(HERE/path):h for path,h in snapshot['files'].items() if not path.startswith('runtime/')};extra.update(snapshot['external_runtime_files']);extra[str(HERE/'SOURCE_SNAPSHOT.json')]=a.expected_snapshot_sha256
 lock={'schema':'dynamic-stage1-qualified-execution-lock-v1','protocol_id':'portable-rmcs-dynamic-kinematic-stage1-v1','qualification_status':'dynamic_kinematics_qualified','qualification_scope':'CPU analytic/discrete-physics and same-host native smoke/repeat qualification only; synthetic image domain and real hardware remain unqualified','files':files,'external_runtime_files':extra,'driver_sha256':H(HERE/'run_dynamic_stage1.py'),'source_snapshot_sha256':a.expected_snapshot_sha256,'qualification_plan_sha256':H(HERE/'registration/NATIVE_QUALIFICATION_PLAN.json'),'native_evidence_manifest_sha256':H(out/'EVIDENCE_MANIFEST_SHA256.json'),'allowed_pair_ids':[x['pair_id'] for x in read(HERE/'registration/DYNAMIC_STAGE1_PLAN.json')['cases']],'variants':{resolve_spec(p)[0]['id']:resolve_spec(p)[1] for p in (root/'configs').glob('*_spec.json')},'exact_repeat_result_sha256':comparisons}
 write(root/'registration/EXECUTION_LOCK.json',lock);verify_execution(root,H(root/'registration/EXECUTION_LOCK.json'));result={'status':'completed','native_episodes':4,'repeat_pairs':2,'execution_lock_sha256':H(root/'registration/EXECUTION_LOCK.json'),'scope':lock['qualification_scope']};write(HERE/'NATIVE_FREEZE_RESULT.json',result);print(json.dumps(result),flush=True)

if __name__=='__main__':main()
