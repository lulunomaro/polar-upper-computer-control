"""Fail-closed coverage and evidence binding for dynamic source/native freezes."""
from pathlib import Path
import hashlib,json,os,sys
if sys.flags.optimize:raise RuntimeError('Freeze checks require normal Python mode')
HERE=Path(__file__).resolve().parent
PLAN_SHA='5c7922c402bfe0970f64a374bff399768abe237b2f3087eb3133e69a11dfc674'
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def require(v,m):
 if not v:raise ValueError(m)
PROJECT_DIRS=('runtime','registration','tests','dependency_verifiers','independent_auditors','qualification_source','cpu_qualification_evidence','test_fixtures','fire_archive_review')
REQUIRED={'test_fixtures/candidate_02_first_actor.json','test_fixtures/candidate_02_initial_input.png','fire_archive_review/audit.py','fire_archive_review/__init__.py','fire_archive_review/test_complete_fire_archive.py','runtime/benchmark/runner.py','runtime/benchmark/registry.py','runtime/benchmark/plant.py','runtime/benchmark/fire_transport.py','runtime/benchmark/transport.py','runtime/benchmark/scoring.py','runtime/benchmark/scene.py','runtime/dynamic_revision/motion.py','runtime/dynamic_revision/scene.py','runtime/dynamic_revision/plant.py','runtime/vendor/rm_match/match_engine.py','runtime/timing_revision/fire_level_delay.py','runtime/configs/baseline_40f7_spec.json','runtime/configs/combined_079a_spec.json','runtime/registration/REGISTRATION_SHA256.json','registration/DYNAMIC_STAGE1_PLAN.json','registration/NATIVE_QUALIFICATION_PLAN.json','registration/CONTACT_VELOCITY_ERROR_BOUNDS.json','registration/AMENDMENT_01_INHERITED_VISUAL_GEOMETRY.json','registration/AMENDMENT_02_DISCRETE_COLLISION_ERROR.json','cpu_qualification_evidence/full-duration-attempt02/qualification.json','cpu_qualification_evidence/contact-oracles-attempt03/contact_oracles.json','cpu_qualification_evidence/contact_velocity_error_bounds_final.json','cpu_qualification_evidence/native_boundary_static_audit.json','prepare_runtime.py','run_dynamic_stage1.py','qualify_native_and_freeze.py','validate_saved_dynamic_episode.py','audit_dynamic_contact_sensitivity.py','freeze_integrity.py','freeze_source_snapshot.py','python_runtime_identity.py','runtime_entry.py','independent_auditors/verify_uid_lifecycle_evidence_v3.py'}
def project_files():
 paths=list(HERE.glob('*.py'))
 for name in PROJECT_DIRS:
  require((HERE/name).is_dir(),'Missing required source/evidence directory '+name)
  paths.extend((HERE/name).rglob('*'))
 result={}
 for p in paths:
  rel=p.relative_to(HERE)
  if '__pycache__' in rel.parts or '.venv' in rel.parts or str(rel)=='runtime/registration/EXECUTION_LOCK.json':continue
  if p.is_file():
   require(not p.is_symlink(),'Unexpected source file symlink '+str(rel));result[str(rel)]=H(p)
 require(REQUIRED<=set(result),'Required source/evidence files missing: '+str(sorted(REQUIRED-set(result))))
 return result

def external_files(source_roots):
 require(set(source_roots)=={'baseline','combined'},'Both distinct source roles required')
 roots={k:(HERE/Path(v)).resolve() for k,v in source_roots.items()};sys.path.insert(0,str(HERE/'dependency_verifiers'))
 from source_identity_preflight import check_distinct_source_pair
 from run_registered_source_regression import check_root
 check_distinct_source_pair(roots['baseline'],roots['combined']);result={};locks={}
 for role,r in roots.items():
  lock=check_root(r);locks[role]=H(r/'registration/EXECUTION_LOCK.json');result[str(r/'registration/EXECUTION_LOCK.json')]=locks[role]
  result.update({str(r/p):h for p,h in lock['files'].items()});result.update(lock['external_runtime_files'])
  spec=read(HERE/'runtime/configs'/('baseline_40f7_spec.json' if role=='baseline' else 'combined_079a_spec.json'));sp=HERE/'runtime/configs'
  expected={'binary':r/'headless_rebuild/build/rmcs_rebuild_candidate','executor_yaml':r/'headless_rebuild/configs/candidate_executor.yaml','autoaim_config':r/'headless_rebuild/configs/candidate.yaml','model_share':r/'headless_rebuild/models'}
  for key,path in expected.items():
   value=Path(spec[key]);actual=value.resolve() if value.is_absolute() else (sp/value).resolve();require(actual==path.resolve(),'Source spec role path mismatch '+role+'/'+key)
   if key!='model_share':require(H(actual)==spec['sha256'][key],'Source asset hash mismatch');result[str(actual)]=H(actual)
   else:result[str(actual/'shenzhen-0526.onnx')]=H(actual/'shenzhen-0526.onnx')
 require(len(result)>100,'Source/runtime coverage unexpectedly empty')
 return result,locks

def check_cpu_evidence():
 q=read(HERE/'cpu_qualification_evidence/full-duration-attempt02/qualification.json');require(q['plan_sha256']==PLAN_SHA and len(q['cases'])==6,'Wrong/incomplete CPU qualification')
 require(q['status']=='PASS_WITH_INHERITED_VISUAL_COVER_LIMITATION','CPU qualification did not pass declared scope')
 for case in q['cases']:require(case['exact_target_endpoints']==50021,'Incomplete full-duration CPU case')
 c=read(HERE/'cpu_qualification_evidence/contact-oracles-attempt03/contact_oracles.json');require(c['status']=='PASS' and c['contact_count']==120 and c['plan_sha256']==PLAN_SHA,'Missing discrete contact qualification')
 require(H(HERE/'registration/CONTACT_VELOCITY_ERROR_BOUNDS.json')==H(HERE/'cpu_qualification_evidence/contact_velocity_error_bounds_final.json'),'Contact bound differs from qualified version')
 for p in (HERE/'runtime/dynamic_revision').glob('*.py'):
  require(H(p)==H(HERE/'qualification_source/dynamic_revision'/p.name),'Qualified/integrated dynamic code differs')
  require(q['qualification_source_sha256']['dynamic_revision/'+p.name]==H(p),'CPU trajectory evidence belongs to different dynamic source')
 for rel,h in q['base_dependencies_sha256'].items():require(H(HERE/'runtime'/rel)==h,'CPU base dependency changed')
 boundary=read(HERE/'cpu_qualification_evidence/native_boundary_static_audit.json');require(boundary['status']=='PASS_STATIC_CODE_AUDIT' and boundary['dynamic_runner_sha256']==H(HERE/'runtime/benchmark/runner.py'),'Native input boundary audit stale')

def verify_snapshot(expected):
 p=HERE/'SOURCE_SNAPSHOT.json';require(H(p)==expected,'Unexpected source snapshot identity');s=read(p);require(s['schema']=='dynamic-source-snapshot-v1','Unknown snapshot schema');require(s['plan_sha256']==PLAN_SHA and H(HERE/'registration/DYNAMIC_STAGE1_PLAN.json')==PLAN_SHA,'Plan identity changed')
 actual=project_files();require(s['files']==actual,'Incomplete, extra or changed project snapshot coverage')
 ext,locks=external_files(s['source_roots']);require(s['external_runtime_files']==ext and s['source_root_lock_sha256']==locks,'Incomplete/changed source runtime coverage')
 for path,h in ext.items():require(H(path)==h,'External source/runtime file changed')
 from python_runtime_identity import capture,require_current
 require_current();require(s['python_runtime_identity']==capture(),'Python interpreter/dependency identity changed')
 check_cpu_evidence();return s

def native_evidence_files():
 r=HERE/'native_qualification';require(r.is_dir(),'Native qualification evidence missing');files={str(p.relative_to(r)):H(p) for p in sorted(r.rglob('*')) if p.is_file() and p.name!='EVIDENCE_MANIFEST_SHA256.json'}
 required={'QUALIFICATION_PASSED.json','baseline_40f7_exact_repeat.json','combined_079a_exact_repeat.json','case.json','PROGRESS.json'}
 for role in ('baseline_40f7','combined_079a'):
  for i in (1,2):
   name=role+'_repeat'+str(i)
   required.update(name+'/'+file for file in ('summary.json','provenance.json','case.json','scene.xml','actor.jsonl.gz','environment.jsonl.gz','launches.json.gz','resolutions.json.gz','contacts.json.gz','referee_events.json.gz','fire_transport.json.gz','fire_attempts.json.gz','source/tracking_mode','source/rmcs_stderr.log'))
   required.add(name+'_audit.json');require(len(list((r/name/'input_frames').glob('*.png')))==217,'Native original pixels missing')
 require(required<=set(files),'Incomplete native qualification archive')
 for role in ('baseline_40f7','combined_079a'):require(read(r/(role+'_exact_repeat.json'))['equal'] is True,'Native repeat did not pass')
 passed=read(r/'QUALIFICATION_PASSED.json');require(passed['native_episodes']==4 and passed['repeat_pairs']==2,'Native qualification count mismatch')
 return files

def verify_execution(root,expected):
 root=Path(root).resolve();require(root==(HERE/'runtime').resolve(),'Wrong dynamic runtime root')
 p=root/'registration/EXECUTION_LOCK.json';require(H(p)==expected,'Unexpected execution lock');lock=read(p);require(lock['schema']=='dynamic-stage1-qualified-execution-lock-v1' and lock['protocol_id']=='portable-rmcs-dynamic-kinematic-stage1-v1','Wrong execution schema/protocol');require(lock['qualification_status']=='dynamic_kinematics_qualified','Not dynamically qualified')
 snap=verify_snapshot(lock['source_snapshot_sha256']);expected_runtime={k.removeprefix('runtime/'):v for k,v in snap['files'].items() if k.startswith('runtime/')};require(lock['files']==expected_runtime,'Snapshot-to-execution runtime coverage changed')
 extra={str(HERE/k):v for k,v in snap['files'].items() if not k.startswith('runtime/')};extra.update(snap['external_runtime_files']);extra[str(HERE/'SOURCE_SNAPSHOT.json')]=lock['source_snapshot_sha256'];require(lock['external_runtime_files']==extra,'Snapshot-to-execution external coverage changed')
 m=HERE/'native_qualification/EVIDENCE_MANIFEST_SHA256.json';require(lock['native_evidence_manifest_sha256']==H(m),'Native qualification manifest changed');require(read(m)==native_evidence_files(),'Native qualification archive deleted/added/changed')
 require(lock['qualification_plan_sha256']==H(HERE/'registration/NATIVE_QUALIFICATION_PLAN.json'),'Native recipe changed')
 expected_repeats={role:H(HERE/'native_qualification'/(role+'_exact_repeat.json')) for role in ('baseline_40f7','combined_079a')};require(lock['exact_repeat_result_sha256']==expected_repeats,'Repeat proof identity changed')
 sys.path.insert(0,str(root));from benchmark.runner import resolve_spec
 actual_variants={resolve_spec(p)[0]['id']:resolve_spec(p)[1] for p in (root/'configs').glob('*_spec.json')};require(set(actual_variants)=={'dynamic_baseline_40f7','dynamic_combined_079a'} and lock['variants']==actual_variants,'Execution source variant/asset coverage differs')
 require(lock['driver_sha256']==H(HERE/'run_dynamic_stage1.py'),'Driver identity changed');require(lock['allowed_pair_ids']==[c['pair_id'] for c in read(HERE/'registration/DYNAMIC_STAGE1_PLAN.json')['cases']],'Allowed case set differs')
 return lock
