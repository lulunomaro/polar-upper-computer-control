"""Frozen T3B outer identity/qualification and only original case03 then05.
The original T2 physics, source transport, camera, scoring and all auditors are
byte-for-byte reused. No external service, hardware, Codex or online GT input.
"""
from pathlib import Path
import argparse,datetime,gzip,hashlib,json,os,subprocess,sys
P=Path(__file__).resolve().parent;W=P.parent;B=W/'autoaim-t2-stage1-regression';C=W/'fire-horizon-consistency-candidate'
sys.path.insert(0,str(P));from python_runtime_identity import command,require_current,capture
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def write(p,j):Path(p).write_text(json.dumps(j,indent=2,allow_nan=False)+'\n')
def need(ok,msg):
 if not ok:raise ValueError(msg)
def files(d):return {str(p.relative_to(d)):H(p) for p in sorted(d.rglob('*')) if p.is_file() and '__pycache__' not in p.parts and '.venv' not in p.parts}
def project_files():
 result={p.name:H(p) for p in sorted(P.glob('*.py'))}
 for directory in ('runtime','registration','independent_auditors','fire_archive_review','actor_qualification'):
  for rel,h in files(P/directory).items():
   if directory=='runtime' and rel=='registration/EXECUTION_LOCK.json':continue
   result[directory+'/'+rel]=h
 for name in ('README.txt','FORMAL_ACTOR_BINDING.json'):result[name]=H(P/name)
 return result

def inventory(alias):
 alias=Path(alias);result={};links={}
 for p in sorted(alias.rglob('*')):
  if p.is_symlink():
   need(not p.is_dir(),'Symlink directory inside dependency tree unsupported: '+str(p));links[str(p.relative_to(alias))]={'link':os.readlink(p),'resolved':str(p.resolve())}
  if p.is_file():result[str(p.relative_to(alias))]={'sha256':H(p),'resolved':str(p.resolve())}
 return {'alias':str(alias),'is_symlink':alias.is_symlink(),'link':os.readlink(alias) if alias.is_symlink() else None,'resolved':str(alias.resolve()),'files':result,'symlinks':links}
def aliases():
 head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
 return {'formal_actor_deps':inventory(C/'t3b/deps'),'headless_deps':inventory(head/'deps'),'headless_models':inventory(head/'models')}
def prior_roots():return [W/'autoaim-dynamic-benchmark-stage1/formal_results',W/'autoaim-preaim-stage1-regression/formal_results',B/'formal_results']
def old_raw():return {str(root):files(root) for root in prior_roots()}
def effective_environment():
 defaults={'MUJOCO_GL':'egl','EGL_PLATFORM':'surfaceless','MESA_SHADER_CACHE_DISABLE':'true','ORT_DISABLE_TELEMETRY':'1','OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','LD_LIBRARY_PATH':'','LD_PRELOAD':''}
 return {k:os.environ.get(k,v) for k,v in defaults.items()}
def inherited_files():
 snapshot=read(B/'SOURCE_SNAPSHOT.json');result={str(B/k):v for k,v in snapshot['files'].items()};result.update(snapshot['inherited_files']);result.update(read(P/'FORMAL_ACTOR_BINDING.json')['files'])
 for p in (B/'SOURCE_SNAPSHOT.json',B/'runtime/registration/EXECUTION_LOCK.json',W/'autoaim-t2-stage1-analysis/RESULTS_FINAL.json',W/'autoaim-t2-stage1-analysis/independent_review/FINAL_REVIEW_SIGNOFF.json'):
  result[str(p)]=H(p)
 # Freeze all existing T3A failures, T3B fixed-replay raw inputs/outputs, and review;
 # exclude the currently developing outer qualification review directory here.
 for name in ('t3a','t3b'):
  for rel,h in files(C/name).items():result[str(C/name/rel)]=h
 for p in sorted(C.glob('*')):
  if p.is_file():result[str(p)]=H(p)
 for name in ('T3B_MECHANISM_REVIEW.json','T3B_FIXED_REPLAY_REVIEW.json','T3B_ALGORITHM_SIGNOFF.json'):
  p=C/'independent_review'/name;result[str(p)]=H(p)
 return result

def verify(expected):
 require_current();need(H(P/'SOURCE_SNAPSHOT.json')==expected,'Unexpected new snapshot identity');s=read(P/'SOURCE_SNAPSHOT.json')
 need(s['files']==project_files(),'T3B source/config/entry/project snapshot changed')
 for path,h in s['inherited_files'].items():need(H(path)==h,'Inherited frozen asset changed: '+path)
 need(s['python_runtime_identity']==capture(),'Python dependency identity changed');need(s['alias_inventories']==aliases(),'Dependency/model alias or file set changed');need(s['prior_raw_files']==old_raw(),'Prior raw evidence changed');need(effective_environment()==s['effective_environment'],'Effective execution environment changed')
 return s

def verify_lock(expected):
 lockpath=P/'runtime/registration/EXECUTION_LOCK.json';need(H(lockpath)==expected,'Unexpected execution lock');lock=read(lockpath);s=verify(lock['source_snapshot_sha256']);need(lock['qualification_status']=='dynamic_kinematics_qualified','Not qualified')
 need(read(P/'native_qualification/EVIDENCE_MANIFEST.json')=={k:v for k,v in files(P/'native_qualification').items() if k!='EVIDENCE_MANIFEST.json'},'Native evidence changed');need(lock['native_evidence_manifest_sha256']==H(P/'native_qualification/EVIDENCE_MANIFEST.json'),'Qualification manifest mismatch')
 return lock

def freeze():
 need(not (P/'SOURCE_SNAPSHOT.json').exists(),'Refuse to overwrite snapshot');plan=read(P/'registration/T3B_REGRESSION_PLAN.json');old=read(B/'registration/T2_REGRESSION_PLAN.json')
 need(plan['formal_cases_unchanged']==[old['formal_cases_unchanged'][i] for i in (2,4)],'Only exact original case03 then05 allowed');need(plan['native_case_unchanged']==old['native_case_unchanged'] and plan['native_repeats']==2,'Qualification altered')
 need(plan['original_t2_plan_sha256']==H(B/'registration/T2_REGRESSION_PLAN.json'),'T2 plan changed');need(plan['original_t2_results_sha256']==H(W/'autoaim-t2-stage1-analysis/RESULTS_FINAL.json'),'T2 results changed');need(plan['baseline_execution_lock_sha256']==H(B/'runtime/registration/EXECUTION_LOCK.json'),'T2 lock changed');need(plan['baseline_actor_sha256']==H(B/'headless_rebuild/build/rmcs_t2_candidate'),'T2 actor changed')
 need(plan['reviewer_t2_final_signoff_sha256']==H(W/'autoaim-t2-stage1-analysis/independent_review/FINAL_REVIEW_SIGNOFF.json'),'T2 final signoff changed')
 for rel in plan['immutable_algorithmic_files']:need(H(P/'runtime'/rel)==H(B/'runtime'/rel),'Inherited algorithmic fixture differs: '+rel)
 need((P/'runtime/benchmark/registry.py').read_text()==(B/'runtime/benchmark/registry.py').read_text().replace('VARIANTS = ("dynamic_t2_trusted_prior",)','VARIANTS = ("dynamic_t3b_incoming_intercept",)'),'Unexpected registry edit');need(read(P/'runtime/registration/matrix.json')==plan['formal_cases_unchanged'],'Cases changed')
 m=read(P/'FORMAL_ACTOR_BINDING.json');need(m['binary_sha256']==H(m['binary']),'Actor differs from formal binding')
 for row in m['compiled_translation_units']:need(not any(any(x in arg for x in ('TRACE','PRESERVE_ORIGINAL','DIAGNOSTIC')) for arg in row['compile']),'Diagnostic macro forbidden')
 need(read(P/'actor_qualification/FORMAL_PROTOCOL_RESULT.json')['status']=='PASS_FORMAL_WRAPPER_TIMING_SMOKE','Protocol missing');need(read(P/'actor_qualification/FORMAL_IMAGE_RESULT.json')['status']=='PASS_MACRO_OFF_ALL_THREE_FIXED_PNG_STREAMS','Formal input equivalence missing')
 ext=inherited_files()
 for path,h in ext.items():need(H(path)==h,'Inherited identity mismatch: '+path)
 snap={'schema':'t3b-two-case-source-snapshot-v1','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'plan_sha256':H(P/'registration/T3B_REGRESSION_PLAN.json'),'files':project_files(),'inherited_files':ext,'python_runtime_identity':capture(),'alias_inventories':aliases(),'prior_raw_files':old_raw(),'effective_environment':effective_environment()}
 write(P/'SOURCE_SNAPSHOT.json',snap);verify(H(P/'SOURCE_SNAPSHOT.json'));print(json.dumps({'snapshot_sha256':H(P/'SOURCE_SNAPSHOT.json'),'files':len(snap['files'])}),flush=True)

def episode(case,dest,diagnostic):
 need(not dest.exists(),'Refuse to overwrite/re-run prior episode');casefile=dest.parent/(dest.name+'_case.json');need(not casefile.exists(),'Prior attempted case retained');write(casefile,case)
 code='import json,sys;from pathlib import Path;sys.path.insert(0,sys.argv[1]);from benchmark.runner import run;run(json.loads(Path(sys.argv[2]).read_text()),Path(sys.argv[3]),Path(sys.argv[4]),diagnostic='+repr(diagnostic)+',archive_inputs=True)'
 with (dest.parent/(dest.name+'.log')).open('x') as f:r=subprocess.run(command()+['-c',code,str(P/'runtime'),str(casefile),str(P/'runtime/configs/t3b_incoming_intercept_spec.json'),str(dest)],stdout=f,stderr=subprocess.STDOUT)
 need(r.returncode==0,'Episode failure preserved: '+str(dest));return read(dest/'summary.json')
def audit(dest,qual=False):
 from run_dynamic_stage1 import audit_archive
 s=read(dest/'summary.json');need(s['status']=='completed' and s['variant']=='dynamic_t3b_incoming_intercept','Wrong episode identity');need(not any(s['counts'][k] for k in ('fire_without_tracking','fire_with_stale_target')),'Source safety anomaly');need(s['counts']['scoring_detector_calls']==(90 if qual else 720),'Inference schedule anomaly')
 a=audit_archive(dest,s,expected_source_calls=601 if qual else 2501,expected_inputs=217 if qual else 901)
 with gzip.open(dest/'actor.jsonl.gz','rt') as f:
  rows=[json.loads(line) for line in f]
 for row in rows:
  r=row['response'];need(type(r['should_control']) is bool and r['should_control']==r['tracking'],'Outer permission alias changed')
 a['outer_envelope']={'rows':len(rows),'episode_and_control_time_ns':'strict validator checked all','should_control_equals_tracking':True};return a

def qualify(expected):
 verify(expected);out=P/'native_qualification';need(not out.exists(),'Prior qualifier preserved; no silent retry');out.mkdir();plan=read(P/'registration/T3B_REGRESSION_PLAN.json');records=[]
 for i in (1,2):
  verify(expected);dest=out/('t3b_repeat'+str(i));s=episode(plan['native_case_unchanged'],dest,True);verify(expected);need(s['case_sha256']==plan['native_case_unchanged']['case_sha256'],'Qualification case mismatch');write(out/(dest.name+'_audit.json'),audit(dest,True));records.append({'repeat':i,'summary_sha256':H(dest/'summary.json'),'counts':s['counts'],'first_kill':s['first_kill'],'wall_seconds':s['wall_seconds']});write(out/'PROGRESS.json',records);print(json.dumps(records[-1]),flush=True)
 sys.path.insert(0,str(P/'runtime'));from benchmark.compare_repeats import compare
 result=compare(out/'t3b_repeat1',out/'t3b_repeat2');write(out/'EXACT_REPEAT.json',result);need(result['equal'],'Functional repeats differ');write(out/'QUALIFICATION_PASSED.json',{'status':'passed','episodes':2,'repeat_pairs':1,'source_snapshot_sha256':expected,'exact_repeat_sha256':H(out/'EXACT_REPEAT.json'),'scope':'Same-host source/archive/clock/geometry/UID/queue qualification, no favorable score gate; not optical/hardware validation'})
 write(out/'EVIDENCE_MANIFEST.json',files(out));s=verify(expected);from benchmark.runner import resolve_spec
 spec,assets=resolve_spec(P/'runtime/configs/t3b_incoming_intercept_spec.json');ext={str(P/k):h for k,h in s['files'].items() if not k.startswith('runtime/')};ext.update(s['inherited_files']);ext[str(P/'SOURCE_SNAPSHOT.json')]=expected
 for inv in s['alias_inventories'].values():ext.update({str(Path(inv['alias'])/rel):value['sha256'] for rel,value in inv['files'].items()})
 for root,values in s['prior_raw_files'].items():ext.update({str(Path(root)/rel):h for rel,h in values.items()})
 lock={'schema':'t3b-two-case-qualified-execution-lock-v1','protocol_id':'portable-rmcs-dynamic-kinematic-stage1-v1','qualification_status':'dynamic_kinematics_qualified','source_snapshot_sha256':expected,'files':{k.removeprefix('runtime/'):v for k,v in s['files'].items() if k.startswith('runtime/')},'external_runtime_files':ext,'native_evidence_manifest_sha256':H(out/'EVIDENCE_MANIFEST.json'),'variants':{spec['id']:assets},'allowed_pair_ids':plan['formal_order']};write(P/'runtime/registration/EXECUTION_LOCK.json',lock);lh=H(P/'runtime/registration/EXECUTION_LOCK.json');verify_lock(lh);write(P/'NATIVE_FREEZE_RESULT.json',{'status':'passed','execution_lock_sha256':lh});print(json.dumps({'qualified':True,'execution_lock_sha256':lh}),flush=True)

def formal(expected,review_sha,stop_after):
 lock=verify_lock(expected);plan=read(P/'registration/T3B_REGRESSION_PLAN.json');reviewpath=P/'independent_review/FORMAL_ENTRY_SIGNOFF.json';need(H(reviewpath)==review_sha,'Independent signoff missing/changed');review=read(reviewpath);need(review['approved_for_exact_two_formal_cases'] is True and review['execution_lock_sha256']==expected and review['formal_order']==plan['formal_order'],'Independent approval does not cover exact identity/order')
 out=P/'formal_results';out.mkdir(exist_ok=True);records=[]
 for case in plan['formal_cases_unchanged']:
  verify_lock(expected);need(H(reviewpath)==review_sha,'Independent signoff changed before episode');dest=out/case['pair_id']
  if dest.exists():need((dest/'summary.json').is_file(),'Prior incomplete episode preserved, no rerun');s=read(dest/'summary.json')
  else:s=episode(case,dest,False)
  verify_lock(expected);need(H(reviewpath)==review_sha,'Independent signoff changed after episode');need(s['case_sha256']==case['case_sha256'],'Formal case identity mismatch');need(s['execution_lock_sha256']==expected and s['asset_hashes']==lock['variants']['dynamic_t3b_incoming_intercept'],'Formal asset identity mismatch');a=audit(dest);ap=out/(case['pair_id']+'_audit.json')
  if ap.exists():need(read(ap)==a,'Existing audit changed')
  else:write(ap,a)
  record={'pair_id':case['pair_id'],'mechanism':case['mechanism'],'summary_sha256':H(dest/'summary.json'),'first_kill':s['first_kill'],'first_life':s['windows']['own_first_life'],'full_window':s['windows']['full_registered'],'tracking_fraction':s['tracking_fraction'],'detector_positive_fraction':s['detector_positive_fraction'],'counts':s['counts'],'wall_seconds':s['wall_seconds']};records.append(record);write(out/'PROGRESS.json',{'planned_runs':2,'completed_runs':len(records),'records':records});print(json.dumps(record),flush=True)
  if stop_after and len(records)==stop_after:print('Requested episode boundary; next original case remains pending',flush=True);return
 write(out/'COMPLETED.json',{'status':'completed','new_candidate_runs':2,'old_t2_runs_reused':2,'scope':'Known two-case single-seed development evidence only; no generalization/deployment/real-time/hardware qualification'})
if __name__=='__main__':
 if not sys.flags.isolated:
  args=command()+[str(Path(__file__).resolve()),*sys.argv[1:]];os.execv(args[0],args)
 require_current();p=argparse.ArgumentParser();p.add_argument('action',choices=['freeze','qualify','check','run']);p.add_argument('--expected');p.add_argument('--review-sha');p.add_argument('--stop-after',type=int,choices=[1]);a=p.parse_args()
 if a.action=='freeze':freeze()
 elif a.action=='qualify':qualify(a.expected)
 elif a.action=='check':verify_lock(a.expected);print('Execution identity PASS')
 else:formal(a.expected,a.review_sha,a.stop_after)
