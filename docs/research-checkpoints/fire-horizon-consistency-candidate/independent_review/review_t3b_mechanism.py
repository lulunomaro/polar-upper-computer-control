"""Read-only review of preregistered T3B source and all mechanical outputs."""
from pathlib import Path
import json,hashlib,datetime,re,collections
D=Path(__file__).resolve().parent;T=D.parent;W=T.parent;B=T/'t3b';O=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/module/fire_control'
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();J=lambda p:json.loads(Path(p).read_text());files={}
def bind(p,h=None):
 p=Path(p);v=H(p)
 if h is not None:assert v==h,str(p)
 files[str(p.relative_to(W)) if p.is_relative_to(W) else str(p)]=v
 return v
for sn in ['T3A_PREREGISTRATION.json','T3B_PREREGISTRATION.json','t3a/MECHANISM_PRETEST_SEAL.json','t3b/MECHANISM_PRETEST_SEAL.json']:
 s=J(T/sn);bind(T/sn)
 for p,h in s['files'].items():bind(W/p if p.startswith('fire-horizon-consistency-candidate/') else T/p,h)
oldcpp=(O/'trajectory_solution.cpp').read_text();newcpp=(B/'source/module/fire_control/trajectory_solution.cpp').read_text();prefix=newcpp.split('auto TrajectorySolution::integration_step()')[0].replace('#include <algorithm>\n','')
assert prefix.rstrip()==oldcpp.rstrip()
header=(B/'source/module/fire_control/trajectory_solution.hpp').read_text();header=re.sub(r'    // Read-only evaluation.*?\n\n','',header,flags=re.S)
assert header==(O/'trajectory_solution.hpp').read_text()
stripped=lambda s:re.sub(r'#ifdef RMCS_T3A_TRACE\n.*?#endif\n','',s,flags=re.S)
assert stripped((B/'source/kernel/fire_control.cpp').read_text())==stripped((T/'t3a/source/kernel/fire_control.cpp').read_text())
assert H(B/'test/incoming_test.cpp')==H(T/'t3a/test/incoming_test.cpp')
# Check old source/fixture inputs against the already signed T2 freeze when present.
snapshot=W/'autoaim-t2-stage1-regression/SOURCE_SNAPSHOT.json';snap=J(snapshot);bind(snapshot,'f45a5ce1cf05c3daad1d6fd19f03f7647d1ad79f2cc2572eba5bfc82a85559f2')
for p in [O/'trajectory_solution.cpp',O/'trajectory_solution.hpp',O/'shoot_evaluator.cpp',O.parent.parent/'test/center_intercept_test.cpp']:
 if not p.exists():continue
 h=bind(p)
 found=[]
 for group in ('files','inherited_files'):
  for k,v in snap[group].items():
   if str(p)==k or str(p).endswith('/'+k):found.append(v)
 if found:assert h in found,(str(p),found)
b=B/'test_build';old=(b/'baseline_snapshots.tsv').read_text().splitlines();iso=(b/'isolation_snapshots.tsv').read_text().splitlines();new=(b/'candidate_snapshots.tsv').read_text().splitlines();assert len(old)==len(iso)==len(new)==16526 and old==iso
events=[json.loads(l) for l in (b/'isolation_events.jsonl').open() if l.startswith('{')];assert len(events)==len(old)
counts=collections.Counter();changes=0
for a,z,e in zip(old,new,events):
 assert a.split()[0]==z.split()[0]
 counts[e['status']]+=1
 if not e['success']:assert a==z,(a.split()[0],e)
 else:assert e['boundary'] and e['points']==4 and 0<=e['index']<4 and 1<=e['iterations']<=5
 if a!=z:changes+=1;assert e['success']
assert changes==5272
reports=[]
for name in ['baseline','isolation','candidate']:
 p=b/(name+'_result.log');r=json.loads(p.read_text());assert r['assertions']==96288 and r['attempts']==14112 and r['success']==11608 and r['rejected']==2504 and r['accepted_oracle_miss']==0;reports.append(r);bind(p)
assert all({k:v for k,v in x.items() if k!='total_helper_us'}=={k:v for k,v in reports[0].items() if k!='total_helper_us'} for x in reports)
position=(b/'position_result.log').read_text();assert position.startswith('PASS 309 assertions')
for p in b.iterdir():
 if p.is_file():bind(p)
for p in [T/'T3A_GEOMETRY_TRACE_AMENDMENT.md',B/'source/kernel/fire_control.cpp',B/'source/module/fire_control/incoming_intercept.hpp',B/'source/module/fire_control/trajectory_solution.cpp',B/'source/module/fire_control/trajectory_solution.hpp',B/'test/position_test.cpp',B/'build_tests.py',B/'build_position_test.py']:bind(p)
out={'decision':'PASS_BOUNDED_MECHANICAL_SOURCE_REVIEW_ELIGIBLE_FOR_THREE_ARCHIVED_INPUT_REPLAYS','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'new_native_or_render_runs_by_reviewer':0,'old_trajectory_function_text_unchanged':True,'t3a_controller_nontrace_logic_unchanged':True,'original_14112_case_test_source_byte_identical':True,'position_tests':309,'full_controller_snapshots':16526,'baseline_preserve_original_exact':True,'all_failed_and_unattempted_trials_equal_original':True,'changed_successful_boundary_snapshots':changes,'statuses':dict(counts),'mechanism_result':{k:v for k,v in reports[0].items() if k!='total_helper_us'},'conservative_acceptance_change_vs_T3A':{'helper_successes':-376,'original_t3a_helper_failures_retained':234},'limits':['Pure helper grid and controller snapshot grid have different seeds; do not equate their acceptance counts.','Forward entry bracket guarantees a sign crossing for the continuous predicted plane model. It does not alone certify finite armor contact, physical damage, occlusion or score.','Original forward oracle remains unchanged. It may conservatively miss double roots; T3B intentionally rejects same-sign integration-cell endpoints.','Full direct/degraded/center-hold/single-point and failed-trial isolation checked on all prespecified mechanical snapshots, not every possible input.','Three frozen native stream comparisons, raw trace/state isolation and timing-tail analysis remain required. No rendered feedback, performance advantage or deployment is signed here.','ASAN/UBSan mechanical timing is not production latency.'],'files':files,'review_script_sha256':H(__file__)}
p=D/'T3B_MECHANISM_REVIEW.json';p.open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items() if k!='files'},indent=2));print('sha256',H(p))
