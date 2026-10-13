from pathlib import Path
import json,collections,hashlib
r=Path(__file__).resolve().parent;b=r/'test_build';sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
base=(b/'baseline_snapshots.tsv').read_text().splitlines();iso=(b/'isolation_snapshots.tsv').read_text().splitlines();cand=(b/'candidate_snapshots.tsv').read_text().splitlines();old=(r.parent/'t3a/test_build/baseline_snapshots.tsv').read_text().splitlines();events=[json.loads(x) for x in (b/'isolation_events.jsonl').read_text().splitlines() if x.startswith('{')]
assert base==iso;old_complete=[x for x in old if len(x.split())==21];assert base[:len(old_complete)]==old_complete;assert len(base)==len(cand)==len(events);counts=collections.Counter();changes=[]
for idx,(a,z,t) in enumerate(zip(base,cand,events)):
 aa=a.split();zz=z.split();assert aa[0]==zz[0]
 counts[t['status']]+=1
 if not t['success']:assert a==z,(idx,t)
 if a!=z:changes.append({'row':idx,'key':aa[0],'status':t['status']});assert t['success'] and t['boundary'] and t['points']==4
assert max(t['iterations'] for t in events)<=5
out={'status':'PASS_MECHANICAL_AND_OUTPUT_ISOLATION_NOT_PERFORMANCE_QUALIFICATION','scope':'14112 generic helper cases plus 2412 history/reversal/zero-window/center-hold controller ticks and 2 single-point snapshots; baseline executable tests the NEW helper while retaining old FireController.','snapshot_count':len(base),'t3a_old_snapshot_comparison':{'complete_available_rows_equal':len(old_complete),'partial_tail_preserved':len(old)-len(old_complete),'unwritten_rows_after_std_exit':len(base)-len(old),'note':'T3A require(false) calls std::exit before ofstream destruction, leaving a partial final buffered snapshot; no claim of full old-file equality.'},'preserve_original_all_fields_equal':True,'all_unsuccessful_or_ineligible_trials_equal':True,'candidate_changed_snapshots':len(changes),'actual_controller_status_counts':dict(counts),'helper_result':json.loads((b/'candidate_result.log').read_text()),'changes':changes,'files':{str(p.relative_to(r)):sha(p) for p in [b/'baseline_snapshots.tsv',b/'isolation_snapshots.tsv',b/'candidate_snapshots.tsv',b/'isolation_events.jsonl',b/'baseline_result.log',b/'candidate_result.log',b/'isolation_result.log',r/'MECHANISM_PRETEST_SEAL.json',Path(__file__)]}}
(r/'MECHANISM_RESULT.json').write_text(json.dumps(out,indent=2)+'\n');print({k:v for k,v in out.items() if k not in ['files','changes']})
