from pathlib import Path
import json,math,hashlib,numpy as np
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):return np.array([[float(x) for x in s.split(',')] for s in p.read_text().splitlines() if s and s[0].isdigit() and ',' in s])
a=rows(w/'independent-aim-review/motion_guarded.csv');b=rows(r/'motion_candidate_trace.jsonl');assert a.shape==b.shape==(6498,15);saved=json.loads((r/'TRANSIENT_COMPARISON.json').read_text());lookup={(e['scenario'],e['initial_speed']):e for e in saved};assert len(lookup)==12
meta=None;tx={}
for s in (r/'motion_candidate_trace.jsonl').open():
 if not s.startswith('{'):continue
 e=json.loads(s)
 if e['event']=='math_input':meta=e
 if e['event']=='transaction_decision':tx[(meta['scenario'],meta['speed'],meta['frame'])]=e
out=[]
for scenario in range(6):
 for speed in [4*math.pi,-4*math.pi]:
  k=(a[:,0]==scenario)&(a[:,1]==speed);aa=a[k];bb=b[k];report=lookup[(scenario,speed)];state=[]
  for variant,x in [('baseline',aa),('candidate',bb)]:
   first=next(int(row[2]) for row in x if row[2]>180 and row[10]*(-speed)>0);s=report[variant]
   assert s['first_correct_sign_frame']==first and s['omega_at_frame183']==x[183,10] and s['omega_at_frame185']==x[185,10]
   assert s['frames181_195']==x[181:196].tolist() and s['ready_181_216']==int(x[181:217,14].sum())
   t=x[10:,2]/36.;truth=np.where(t<=5,speed,-speed)
   state.append({'variant':variant,'first_correct_sign_frame':first,'mature_omega_MAE':float(abs(x[10:,10]-truth).mean()),'mature_ready':int(x[10:,14].sum())})
  e=tx[(scenario,speed,183)];e185=tx[(scenario,speed,185)]
  out.append({'scenario':scenario,'initial_speed':speed,'all_361_rows_exact_baseline':bool(np.array_equal(aa,bb)),'first_sign_delay_frames':state[1]['first_correct_sign_frame']-state[0]['first_correct_sign_frame'],'metrics':state,'frame183_prior_consistent':e['prior_consistent'],'frame183_chosen':e['chosen'],'frame183_trials':len(e['trials']),'frame185_prior_consistent':e185['prior_consistent'],'frame185_chosen':e185['chosen'],'frame185_omega':bb[185,10]})
known=[x for x in out if x['scenario'] in [0,1,3,4] and x['initial_speed']<0]
result={'status':'PASS_KNOWN_LEGITIMATE_REVERSAL_QUALIFICATION' if all(x['all_361_rows_exact_baseline'] for x in known) else 'REQUIRES_REVIEW_KNOWN_COUNTEREXAMPLE_DIFFERENCES','known_T1_counterexamples_exact_baseline':sum(x['all_361_rows_exact_baseline'] for x in known),'all_fixture_6498_rows_exact_baseline':bool(np.array_equal(a,b)),'reversal_combinations':out,'comparison_sha256':sha(r/'TRANSIENT_COMPARISON.json'),'source_trace_sha256':sha(r/'motion_candidate_trace.jsonl'),'qualification_limit':'Only known legitimate-reversal requirement. Final qualification also needs all dynamic tradeoffs, identity, lifecycle, covariance/fit and prior-only causality checks. No T2 production acceptance.'}
(r/'independent_review/TRANSIENT_QUALIFICATION_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print(result)
