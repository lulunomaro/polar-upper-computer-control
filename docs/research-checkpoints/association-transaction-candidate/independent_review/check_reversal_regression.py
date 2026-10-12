from pathlib import Path
import numpy as np,json,math,hashlib
r=Path(__file__).resolve().parents[1];w=r.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def rows(p):return np.array([[float(x) for x in s.split(',')] for s in p.read_text().splitlines() if s and s[0].isdigit() and ',' in s])
a=rows(w/'independent-aim-review/motion_guarded.csv');b=rows(r/'motion_candidate_trace.jsonl');reports=json.loads((r/'FIXTURE_COMPARISON.json').read_text());lookup={(x['scenario'],x['speed']):x for x in reports['cases']};meta=None;tx={}
for s in (r/'motion_candidate_trace.jsonl').open():
    if not s.startswith('{'):continue
    e=json.loads(s)
    if e['event']=='math_input':meta=e
    if e['event']=='transaction_decision':tx[(meta['scenario'],meta['speed'],meta['frame'])]=e
out=[]
for scenario in range(6):
 for speed in [0,4*math.pi,-4*math.pi]:
    k=(a[:,0]==scenario)&(a[:,1]==speed);aa=a[k];bb=b[k];rep=lookup[(scenario,speed)]
    for window,start,end in [('all',0,360),('mature',10,360),('before_reversal_mature',10,180),('reversal_first_second',181,216),('original_steady_window',270,360)]:
      for name,values in [('baseline',aa),('candidate',bb)]:
        v=values[(values[:,2]>=start)&(values[:,2]<=end)];time=v[:,2]/36.;truth=np.where(time<=5,speed,-speed);err=abs(v[:,10]-truth);position=np.stack([time*0+2.5,.6*np.sin(3*time),time*0-.35],axis=1);pe=np.linalg.norm(v[:,3:6]-position,axis=1)
        saved=rep['comparison'][window][name]
        for errors,key in [(err,'omega_abs_error_rad_s'),(pe,'center_euclidean_error_m')]:
          actual={'n':len(errors),'mean':float(np.mean(errors)),'median':float(np.median(errors)),'p95':float(np.quantile(errors,.95)),'max':float(np.max(errors))}
          for kk,val in actual.items():assert math.isclose(saved[key][kk],val,rel_tol=1e-12,abs_tol=1e-12),(scenario,speed,window,name,key,kk)
        assert saved['ready_frames']==int(v[:,14].sum()) and saved['frames']==len(v)
    if scenario in [0,1,3,4] and speed<0:
      firsta=int(np.flatnonzero((aa[:,2]>180)&(aa[:,10]>0))[0]);firstb=int(np.flatnonzero((bb[:,2]>180)&(bb[:,10]>0))[0]);firstdiff=int(np.flatnonzero(np.any(aa!=bb,axis=1))[0]);e=tx[(scenario,speed,183)];assert firstdiff==183 and e['chosen']!=0
      out.append({'scenario':scenario,'speed':speed,'first_changed_frame':firstdiff,'first_correct_sign_baseline_frame':firsta,'first_correct_sign_candidate_frame':firstb,'correct_sign_delay_s':(firstb-firsta)/36.,'mature':rep['comparison']['mature'],'reversal_first_second':rep['comparison']['reversal_first_second'],'candidate_frame185_state':bb[185,3:14].tolist(),'true_frame185_omega':-speed,'frame183_same_prior_transaction':e})
assert len(out)==4 and all(x['mature']['candidate']['omega_abs_error_rad_s']['mean']>x['mature']['baseline']['omega_abs_error_rad_s']['mean'] for x in out)
res={'status':'FAIL_T1_QUALIFICATION_LEGITIMATE_REVERSAL_REGRESSION','verified_fixture_metric_windows':18*5*2,'rejected_for_closed_loop_qualification':True,'counterexamples':out,'comparison_sha256':sha(r/'FIXTURE_COMPARISON.json'),'interpretation':'A strict same-frame two-objective improvement can select a trajectory whose next-frame and reversal recovery behavior is worse. This is a causal policy limitation, not a score-reconstruction or transaction-copy implementation failure. No tuning or evidence removal is justified.'}
(r/'independent_review/REVERSAL_REGRESSION_REVIEW.json').write_text(json.dumps(res,indent=2)+'\n');print('FAIL qualification; 180 fixture metric windows independently matched')
for x in out:print(x['scenario'],x['first_correct_sign_baseline_frame'],x['first_correct_sign_candidate_frame'],x['correct_sign_delay_s'],x['mature']['baseline']['omega_abs_error_rad_s']['mean'],x['mature']['candidate']['omega_abs_error_rad_s']['mean'])
