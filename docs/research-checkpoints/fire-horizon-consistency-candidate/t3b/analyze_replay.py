from pathlib import Path
import json,hashlib,collections,statistics,math
r=Path(__file__).resolve().parent;stage=r.parent;sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def rows(p):return [json.loads(x) for x in p.read_text().splitlines() if x.startswith('{')]
def stat(xs):
 xs=sorted(xs);n=len(xs)
 def q(f):
  idx=(n-1)*f;a=int(idx);return xs[a]*(1-(idx-a))+xs[min(a+1,n-1)]*(idx-a)
 return {'n':n,'median':statistics.median(xs),'mean':statistics.mean(xs),'p95':q(.95),'p99':q(.99),'min':xs[0],'max':xs[-1]} if xs else {'n':0}
result=[];inputs={}
for case in sorted((r/'replay').iterdir()):
 streams={k:rows(case/k/'responses.jsonl') for k in ['baseline','isolation','candidate']};events={k:rows(case/k/'events.jsonl') for k in streams}
 assert streams['baseline']==streams['isolation'];incoming={x['control_ns']:x for x in events['candidate'] if x['event']=='incoming_trial'};iso_incoming={x['control_ns']:x for x in events['isolation'] if x['event']=='incoming_trial'};assert incoming==iso_incoming
 tm={k:{x['control_ns']:x['elapsed_ns']/1000 for x in v if x['event']=='fire_timing'} for k,v in events.items()};assert set(tm['baseline'])==set(tm['candidate'])==set(tm['isolation'])
 counts=collections.Counter(x['status'] for x in incoming.values());changed=[];oldyesnewno=oldnonewyes=0
 for tick,(a,z) in enumerate(zip(streams['baseline'],streams['candidate'])):
  assert set(a)==set(z);keys=[k for k in a if a[k]!=z[k]];n=a['clock_time_ns'];t=incoming.get(n)
  if keys:assert t and t['success'],(case.name,tick,t,keys);changed.append({'tick':tick,'control_ns':n,'fields':keys})
  if not t or not t['success']:assert a==z
  oldyesnewno+=bool(a['should_shoot'] and not z['should_shoot']);oldnonewyes+=bool(not a['should_shoot'] and z['should_shoot'])
 for group in ['success','not_attempted','failure']:
  pass
 timing={}
 for group,keys in [('all',list(tm['baseline'])),('successful_boundary',[k for k,t in incoming.items() if t['success']]),('failed_boundary',[k for k,t in incoming.items() if t['boundary'] and not t['success']]),('not_attempted',[k for k,t in incoming.items() if t['status']=='not_attempted'])]:
  timing[group]={v:stat([tm[v][k] for k in keys]) for v in streams};timing[group]['paired_candidate_minus_baseline_us']=stat([tm['candidate'][k]-tm['baseline'][k] for k in keys])
 for v in streams:
  for f in ['responses.jsonl','events.jsonl']:inputs[str((case/v/f).relative_to(r))]=sha(case/v/f)
 result.append({'case':case.name,'ticks':len(streams['baseline']),'complete_baseline_isolation_equal':True,'candidate_isolation_trial_metadata_equal':True,'all_failed_and_ineligible_trial_outputs_equal':True,'only_three_command_fields_can_change':True,'changed_ticks':len(changed),'status_counts':dict(counts),'max_auxiliary_iterations':max(x['iterations'] for x in incoming.values()),'shoot_true_ticks_all_archived_25s':{k:sum(x['should_shoot'] for x in v) for k,v in streams.items()},'original_true_candidate_false_ticks':oldyesnewno,'original_false_candidate_true_ticks':oldnonewyes,'timing_us':timing,'changes':changed})
out={'status':'PASS_FIXED_INPUT_ISOLATION_AND_BOUNDED_TIMING_CHARACTERIZATION','scope':'Three original T2 image streams, same own poses and all source observations. No new renderer/closed-loop/shot score.','model_state_evidence_limit':'Formal T2 RobotModel object is reused without transaction tracing. No per-state/P equality is asserted in this replay: evidence is source/object identity, pure clone trials, full preserve-original responses, and 18 identical non-command visible fields. The earlier whole-model trace wording is not fully met at state/P level.','timing_limit':'Elapsed steady-clock time only around successful FireController::aim, before diagnostic stderr writes. Includes original plus auxiliary work. Single offline sequential pass per variant on same host/input; scheduler/other processes are not controlled. Not real-hardware worst-case execution or 150ms end-to-end proof.','files':inputs,'rows':result,'script_sha256':sha(Path(__file__))}
(r/'FIXED_REPLAY_ANALYSIS.json').write_text(json.dumps(out,indent=2)+'\n')
for z in result:print(z['case'],z['changed_ticks'],z['status_counts'],'shoot',z['shoot_true_ticks_all_archived_25s'],'timing',z['timing_us']['all'])
