"""Fixed diagnostic masks from saved logs only. Never runs the actor."""
from pathlib import Path
import json,hashlib,collections,math
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def need(ok,msg):
 if not ok:raise RuntimeError(msg)
need(sha(R/'PREREGISTRATION.md')==json.loads((R/'PRECOUNT_SEAL.json').read_text())['contract_sha256'],'Contract drift')
read=lambda p:[json.loads(l)for l in p.open()if l.startswith('{')]
def gate(history,H,window,genuine):
 if len(history)!=2:return False,'missing_two_commits',None
 a,b=history
 if not all(x['ok'] and x['consistent'] and x['count']>=10 for x in history):return False,'original_maturity_or_consistency',None
 if b['counter']!=a['counter']+1:return False,'nonconsecutive',None
 if genuine and(a['identity']is None or a['identity']!=b['identity']):return False,'identity',None
 if not genuine:return False,'missing_genuine_generation',None
 numbers=[H,window,*[x[k]for x in history for k in('dtheta','domega')]]
 if not all(math.isfinite(x)for x in numbers)or H<=0 or window<=0:return False,'finite_horizon_or_window',None
 U=max(x['dtheta']for x in history)+H*max(x['domega']for x in history)
 return U<window,'pass'if U<window else 'historical_correction_envelope',{'H_s':H,'window_rad':window,'U_rad':U,'U_over_window':U/window}
cohorts=[('actual_T3B_case03','actual',W/'autoaim-causal-t3b-diagnostic-replay-v1/capture/events.jsonl',None)]
for case in ['03_sine_reversing','05_whole_target_vertical_sine','06_combined']:
 name=f'dynamic_stage1_{case}_3.5m_s131071'
 cohorts.append(('T2_fixed_input_'+case,'legacy',W/'fire-horizon-consistency-candidate/trace'/name/'events.jsonl',W/'fire-horizon-consistency-candidate/t3b/replay'/name))
results=[];all_decisions={};inputs={};
for name,kind,path,paired in cohorts:
 events=read(path);inputs[str(path.relative_to(W))]=sha(path)
 trial_bycontrol={};base={};candidate={}
 if paired:
  q=paired/'candidate/events.jsonl';trial_bycontrol={x['control_ns']:x for x in read(q)if x['event']=='incoming_trial'};inputs[str(q.relative_to(W))]=sha(q)
  for v,dest in [('baseline',base),('candidate',candidate)]:
   q=paired/v/'responses.jsonl';dest.update({x['clock_time_ns']:x for x in read(q)});inputs[str(q.relative_to(W))]=sha(q)
 history=collections.defaultdict(list);decisions=[]
 for e in events:
  event=e['event']
  if kind=='actual'and event=='model_initialization':history[e['genre']]=[]
  if kind=='actual'and event=='model_correction_commit':
   h={'identity':(e['instance_epoch'],e['basis_epoch'])if e['identity_valid']else None,'counter':e['commits'],'count':e['update_count'],'consistent':e['correction_consistent'],'ok':e['accepted'],'omega':e['omega_after'],'dtheta':abs(math.remainder(e['theta_after']-e['theta_before'],2*math.pi)),'domega':abs(e['omega_after']-e['omega_before'])}
   history[e['genre']]=(history[e['genre']]+[h])[-2:]
  if kind=='legacy'and event=='transaction_decision':
   t=e['trials'][e['chosen']];s=t['state'];p=e['prior_state']
   h={'identity':None,'counter':t['count'],'count':t['count'],'consistent':t['ready'],'ok':t['regular'],'omega':s[7],'dtheta':abs(math.remainder(s[6]-p[6],2*math.pi)),'domega':abs(s[7]-p[7])}
   history[e['genre']]=(history[e['genre']]+[h])[-2:]
  if event!='fire_horizon':continue
  eligible=e['boundary'] and len(e['input_points'])==4
  incoming=e.get('incoming_success')if kind=='actual'else trial_bycontrol[e['control_ns']]['success']
  H=e['increment']+(e['iterations'][-1]['time_out']if e['iterations']else e['final_fly_time']);window=abs(e['pre_aim_offset']);hist=history[e['genre']]
  aligned=bool(hist)and hist[-1]['omega']==e['omega']
  if not eligible:strict,why,metric=False,'unmodified_nonboundary_path',None;proxy,pwhy,pmetric=strict,why,metric
  elif not aligned:strict,why,metric=False,'missing_matching_committed_state',None;proxy,pwhy,pmetric=strict,why,metric
  else:
   strict,why,metric=gate(hist,H,window,kind=='actual')
   # Display-only optimistic continuity proxy; not an activation decision.
   proxyhist=[{**x,'identity':('unverified_observable_counter_proxy',e['genre'])}for x in hist]
   proxy,pwhy,pmetric=gate(proxyhist,H,window,True)
  changed=bool(paired and base[e['control_ns']]!=candidate[e['control_ns']])
  decisions.append({'control_ns':e['control_ns'],'boundary_eligible':eligible,'incoming_success':bool(incoming),'strict_allow':strict,'strict_reason':why,'observable_proxy_allow':proxy,'proxy_reason':pwhy,'metric':pmetric,'paired_original_candidate_response_differs':changed,'proxy_would_keep_changed_t3b_response':proxy and bool(incoming)and changed})
 eligible=[x for x in decisions if x['boundary_eligible']];successful=[x for x in eligible if x['incoming_success']];reasons=collections.Counter(x['strict_reason']for x in successful);preasons=collections.Counter(x['proxy_reason']for x in successful)
 result={'name':name,'scope':'Actual T3B trajectory'if kind=='actual'else 'Separate signed T2 fixed-input trajectory; no matching actual T3B per-shot attribution','fire_controls':len(decisions),'eligible_boundary_controls':len(eligible),'successful_incoming_controls':len(successful),'strict_keep_t3b':sum(x['strict_allow']for x in successful),'strict_fallback_to_t2':sum(not x['strict_allow']for x in successful),'strict_reason_counts':dict(reasons),'optimistic_observable_proxy_keep_t3b':sum(x['observable_proxy_allow']for x in successful),'optimistic_proxy_reason_counts':dict(preasons),'proxy_keeps_response_different_from_t2':sum(x['proxy_would_keep_changed_t3b_response']for x in decisions),'genuine_generation_available':kind=='actual'}
 results.append(result);all_decisions[name]=decisions
shotsfile=W/'t3b-postformal-diagnosis-v1/ACTUAL_BRANCH_FORECAST.json';shots=json.loads(shotsfile.read_text())['shots'];byc={x['control_ns']:x for x in all_decisions['actual_T3B_case03']};shotrows=[]
for shot in shots:
 d=byc[round(shot['decision_s']*1e9)];shotrows.append({'uid':shot['uid'],'decision_s':shot['decision_s'],'original_branch':shot['branch'],**d})
incoming=[r for r in shotrows if r['original_branch']=='incoming']
report={'status':'DESIGN_REJECTED_FOR_ACTIVATION_KEEP_T2_DEFAULT','cohorts':results,'actual_case03_first_life':{'all_shots_retained':len(shotrows),'original_incoming_shots':len(incoming),'incoming_strict_keep_t3b':sum(r['strict_allow']for r in incoming),'incoming_strict_fallback_to_t2':sum(not r['strict_allow']for r in incoming)},'constant_stable_gate_qualification':'Unavailable: saved constant stream is a different older tracker baseline without corresponding original T2 fire H/window and genuine epochs. No fabricated comparison.','interpretation':'Historical correction envelope is not a reliable reversal classifier. A nonzero strict-allow set in the actual reversing trajectory plus changed reversal T3B responses retained by the optimistic fixed-input proxy fails the preregistered exact-T2 reversal gate. Missing generation prevents strict vertical qualification; proxy retention is not demonstrated preserved benefit. No parameter scan or adjusted threshold follows.','closed_loop_claim':False,'GT_used_for_gate':False,'original_shots_or_controls_changed':False,'files':{**inputs,str(shotsfile.relative_to(W)):sha(shotsfile),'contract':sha(R/'PREREGISTRATION.md'),'script':sha(Path(__file__))}}
(R/'DISTRIBUTION.json').open('x').write(json.dumps(report,indent=2)+'\n');(R/'DECISIONS.json').open('x').write(json.dumps({'cohorts':all_decisions,'actual_case03_original_shots':shotrows},indent=2)+'\n');print(json.dumps(report,indent=2))
