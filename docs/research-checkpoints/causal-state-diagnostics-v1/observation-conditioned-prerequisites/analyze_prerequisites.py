from pathlib import Path
import json
R=Path(__file__).resolve().parent;O=R/'prerequisites';B=R.parent/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02'
def events(f,v):return [json.loads(l)for l in((B if v=='baseline'else O)/(f+'_'+v)/'events.jsonl').read_text().splitlines()if l.startswith('{')]
def full(es,label='committed'):return [{k:v for k,v in e.items()if k!='label'}for e in es if e['event']=='full_model_state'and e['label']==label]
def ev(es,n):return [e for e in es if e['event']==n]
result={'checks':{},'micro':{},'failures':[]}
def check(n,x):result['checks'][n]=bool(x);result['failures']+=[]if x else[n]
for f in ['micro','recorded','lifecycle']:
 b=events(f,'baseline');i=events(f,'isolation');c=events(f,'candidate')
 check(f+'_isolation_complete_snapshot_exact',full(b)==full(i));check(f+'_isolation_preserves_t2_copy',full(i)==full(i,'t2_winner'))
 for v,es in [('baseline',b),('isolation',i),('candidate',c)]:check(f+'_'+v+'_whole_transaction_commit',full(es)==full(es,'selected_trial'))
 check(f+'_isolation_stdout_exact',(B/(f+'_baseline')/'stdout.log').read_bytes()==(O/(f+'_isolation')/'stdout.log').read_bytes())
 for v,es in [('isolation',i),('candidate',c)]:
  a=ev(es,'adjacent_recovery');t=ev(es,'transaction_decision');check(f+'_'+v+'_pool_bounded',all(x['trial_count']<=4 for x in a))
  check(f+'_'+v+'_only_unique_adjacent_back_anchors',len(a)==len(t)and all(len({q['anchor']for q in y['trials']if q['anchor']>=0})==sum(q['anchor']>=0 for q in y['trials']) and all((q['anchor']-y['trials'][0]['anchor'])%4 in(1,3)for q in y['trials'][x['t2_count']:])for x,y in zip(a,t)))
 if f=='micro':
  def cases(es):
   out={};name=None
   for e in es:
    if e['event']=='micro_case':name=e['case'];out[name]=[]
    elif name:out[name].append(e)
   return out
  bc,ic,cc=map(cases,[b,i,c])
  for name in bc:
   ab=ev(cc[name],'adjacent_recovery')[-1];tb=ev(bc[name],'transaction_decision')[-1];tc=ev(cc[name],'transaction_decision')[-1]
   bs=full(bc[name])[-1];cs=full(cc[name])[-1]
   result['micro'][name]={'candidate_recovery':ab,'baseline_final':bs,'candidate_final':cs,'baseline_regular':tb['trials'][tb['chosen']]['regular'],'candidate_regular':tc['trials'][tc['chosen']]['regular'],'same_snapshot':bs==cs}
   if name in('mirror_lr','reverse_tb'):check(name+'_no_extra_and_exact_t2',ab['chosen']<ab['t2_count']and bs==cs)
   if name=='large_120deg':
    regular=tb['trials'][tb['chosen']]['regular'];check('large_change_preserves_t2_reinit',regular or bs==cs)
    if regular:
     check('large_change_no_lost_regular_update',tc['trials'][tc['chosen']]['regular'])
     # Fixed current state/rate reference; angle gauge not re-aligned from truth.
     import math
     target=[3.5,0,-.3,0,0,0,None,8*math.pi,.31,.26,0]
     indices=[0,1,2,7,8,9,10]
     for j in indices:check('large_change_error_not_worse_'+str(j),abs(cs['state'][j]-target[j])<=abs(bs['state'][j]-target[j])+1e-12)
  check('same_pixels_opposite_label_same_output',full(cc['unchanged'])==full(cc['same_pixels_opposite_physical_label']))
result['passed']=not result['failures'];(R/'PREREQUISITE_RESULT.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps({'passed':result['passed'],'checks':len(result['checks']),'failures':result['failures'],'micro':{n:{k:v for k,v in x.items()if k not in('baseline_final','candidate_final')}for n,x in result['micro'].items()}},indent=2))
if not result['passed']:raise SystemExit(1)
