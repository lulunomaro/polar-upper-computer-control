from pathlib import Path
import json,hashlib,math,re
R=Path(__file__).resolve().parent;O=R/'prerequisites';B=R.parent/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02'
def scan(v):
 hashes={k:hashlib.sha256()for k in['full','causal']};counts={};rows={};atomic=True;t2_exact=True;last_select=None;last_t2=None;extra=0;eligible=0;t2_count=0
 for l in((B if v=='baseline'else O)/('motion_'+v)/'events.jsonl').open():
  if not l.startswith('{'):
   if l[0].isdigit():
    x=l.strip().split(',')
    if len(x)==15:rows[(int(x[0]),float(x[1]),int(x[2]))]=[float(i)for i in x[3:]]
   continue
  e=json.loads(l);name=e['event'];counts[name]=counts.get(name,0)+1
  if name=='full_model_state':
   label=e.pop('label');value=l.replace('\"label\":\"'+label+'\",','').rstrip('\n')
   if label=='selected_trial':last_select=value
   if label=='t2_winner':last_t2=value
   if label=='committed':
    hashes['full'].update(value.encode());hashes['full'].update(b'\n');atomic &= value==last_select
    if v=='isolation':t2_exact &= value==last_t2
  if name=='adjacent_recovery':t2_count=e['t2_count']
  common=name in ['model_prediction','model_initialization','model_correction_commit']
  common |= name=='model_correction_trial'and(v=='baseline'or e['selected']<t2_count)
  common |= name=='model_association_candidate'and(v=='baseline'or e['candidate']<t2_count)
  if common:
   raw=re.sub(r',\"candidate_count\":\d+','',l);hashes['causal'].update(raw.encode())
  if name=='adjacent_recovery':extra+=e['chosen']>=e['t2_count'];eligible+=e['eligible']
 return {'hashes':{k:x.hexdigest()for k,x in hashes.items()},'counts':counts,'atomic':atomic,'t2_copy_exact':t2_exact,'extra_commits':extra,'eligible_frames':eligible},rows
s={};rows={}
for v in ['baseline','isolation','candidate']:s[v],rows[v]=scan(v)
checks={'baseline_isolation_all_rows_exact':rows['baseline']==rows['isolation'],'baseline_isolation_full_snapshot_exact':s['baseline']['hashes']['full']==s['isolation']['hashes']['full'],'baseline_isolation_causal_exact_declared_count_only':s['baseline']['hashes']['causal']==s['isolation']['hashes']['causal'],'all_atomic':all(v['atomic']for v in s.values()),'isolation_t2_complete_commit':s['isolation']['t2_copy_exact'],'all_6498_frames':all(len(v)==6498 for v in rows.values())}
metrics={};details={}
for sc in range(6):
 for speed in [0.,4*math.pi,-4*math.pi]:
  key=f'{sc}_{speed}';metrics[key]={}
  for v in rows:
   seq=[(f,rows[v][(sc,speed,f)])for f in range(361)]
   metrics[key][v]={'full_omega_rmse':math.sqrt(sum((x[7]-(speed if f<=180 else -speed))**2 for f,x in seq)/len(seq)),'post_first_correct_sign':next((f for f,x in seq if f>=181 and x[7]*(-speed)>0),None),'frame185_omega_abs_error':abs(rows[v][(sc,speed,185)][7]+speed),'ready_181_216':sum(rows[v][(sc,speed,f)][11]for f in range(181,217))}
  if sc in(0,1,3,4)and speed==-4*math.pi:
   b=metrics[key]['baseline'];c=metrics[key]['candidate'];checks[key+'_recovery_not_after187']=c['post_first_correct_sign']is not None and c['post_first_correct_sign']<=187
   checks[key+'_frame185_not_worse']=c['frame185_omega_abs_error']<=b['frame185_omega_abs_error']
   checks[key+'_readiness_not_reduced']=c['ready_181_216']>=b['ready_181_216']
   details[key]={v:{str(f):rows[v][(sc,speed,f)]for f in range(179,196)}for v in rows}
out={'checks':checks,'passed':all(checks.values()),'summary':s,'metrics':metrics,'T1_onset_179_195':details,'scope':'18 known synthetic numerical motion cases, no inference/render. Original accuracy assertions remain diagnostic failures and are reported in MOTION_RUNS.'}
(R/'MOTION_RESULT.json').open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps({'passed':out['passed'],'failed':[k for k,v in checks.items()if not v],'summary':s,'T1':{k:x for k,x in metrics.items()if k in details}},indent=2))
if not out['passed']:raise SystemExit(1)
