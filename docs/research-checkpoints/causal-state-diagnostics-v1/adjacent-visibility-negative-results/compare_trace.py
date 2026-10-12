import json,re,hashlib

def summarize(path, isolation=False):
 h={k:hashlib.sha256()for k in ['full','causal','causal_original']};count={};t2_count=None;last_selected=None;last_t2=None;atomic=True;t2_same=True;all_counts=True;recovery=[];transactions=[]
 for l in open(path):
  if not l.startswith('{'):continue
  e=json.loads(l);n=e['event'];count[n]=count.get(n,0)+1
  if n=='full_model_state':
   label=e['label'];raw=l.replace('"label":"'+label+'",','')
   if label=='selected_trial':last_selected=raw
   if label=='t2_winner':last_t2=raw
   if label=='committed':
    h['full'].update(raw.encode());atomic &= raw==last_selected
    if isolation:t2_same &= raw==last_t2
  if n=='adjacent_recovery':t2_count=e['t2_count'];recovery.append(e)
  if n=='transaction_decision'and e['control_ns']==2340000000:transactions.append(e)
  common=n in ['model_prediction','model_initialization','model_correction_commit']
  common |= n=='model_correction_trial'and(not isolation or e['selected']<t2_count)
  common |= n=='model_association_candidate'and(not isolation or e['candidate']<t2_count)
  if common:
   h['causal_original'].update(l.encode())
   h['causal'].update(re.sub(r',"candidate_count":\d+','',l).encode())
  if isolation and n in ['model_correction_trial','model_correction_commit']:all_counts &= e['candidate_count']==recovery[-1]['trial_count']
 return {'hashes':{k:v.hexdigest()for k,v in h.items()},'counts':count,'whole_commit_exact':atomic,'t2_copy_commit_exact':t2_same,'truthful_pool_counts':all_counts,'recovery':recovery,'focused_transactions':transactions}
