from pathlib import Path
import json,hashlib,re
R=Path(__file__).resolve().parent.parent/'autoaim-adjacent-visibility-recovery-v1';W=R.parent;O=Path(__file__).resolve().parent
expected=(W/'autoaim-angular-continuous-q-candidate-v1/runs/development03/t2/responses.jsonl').read_bytes();stats={};focus=None;recovery=None
for v in ['baseline','isolation']:
 p=R/'runs/development03'/v;assert(p/'responses.jsonl').read_bytes()==expected
 full=hashlib.sha256();causal=hashlib.sha256();rawcausal=hashlib.sha256();last=lastt2=None;n=0;old_count=0;extras=0
 for l in open(p/'events.jsonl'):
  if not l.startswith('{'):continue
  e=json.loads(l);name=e['event']
  if name=='adjacent_recovery':
   old_count=e['t2_count'];assert e['trial_count']>=old_count and e['trial_count']<=4 and e['chosen']==e['t2_chosen']
   if e['control_ns']==2340000000:recovery=e
  if name=='transaction_decision'and e['control_ns']==2340000000 and v=='isolation':focus=e
  if name=='full_model_state':
   label=e['label'];raw=l.replace('"label":"'+label+'",','')
   if label=='selected_trial':last=raw
   if label=='t2_winner':lastt2=raw
   if label=='committed':
    assert raw==last
    if v=='isolation':assert raw==lastt2
    full.update(raw.encode());n+=1
  include=name in ['model_initialization','model_prediction','model_correction_commit']
  if name=='model_correction_trial':include=v=='baseline'or e['selected']<old_count;extras+=not include
  if name=='model_association_candidate':include=v=='baseline'or e['candidate']<old_count
  if include:causal.update(re.sub(r',"candidate_count":\d+','',l).encode());rawcausal.update(l.encode())
 stats[v]={'committed_snapshots':n,'full':full.hexdigest(),'causal_declared':causal.hexdigest(),'causal_raw':rawcausal.hexdigest(),'extra_speculative_trials':extras}
assert stats['baseline']['full']==stats['isolation']['full']and stats['baseline']['causal_declared']==stats['isolation']['causal_declared']and stats['baseline']['committed_snapshots']==605
h=hashlib.sha256()
for l in open(W/'autoaim-angular-continuous-q-candidate-v1/runs/development03/t2/events.jsonl'):
 if not l.startswith('{'):continue
 if json.loads(l)['event']in ['model_initialization','model_prediction','model_correction_commit','model_correction_trial','model_association_candidate']:h.update(l.encode())
assert h.hexdigest()==stats['baseline']['causal_raw']
assert recovery['eligible']and recovery['t2_count']==2 and recovery['trial_count']==3 and recovery['suggested']==recovery['t2_chosen']==0
trial=focus['trials'][2];assert trial['anchor']==3 and trial['regular']and trial['consistent']and trial['accepted_mask']==focus['trials'][0]['accepted_mask']==[True,True]and trial['visible'][6:8]==[False,True]and all(trial['projection_valid'][6:8]) and trial['fit']is None and trial['motion']is None
stop=json.load(open(R/'EARLY_STOP.json'));assert stop['completed_baseline_isolation_streams']==1 and stop['unrun_remaining_isolation_streams']==6 and stop['candidate_performance_runs']==0
out={'status':'PASS_INDEPENDENT_REPLICATION_OF_REGISTERED_MECHANISM_FAILURE','variants':stats,'native_responses':2501,'native_fields':21,'development_original_T2_bytes_exact':True,'partial_posterior_neighbor_rejected':True,'T2_winner_retained':True,'candidate_performance_runs':0,'remaining_isolation_unrun':6,'limits':'Prerequisite preservation and same-prior mechanism rejection only. No candidate hit-rate or full regression performance claim.'};(O/'DEVELOPMENT_STOP_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
