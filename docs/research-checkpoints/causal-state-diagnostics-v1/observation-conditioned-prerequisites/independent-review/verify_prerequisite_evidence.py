from pathlib import Path
import json,hashlib,re,math
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-observation-conditioned-visibility-v1';O=Path(__file__).resolve().parent
result=json.load(open(R/'PREREQUISITE_RESULT.json'));assert result['passed']and len(result['checks'])==42 and all(result['checks'].values())
mr=json.load(open(R/'MOTION_RESULT.json'));records={};metrics={}
for variant in ['baseline','isolation','candidate']:
 h=hashlib.sha256();ca=hashlib.sha256();n=0;last=None;lastt2=None;t2_count=0;extra=eligible=0;rows={}
 for line in open(((W/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02') if variant=='baseline' else R/'prerequisites')/('motion_'+variant)/'events.jsonl'):
  if not line.startswith('{'):
   bits=line.strip().split(',')
   if len(bits)==15 and bits[0].isdigit():rows[(int(bits[0]),float(bits[1]),int(bits[2]))]=[float(x)for x in bits[3:]]
   continue
  e=json.loads(line);event=e['event']
  if event=='adjacent_recovery':t2_count=e['t2_count'];extra+=e['chosen']>=t2_count;eligible+=e['eligible'];assert e['trial_count']<=4
  if event=='full_model_state':
   label=e['label'];raw=line.replace('"label":"'+label+'",','')
   if label=='selected_trial':last=raw
   if label=='t2_winner':lastt2=raw
   if label=='committed':
    assert raw==last
    if variant=='isolation':assert raw==lastt2
    h.update(raw.encode());n+=1
  include=event in ['model_initialization','model_prediction','model_correction_commit']
  include|=event=='model_correction_trial'and(variant=='baseline'or e['selected']<t2_count)
  include|=event=='model_association_candidate'and(variant=='baseline'or e['candidate']<t2_count)
  if include:ca.update(re.sub(r',"candidate_count":\d+','',line).encode())
 assert n==6480 and len(rows)==6498
 records[variant]={'committed_snapshots':n,'raw_complete_snapshot_sha256':h.hexdigest(),'declared_causal_sha256':ca.hexdigest(),'extra_commits':extra,'eligible':eligible}
 metrics[variant]={}
 for sc in [0,1,3,4]:
  speed=-4*math.pi;first=next(f for f in range(181,361)if rows[(sc,speed,f)][7]>0);err=abs(rows[(sc,speed,185)][7]+speed);ready=sum(rows[(sc,speed,f)][11]for f in range(181,217));metrics[variant][sc]=[first,err,ready]
assert len({r['raw_complete_snapshot_sha256']for r in records.values()})==1 and len({r['declared_causal_sha256']for r in records.values()})==1
assert metrics['baseline']==metrics['isolation']==metrics['candidate'] and all(x[0]==187 for x in metrics['candidate'].values())
out={'status':'PASS_BOUNDED_HISTORICAL_FIXTURE_EVIDENCE','observation_geometry_helper_independently_rerun':224,'author_prerequisite_checks':42,'full_motion_frames_per_variant':6498,'variants':records,'T1_recovery_metrics':metrics,'limits':['No extra candidate committed in these eighteen motion fixtures; this proves preservation here, not successful recovery.','Historical accuracy assertion failures are retained and do not become accuracy passes.','Seven real measured-stream baseline/isolation gates still pending.']};(O/'PREREQUISITE_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
