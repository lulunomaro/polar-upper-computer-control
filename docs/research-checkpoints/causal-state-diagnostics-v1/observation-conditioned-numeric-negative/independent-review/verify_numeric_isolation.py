from pathlib import Path
import json,hashlib,re
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-observation-conditioned-numeric-v1';Q=W/'autoaim-angular-continuous-q-candidate-v1';O=W/'autoaim-adjacent-visibility-recovery-v1';D=Path(__file__).resolve().parent
streams=json.load(open(Q/'INPUTS.json'))['streams'];results=[]
def digest(path,isolation):
 full=hashlib.sha256();ca=hashlib.sha256();n=0;last=t2=None;count=0
 for l in open(path):
  if not l.startswith('{'):continue
  e=json.loads(l);ev=e['event']
  if ev=='adjacent_recovery':count=e['t2_count']
  if ev=='full_model_state':
   label=e['label'];raw=l.replace('"label":"'+label+'",','')
   if label=='selected_trial':last=raw
   if label=='t2_winner':t2=raw
   if label=='committed':
    assert raw==last
    if isolation:assert raw==t2
    full.update(raw.encode());n+=1
  include=ev in ['model_initialization','model_prediction','model_correction_commit']
  include|=ev=='model_correction_trial'and(not isolation or e['selected']<count)
  include|=ev=='model_association_candidate'and(not isolation or e['candidate']<count)
  if include:ca.update(re.sub(r',"candidate_count":\d+','',l).encode())
 return {'snapshots':n,'full_sha256':full.hexdigest(),'causal_sha256':ca.hexdigest()}
for s in streams:
 name=s['name'];i=R/'runs'/name/'isolation';b=(O/'runs'/name/'baseline')if name=='development03'else(R/'runs'/name/'baseline');old=Q/'runs'/name/'t2'
 raw=(i/'responses.jsonl').read_bytes();assert raw==(b/'responses.jsonl').read_bytes()==(old/'responses.jsonl').read_bytes();rows=[json.loads(l)for l in raw.splitlines()];assert len(rows)==2501 and all(len(x)==21 and x['inference_calls']==0 and not x['detector_executed']for x in rows)
 ih=digest(i/'events.jsonl',True);bh=digest(b/'events.jsonl',False);assert ih==bh
 for d in [i,b]:
  result=json.load(open(d/'RESULT.json'));assert result['responses_sha256']==hashlib.sha256((d/'responses.jsonl').read_bytes()).hexdigest();assert result['events_sha256']==hashlib.sha256((d/'events.jsonl').read_bytes()).hexdigest()
 results.append({'stream':name,'requests':2501,'native_fields':21,'original_bytes_exact':True,**ih})
out={'status':'PASS_7_FIXED_STREAM_ISOLATION','streams':results,'limits':['Pure recorded-measurement numerical equality, no detector or renderer run','Candidate performance remains separate']};(D/'ALL_ISOLATION_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out))
