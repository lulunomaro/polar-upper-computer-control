"""Independent byte comparisons of saved T2/isolation output, no actor runs."""
from pathlib import Path
import hashlib,json,collections
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-horizontal-init-candidate-v1';O=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((R/'EVALUATION_PRE_RUN_SEAL.json').read_text());bad=[p for p,h in seal['files'].items()if sha(p)!=h];assert not bad,bad
streams=json.loads((W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json').read_text())['streams'];out=[]
def events(path):
 h=hashlib.sha256();count=collections.Counter();fullhash=hashlib.sha256()
 for l in path.open('rb'):
  if not l.startswith(b'{'):continue
  e=json.loads(l);count[e['event']]+=1
  if e['event']=='init_geometry':continue
  h.update(l)
  if e['event']=='full_model_state':fullhash.update(l)
 return {'original_json_sha256':h.hexdigest(),'counts':dict(count),'full_state_sha256':fullhash.hexdigest()}
for s in streams:
 b=(W/'autoaim-adjacent-visibility-recovery-v1'if s['name']=='development03'else W/'autoaim-observation-conditioned-numeric-v1')/'runs'/s['name']/'baseline';a=R/'runs'/s['name']/'isolation'
 response=(a/'responses.jsonl').read_bytes();assert response==(b/'responses.jsonl').read_bytes();rr=[json.loads(l)for l in response.splitlines()];assert len(rr)==2501
 assert all(len(r)==21 and r['inference_calls']==0 and not r['detector_executed']for r in rr)
 ea=events(a/'events.jsonl');eb=events(b/'events.jsonl');assert ea['original_json_sha256']==eb['original_json_sha256'];assert ea['full_state_sha256']==eb['full_state_sha256']
 out.append({'stream':s['name'],'responses':len(rr),'fields_each':21,'responses_sha256':sha(a/'responses.jsonl'),'baseline':eb,'isolation':ea,'all_original_bytes_match':True})
r={'status':'PASS_ALL_SEVEN_ISOLATION_STREAMS_ONLY','sealed_inputs_checked':len(seal['files']),'drift':bad,'runs':out,'total_responses':sum(x['responses']for x in out),'scope':'Only added init_geometry events excluded; entire other JSON lines including full P/state/cache/additions match exact. No candidate performance claim or new native execution.'}
(O/'ISOLATION_REVIEW.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
