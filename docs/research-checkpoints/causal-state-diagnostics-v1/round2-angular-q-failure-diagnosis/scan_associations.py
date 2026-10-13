from pathlib import Path
import json,hashlib
R=Path(__file__).resolve().parent;W=R.parent;Q=W/'autoaim-angular-continuous-q-candidate-v1/runs/development03';allrows={};diffs=[]
for v in ['t2','candidate']:
 es=[json.loads(l)for l in(Q/v/'events.jsonl').open()if l.startswith('{')];commits={e['control_ns']:e for e in es if e['event']=='model_correction_commit'and e['genre']==4};rows={}
 for e in es:
  c=commits.get(e.get('control_ns'))
  if e['event']=='model_association_candidate'and e['selected']and c and e['instance_epoch']==c['instance_epoch']:
   rows[e['control_ns']]=e
 allrows[v]=rows
for ns,b in allrows['t2'].items():
 c=allrows['candidate'][ns];fields={k:{'t2':b[k],'candidate':c[k]}for k in ['anchor','assigned_lightbars','regular_update','candidate_basis_epoch']if b[k]!=c[k]}
 if fields:diffs.append({'control_ns':ns,'differences':fields,'t2':b,'candidate':c})
x={'scope':'Compare selected association semantics, not just trial ordinal; raw model indices still not physical plate labels','first_selected_signature_difference':diffs[0]if diffs else None,'different_selected_signatures':len(diffs),'rows':diffs};(R/'ASSOCIATION_DIVERGENCES.json').open('x').write(json.dumps(x,indent=2)+'\n');print(json.dumps({k:v for k,v in x.items()if k!='rows'},indent=2))
