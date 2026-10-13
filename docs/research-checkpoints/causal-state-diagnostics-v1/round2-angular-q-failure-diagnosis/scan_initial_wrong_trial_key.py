from pathlib import Path
import json,hashlib,math
R=Path(__file__).resolve().parent;W=R.parent;Q=W/'autoaim-angular-continuous-q-candidate-v1';base=Q/'runs/development03';read=lambda p:[json.loads(l)for l in p.open()if l.startswith('{')];inputs={v:read(base/v/'events.jsonl')for v in ['t2','candidate']};commits={v:{x['control_ns']:x for x in xs if x['event']=='model_correction_commit'and x['genre']==4}for v,xs in inputs.items()}
assocs={v:{(x['control_ns'],x['trial_index']):x for x in xs if x['event']=='model_association_candidate'and x.get('genre',4)==4}for v,xs in inputs.items()};diffs=[];first_basis=None;first_selection=None;first_state=None
for ns,b in commits['t2'].items():
 c=commits['candidate'].get(ns)
 if not c:raise RuntimeError('Missing commit')
 fields={k:{'t2':b[k],'candidate':c[k]}for k in b if k in c and b[k]!=c[k]}
 row={'control_ns':ns,'different_fields':fields,'t2':b,'candidate':c}
 if fields:diffs.append(row)
 if first_state is None and any(k in fields for k in ['theta_after','omega_after']):first_state=row
 if first_basis is None and(b['basis_epoch']!=c['basis_epoch']or b['instance_epoch']!=c['instance_epoch']):first_basis=row
 if first_selection is None and any(k in fields for k in ['selected','candidate_count','reason','accepted']):first_selection=row
out={'scope':'Read existing frozen21run only; descriptive chronological first divergence; trial ordinal alone is not physical association identity','first_continuous_state_difference':first_state,'first_discrete_selection_or_acceptance_difference':first_selection,'first_model_generation_difference':first_basis,'commits_different':len(diffs),'input_hashes':{str(base/v/'events.jsonl'):hashlib.sha256((base/v/'events.jsonl').read_bytes()).hexdigest()for v in inputs}}
(R/'FIRST_DIVERGENCE.json').open('x').write(json.dumps(out,indent=2)+'\n');(R/'ALL_COMMIT_DIFFERENCES.json').open('x').write(json.dumps(diffs,indent=2)+'\n');print(json.dumps(out,indent=2))
