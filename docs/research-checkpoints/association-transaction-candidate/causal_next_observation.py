from pathlib import Path
import json,sys,numpy as np
r=Path(__file__).resolve().parent;sys.path.insert(0,str(r/'independent_review'))
from check_transaction_logs import pixels
rows=[]
for variant in ['isolation','candidate']:
 meta=None
 for line in (r/f'motion_{variant}_trace.jsonl').open():
  if not line.startswith('{'):continue
  e=json.loads(line)
  if e['event']=='math_input':meta=e
  if e['event']=='transaction_decision' and meta['scenario'] in [0,3] and meta['speed']<0 and 182<=meta['frame']<=186:
   uv,xyz=pixels({'state':e['prior_state']},e);obs=e['trials'][0]['bars'];cost=0.;ids=[]
   for j in range(0,len(obs),2):
    y=np.array([obs[j]['upper'],obs[j]['lower'],obs[j+1]['upper'],obs[j+1]['lower']]);errors=[]
    for board in range(4):errors.append(float(np.sum((uv[board*2:board*2+2].reshape(4,2)-y)**2)))
    cost+=min(errors);ids.append(int(np.argmin(errors)))
   rows.append({'scenario':meta['scenario'],'frame':meta['frame'],'variant':variant,'best_unrestricted_prior_pixel_error':cost,'ids':ids})
(r/'CAUSAL_NEXT_OBSERVATION.json').write_text(json.dumps(rows,indent=2)+'\n')
print(json.dumps(rows,indent=2))
