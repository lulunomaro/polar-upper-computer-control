"""Descriptive availability strata; retain primary full denominator unchanged."""
from pathlib import Path
import json,math,hashlib
R=Path(__file__).resolve().parent;out=[]
for p in sorted((R/'results').glob('*/FORECAST_ROWS.json')):
 rows=json.load(p.open());groups={}
 for label in ('candidate_four_point','candidate_one_point_fallback'):
  chosen=[r for r in rows if r['values']['candidate'].get('controller_full_four')==(label=='candidate_four_point')]
  groups[label]={'rows':len(chosen)}
  for v in ('t2','candidate'):
   e=[r['values'][v]['set']['four_center_rms_m'] for r in chosen if 'set' in r['values'][v]];groups[label][v]={'n':len(e),'rmse_m':math.sqrt(sum(x*x for x in e)/len(e))if e else None,'max_m':max(e)if e else None}
 out.append({'stream':p.parent.name,'full_denominator':len(rows),'groups':groups})
result={'scope':'Post-result descriptive strata by existing candidate controller topology; no discarded rows, unchanged primary metric, no new gate. Within each group both variants use the same original T2 horizon and control timestamps.','script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'streams':out}
with (R/'CONTROLLER_AVAILABILITY_STRATA.json').open('x')as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps(out[0],indent=2))
