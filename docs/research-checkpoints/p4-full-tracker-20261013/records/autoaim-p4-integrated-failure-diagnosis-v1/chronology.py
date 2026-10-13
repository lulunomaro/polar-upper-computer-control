if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import json,gzip,hashlib
R=Path(__file__).resolve().parent;out=R/'CHRONOLOGY.json'
if out.exists():raise SystemExit('Output exists')
records=[]
for p in sorted((R/'outputs').glob('*_ROWS.json.gz')):
 rr=json.load(gzip.open(p,'rt'));found=[]
 for i,r in enumerate(rr):
  a,b=r['r0_association'],r['rc_association']
  if r['selection']!='original' or a is None or b is None:continue
  if sum(a['accepted_mask'])!=sum(b['accepted_mask']):
   prev=next((z for z in reversed(rr[:i])if z['selection']=='proposed'),None)
   found.append({'event':r,'nearest_previous_actual_refinement':prev})
 records.append({'stream':rr[0]['stream'],'positive_exposures':len(rr),'same_original_input_accepted_cardinality_divergences':found})
with out.open('x')as f:json.dump({'scope':'First/complete structural chronology in all11 streams. Count of accepted bars is invariant to mere model board relabeling; it still does not establish physical correspondence or causal blame. No numerical major-error threshold was selected.','streams':records},f,indent=2);f.write('\n')
print(sum(len(x['same_original_input_accepted_cardinality_divergences'])for x in records))
