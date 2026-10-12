from pathlib import Path
import json,math
r=Path(__file__).resolve().parent;old=r.parent/'association-shadow-audit'
def load(p):
 rows=[]
 for l in p.open():
  if l and l[0].isdigit() and ',' in l:rows.append(list(map(float,l.split(','))))
 return rows
b=load(old/'motion_trace.jsonl');c=load(r/'motion_candidate_trace.jsonl');assert len(b)==len(c)==6498
out=[]
for scenario in range(6):
 for speed in [4*math.pi,-4*math.pi]:
  row={'scenario':scenario,'initial_speed':speed,'true_post_reversal_speed':-speed}
  for variant,rows in [('baseline',b),('candidate',c)]:
   a=[x for x in rows if x[0]==scenario and x[1]==speed and x[2]>180]
   row[variant]={'first_correct_sign_frame':next((int(x[2]) for x in a if x[10]*(-speed)>0),None),'omega_at_frame183':next(x[10] for x in a if x[2]==183),'omega_at_frame185':next(x[10] for x in a if x[2]==185),'ready_181_216':sum(int(x[-1]) for x in a if x[2]<=216),'frames181_195':a[:15]}
  row['correct_sign_delay_frames']=row['candidate']['first_correct_sign_frame']-row['baseline']['first_correct_sign_frame'];out.append(row)
(r/'TRANSIENT_COMPARISON.json').write_text(json.dumps(out,indent=2)+'\n')
print([(x['scenario'],x['initial_speed'],x['correct_sign_delay_frames']) for x in out])
