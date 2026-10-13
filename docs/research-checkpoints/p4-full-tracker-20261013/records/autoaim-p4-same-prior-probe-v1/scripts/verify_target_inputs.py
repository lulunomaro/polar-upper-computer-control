"""Additional read-only identity check; sealed before either arm, not an actor change."""
if not __debug__:raise SystemExit('Refuses optimized Python')
from pathlib import Path
import json,hashlib
from compare import events,one,normal,equal,TARGET,END
R=Path(__file__).resolve().parents[1]
def main():
 a=events(R/'runs/identity/events.jsonl.gz');b=events(R/'runs/single_original/events.jsonl.gz');checks=[]
 for ns in [TARGET,END]:
  for event in ['p4_preflight','p4_frontend','p4_init_transaction']:
   x=normal(one(a,event,ns));y=normal(one(b,event,ns))
   removed=[]
   if ns==TARGET:
    removed=['selected_frame']if event=='p4_frontend'else ['frame_selected','cache_selected']if event=='p4_init_transaction'else []
   for k in removed:del x[k];del y[k]
   if not equal(x,y):raise ValueError('Unexpected target input/table difference '+str((ns,event)))
   checks.append({'control_ns':ns,'event':event,'allowed_selection_fields':removed,'all_other_values_typed_IEEE_exact':True})
 p=R/'TARGET_INPUTS_REVIEW.json'
 with p.open('x')as f:json.dump({'checks':checks,'status':'PASS_BOTH_FRAME_INPUTS_AND_TABLES'},f,indent=2);f.write('\n')
 print('PASS additional six input/table checks')
if __name__=='__main__':main()
