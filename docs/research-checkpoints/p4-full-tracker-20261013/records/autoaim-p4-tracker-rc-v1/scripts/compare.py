"""Typed/IEEE output and old/new deterministic state trace comparison."""
if not __debug__:raise SystemExit('Refuses optimized Python')
import gzip,hashlib,json,struct
from pathlib import Path
NEW_DIAGNOSTICS={'p4_frontend','p4_preflight','p4_init_usage','p4_init_transaction'}
NEW_STATE={'p4_init_full_state','p4_kernel_state','p4_wrapper_state'}
def raw_open(p):
 p=Path(p);return gzip.open(p,'rb')if p.suffix=='.gz'else p.open('rb')
def equal(a,b):
 if type(a)is not type(b):return False
 if isinstance(a,float):return struct.pack('!d',a)==struct.pack('!d',b)
 if isinstance(a,dict):return a.keys()==b.keys()and all(equal(a[k],b[k])for k in a)
 if isinstance(a,list):return len(a)==len(b)and all(equal(x,y)for x,y in zip(a,b))
 return a==b

def responses(path):
 with raw_open(path)as f:rows=[json.loads(x)for x in f if x.strip()]
 if len(rows)!=2501:raise ValueError('Expected2501 responses')
 keys=set(rows[0])
 if len(keys)!=21:raise ValueError('Expected complete21 original fields')
 for x in rows:
  if set(x)!=keys or x.get('status')!='ok' or x.get('inference_calls')!=0 or x.get('detector_executed')is not False:raise ValueError('Non-original schema or NN execution')
 return rows

def trace(path):
 hashes={k:hashlib.sha256()for k in ['all_original_json','full_robot_state','new_deterministic_state']};counts={};frontends=0;preflights=0;lookups=0;fallbacks=0;extra_calls=0;reinit_reasons={};cache_hits=0
 with raw_open(path)as f:
  for line in f:
   if not line.startswith(b'{'):continue
   x=json.loads(line);event=x.get('event')
   if not event:raise ValueError('Unidentified JSON stderr row')
   counts[event]=counts.get(event,0)+1
   if event in ['model_initialization','model_correction_commit']:
    reason=x.get('reason','missing');reinit_reasons[reason]=reinit_reasons.get(reason,0)+1
   if event in NEW_STATE:hashes['new_deterministic_state'].update(line)
   elif event not in NEW_DIAGNOSTICS:hashes['all_original_json'].update(line)
   if event=='full_model_state':hashes['full_robot_state'].update(line)
   if event=='p4_frontend':
    frontends+=1
    if x['selected_frame']!='original':raise ValueError('RC not authorized')
   if event=='p4_preflight':
    preflights+=1;extra_calls+=x['original_calls']+x['proposed_calls'];fallbacks+=not x['original_ready']
   if event=='p4_init_usage':
    if x['fatal']:raise ValueError('Late cache fault')
    lookups+=x['lookups'];cache_hits+=sum(x['hits'])
 return {'hashes':{k:v.hexdigest()for k,v in hashes.items()},'counts':counts,'frontend_exposures':frontends,
   'preflight_exposures':preflights,'init_lookup_calls':lookups,'original_direct_fallbacks':fallbacks,'extra_init_solves':extra_calls,'cache_selected_hits':cache_hits,'lifecycle_reason_counts':reinit_reasons,
   'coverage':{'robot_full_state_nonempty':counts.get('full_model_state',0)>0,'init_state_nonempty':counts.get('p4_init_full_state',0)>0,'kernel_count':counts.get('p4_kernel_state',0),'wrapper_count':counts.get('p4_wrapper_state',0),
    'reinit_no_anchor_observed':reinit_reasons.get('reinit_no_associated_complete_armor',0)>0,'reinit_zero_accepted_observed':reinit_reasons.get('reinit_zero_accepted_corrections',0)>0}}

def compare_outputs(actual,baseline,*,same_new_state):
 a=responses(actual/'responses.jsonl');b=responses(baseline/'responses.jsonl')
 mismatch=[i for i,(x,y)in enumerate(zip(a,b))if not equal(x,y)]
 ta=trace(actual/'events.jsonl.gz');bp=baseline/'events.jsonl.gz'
 if not bp.exists():bp=baseline/'events.jsonl'
 tb=trace(bp)
 good=not mismatch and ta['hashes']['all_original_json']==tb['hashes']['all_original_json'] and ta['hashes']['full_robot_state']==tb['hashes']['full_robot_state']
 if same_new_state:good &= ta['hashes']['new_deterministic_state']==tb['hashes']['new_deterministic_state']
 return {'pass':bool(good),'mismatch_control_indices':mismatch,'responses':2501,'fields':21,'actual_trace':ta,'reference_trace':tb,'new_state_comparison_required':same_new_state}
