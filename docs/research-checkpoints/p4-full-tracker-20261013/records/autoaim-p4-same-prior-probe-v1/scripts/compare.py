"""Fixed same-prior probe comparison. No tolerances or GT evaluation."""
if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import collections,gzip,hashlib,json,struct
TARGET=13840000000;END=13870000000;COUNT=1388
TIMINGS={'p4_frontend':('original_us','pixel_us','proposed_us'),'p4_preflight':('original_us','proposed_us')}
PRIOR=('event','control_ns','genre','prior_count','prior_state','prior_consistent','R','prior_covariance','camera_q','camera_p','K','D')
def equal(a,b):
 if type(a)is not type(b):return False
 if isinstance(a,float):return struct.pack('!d',a)==struct.pack('!d',b)
 if isinstance(a,dict):return a.keys()==b.keys()and all(equal(a[k],b[k])for k in a)
 if isinstance(a,list):return len(a)==len(b)and all(equal(x,y)for x,y in zip(a,b))
 return a==b
def normal(e):
 e=dict(e)
 for k in TIMINGS.get(e['event'],()):
  if k not in e:raise ValueError('Missing declared timing '+k)
  del e[k]
 return e
def responses(p,*,actual=False):
 lines=Path(p).read_bytes().splitlines(keepends=True);rows=[json.loads(x)for x in lines]
 if actual and len(rows)!=COUNT:raise ValueError('Actual response count mismatch')
 for x in rows:
  if len(x)!=21 or x.get('status')!='ok' or x.get('inference_calls')!=0 or x.get('detector_executed')is not False:raise ValueError('Response/schema/inference failure')
 pairs=[(l,e)for l,e in zip(lines,rows)if e['clock_time_ns']<=END]
 if len(pairs)!=COUNT or [e['clock_time_ns']for _,e in pairs]!=list(range(0,END+1,10000000)):raise ValueError('Missing/extra controls')
 return pairs
def events(p,*,actual=False):
 out=[]
 with (gzip.open(p,'rb')if str(p).endswith('.gz')else open(p,'rb'))as f:
  for l in f:
   if not l.startswith(b'{'):continue
   e=json.loads(l)
   if not e.get('event')or type(e.get('control_ns'))is not int:raise ValueError('Unknown or untimed event')
   if actual and e['control_ns']>END:raise ValueError('Actual events exceed sealed prefix')
   if e['control_ns']<=END:out.append((l,e))
 return out
def event_gate(a,b,stop=END+1):
 def filt(v):return [(l,e)for l,e in v if e['control_ns']<stop and e['event']!='p4_fixed_probe']
 aa,bb=filt(a),filt(b)
 if len(aa)!=len(bb):raise ValueError('Event count mismatch')
 h=hashlib.sha256();counts=collections.Counter()
 for i,((la,x),(lb,y))in enumerate(zip(aa,bb)):
  if not equal(normal(x),normal(y)):raise ValueError('Typed/IEEE trace mismatch '+str((i,x['event'],x['control_ns'])))
  if x['event']not in TIMINGS and la!=lb:raise ValueError('Raw deterministic trace mismatch '+str(i))
  h.update(json.dumps(normal(x),separators=(',',':'),allow_nan=False).encode()+b'\n');counts[x['event']]+=1
 for name in ['full_model_state','p4_init_full_state','p4_kernel_state','p4_wrapper_state']:
  if not counts[name]:raise ValueError('Vacuous state equality '+name)
 return {'all_event_semantics_exact':True,'raw_non_timing_events_exact':True,'counts':dict(counts),'normalized_sha256':h.hexdigest()}
def one(ev,event,ns,genre=None):
 rows=[e for _,e in ev if e['event']==event and e['control_ns']==ns and (genre is None or e.get('genre')==genre)]
 if len(rows)!=1:raise ValueError('Expected unique event '+str((event,ns,genre,len(rows))))
 return rows[0]
def probe(ev,arm):
 rows=[e for _,e in ev if e['event']=='p4_fixed_probe'];want={'event':'p4_fixed_probe','control_ns':TARGET,'exposure_ns':13837500000,'arm':arm,'eligible':True,'selected_frame':'proposed'if arm=='identity'else'original'}
 if len(rows)!=1 or not equal(rows[0],want):raise ValueError('Wrong/missing fixed probe')
 counts=collections.Counter(e['event']for _,e in ev)
 if counts['p4_wrapper_state']!=COUNT or counts['p4_frontend']!=499 or counts['p4_kernel_state']!=499:raise ValueError('Missing coverage')
 if any(e.get('fatal')is True for _,e in ev):raise ValueError('Fatal cache event')
 for ns in [TARGET,END]:
  f=one(ev,'p4_frontend',ns);t=one(ev,'p4_init_transaction',ns)
  expected=('proposed'if arm=='identity'else'original')if ns==TARGET else 'original'
  if f['selected_frame']!=expected or t['frame_selected']!=expected or t['cache_selected']!=expected+'_cache':raise ValueError('Incorrect selected frame/cache')
  if ns==END and (f['proposal_commit']is not False or f['reason']!='no_change'):raise ValueError('Following frame not restored original registered route')
 return dict(counts)
def compare(actual,reference,arm):
 ar=responses(actual/'responses.jsonl',actual=True);br=responses(reference/'responses.jsonl');ae=events(actual/'events.jsonl.gz',actual=True);be=events(reference/'events.jsonl.gz');coverage=probe(ae,arm)
 stop=END+1 if arm=='identity'else TARGET
 ap=[(l,e)for l,e in ar if e['clock_time_ns']<stop];bp=[(l,e)for l,e in br if e['clock_time_ns']<stop]
 if len(ap)!=len(bp)or any(la!=lb or not equal(x,y)for(la,x),(lb,y)in zip(ap,bp)):raise ValueError('Control prefix not byteexact')
 result={'arm':arm,'responses_compared':len(ap),'fields':21,'control_raw_exact':True,'coverage':coverage,'history':event_gate(ae,be,stop)}
 if arm=='single_original':
  # Includes the actual prediction's identity/basis/count and both prior state/P and sensor feature.
  a=one(ae,'transaction_decision',TARGET,4);b=one(be,'transaction_decision',TARGET,4)
  aa={k:a[k]for k in PRIOR};bb={k:b[k]for k in PRIOR}
  if not equal(aa,bb):raise ValueError('Target predicted full prior/feature differs')
  pred_a=one(ae,'model_prediction',TARGET,4);pred_b=one(be,'model_prediction',TARGET,4)
  if not equal(pred_a,pred_b):raise ValueError('Target prediction identity/state differs')
  result['same_prior']={'transaction_prior':aa,'prediction_identity':pred_a,'exact':True}
  result['frames']={}
  for ns in [TARGET,END]:
   per={}
   for label,ev,rr in [('identity',be,br),('single_original',ae,ar)]:
    per[label]={'transaction':one(ev,'transaction_decision',ns,4),'commit':one(ev,'model_correction_commit',ns,4),'prediction':one(ev,'model_prediction',ns,4),'kernel':one(ev,'p4_kernel_state',ns),'frontend':normal(one(ev,'p4_frontend',ns)),'init_transaction':one(ev,'p4_init_transaction',ns),'full_model_states':[e for _,e in ev if e['event']=='full_model_state'and e['control_ns']==ns],'associations':[e for _,e in ev if e['event']=='model_association_candidate'and e['control_ns']==ns],'output':next(e for _,e in rr if e['clock_time_ns']==ns)}
   result['frames'][str(ns)]=per
 result['status']='PASS_IDENTITY_EXACT'if arm=='identity'else'COMPLETE_FIXED_LOCAL_INTERVENTION_SAME_PRIOR'
 return result
