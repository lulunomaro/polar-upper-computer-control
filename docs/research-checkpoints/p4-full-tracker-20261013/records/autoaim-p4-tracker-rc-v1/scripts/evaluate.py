"""Frozen legacy full4 evaluator plus explicit complete-control/omega/reset gates."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import sys,json,gzip,hashlib,math,collections,importlib.util,statistics
import numpy as np
R=Path(__file__).resolve().parents[1];W=R.parent;A=W/'autoaim-p4-tracker-integration-v1';H=W/'autoaim-horizontal-init-candidate-v1'
sys.path.insert(0,str(H));spec=importlib.util.spec_from_file_location('frozen_h1_evaluation',H/'evaluate_geometry.py');legacy=importlib.util.module_from_spec(spec);spec.loader.exec_module(legacy)
from dynamic_revision.motion import sample_at_ns
logical=[]
def rows(path):
 p=Path(path)
 if not p.exists()and p.name=='events.jsonl':p=p.with_suffix('.jsonl.gz')
 with(gzip.open(p,'rt')if p.suffix=='.gz'else p.open())as f:
  for l in f:
   if l.startswith('{'):yield json.loads(l)
def dump(path,data):
 p=Path(path)
 if p.stem.endswith('_ROWS')or p.stem in ['OWN_RECORDED_GEOMETRY','LOCAL_ANCHORS']:
  b=(json.dumps(data,indent=2,allow_nan=False)+'\n').encode();p=p.with_suffix('.json.gz')
  with p.open('xb')as f,gzip.GzipFile(fileobj=f,filename='',mode='wb',mtime=0,compresslevel=1)as z:z.write(b)
  logical.append({'path':str(p.relative_to(R)),'logical_json_sha256':hashlib.sha256(b).hexdigest(),'logical_bytes':len(b)})
 else:
  with p.open('x')as f:json.dump(data,f,indent=2,allow_nan=False);f.write('\n')
legacy.R=R;legacy.rows=rows;legacy.dump=dump;legacy.runs=lambda n:{'t2':A/'runs'/n/'R0','candidate':R/'runs'/n/'RC'}
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def check():
 m=json.loads((R/'PRE_RUN_SEAL.json').read_text())
 for f,h in m['files'].items():
  if sha(W/f)!=h:raise RuntimeError('Identity drift '+f)
 return m

def reversals(spec,end_ns=25000000000):
 if spec.omega_amplitude_rad_s<=abs(spec.omega_mean_rad_s)or spec.rotation_frequency_hz<=0:return []
 a=math.asin(-spec.omega_mean_rad_s/spec.omega_amplitude_rad_s);k=2*math.pi*spec.rotation_frequency_hz
 out=set()
 for phase in [a,math.pi-a]:
  for j in range(math.floor((spec.rotation_phase_rad-phase)/(2*math.pi))-1, math.ceil((k*(end_ns/1e9)+spec.rotation_phase_rad-phase)/(2*math.pi))+2):
   t=(phase+2*math.pi*j-spec.rotation_phase_rad)/k;ns=round(t*1e9)
   if 0<ns<end_ns:out.add(ns)
 return sorted(out)
def omega(stream,data):
 spec=legacy.motion_spec(json.loads(Path(stream['case']).read_text()));base=set(data['t2']['commits']);out={};zero=reversals(spec)
 for v,d in data.items():
  values=[]
  for ns,m in sorted(d['commits'].items()):
   truth=sample_at_ns(spec,ns)['omega_rad_s'];w=m['full']['state'][7];values.append({'exposure_ns':ns,'omega':w,'truth':truth,'signed_error':w-truth,'absolute_error':abs(w-truth),'in_baseline':ns in base})
  recovery=[]
  for i,t in enumerate(zero):
   end=zero[i+1]if i+1<len(zero)else 25000000000;sign=1 if sample_at_ns(spec,t+1000)['omega_rad_s']>0 else -1
   found=next((x['exposure_ns']for x in values if t<x['exposure_ns']<end and sign*x['omega']>0),None)
   recovery.append({'reversal_ns':t,'interval_end_ns':end,'new_sign':sign,'first_correct_ns':found,'delay_s':None if found is None else(found-t)/1e9,'right_censored':found is None,'wrong_sign_samples':sum(sign*x['omega']<=0 for x in values if t<x['exposure_ns']<end)})
  out[v]={'independent':legacy.stat([x['absolute_error']for x in values]),'baseline_opportunities':legacy.stat([x['absolute_error']for x in values if x['in_baseline']]),'signed_mean':statistics.mean(x['signed_error']for x in values)if values else None,'missing_baseline_exposures':sorted(base-set(d['commits'])),'by_true_sign':{str(sign):legacy.stat([x['absolute_error']for x in values if (1 if x['truth']>0 else -1 if x['truth']<0 else 0)==sign])for sign in [-1,0,1]},'recovery':recovery}
  dump(R/'results'/stream['name']/(v+'_OMEGA_ROWS.json'),values)
 return out

def lifecycle(events):
 """Authoritative accepted transitions, independently keyed by genre and instance."""
 seen={};initial=[];resets=[]
 for e in events:
  if e['event'] not in ('model_initialization','model_correction_commit') or not e.get('accepted') or e.get('speculative'):continue
  key=(e['genre'],e['instance_epoch']);basis=e['basis_epoch'];old=seen.get(key)
  if old is None:initial.append(e)
  elif basis!=old:resets.append(e)
  seen[key]=basis
 return initial,resets

def recovery_gate(base,candidate,allow=1e-9):
 identity=lambda xs:[(x['reversal_ns'],x['interval_end_ns'],x['new_sign'])for x in xs]
 if identity(base)!=identity(candidate):raise ValueError('Recovery interval identity mismatch')
 return all(x['delay_s'] is None or y['delay_s'] is not None and y['delay_s']<=x['delay_s']+allow for x,y in zip(base,candidate))

def control_summary(stream,data):
 out={};associations={}
 for v,path in legacy.runs(stream['name']).items():
  response=list(rows(path/'responses.jsonl'))
  if len(response)!=2501:raise ValueError('Missing control rows')
  finite=lambda x:len(x)==3 and all(type(a)in(int,float)and math.isfinite(a)for a in x)
  unsafe=[x['clock_time_ns']for x in response if x['should_shoot']and(not x['tracking']or not finite(x['direction'])or sum(a*a for a in x['direction'])==0)]
  marks={'tracking':[x['clock_time_ns']for x in response if x['tracking']],'finite_direction':[x['clock_time_ns']for x in response if finite(x['direction'])],'shoot':[x['clock_time_ns']for x in response if x['should_shoot']],'observed_now':[x['clock_time_ns']for x in response if x['completed_result_observed_now']],'completed':[x['clock_time_ns']for x in response if x['completed_result_event']]}
  counts=collections.Counter();wrapper={};assoc={};trial_resets=collections.Counter();lifecycle_events=[];selected=collections.Counter()
  for e in rows(path/'events.jsonl.gz'):
   event=e['event'];counts[event]+=1
   if event=='p4_wrapper_state':wrapper[e['control_ns']]=e
   if event=='p4_init_transaction':selected[e['frame_selected']]+=1
   if event=='transaction_decision':
    chosen=e['chosen'];t=e['trials'][chosen];assoc[(e['control_ns'],e['genre'])]={'chosen':chosen,'anchor':t['anchor'],'accepted_mask':t['accepted_mask']}
   if event=='model_correction_trial'and e.get('reason','').startswith('reinit_'):trial_resets[e['reason']]+=1
   if event in ('model_initialization','model_correction_commit'):lifecycle_events.append(e)
  all_inits,all_resets=lifecycle(lifecycle_events)
  if len(wrapper)!=2501 or set(wrapper)!={x['clock_time_ns']for x in response}:raise ValueError('Wrapper/control identity mismatch')
  marks['model_present']=[ns for ns,x in wrapper.items()if x['current_id']is not None]
  marks['full4_cache']=[ns for ns,x in wrapper.items()if len(x['current_aimpoints'])==4]
  out[v]={'controls':2501,'counts':{k:len(z)for k,z in marks.items()},'opportunity_ns':marks,'unsafe_control_ns':unsafe,'selected_committed_reinitializations':len(all_resets),'initial_instances':len(all_inits),'all_initializations':all_inits,'all_committed_resets':all_resets,'speculative_trial_reason_records':dict(trial_resets),'event_counts':dict(counts),'frame_selection':dict(selected)};associations[v]=assoc
 out['association_changes']=[{'control_ns':ns[0],'genre':ns[1],'t2':associations['t2'].get(ns),'candidate':associations['candidate'].get(ns)}for ns in sorted(set(associations['t2'])|set(associations['candidate']))if associations['t2'].get(ns)!=associations['candidate'].get(ns)]
 return out

def gates(summary,om,cs,proof):
 b,c='t2','candidate';g={};allow=1e-9
 g['source_reconstruction']=all(x['pass']and x['input_rows']>0 for x in proof['variants'].values())
 for group in ['exposure','fixed_t2_horizon']:
  s=summary[group];x=s[b]['set']['four_center_rms_m'];y=s[c]['set']['four_center_rms_m'];g[group+'_coverage']=s[c]['available']>=s[b]['available']and not set(s[c]['unavailable'])-set(s[b]['unavailable']);g[group+'_rmse']=bool(x['n']and y['n']and y['rmse']<=x['rmse']+allow)
 for domain in ['independent','baseline_opportunities']:
  x,y=om[b][domain],om[c][domain];g['omega_'+domain]=bool(x['n']and y['n']and y['rmse']<=x['rmse']+allow)
 g['omega_coverage']=not om[c]['missing_baseline_exposures'];g['recovery']=recovery_gate(om[b]['recovery'],om[c]['recovery'],allow)
 g['no_added_initial_instances']=cs[c]['initial_instances']<=cs[b]['initial_instances'];g['no_added_committed_resets']=cs[c]['selected_committed_reinitializations']<=cs[b]['selected_committed_reinitializations'];g['no_new_unsafe_command']=not set(cs[c]['unsafe_control_ns'])-set(cs[b]['unsafe_control_ns'])
 for k in ['tracking','finite_direction','model_present','full4_cache']:
  g[k+'_coverage']=not set(cs[b]['opportunity_ns'][k])-set(cs[c]['opportunity_ns'][k])
 return {'all_pass':all(g.values()),'gates':g,'failed':[k for k,v in g.items()if not v]}

def main():
 check();p=R/'EVALUATION_RESULT.json'
 if p.exists()or(R/'results').exists():raise SystemExit('Evaluation output already exists')
 streams=json.loads((R/'EVALUATION_INPUTS.json').read_text())['streams'];out=[]
 for s in streams:
  result=json.loads((R/'runs'/s['name']/'RC/RESULT.json').read_text())
  if result['status']!='COMPLETE_RC_NUMERIC_NO_PERFORMANCE_CLAIM':raise RuntimeError('RC incomplete')
  data,origins=legacy.load_stream(s);proof=legacy.reconstruct(s,data)
  if not all(x['pass']and x['input_rows']>0 for x in proof['variants'].values()):raise RuntimeError('Source reconstruction incomplete')
  summary=legacy.evaluate_stream(s,data,origins);om=omega(s,data);cs=control_summary(s,data);gate=gates(summary,om,cs,proof);r={'stream':s['name'],'reconstruction':proof,'geometry':summary,'omega':om,'controls':cs,'decision':gate};dump(R/'results'/s['name']/'FULL_GATE.json',r);out.append(r);print(s['name'],gate,flush=True)
 check();dump(R/'SAVED_LOGICAL_FILES.json',logical);dump(p,{'status':'PASS_OLD_DATA_GATE'if all(x['decision']['all_pass']for x in out)else'REJECT_OLD_DATA_GATE','streams':out,'scope':'Previously seen11streams full-tracker numerical inputs only. No NN/image-chain/hits/hardware/holdout qualification.'})
if __name__=='__main__':main()
