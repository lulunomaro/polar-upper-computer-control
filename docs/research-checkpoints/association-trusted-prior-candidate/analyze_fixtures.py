"""Compare existing deterministic input fixtures; generated truth is scoring-only."""
from pathlib import Path
import json,math,collections,hashlib
import numpy as np
r=Path(__file__).resolve().parent;old=r.parent/'association-shadow-audit'
def load(p):
 rows=[];trans={};meta=None;inputs=[]
 for line in p.open():
  if line.startswith('{'):
   e=json.loads(line)
   if e['event']=='math_input':meta=e;inputs.append(e)
   if e['event']=='transaction_decision':trans[(meta['scenario'],meta['speed'],meta['frame'])]=e
  elif line and line[0].isdigit() and ',' in line:rows.append(list(map(float,line.split(','))))
 return np.array(rows),trans,inputs
def stats(a):
 a=np.asarray(a,dtype=float)
 return {'n':len(a),'mean':float(a.mean()),'median':float(np.median(a)),'p95':float(np.quantile(a,.95)),'max':float(a.max())} if len(a) else {'n':0}
def metric(a):
 t=a[:,2]/36.;speed=a[:,1];omega=np.where(t<=5,speed,-speed);phase=np.where(t<=5,speed*t,speed*(10-t));theta=a[:,9]
 return {'omega_abs_error_rad_s':stats(abs(a[:,10]-omega)),'center_euclidean_error_m':stats(np.linalg.norm(a[:,3:6]-np.stack([t*0+2.5,.6*np.sin(3*t),t*0-.35],axis=1),axis=1)),
 'center_x_abs_error_m':stats(abs(a[:,3]-2.5)),'xy_velocity_error_m_s':stats(np.linalg.norm(a[:,6:8]-np.stack([t*0,1.8*np.cos(3*t)],axis=1),axis=1)),
 'phase_abs_residual_mod_quarter_turn_rad':stats(abs((theta-phase+math.pi/4)%(math.pi/2)-math.pi/4)),'ready_frames':int(a[:,-1].sum()),'frames':len(a)}
b,_,bi=load(old/'motion_trace.jsonl');i,it,ii=load(r/'motion_isolation_trace.jsonl');c,ct,ci=load(r/'motion_candidate_trace.jsonl')
assert b.shape==i.shape==c.shape==(6498,15);assert np.array_equal(b,i);assert bi==ii==ci
cases=[];focus=[]
for scenario in range(6):
 for speed in [0.,4*math.pi,-4*math.pi]:
  ix=(b[:,0]==scenario)&(b[:,1]==speed);assert ix.sum()==361
  bb=b[ix];cc=c[ix];chosen=[e for (s,v,f),e in ct.items() if s==scenario and v==speed and e['chosen']]
  comparison={}
  for window,start,end in [('all',0,360),('mature',10,360),('before_reversal_mature',10,180),('reversal_first_second',181,216),('original_steady_window',270,360)]:
   mask=(bb[:,2]>=start)&(bb[:,2]<=end);comparison[window]={'baseline':metric(bb[mask]),'candidate':metric(cc[mask])}
  cases.append({'scenario':scenario,'speed':speed,'pixel_noise_sigma':(0,1.5,6)[scenario%3],'distortion':'actual' if scenario<3 else 'zero','substitutions':len(chosen),'selected_frames':[f for (s,v,f),e in ct.items() if s==scenario and v==speed and e['chosen']],'in_correct_reinitializations':sum(not e['trials'][e['chosen']]['regular'] for (s,v,f),e in ct.items() if s==scenario and v==speed),'exact_state_rows':int(np.sum(np.all(bb==cc,axis=1))),'comparison':comparison})
  if speed==-4*math.pi:
   for frame in [185]:
    for variant,ts in [('isolation',it),('candidate',ct)]:
     e=ts[(scenario,speed,frame)];focus.append({'scenario':scenario,'speed':speed,'frame':frame,'variant':variant,'chosen':e['chosen'],'suggested':e['suggested'],'prior_state':e['prior_state'],'trials':[{k:t[k] for k in ['anchor','regular','count','ready','fit','motion','state','accepted_mask']} for t in e['trials']]})
others={}
for name in ['recorded','lifecycle']:
 variants={}
 for variant in ['baseline','isolation','candidate']:
  p=old/f'{name}_stdout.log' if variant=='baseline' else r/f'{name}_{variant}_stdout.log';tr=old/f'{name}_trace.jsonl' if variant=='baseline' else r/f'{name}_{variant}_trace.jsonl'
  es=[json.loads(l) for l in tr.open() if l.startswith('{')];tx=[e for e in es if e['event']=='transaction_decision']
  variants[variant]={'stdout':p.read_text(),'transactions':len(tx),'substitutions':sum(e['chosen']>0 for e in tx),'sha256':hashlib.sha256(tr.read_bytes()).hexdigest()}
 others[name]=variants
out={'status':'FIXED_FIXTURE_BEHAVIOR_COMPARISON','frames':len(b),'corrections':len(ct),'initializations':18,'baseline_isolation_exact_csv_rows':len(b),'generated_input_metadata_exact':len(bi),'candidate_changed_csv_rows':int(np.sum(np.any(b!=c,axis=1))),'cases':cases,'prior_raw_false_positive_frame185':focus,'other_fixtures':others,'stdout':{v:(old/'motion_stdout.log' if v=='baseline' else r/f'motion_{v}_stdout.log').read_text() for v in ['baseline','isolation','candidate']},'limits':['18 synthetic scenarios combine camera rotation, 1.8 m/s peak lateral translation, 0/+4pi/-4pi reversal, 0/1.5/6px noise, actual/zero distortion. They are not hardware noise calibration.','Phase modulo quarter-turn is a symmetry-relative residual and does not certify physical plate identity.','Existing fixture accuracy checks at frames270-360 are diagnostic and baseline already fails many; comparison preserves all failures rather than labeling exit0 as accuracy pass.','Recorded fixture includes partial stray-lightbar rejection and lifecycle covers empty observations and reacquisition; persistent external occluder is not exercised by these native fixtures.']}
(r/'FIXTURE_COMPARISON.json').write_text(json.dumps(out,indent=2)+'\n')
for x in cases:
 p=x['comparison']['mature'];print(x['scenario'],x['speed'],'subs',x['substitutions'],'same rows',x['exact_state_rows'],'omega',p['baseline']['omega_abs_error_rad_s']['mean'],p['candidate']['omega_abs_error_rad_s']['mean'],'center',p['baseline']['center_euclidean_error_m']['mean'],p['candidate']['center_euclidean_error_m']['mean'],'ready',p['baseline']['ready_frames'],p['candidate']['ready_frames'])
print(out['stdout']['candidate']);print(json.dumps(others,indent=2))
