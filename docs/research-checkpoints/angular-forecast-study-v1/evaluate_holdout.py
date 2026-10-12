from pathlib import Path
import json,hashlib,math,random,time,collections
from causal_phase import CausalPhase
R=Path(__file__).resolve().parent
PROTOCOL={'seeds':[196613,262147],'mechanisms':['constant_zero','constant_positive','constant_negative','linear_ramp','smooth_cubic','triangle','abrupt_reversal','sine'],'noise_pairs':[[0,0],[.005,.2],[.02,.8]],'rate_lag_s':[0,.08],'horizons_s':[.1,.2],'duration_s':6,'observation_hz':36,'control_hz':100,'jitter_s':.001,'fixed_gap_s':[2,2.19],'drop_probability':.05,'accuracy_sampling':'One row per actually accepted new model timestamp, no duplicated control weighting','timing':'All100Hz queries, offline Python wall time; not native/hardware real-time assurance'}
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def truth(kind,t,phase):
 if kind=='constant_zero':return phase,0.
 if kind=='constant_positive':return phase+2*math.pi*t,2*math.pi
 if kind=='constant_negative':return phase-2*math.pi*t,-2*math.pi
 if kind=='linear_ramp':return phase-4*t+2*t*t/3,-4+4*t/3
 if kind=='smooth_cubic':return phase-6*t+12*(t**3/36-t**4/432),-6+12*(3*(t/6)**2-2*(t/6)**3)
 if kind=='triangle':
  u=t%3
  if u<=1.5:return phase-6*u+4*u*u,-6+8*u
  v=u-1.5;return phase+6*v-4*v*v,6-8*v
 if kind=='abrupt_reversal':return (phase+6*t,6) if t<3 else (phase+18-6*(t-3),-6)
 if kind=='sine':
  k=2*math.pi/3.7;return phase+6/k*(math.cos(phase)-math.cos(k*t+phase)),6*math.sin(k*t+phase)
 raise ValueError(kind)
def metrics(xs):
 s=sorted(abs(x) for x in xs);return {'n':len(s),'rmse_rad':math.sqrt(sum(x*x for x in xs)/len(xs)),'p95_abs_rad':s[math.ceil(.95*len(s))-1],'max_abs_rad':s[-1]}
def stream(kind,seed,phase_noise,rate_noise,lag):
 rng=random.Random(seed);phase=rng.uniform(-math.pi,math.pi);out=[];rate=None;prev=0.
 for i in range(217):
  t=0. if i==0 else i/36+rng.uniform(-.001,.001)
  if t>6:continue
  if 2<=t<=2.19 or (i>0 and rng.random()<.05):continue
  theta,omega=truth(kind,t,phase)
  rate=omega if rate is None or lag==0 else rate+(1-math.exp(-(t-prev)/lag))*(omega-rate)
  out.append((round(t*1e9),math.remainder(theta+rng.gauss(0,phase_noise),2*math.pi),rate+rng.gauss(0,rate_noise)));prev=t
 return phase,out

def evaluate():
 seal=json.loads((R/'PREEVALUATION_SEAL.json').read_text())
 for name,h in seal['files'].items():assert sha(R/name)==h,name
 rows=[];transients=[];timings=[];identities=[]
 for seed in PROTOCOL['seeds']:
  for kind in PROTOCOL['mechanisms']:
   for pn,rn in PROTOCOL['noise_pairs']:
    for lag in PROTOCOL['rate_lag_s']:
     phase,observations=stream(kind,seed,pn,rn,lag);input_hash=hashlib.sha256(json.dumps(observations,separators=(',',':')).encode()).hexdigest();identities.append({'seed':seed,'mechanism':kind,'noise':[pn,rn],'lag':lag,'sha256':input_hash})
     for h in PROTOCOL['horizons_s']:
      p=CausalPhase();index=0;errors=[];original=[];choices=collections.Counter();events=collections.Counter();records=[]
      for tick in range(601):
       control_ns=tick*10_000_000;new=False
       while index<len(observations) and observations[index][0]<=control_ns:
        n,a,v=observations[index];p.push(n,a,v,generation=0,basis=0,topology=0);events[p.last_event]+=1;index+=1;new=True
       start=time.perf_counter_ns();out=p.forecast(h);timings.append(time.perf_counter_ns()-start)
       assert out['fits']<=5 and len(p.samples)<=32 and len(p.pending)<=32 and len(p.completed)<=32
       if not new:continue
       n,a,v=observations[index-1];actual=truth(kind,n/1e9+h,phase)[0];err=math.remainder(out['phase']-actual,2*math.pi);old=math.remainder(a+v*h-actual,2*math.pi);errors.append(err);original.append(old);choices[out['choice']]+=1
       if kind in ['abrupt_reversal','triangle'] and 2.7<=n/1e9<=3.5:records.append({'model_ns':n,'choice':out['choice'],'candidate_error_rad':err,'cv_error_rad':old,'input_rate':v,'fit_rate':out.get('fit_rate'),'truth_rate_at_model_time':truth(kind,n/1e9,phase)[1]})
      row={'seed':seed,'mechanism':kind,'phase_noise_sd_rad':pn,'rate_noise_sd_rad_s':rn,'rate_lag_s':lag,'horizon_s':h,'candidate':metrics(errors),'cv':metrics(original),'choices':dict(choices),'input_events':dict(events),'stream_sha256':input_hash};rows.append(row)
      if records:transients.append({k:row[k] for k in ['seed','mechanism','phase_noise_sd_rad','rate_lag_s','horizon_s']}|{'records':records})
 constants=[x for x in rows if x['mechanism'].startswith('constant') and x['phase_noise_sd_rad']>0];steps=[x for x in rows if x['mechanism']=='abrupt_reversal'];badconst=[x for x in constants if x['candidate']['rmse_rad']>x['cv']['rmse_rad']+1e-12];badstep=[x for x in steps if x['candidate']['rmse_rad']>x['cv']['rmse_rad']+1e-12]
 ts=sorted(timings);summary={'status':'UNSUPPORTED_FULL_SCOPE' if badconst or badstep else 'MECHANICAL_AND_HOLDOUT_SCOPE_ONLY_NOT_ONLINE_QUALIFIED','cells':len(rows),'noisy_constant_regressions':len(badconst),'noisy_constant_cells':len(constants),'abrupt_reversal_regressions':len(badstep),'abrupt_reversal_cells':len(steps),'all_rmse_improved_cells':sum(x['candidate']['rmse_rad']<x['cv']['rmse_rad']-1e-12 for x in rows),'all_rmse_worsened_cells':sum(x['candidate']['rmse_rad']>x['cv']['rmse_rad']+1e-12 for x in rows),'python_query_latency_us':{'n':len(ts),'median':ts[len(ts)//2]/1000,'p95':ts[math.ceil(.95*len(ts))-1]/1000,'max':ts[-1]/1000},'limits':['Synthetic estimates, not actual closed-loop camera/filter inputs.','No online lifecycle/basis metadata exists yet; explicit fixture tokens cannot qualify integration.','Past prediction comparison is empirical and correlated, not calibrated confidence.','These holdout seeds are consumed by this run and must not be reused as unseen data in later tuning.']}
 for name,obj in [('HOLDOUT_RESULTS.json',{'protocol':PROTOCOL,'summary':summary,'rows':rows,'input_identities':identities}),('REVERSAL_TRANSIENTS.json',transients)]:
  with (R/name).open('x') as f:json.dump(obj,f,indent=2);f.write('\n')
 print(json.dumps(summary,indent=2))
if __name__=='__main__':evaluate()
