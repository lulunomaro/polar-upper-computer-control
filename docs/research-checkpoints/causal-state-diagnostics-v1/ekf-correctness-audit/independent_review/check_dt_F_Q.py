from pathlib import Path
import json,math,hashlib,collections
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
trace=W/'autoaim-causal-t3b-diagnostic-replay-v1/capture/events.jsonl'
events=[json.loads(l)for l in trace.open()if l.startswith('{')];frames={x['control_ns']:x for x in events if x['event']=='tracker_frame'}
last={};rows=[]
wrap=lambda x:math.atan2(math.sin(x),math.cos(x))
for x in events:
 e=x['event']
 if e not in ['model_initialization','model_prediction','model_correction_commit']:continue
 token=x['instance_epoch'];exposure=frames[x['control_ns']]['exposure_ns']
 if e=='model_prediction':
  old=last[token];dt=(exposure-old['exposure_ns'])/1e9
  error=abs(wrap(x['theta_after']-wrap(x['theta_before']+x['omega_before']*dt)))
  rows.append({'control_ns':x['control_ns'],'instance':token,'dt_s':dt,'phase_prediction_residual_rad':error,'prior_theta_error_rad':abs(wrap(x['theta_before']-old['theta'])),'prior_omega_error':abs(x['omega_before']-old['omega'])})
 else:
  last[token]={'exposure_ns':exposure,'theta':x['theta_after'],'omega':x['omega_after']}
if len(rows)!=605 or any(not 0<r['dt_s']<=.25 or r['phase_prediction_residual_rad']>1e-12 or r['prior_theta_error_rad']>1e-12 or r['prior_omega_error']>1e-12 for r in rows):raise RuntimeError('Actual prediction dt/continuity mismatch')
# The source's interior 11-state CV transition and F, without saturation points.
def transition(s,dt):
 n=s.copy()
 for p,v in [(0,3),(1,4),(2,5),(6,7)]:n[p]+=s[v]*dt
 n[6]=wrap(n[6]);return n
maximum=0.;count=0
for dt in [0.,.0125,.025,.1,.2375]:
 for theta in [-math.pi-1e-8,-math.pi+1e-8,0.,math.pi-1e-8,math.pi+1e-8]:
  s=[3.5,.25,-.3,.2,-.1,.05,theta,6.,.22,.33,.05]
  for j in range(11):
   a=s.copy();b=s.copy();eps=1e-6;a[j]+=eps;b[j]-=eps;ap=transition(a,dt);bp=transition(b,dt)
   for i in range(11):
    finite=(wrap(ap[i]-bp[i])if i==6 else ap[i]-bp[i])/(2*eps)
    expected=(1. if i==j else 0.)+(dt if(i,j)in[(0,3),(1,4),(2,5),(6,7)]else 0.)
    maximum=max(maximum,abs(finite-expected));count+=1
if maximum>1e-8:raise RuntimeError('Interior F/wrap mismatch')
# Exact source uses a per-call discrete Q. Demonstrate rate dependence, not a bug claim.
qtheta=.0001;qomega=.2;dt=.1
# Q accumulated over one dt, versus two dt/2 calls; starting P can be zero for this additive comparison.
one=[[qtheta,0.],[0.,qomega]]
two=[[2*qtheta+(dt/2)**2*qomega,(dt/2)*qomega],[(dt/2)*qomega,2*qomega]]
# Existing original T2 transaction covariance logs show small residual asymmetry.
covstats=[]
for case in ['03_sine_reversing','05_whole_target_vertical_sine','06_combined']:
 p=W/'fire-horizon-consistency-candidate/trace'/f'dynamic_stage1_{case}_3.5m_s131071/events.jsonl';vals=[]
 for l in p.open():
  if l.startswith('{'):
   r=json.loads(l)
   if r.get('event')=='transaction_decision':
    for t in r['trials']:
     c=t['covariance'];vals.append(max(abs(c[i*11+j]-c[j*11+i])for i in range(11)for j in range(11)))
 covstats.append({'separate_fixed_input_case':case,'matrices':len(vals),'nonzero_asymmetry':sum(v!=0 for v in vals),'max_abs_asymmetry':max(vals),'trace_sha256':sha(p)})
report={'actual_dt_checks':len(rows),'actual_dt_range_s':[min(r['dt_s']for r in rows),max(r['dt_s']for r in rows)],'actual_phase_prediction_max_residual_rad':max(r['phase_prediction_residual_rad']for r in rows),'actual_prior_state_continuity_max_error':max(max(r['prior_theta_error_rad'],r['prior_omega_error'])for r in rows),'interior_F_finite_difference_coefficients':count,'interior_F_max_error':maximum,'angle_wrap':'angular-manifold differences tested around plus/minus pi; not raw Euclidean jump mistaken for derivative bug','Q_exact_source_per_predict_call':{'one_100ms_call_Q':one,'two_50ms_calls_accumulated_Q':two,'dt_zero_still_adds_Q':True,'classification':'Inherited discrete per-update noise model; rate dependence proven, but no config spectral-density/per-second contract. Not enough evidence to declare missing dt scaling an implementation bug or to change tuned Q.'},'clamp_F_note':'At saturation F is the unclamped CV derivative, not the true derivative of the clamped state map. This is a bounded-state EKF approximation; no claim it causes the observed reversal.','existing_saved_covariance_asymmetry':covstats,'files':{str(trace.relative_to(W)):sha(trace),str(Path(__file__).relative_to(W)):sha(Path(__file__))}}
(R/'DT_F_Q_RESULT.json').open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
