from pathlib import Path
import json,hashlib,math
import numpy as np
R=Path(__file__).resolve().parent;d=json.loads((R/'INPUT.json').read_text());r=json.loads((R/'RESULT.json').read_text());checks=0

def check(x):
 global checks
 checks+=1
 if not x:raise AssertionError(checks)
p=np.array(d['prior_covariance']).reshape(11,11);L=np.linalg.cholesky((p+p.T)/2);x0=np.array(d['prior_state']);obs=np.array([x['upper']+x['lower']for x in d['measurements']]).reshape(-1)
check(hashlib.sha256((R/'INPUT.json').read_bytes()).hexdigest()==r['input_sha256']);check(hashlib.sha256((R/'analyze.py').read_bytes()).hexdigest()==r['source_sha256']);check(abs(r['single_EKF_start_theta_delta_rad_no_rewrap'])<math.pi)
for name,run in r['runs'].items():
 check(len(run['iterations'])<=13);last=float('inf')
 for i,z in enumerate(run['iterations']):
  x=np.array(z['state']);u=np.linalg.solve(L,x-x0);prior=float(u@u);e=(obs-np.array(z['prediction_float64_px']))/math.sqrt(d['R']);fit=float(e@e);ef=(obs-np.array(z['prediction_float32_px']))/math.sqrt(d['R']);fitf=float(ef@ef)
  check(abs(prior-z['prior_cost'])<1e-9);check(abs(fit-z['fit_cost'])<1e-9);check(abs(fitf-z['original_float32_fit_cost'])<1e-9);check(abs(prior+fit-z['total_cost'])<1e-9);check(z['total_cost']<last);last=z['total_cost'];check(z['original_state_bounds_valid']and z['positive_depth']);check(z['full_visible_under70']==(z['facing_deg']<70))
 check(run['full_visible_accepted_iterates']==[]);check(run['final']['facing_deg']>70)
check(not r['any_full_visible_consistent_decreasing_solution'])
print('PASS',checks,'saved-result arithmetic checks; not a new optimizer or performance run')
