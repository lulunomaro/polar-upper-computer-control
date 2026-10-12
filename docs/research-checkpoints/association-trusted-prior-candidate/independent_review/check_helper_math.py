from pathlib import Path
import numpy as np, subprocess, json, hashlib, math
r=Path(__file__).resolve().parent; root=r.parent; rng=np.random.default_rng(190019)
cases=[]; expected=[]; names=[]
for k in range(200):
    B=rng.normal(size=(11,11)); P=B@B.T+np.eye(11)*10**rng.uniform(-3,1)
    a=rng.normal(size=11); b=a+rng.normal(size=11);a[6]=rng.uniform(-math.pi,math.pi);b[6]=rng.uniform(-math.pi,math.pi)
    d=b-a;d[6]=math.atan2(math.sin(d[6]),math.cos(d[6]))
    cases.append((a,b,P));expected.append(float(d@np.linalg.solve(P,d)));names.append('full_correlated_%d'%k)
for scale in [1e-150,1e-50,1e-10,1e10,1e50,1e150]:
    a,b,P=cases[0];cases.append((a,b,P*scale));expected.append(expected[0]/scale);names.append('global_scale_%g'%scale)
for label,P in [('zero',np.zeros((11,11))),('negative',-np.eye(11)),('ill_conditioned',np.diag([1e-20]+[1.]*10)),('asymmetric',np.eye(11)+np.triu(np.ones((11,11)),1))]:
    cases.append((np.zeros(11),np.ones(11),P));expected.append(None);names.append(label)
P=np.eye(11)*1e-20;P[0,1]=1e-16;P[1,0]=-1e-16
cases.append((np.zeros(11),np.ones(11),P));expected.append(None);names.append('tiny_relative_asymmetry')
text=str(len(cases))+'\n'+'\n'.join(' '.join(format(float(v),'.17g') for x in c for v in x.ravel()) for c in cases)+'\n'
p=subprocess.run([str(r/'helper_probe')],input=text,text=True,capture_output=True,check=True);actual=[None if x=='null' else float(x) for x in p.stdout.splitlines()]
assert len(actual)==len(cases)
errors=[abs(a-b)/max(1e-300,abs(b)) for a,b in zip(actual,expected) if b is not None]
assert max(errors)<1e-10,max(errors)
for name,a,b in zip(names,actual,expected):
    if b is None:assert a is None,(name,a)
result={'status':'PASS','random_seed':190019,'full_correlated_P_cases':200,'scale_equivariance_cases':6,'invalid_covariance_cases':5,'maximum_relative_cost_error':max(errors),'helper_sha256':hashlib.sha256((root/'source/module/tracker/association_transaction.hpp').read_bytes()).hexdigest(),'method':'C++ LLT quadratic cost compared independently against numpy.linalg.solve of complete correlated prior covariance, shortest wrapped angular difference; no diagonal approximation or inverse.'}
(r/'HELPER_MATH_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
