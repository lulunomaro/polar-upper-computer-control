import math,json,hashlib
from pathlib import Path
h=.025;qa=(1e-4-.2*h*h/3)/h;qw=.2/h
assert qa>=0 and qw>=0
def Q(t):return [[qa*t+qw*t**3/3,qw*t*t/2],[qw*t*t/2,qw*t]]
rows=[]
for t in [0.,1e-9,.001,.0125,.025,1/36,.05,.1,.1875,1.]:
 q=Q(t);d=q[0][0]*q[1][1]-q[0][1]**2;assert all(math.isfinite(x)for row in q for x in row);assert q[0][0]>=0 and q[1][1]>=0 and d>=-1e-14;rows.append({'dt':t,'Q':q,'determinant':d})
assert Q(0)==[[0,0],[0,0]];assert abs(Q(h)[0][0]-1e-4)<1e-18 and Q(h)[1][1]==.2
errors=[]
for a,b in[(.0125,.0125),(.025,.05),(.001,.1875)]:
 q=Q(a);r=Q(b);composed=[[q[0][0]+2*b*q[0][1]+b*b*q[1][1]+r[0][0],q[0][1]+b*q[1][1]+r[0][1]],[q[0][1]+b*q[1][1]+r[1][0],q[1][1]+r[1][1]]];z=Q(a+b);err=max(abs(composed[i][j]-z[i][j])for i in range(2)for j in range(2));assert err<1e-14;errors.append(err)
r=Path('autoaim-angular-continuous-q-candidate-v1');seal=json.loads((r/'PREREGISTRATION_SEAL.json').read_text())
for p,s in seal['files'].items():assert hashlib.sha256((r/p).read_bytes()).hexdigest()==s
out={'status':'MATH_AND_UNIT_CONTRACT_PASS_PENDING_PHASE_EVALUATOR_CONTRACT','q_theta_rad2_per_s':qa,'q_omega_rad2_per_s3':qw,'reference_period_s':h,'reference_is_new_engineering_assumption':True,'old_diagonal_preserved_at_reference':True,'new_reference_cross_rad2_per_s':Q(h)[0][1],'properties':rows,'composition_max_error':max(errors),'scope':'Angular2x2 only; other9 Q entries remain discrete; invaliddt outside prototypecallercontract; not calibratednoise'}
Path('autoaim-angular-q-independent-review-v1/MATH_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items()if k!='properties'},indent=2))
