from pathlib import Path
import json, hashlib, math
import numpy as np
import cv2
W=Path(__file__).resolve().parent.parent; R=W/'autoaim-single-frame-nonlinear-analysis-v1'; O=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
f=json.load(open(R/'SOURCE_FREEZE.json'))
for n,h in f['files'].items():assert sha(R/n)==h,n
d=json.load(open(R/'INPUT.json')); out=json.load(open(R/'RESULT.json')); x0=np.array(d['prior_state']); P=np.array(d['prior_covariance']).reshape(11,11); L=np.linalg.cholesky((P+P.T)/2)
w,x,y,z=d['camera_q']; C=np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],[2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
K=np.array(d['K']).reshape(3,3); D=np.array(d['D']); cp=np.array(d['camera_p']); obs=np.array([a['upper']+a['lower'] for a in d['measurements']]).reshape(-1)
checks=0; maxerr=0; summaries={}
for name,r in out['runs'].items():
 prev=float('inf')
 for i,q in enumerate(r['iterations']):
  s=np.array(q['state']); t=s[6]+math.pi/2; c=math.cos(t); v=math.sin(t); ct=math.cos(math.pi/12); st=math.sin(math.pi/12)
  rotation=np.array([[c*ct,-v,c*st],[v*ct,c,v*st],[-st,0,ct]])
  center=s[:3]+np.array([s[9]*math.sin(s[6]),-s[9]*math.cos(s[6]),s[10]])
  optical=[]
  for a,b in [(1,1),(1,-1),(-1,1),(-1,-1)]:
   p=center+a*.0675*rotation[:,1]+b*.028*rotation[:,2]; cam=C.T@(p-cp); optical.append([-cam[1],-cam[2],cam[0]])
  optical=np.array(optical); assert np.min(optical[:,2])>0
  # Independent world-to-camera construction, same pinned OpenCV Brown projection.
  pred=cv2.projectPoints(optical,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1)
  pred32=cv2.projectPoints(optical.astype(np.float32),np.zeros(3),np.zeros(3),K,D)[0].reshape(-1)
  err=max(abs(pred-np.array(q['prediction_float64_px'])));maxerr=max(maxerr,float(err));assert err<1e-9
  assert max(abs(pred32-np.array(q['prediction_float32_px'])))==0
  delta=s-x0; prior=float(delta@np.linalg.solve((P+P.T)/2,delta)); fit=float(sum((obs-pred)**2)/d['R'])
  assert abs(prior-q['prior_cost'])<1e-9 and abs(fit-q['fit_cost'])<1e-9
  total=prior+fit; assert abs(total-q['total_cost'])<1e-9 and q['total_cost']<prev;prev=q['total_cost']
  facing=math.degrees(math.acos(np.clip((-rotation[:,0])@((cp-center)/np.linalg.norm(cp-center)),-1,1)))
  assert abs(facing-q['facing_deg'])<1e-10 and facing>=70
  assert all(abs(s[k])<=b for k,b in [(0,15),(1,15),(2,2),(3,10),(4,10),(5,1),(7,8*math.pi),(10,.2)])
  assert .1<=s[8]<=.4 and .1<=s[9]<=.4 and abs(s[6]-x0[6])<math.pi
  if i:assert q['accepted_alpha'] in [2.**-n for n in range(8)]
  checks+=1
 assert len(r['iterations'])<=13 and r['stop']=='no_valid_strictly_decreasing_step'
 summaries[name]={'accepted_steps':len(r['iterations'])-1,'final_cost':r['final']['total_cost'],'final_facing_deg':r['final']['facing_deg']}
assert np.max(abs(np.array(out['runs']['prior']['start']['state'])-x0))<1e-12
assert np.max(abs(np.array(out['runs']['single_EKF']['start']['state'])-np.array(d['single_EKF_state'])))<1e-12
assert not out['any_full_visible_consistent_decreasing_solution']
result={'status':'PASS_BOUNDED_NEGATIVE_RESULT','frozen_files':len(f['files']),'saved_iterates_independently_recomputed':checks,'max_projection_delta_px':maxerr,'runs':summaries,'new_optimizer_runs':0,'limits':['Two fixed starts in one frame; not proof no other solution exists.','Fixed prior/P and single measurement objective; no covariance/control candidate.','Old 70-degree gate remained binding for this registered experiment; later semantic critique does not reclassify it.']}
(O/'RESULT_REVIEW.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
