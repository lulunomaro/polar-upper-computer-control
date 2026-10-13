from pathlib import Path
import json,math,hashlib
import numpy as np
import cv2
R=Path(__file__).resolve().parent;data=json.loads((R/'MECHANISM_234.json').read_text());tr=data['transaction']
def quat(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1.]])
def ry(a):return np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
qcam=quat(tr['camera_q']);pcam=np.array(tr['camera_p']);K=np.array(tr['K']).reshape(3,3);D=np.array(tr['D'])
def geometry(x):
 c=np.array(x[:3]);q=rz(x[6]);centers=[c+x[8]*q[:,0],c+x[9]*q[:,1]+[0,0,x[10]],c-x[8]*q[:,0],c-x[9]*q[:,1]+[0,0,x[10]]];bars=[];yaws=[]
 for center,d in zip(centers,[math.pi,-math.pi/2,0,math.pi/2]):
  rot=rz(d)@q@ry(math.pi/12);face=-rot[:,0];view=(pcam-center)/np.linalg.norm(pcam-center);yaws.append(math.degrees(math.acos(np.clip(face@view,-1,1))))
  for sign in[1,-1]:
   pts=[]
   for z in[1,-1]:
    p=center+sign*.135/2*rot[:,1]+z*.056/2*rot[:,2];v=qcam.T@(p-pcam);pts.append([-v[1],-v[2],v[0]])
   bars.append(cv2.projectPoints(np.array(pts,dtype=np.float32),np.zeros(3),np.zeros(3),K,D)[0].reshape(-1).astype(float))
 return bars,yaws
prior=np.array(tr['prior_state']);P=np.array(tr['prior_covariance']).reshape(11,11);Ps=(P+P.T)/2;L=np.linalg.cholesky(Ps);out=[]
for trial in tr['trials']:
 bars,yaws=geometry(trial['state']);res=[]
 for b in trial['bars']:
  if not b['accepted']:continue
  obs=np.array(b['upper']+b['lower']);r=obs-bars[b['id']];res.append({'model_lightbar':b['id'],'observed_px':obs.tolist(),'final_prediction_px':bars[b['id']].tolist(),'residual_px':r.tolist(),'residual_squared_over_R':float(r@r/tr['R'])})
 d=np.array(trial['state'])-prior;d[6]=math.atan2(math.sin(d[6]),math.cos(d[6]));v=np.linalg.solve(L,d);motion=float(v@v);anchor=trial['anchor'];pp=np.array(trial['covariance']).reshape(11,11);eig=np.linalg.eigvalsh((pp+pp.T)/2);tol=11*np.finfo(float).eps;covvalid=np.isfinite(pp).all()and np.max(abs(pp-pp.T))<=tol*np.max(abs(pp))and eig[0]>tol*eig[-1]
 out.append({'anchor':anchor,'regular':trial['regular'],'raw_fit_descriptive_only':sum(r['residual_squared_over_R']for r in res)if res else None,'raw_motion_descriptive_only':motion,'posterior_covariance_valid':bool(covvalid),'consistent':trial['consistent'],'logged_visible_pair':trial['visible'][anchor*2:anchor*2+2],'reconstructed_facing_deg':yaws[anchor],'full_visibility_under70':yaws[anchor]<70,'all_posterior_board_facing_deg':yaws,'residuals':res,'omega_rad_s':trial['state'][7],'registered_scores':{'fit':trial['fit'],'motion':trial['motion']}})
original=out[0];assert abs(original['raw_fit_descriptive_only']-tr['trials'][0]['fit'])<1e-9
neighbor=next(x for x in out if x['anchor']==3)
assert neighbor['consistent']and not neighbor['full_visibility_under70']and neighbor['logged_visible_pair']==[False,True]
x={'status':'REJECTED_AS_REGISTERED_NO_PERFORMANCE_QUALIFICATION','control_ns':2340000000,'native_input':'Only recorded 2D armor measurements, camera calibration/own pose, original predicted model prior; no ground truth used anywhere in this explanatory script.','reason':'Actual neighbor3 posterior is partial-facing, not full-visible, so cannot qualify. The registered geometric check cannot be relaxed after seeing this failure.','trials':out,'raw_cost_note':'Scores for excluded trials recomputed descriptively only; never supplied to actor or used for new selection. Complete11D prior LLT quadratic, theta wrap2pi, unchanged R40.','posterior_angles_are_model_hypotheses_not_physical_label_proof':True}
(R/'FAILURE_EXPLANATION.json').open('x').write(json.dumps(x,indent=2)+'\n');print(json.dumps({k:v for k,v in x.items()if k!='trials'},indent=2));print(json.dumps([{k:v for k,v in z.items()if k!='residuals'}for z in out],indent=2))
