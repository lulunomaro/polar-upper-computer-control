from pathlib import Path
import json,math,hashlib
import numpy as np
import cv2
R=Path(__file__).resolve().parent;d=json.loads((R/'INPUT.json').read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
for p,h in json.loads((R/'PREREGISTRATION_SEAL.json').read_text())['files'].items():assert sha(p)==h,p
x0=np.array(d['prior_state']);P=np.array(d['prior_covariance']).reshape(11,11);L=np.linalg.cholesky((P+P.T)/2);K=np.array(d['K']).reshape(3,3);D=np.array(d['D']);cp=np.array(d['camera_p']);w,x,y,z=d['camera_q'];cq=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
obs=np.array([q['upper']+q['lower']for q in d['measurements']]).reshape(-1);ids=[q['id']for q in d['measurements']];assert ids==[6,7]and all(q['accepted']for q in d['measurements'])
def rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1.]])
def ry(a):return np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
def project(state,dtype=np.float64):
 c=state[:3];rot=rz(state[6]);board=3;center=c-state[9]*rot[:,1]+[0,0,state[10]];r=rz(math.pi/2)@rot@ry(math.pi/12);view=(cp-center)/np.linalg.norm(cp-center);yaw=math.degrees(math.acos(np.clip(-r[:,0]@view,-1,1)));pts=[]
 for sign in [1,-1]:
  for vertical in [1,-1]:
   world=center+sign*.135/2*r[:,1]+vertical*.056/2*r[:,2];cam=cq.T@(world-cp);pts.append([-cam[1],-cam[2],cam[0]])
 points=np.array(pts,dtype=dtype);pred=cv2.projectPoints(points,np.zeros(3),np.zeros(3),K,D)[0].reshape(-1).astype(float)
 return pred,yaw,bool(np.all(points[:,2]>0))
def state(u):return x0+L@u
def valid(x):return bool(np.isfinite(x).all()and abs(x[6]-x0[6])<math.pi and all(abs(x[k])<=b for k,b in [(0,15),(1,15),(2,2),(3,10),(4,10),(5,1),(7,8*math.pi),(10,.2)])and .1<=x[8]<=.4 and .1<=x[9]<=.4)
def measurement_residual(u):return (obs-project(state(u))[0])/math.sqrt(d['R'])
def full_residual(u):return np.r_[u,measurement_residual(u)]
def jacobian(u):
 h=1e-5;J=np.empty((8,11))
 for j in range(11):
  delta=np.zeros(11);delta[j]=h;J[:,j]=(measurement_residual(u+delta)-measurement_residual(u-delta))/(2*h)
 return J

def report(u,iteration,alpha=None):
 x=state(u);pred,yaw,depth=project(x);actual,actualyaw,actualdepth=project(x,np.float32);r=(obs-pred)/math.sqrt(d['R']);r32=(obs-actual)/math.sqrt(d['R']);fit=float(r@r);prior=float(u@u);energies=[float(q@q)for q in r.reshape(2,4)];actualenergies=[float(q@q)for q in r32.reshape(2,4)];g=u+jacobian(u).T@r
 return {'iteration':iteration,'accepted_alpha':alpha,'state':x.tolist(),'prior_cost':prior,'fit_cost':fit,'total_cost':prior+fit,'original_float32_fit_cost':float(r32@r32),'facing_deg':yaw,'full_visible_under70':yaw<70,'each_lightbar_consistent':all(q<=13.2767041359876 for q in actualenergies),'lightbar_energies_float64':energies,'lightbar_energies_float32':actualenergies,'prediction_float64_px':pred.tolist(),'prediction_float32_px':actual.tolist(),'max_float64_float32_pixel_difference':float(max(abs(pred-actual))),'gradient_infinity_norm_half_cost':float(max(abs(g))),'original_state_bounds_valid':valid(x),'positive_depth':depth and actualdepth}
initial_delta=np.array(d['single_EKF_state'])-x0
assert abs(initial_delta[6])<math.pi, 'Single EKF start outside fixed local chart; stop without remapping'
starts={'prior':np.zeros(11),'single_EKF':np.linalg.solve(L,initial_delta)}
assert all(valid(state(u))for u in starts.values()), 'Fixed start violates original state limits; stop'
assert max(abs(state(starts['single_EKF'])-np.array(d['single_EKF_state'])))<1e-12
runs={}
for name,u in starts.items():
 rows=[report(u,0)];rejected=[];stop='iteration_cap_12'
 for it in range(1,13):
  r=measurement_residual(u);J=jacobian(u);g=u+J.T@r;step=np.linalg.solve(np.eye(11)+J.T@J,-g);cost=rows[-1]['total_cost'];accepted=False
  for b in range(8):
   alpha=2.**-b;v=u+alpha*step;xx=state(v)
   if not valid(xx)or not project(xx)[2]:rejected.append({'iteration':it,'alpha':alpha,'reason':'original_state_limits_or_depth_or_chart'});continue
   rr=full_residual(v);new=float(rr@rr)
   if new<cost:
    u=v;rows.append(report(u,it,alpha));accepted=True;break
   rejected.append({'iteration':it,'alpha':alpha,'reason':'total_cost_not_decreased','cost':new})
  if not accepted:stop='no_valid_strictly_decreasing_step';break
 runs[name]={'start':rows[0],'iterations':rows,'stop':stop,'rejected_steps':rejected,'strict_monotonic':all(b['total_cost']<a['total_cost']for a,b in zip(rows,rows[1:])),'full_visible_accepted_iterates':[q['iteration']for q in rows if q['full_visible_under70']and q['each_lightbar_consistent']and q['positive_depth']],'final':rows[-1]}
out={'scope':'One fixed-association frame, fixed original prior covariance throughout; no GT, no control-loop candidate or covariance update','algorithm':'two fixed starts; at most12 GN iterations with predeclared 8-step monotone backtracking','input_sha256':sha(R/'INPUT.json'),'source_sha256':sha(Path(__file__)),'single_EKF_start_theta_delta_rad_no_rewrap':float(initial_delta[6]),'prior_covariance_sha256_unchanged':hashlib.sha256(P.tobytes()).hexdigest(),'runs':runs,'any_full_visible_consistent_decreasing_solution':any(any(q['full_visible_under70']and q['each_lightbar_consistent']and q['total_cost']<runs[name]['start']['total_cost']for q in run['iterations'][1:])for name,run in runs.items())}
(R/'RESULT.json').open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps({'any_full_visible_consistent_decreasing_solution':out['any_full_visible_consistent_decreasing_solution'],'runs':{n:{'stop':r['stop'],'n':len(r['iterations'])-1,'full_visible_iterates':r['full_visible_accepted_iterates'],'start_cost':r['start']['total_cost'],'final':{k:v for k,v in r['final'].items()if k not in ['state','prediction_float32_px','prediction_float64_px']},'omega':r['final']['state'][7]}for n,r in runs.items()}},indent=2))
