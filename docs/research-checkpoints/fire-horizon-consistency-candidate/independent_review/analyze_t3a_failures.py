"""Independent offline roots of the unchanged 5 ms projectile interpolant.

Uses only the archived deterministic test parameters, never the native actor.
"""
from pathlib import Path
import json, math, hashlib, datetime, collections
import numpy as np
D=Path(__file__).resolve().parent; T=D.parent
log=T/'t3a/failure_diagnosis/result.log';H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
rows=[];counts=collections.Counter(); cp=math.cos(math.pi/12);sp=math.sin(math.pi/12)
for line in log.read_text().splitlines():
 if not line.startswith('failure '):continue
 v=line.split();d,r,omega=map(float,v[1:4]);phase_i,geo,vel,index=map(int,v[4:8]);time_in,fly=map(float,v[8:10]);iterations=int(v[10]);yaw,pitch=map(float,v[11:13]);attack=np.array(list(map(float,v[13:16])));old_lat,old_vert=map(float,v[16:18])
 cy,sy,cpi,spi=math.cos(yaw),math.sin(yaw),math.cos(pitch),math.sin(pitch)
 origin=np.array([.38*cpi*cy,.38*cpi*sy,-.38*spi]);position=origin.copy();velocity=22.5*np.array([cpi*cy,cpi*sy,-spi]);pts=[position.copy()]
 # Match original oracle's semi-implicit 5 ms path, then interpolate those segments.
 times=[0.]; t=.005
 while t<=1.+.005:
  velocity-=.003*np.linalg.norm(velocity)*velocity*.005
  velocity[2]-=9.81*.005
  position=position+velocity*.005;pts.append(position.copy());times.append(t);t+=.005
 times=np.array(times);pts=np.array(pts)
 target_v=np.zeros(3)
 if vel:target_v[(vel-1)//2]=2. if vel%2 else -2.
 radius=r+(.1 if geo and index%2 else 0);height=.12 if geo and index%2 else 0
 basephase=2*math.pi*phase_i/24+index*math.pi/2
 def state(ts):
  ts=np.asarray(ts);bullet=np.stack([np.interp(ts,times,pts[:,i]) for i in range(3)],axis=-1)
  theta=basephase+omega*(.04+ts);co=np.cos(theta);si=np.sin(theta)
  center=np.array([d,0.,-.3])+(.04+ts)[...,None]*target_v
  armor=center+np.stack([radius*co,radius*si,np.zeros_like(co)+height],axis=-1)
  n=np.stack([cp*co,cp*si,np.zeros_like(co)+sp],axis=-1)
  rel=bullet-armor
  f=np.sum(rel*n,axis=-1)
  lateral=-rel[...,0]*si+rel[...,1]*co
  vertical=-(rel[...,0]*co+rel[...,1]*si)*sp+rel[...,2]*cp
  front=np.sum((origin-armor)*n,axis=-1)
  return f,lateral,vertical,front,bullet,armor
 def roots(ts):
  fs=state(ts)[0];ii=np.flatnonzero((fs[:-1]>0)&(fs[1:]<=0));ans=[]
  for i in ii:
   lo=float(ts[i]);hi=float(ts[i+1])
   for _ in range(45):
    mid=(lo+hi)/2
    if float(state(mid)[0])>0:lo=mid
    else:hi=mid
   t=(lo+hi)/2;f,lat,vert,front,_,_=state(t)
   if float(front)>0:ans.append({'time_s':t,'lateral_m':float(lat),'vertical_m':float(vert),'front_side':float(front),'within_original_10ms_matching_window':abs(t-fly)<.01,'within_original_geometric_tolerances':abs(float(lat))<=.07 and abs(float(vert))<=.04})
  return ans
 coarse=roots(times);dense_t=np.linspace(0,float(times[-1]),int(math.ceil(times[-1]/.00001))+1);dense=roots(dense_t)
 saved=[]
 for h in v[19:]:
  q=h.split(':')
  if int(q[0])==index:saved.append(tuple(map(float,q[1:])))
 assert len(saved)==len(coarse),(v[:8],saved,coarse)
 for a,b in zip(saved,coarse):assert abs(a[0]-b['time_s'])<1e-9 and abs(a[1]-b['lateral_m'])<1e-7 and abs(a[2]-b['vertical_m'])<1e-7
 matched=[x for x in dense if x['within_original_10ms_matching_window']]
 passes=bool(matched and matched[0]['within_original_geometric_tolerances'])
 category='original_5ms_oracle_missed_passing_root' if passes else 'dense_matching_root_outside_existing_geometric_tolerances' if matched else 'no_dense_entry_root_in_original_matching_window'
 counts[category]+=1
 f,lat,vert,front,bullet,armor=state(fly);speed=(float(state(fly+1e-7)[0])-float(state(fly-1e-7)[0]))/2e-7
 rows.append({'distance':d,'radius':r,'omega':omega,'phase_index':phase_i,'geometry':geo,'velocity_index':vel,'selected':index,'prediction_time':time_in,'fly_time':fly,'iterations':iterations,'old_reported_lateral_m':old_lat,'old_reported_vertical_m':old_vert,'dense_classification':category,'original_coarse_selected_roots':coarse,'dense_selected_roots':dense,'at_output_fly_time':{'signed_plane_distance_m':float(f),'lateral_m':float(lat),'vertical_m':float(vert),'signed_plane_distance_derivative_m_s':speed,'projectile_point_m':bullet.tolist(),'moving_plate_center_m':armor.tolist(),'center_error_m':float(np.linalg.norm(bullet-armor))}})
assert len(rows)==234
out={'status':'INDEPENDENT_READ_ONLY_T3A_ORACLE_DIAGNOSTIC','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'new_actor_or_render_runs':0,'input_log_sha256':H(log),'script_sha256':H(__file__),'counts':dict(counts),'method':'Reconstruct original 5 ms semi-implicit drag/gravity path. First independently reproduce all archived selected-plate oracle roots, then use <=10 us samples ONLY on its piecewise-linear interpolant and bisect positive-to-nonpositive moving tilted-plane roots. Same outward front side, 10 ms matching window and 0.07/0.04 m tolerances as frozen test. No trajectory reintegration at a different step.','limits':['Dense numerical root search is diagnostic, not certified interval root isolation. A no-root result is not a proof against an arbitrarily narrow tangent pair.','The frame is the synthetic estimated robot and unchanged solver drag model, not physical benchmark ground truth or a scored counterfactual.','Only the original234 reported helper failures are examined; cannot infer whole-grid candidate performance or qualify direct branches.'],'rows':rows}
p=D/'T3A_FAILURE_ROOT_DIAGNOSTIC.json';p.open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps({k:v for k,v in out.items() if k!='rows'},indent=2));print('sha256',H(p))
