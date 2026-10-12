from pathlib import Path
import numpy as np,json,math,hashlib
r=Path(__file__).resolve().parent
rows=[]
for line in (r/'result.log').read_text().splitlines():
 if not line.startswith('failure '):continue
 a=line.split();d,rad,omega=float(a[1]),float(a[2]),float(a[3]);k,geo,vel,idx=map(int,a[4:8]);tin,tout=float(a[8]),float(a[9]);yaw,pitch=float(a[11]),float(a[12]);target=np.array(list(map(float,a[13:16])));vtarget=np.zeros(3)
 if vel:vtarget[(vel-1)//2]=2 if vel%2 else -2
 cp,sp,cy,sy=math.cos(pitch),math.sin(pitch),math.cos(yaw),math.sin(yaw)
 origin=np.array([.38*cp*cy,.38*cp*sy,-.38*sp]);p=origin.copy();v=np.array([22.5*cp*cy,22.5*cp*sy,-22.5*sp]);path=[p.copy()]
 for step in range(200):v-= (.003*np.linalg.norm(v)*v+np.array([0,0,9.81]))*.005;p=p+v*.005;path.append(p.copy())
 path=np.array(path);cosp,sinp=math.cos(math.pi/12),math.sin(math.pi/12);radius=rad+(geo*.1 if idx%2 else 0);height=geo*.12 if idx%2 else 0
 def position(t):
  h=min(int(t/.005),199);return path[h]+(path[h+1]-path[h])*(t-h*.005)/.005
 def state(t):
  theta=2*math.pi*k/24+omega*(.04+t)+idx*math.pi/2;radial=np.array([math.cos(theta),math.sin(theta),0]);normal=radial*cosp+np.array([0,0,sinp]);center=np.array([d,0,-.3])+vtarget*(.04+t);armor=center+radius*radial+np.array([0,0,height]);return armor,normal,radial
 def distance(t):
  ar,n,_=state(t);return float(np.dot(position(t)-ar,n))
 times=np.linspace(max(0,tout-.015),tout+.015,3001);ds=[distance(t) for t in times];roots=[]
 for lo,hi,dl,dh in zip(times[:-1],times[1:],ds[:-1],ds[1:]):
  if not(dl>0 and dh<=0):continue
  for it in range(40):
   mid=(lo+hi)/2
   if distance(mid)>0:lo=mid
   else:hi=mid
  t=(lo+hi)/2;ar,n,radial=state(t);delta=position(t)-ar;lat=np.dot(delta,[-radial[1],radial[0],0]);vert=np.dot(delta,-radial*sinp+np.array([0,0,cosp]));roots.append({'time':t,'lateral':float(lat),'vertical':float(vert),'front':float(np.dot(origin-ar,n))>0,'normal_distance_derivative_mps':(distance(t+1e-7)-distance(t-1e-7))/2e-7})
 ar,n,_=state(tout);matching=[x for x in roots if x['front'] and abs(x['time']-tout)<.01 and abs(x['lateral'])<=.07 and abs(x['vertical'])<=.04]
 rows.append({'grid':{'d':d,'radius':rad,'omega':omega,'phase_index':k,'geometry':geo,'velocity':vel,'index':idx},'time_in':tin,'time_out':tout,'endpoint_to_moving_plate_center_m':float(np.linalg.norm(position(tout)-ar)),'endpoint_to_solved_point_m':float(np.linalg.norm(position(tout)-target)),'plane_distance_at_time_out':distance(tout),'local_min_distance':min(ds),'local_max_distance':max(ds),'dense_chord_crossings':roots,'diagnostic_matching_crossing':bool(matching)})
o={'scope':'Diagnostic only: preserve original 5ms projectile integrator/chords, independently sample rotating tilted plane distance at 10us within +/-15ms of reported flighttime; no helper/original oracle threshold changes.','n':len(rows),'recoverable_sampled_crossings':sum(x['diagnostic_matching_crossing'] for x in rows),'still_failed':sum(not x['diagnostic_matching_crossing'] for x in rows),'rows':rows}
(r/'CROSSING_DIAGNOSIS.json').write_text(json.dumps(o,indent=2)+'\n');print({k:v for k,v in o.items() if k!='rows'});print(json.dumps(rows[0],indent=2))
