"""Conditional analytic clearance along recorded flights, not new scored simulations."""
from pathlib import Path
import json,math,hashlib,sys,datetime,collections
import numpy as np
D=Path(__file__).resolve().parent;W=D.parents[1];S=W/'autoaim-t2-stage1-regression';B=W/'autoaim-dynamic-benchmark-stage1'
sys.path.insert(0,str(S/'runtime'));from dynamic_revision.motion import motion_spec,plate_states
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();R=lambda p:json.loads(Path(p).read_text())
import gzip
def load(d,n):return json.loads(gzip.decompress((d/(n+'.json.gz')).read_bytes()))
HALF=np.array([.0015,.0675,.0625]);RAD=.0084
# Target poses are exact analytic diagnostic GT, used only after all scored runs completed.
def closest(spec,t,point):
 out=[]
 for p in plate_states(spec,round(t*1e9)):
  local=np.asarray(p['rotation_world_from_local']).T@(point-np.asarray(p['center_world_m']));gap=float(np.linalg.norm(np.maximum(np.abs(local)-HALF,0))-RAD)
  out.append((gap,p['label'],local.tolist()))
 return min(out,key=lambda x:x[0])
def minpath(spec,start,end,p0,v0):
 def f(t):
  dt=t-start;pos=p0+v0*dt+np.array([0,0,-4.905*dt*dt]);gap,label,local=closest(spec,t,pos);return {'time_s':t,'gap_m':gap,'nearest_physical_plate':label,'local_ball_center_m':local,'world_point_m':pos.tolist()}
 # Use <= original0.5ms physics spacing throughout the actual recorded launch-to-contact interval.
 ts=np.linspace(start,end,math.ceil((end-start)/.0005)+1);xs=[f(float(t)) for t in ts];best=min(xs,key=lambda x:x['gap_m']);intervals=[]
 for i in range(1,len(xs)-1):
  if xs[i]['gap_m']<=xs[i-1]['gap_m'] and xs[i]['gap_m']<=xs[i+1]['gap_m']:intervals.append((float(ts[i-1]),float(ts[i+1])))
 # Refine every sampled local minimum. Endpoints remain explicit candidates.
 phi=(math.sqrt(5)-1)/2
 for lo,hi in intervals:
  c=hi-phi*(hi-lo);d=lo+phi*(hi-lo);fc=f(c);fd=f(d)
  for _ in range(40):
   if hi-lo<1e-9:break
   if fc['gap_m']<fd['gap_m']:hi,d,fd=d,c,fc;c=hi-phi*(hi-lo);fc=f(c)
   else:lo,c,fc=c,d,fd;d=lo+phi*(hi-lo);fd=f(d)
  best=min([best,fc,fd],key=lambda x:x['gap_m'])
 return best
source=R(D/'LAUNCH_GEOMETRY_DIAGNOSTIC.json');out=[]
for row in source['rows']:
 case=next(c for c in R(S/'registration/T2_REGRESSION_PLAN.json')['formal_cases_unchanged'] if c['pair_id']==row['case']);d=S/'formal_results'/row['case'] if row['role']=='t2_trusted_prior' else B/'formal_results/runs'/row['case']/'dynamic_combined_079a';launches={x['uid']:x for x in load(d,'launches')};spec=motion_spec(case);records=[]
 for shot in row['shots']:
  la=launches[shot['uid']];start=la['time_s'];end=shot['impact_s'];p0=np.asarray(la['muzzle_position_world_m']);actual=np.asarray(la['launch_velocity_world_mps']);cmd=22.5*np.asarray(shot['command_direction'])+np.asarray(la['muzzle_velocity_world_mps'])
  records.append({'uid':shot['uid'],'reason':shot['reason'],'geom':shot['geom'],'launch_s':start,'decision_s':shot['decision_s'],'actual_first_contact_s':end,'actual_recorded_segment_minimum':minpath(spec,start,end,p0,actual),'decision_command_axis_conditional_segment_minimum':minpath(spec,start,end,p0,cmd),'decision_to_launch_ms':shot['decision_to_launch_ms'],'command_to_actual_launch_deg':shot['command_to_actual_launch_deg']})
 summaries={}
 for group,rr in [('all',records),('non_armor_contact',[x for x in records if x['reason']=='non_armor_contact']),('valid_damage',[x for x in records if x['reason']=='valid_damage'])]:
  summaries[group]={'n':len(rr)}
  for key in ['actual_recorded_segment_minimum','decision_command_axis_conditional_segment_minimum']:
   vals=[x[key]['gap_m'] for x in rr]
   summaries[group][key]={'mean_gap_m':float(np.mean(vals)) if vals else None,'min_gap_m':min(vals,default=None),'max_gap_m':max(vals,default=None),'gap_positive_over_1mm':sum(v>.001 for v in vals),'negative_geometric_overlap_below_minus1mm':sum(v<-.001 for v in vals)}
 out.append({'case':row['case'],'role':row['role'],'summary':summaries,'shots':records})
 print(json.dumps({'case':row['case'],'role':row['role'],'summary':summaries}),flush=True)
r={'status':'READ_ONLY_RECORDED_FLIGHT_CLEARANCE_DIAGNOSTIC','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'input_geometry_sha256':H(D/'LAUNCH_GEOMETRY_DIAGNOSTIC.json'),'script_sha256':H(__file__),'rows':out,'method':'Analytic vacuum flight validated against every actual recorded endpoint, exact registered analytic box poses, finite radius0.0084m. Sample entire recorded flight at<=0.5ms and bounded-refine all sampled local minima; this is diagnostic numerical clearance, not an independently certified global interval bound or new hit score.','limits':['Alternative command-axis segment retains actual muzzle origin, muzzle velocity and recorded stop time; may encounter other geometry at a different time, so cannot infer counterfactual damage or rescore.','1mm summary margin is an explicitly coarse reporting category above numerical interpolation error, never a source/fire threshold or performance gate.','Nearest physical armor identity is analysis-only, not the native selected hypothesis.','Do not treat an unlogged internal solver attack point or horizon as observed.']}
with (D/'RECORDED_PATH_CLEARANCE.json').open('x') as f:json.dump(r,f,indent=2);f.write('\n')
