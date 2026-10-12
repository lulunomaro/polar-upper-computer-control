from pathlib import Path
import json,gzip,hashlib,math,sys,collections,datetime
import numpy as np
D=Path(__file__).resolve().parent;W=D.parents[1];S=W/'autoaim-t2-stage1-regression';B=W/'autoaim-dynamic-benchmark-stage1'
sys.path.insert(0,str(S/'runtime'));from dynamic_revision.motion import motion_spec,plate_states
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();R=lambda p:json.loads(Path(p).read_text())
def gz(d,n):return json.loads(gzip.decompress((d/(n+'.json.gz')).read_bytes()))
def rows(d,n):return [json.loads(s) for s in gzip.decompress((d/(n+'.jsonl.gz')).read_bytes()).splitlines()]
def axis(own):
 w,x,y,z=own['pitchlink_to_world_quaternion_wxyz'];return np.array([1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)])
def unit(v):v=np.array(v,dtype=float);return v/np.linalg.norm(v)
def angle(a,b):return math.degrees(math.atan2(np.linalg.norm(np.cross(unit(a),unit(b))),np.dot(unit(a),unit(b))))
def yp(v):v=unit(v);return math.atan2(v[1],v[0]),math.atan2(v[2],np.hypot(v[0],v[1]))
def diff(a,b):
 x,y=yp(a);u,v=yp(b);return [math.degrees(math.remainder(x-u,2*math.pi)),math.degrees(y-v)]
def stat(vals):
 if not vals:return None
 x=np.array(vals);return {'n':len(vals),'mean':float(np.mean(x)),'median':float(np.median(x)),'p95':float(np.quantile(x,.95)),'max':float(np.max(x))}
def one(case,role,d):
 actors=rows(d,'actor');ar={x['request']['control_time_ns']:x for x in actors};seen={};latest=None
 for row in actors:
  f=row['request']['frame']
  if f and row['response']['frame_accepted']:latest=f
  seen[row['request']['control_time_ns']]=latest
 s=R(d/'summary.json');launches=gz(d,'launches');res={x['uid']:x for x in gz(d,'resolutions')};events=gz(d,'referee_events');impact={x['projectile_uid']:x for x in events if x['type']=='impact'};contacts={x['projectile']:x for x in gz(d,'contacts')};spec=motion_spec(case);death=s['first_kill']['absolute_first_death_s'];result=[]
 for launch in launches:
  if not 2<=launch['time_s']<death:continue
  uid=launch['uid'];r=res[uid];e=impact[uid];contact=contacts[uid];assert r['kind']=='contact' and abs(contact['sim_time']-r['time_s'])<1e-12
  decision=launch['transport_event']['decision_ns'];row=ar[decision];response=row['response'];assert response['should_shoot'] and response['tracking'] and launch['transport_event']['level']
  frame=seen[decision];assert frame is not None
  cmd=unit(response['direction']);measured=axis(frame['own']);current=axis(row['own']);actual=unit(launch['muzzle_axis_world'])
  delta=r['time_s']-launch['time_s'];p0=np.array(launch['muzzle_position_world_m']);v0=np.array(launch['launch_velocity_world_mps']);position=np.array(contact['position']);recon=p0+v0*delta+np.array([0,0,-4.905*delta*delta])
  assert np.linalg.norm(recon-position)<4e-7, (uid,'ballistic reconstruction',recon-position)
  ps=plate_states(spec,round(r['time_s']*1e9));nearest=[]
  for plate in ps:
   local=np.asarray(plate['rotation_world_from_local']).T@(position-plate['center_world_m']);outside=np.maximum(np.abs(local)-np.array([.0015,.0675,.0625]),0);gap=float(np.linalg.norm(outside)-.0084)
   nearest.append({'index':plate['index'],'label':plate['label'],'local_ball_center_m':local.tolist(),'sphere_to_box_separation_m':gap,'lateral_beyond_finite_radius_m':max(0,float(abs(local[1])-.0675-.0084)),'vertical_beyond_finite_radius_m':max(0,float(abs(local[2])-.0625-.0084))})
  closest=min(nearest,key=lambda x:x['sphere_to_box_separation_m'])
  # A counterfactual endpoint only: retain actual origin, own muzzle velocity and actual contact time,
  # substitute the recorded decision command axis. Not a scored resimulation or unlogged intended point.
  command_endpoint=p0+(22.5*cmd+np.array(launch['muzzle_velocity_world_mps']))*delta+np.array([0,0,-4.905*delta*delta])
  latestrow=ar[(launch['launch_ns']//10000000)*10000000];latestcmd=latestrow['response'].get('direction')
  reason='valid_damage' if r['valid_damage'] else e['reason']
  result.append({'uid':uid,'launch_s':launch['time_s'],'decision_s':decision/1e9,'impact_s':r['time_s'],'reason':reason,'geom':r['geom'],'normal_speed_m_s':contact['normal_speed'],'impact_after_own_first_death':r['time_s']>=death,'decision_to_launch_ms':(launch['launch_ns']-decision)/1e6,'retained_pose_age_at_decision_ms':(decision-frame['exposure_timestamp_ns'])/1e6,'source_target_age_s':response['target_age_s'],'source_predicted_center_pivot_relative_m':response['robot_center'],'command_direction':cmd.tolist(),'source_retained_measured_axis':measured.tolist(),'decision_current_own_axis':current.tolist(),'actual_launch_axis':actual.tolist(),'command_to_retained_pose_deg':angle(cmd,measured),'command_to_current_decision_pose_deg':angle(cmd,current),'command_to_actual_launch_deg':angle(cmd,actual),'command_to_launch_yaw_elevation_delta_deg':diff(actual,cmd),'latest_control_command_to_launch_deg':angle(latestcmd,actual) if latestcmd and all(x is not None for x in latestcmd) else None,'retained_to_current_decision_pose_deg':angle(measured,current),'contact_position_world_m':position.tolist(),'recorded_ballistic_reconstruction_error_m':float(np.linalg.norm(recon-position)),'nearest_physical_plate_at_recorded_impact':closest,'all_physical_plates_at_recorded_impact':nearest,'decision_command_endpoint_at_actual_contact_time_m':command_endpoint.tolist(),'endpoint_shift_actual_minus_command_m':(position-command_endpoint).tolist(),'pointing_shift_m':float(np.linalg.norm(position-command_endpoint))})
 groups={}
 for g,items in [('all',result),('valid_damage',[x for x in result if x['reason']=='valid_damage']),('non_armor_contact',[x for x in result if x['reason']=='non_armor_contact']),('other_rejection',[x for x in result if x['reason'] not in ['valid_damage','non_armor_contact']])]:
  groups[g]={'count':len(items),'reasons':dict(collections.Counter(x['reason'] for x in items)),'impact_geoms':dict(collections.Counter(x['geom'] for x in items)),'non_target_contacts':sum(not x['geom'].startswith('blue_infantry__') for x in items),'unsettled':0,'expired_or_out_of_bounds':0,'after_own_first_death':sum(x['impact_after_own_first_death'] for x in items)}
  for key in ['decision_to_launch_ms','retained_pose_age_at_decision_ms','command_to_retained_pose_deg','command_to_current_decision_pose_deg','command_to_actual_launch_deg','retained_to_current_decision_pose_deg','pointing_shift_m','latest_control_command_to_launch_deg']:
   groups[g][key]=stat([x[key] for x in items if x[key] is not None])
  for key in ['sphere_to_box_separation_m','lateral_beyond_finite_radius_m','vertical_beyond_finite_radius_m']:
   groups[g][key]=stat([x['nearest_physical_plate_at_recorded_impact'][key] for x in items])
 return {'case':case['pair_id'],'role':role,'first_death_absolute_s':death,'groups':groups,'shots':result,'raw_sha256':{n:H(d/n) for n in ['actor.jsonl.gz','launches.json.gz','resolutions.json.gz','contacts.json.gz','referee_events.json.gz','case.json','summary.json']}}
output=[]
for case in R(S/'registration/T2_REGRESSION_PLAN.json')['formal_cases_unchanged'][4:]:
 for role,d in [('combined_079a',B/'formal_results/runs'/case['pair_id']/'dynamic_combined_079a'),('t2_trusted_prior',S/'formal_results'/case['pair_id'])]:output.append(one(case,role,d))
r={'status':'PASS_READ_ONLY_LAUNCH_GEOMETRY_DIAGNOSTIC','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'contract_sha256':H(D/'CONTRACT.md'),'script_sha256':H(__file__),'files':{'motion':H(S/'runtime/dynamic_revision/motion.py'),'main':H(S/'headless_rebuild/main.cpp'),'fire_control':H(S/'headless_rebuild/candidate/src/kernel/fire_control.cpp'),'plant':H(S/'runtime/benchmark/plant.py')},'rows':output,'limits':['No selected plate, preaim/degraded branch, attack point, full state/P or internally solved flight time in native log. Cannot reconstruct original internal model prediction error completely.','Recorded robot_center is forward-predicted by fire solver at an unlogged horizon, not a posterior measurement.','Nearest physical plate is an analysis-only nearest box at recorded impact, not original selected armor identity.','Command endpoint uses actual contact time and actual muzzle origin/velocity. It is a conditional directional diagnostic, not a rescored counterfactual hit or proof of a causal mechanism.']}
with (D/'LAUNCH_GEOMETRY_DIAGNOSTIC.json').open('x') as f:json.dump(r,f,indent=2);f.write('\n')
for x in output:print(json.dumps({'case':x['case'],'role':x['role'],'groups':x['groups']}),flush=True)
