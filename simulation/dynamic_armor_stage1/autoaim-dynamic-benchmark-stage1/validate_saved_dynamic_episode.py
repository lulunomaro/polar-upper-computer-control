"""Strict saved evidence validation, including decoded pixels and analytic poses.

This checks recorded identities and internal consistency; it is not a substitute
for the independently run physical/renderer qualification.
"""
from pathlib import Path
from collections import Counter
import gzip,hashlib,importlib.util,json,math,sys
HERE=Path(__file__).resolve().parent
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def require(value,message):
 if not value:raise ValueError(message)
def read(p):return json.loads(Path(p).read_text())
def equal_float(a,b,tolerance=1e-12):return isinstance(a,(int,float)) and not isinstance(a,bool) and math.isfinite(a) and abs(a-b)<=tolerance

def verify_geometry(state,case,ns):
 import numpy as np
 sys.path.insert(0,str(HERE/'runtime'))
 from dynamic_revision.motion import motion_spec,sample_at_ns,plate_states
 spec=motion_spec(case);expected=sample_at_ns(spec,ns);plates=plate_states(spec,ns)
 require(state['schema']=='rmcs-evaluator-dynamic-snapshot-v1' and type(state['time_ns']) is int and state['time_ns']==ns,'Dynamic state schema/time')
 require(state['target_control']=='externally_prescribed_kinematic','Unexpected target control')
 require(set(state['expected_root'])==set(expected),'Expected root schema incomplete')
 for k,v in expected.items():require(equal_float(state['expected_root'][k],v), 'Analytic root mismatch '+k)
 joints=state['actual_root_joints'];require(set(joints)=={'base_x','base_y','base_yaw','base_z'},'Root joint schema incomplete')
 for name,p,v in [('base_x',0.,0.),('base_y',0.,0.),('base_yaw',expected['theta_rad'],expected['omega_rad_s']),('base_z',expected['center_lift_m'],expected['center_vz_m_s'])]:
  require(set(joints[name])=={'position','velocity'} and equal_float(joints[name]['position'],p) and equal_float(joints[name]['velocity'],v),'Actual root drift '+name)
 require(len(state['plates'])==4,'Missing plate states');maxima={}
 for actual,p in zip(state['plates'],plates):
  require(type(actual['index']) is int and actual['index']==p['index'] and actual['label']==p['label'] and actual['geom_name']=='blue_infantry__armor_'+p['label'],'Wrong permanent plate identity')
  require(set(actual['expected'])==set(p),'Incomplete expected plate state')
  for key,value in p.items():
   if isinstance(value,str):require(actual['expected'][key]==value,'Expected plate label mismatch')
   else:require(np.asarray(actual['expected'][key]).shape==np.asarray(value).shape and np.isfinite(actual['expected'][key]).all() and np.max(np.abs(np.asarray(actual['expected'][key])-value))<1e-12,'Expected analytic plate mismatch '+key)
  a=actual['actual'];needed={'center_world_m','rotation_world_from_local','center_velocity_world_m_s','angular_velocity_world_rad_s','visual_body_center_world_m'};require(set(a)==needed,'Incomplete actual plate fields')
  for key,shape in [('center_world_m',(3,)),('rotation_world_from_local',(3,3)),('center_velocity_world_m_s',(3,)),('angular_velocity_world_rad_s',(3,)),('visual_body_center_world_m',(3,))]:require(np.asarray(a[key]).shape==shape and np.isfinite(a[key]).all(),'Invalid actual plate field '+key)
  residual={name:float(np.max(np.abs(np.asarray(a[key])-p[key]))) for name,key in [('center_m','center_world_m'),('rotation','rotation_world_from_local'),('velocity_m_s','center_velocity_world_m_s'),('angular_velocity_rad_s','angular_velocity_world_rad_s')]};residual['visual_collider_center_m']=float(np.max(np.abs(np.asarray(a['center_world_m'])-a['visual_body_center_world_m'])))
  require(set(actual['max_abs_residual'])==set(residual),'Incomplete residual schema')
  for key,value in residual.items():
   require(0<=value<1e-9 and equal_float(actual['max_abs_residual'][key],value),'False or excessive dynamic residual '+key);maxima[key]=max(maxima.get(key,0),value)
 return maxima

def validate(d,summary,*,expected_source_calls,expected_inputs,root=None):
 from PIL import Image
 d=Path(d);root=Path(root) if root else HERE/'runtime';case=read(d/'case.json');raw=dict(case);claimed=raw.pop('case_sha256');require(hashlib.sha256(json.dumps(raw,sort_keys=True,separators=(',',':')).encode()).hexdigest()==claimed,'Case hash mismatch')
 require(summary['case_sha256']==claimed and summary['pair_id']==case['pair_id'],'Summary case identity mismatch');require(summary['protocol_id']=='portable-rmcs-dynamic-kinematic-stage1-v1','Wrong saved protocol')
 role=summary['variant'].removeprefix('dynamic_');require(role in ('baseline_40f7','combined_079a') and summary['variant']=='dynamic_'+role,'Wrong saved source role')
 sp=root/'configs'/(role+'_spec.json');spec=read(sp);assets={}
 for key in ('binary','executor_yaml','autoaim_config'):
  p=Path(spec[key]);p=p if p.is_absolute() else sp.parent/p;assets[key]=H(p);require(spec['sha256'][key]==assets[key],'Source asset changed')
 model=Path(spec['model_share']);model=model if model.is_absolute() else sp.parent/model;assets.update(model=H(model/'shenzhen-0526.onnx'),spec=H(sp));require(summary['asset_hashes']==assets,'Saved source assets mismatch')
 prov=read(d/'provenance.json');require(prov['case']==case and prov['asset_hashes']==assets and prov['variant']==summary['variant'] and prov['protocol_id']==summary['protocol_id'],'Provenance identity mismatch')
 require(prov['adapter_identity']=='rmcs-sync-rebuild-v2' and prov['all_delivered_pixels_archived'] is True,'Incomplete actor/pixel provenance')
 require(prov['scene_sha256']==H(d/'scene.xml'),'Scene bytes disagree with provenance')
 sys.path[:0]=[str(root),str(root/'vendor')]
 from dynamic_revision.scene import create_scene
 xml,_,actual_camera,nominal_camera,visual=create_scene(case)
 require(hashlib.sha256(xml.encode()).hexdigest()==H(d/'scene.xml'),'Scene differs from registered actual implementation')
 require(prov['actual_camera']==actual_camera.manifest() and prov['declared_actor_camera']==nominal_camera.manifest(),'Camera provenance differs from frozen case')
 require(prov['visual']==json.loads(json.dumps(visual)),'Visual/dynamic fixture provenance differs')
 impl={str(p.relative_to(root)):H(p) for name in ('benchmark','vendor/rm_match','geometry_revision','timing_revision','dynamic_revision') for p in sorted((root/name).rglob('*')) if p.is_file() and p.suffix in ('.py','.xml')};require(prov['implementation_sha256']==impl,'Provenance implementation coverage/hash mismatch')
 require((d/'source/tracking_mode').read_text()=='multi_ekf\n' and (d/'source/rmcs_stderr.log').is_file(),'Missing source mode/stderr evidence')
 rows={}
 for name in ('actor','environment'):
  with gzip.open(d/(name+'.jsonl.gz'),'rt') as f:rows[name]=[json.loads(x) for x in f]
 steps=list(range(0,round(case['settlement_end_s']*2000),20));require(len(steps)==expected_source_calls and all(len(v)==len(steps) for v in rows.values()),'Incomplete source/control records')
 require(case['dr']['drop_probability']==0 and case['dr']['latency_ms']==0,'This strict archive schedule audit is scoped to registered nominal dynamic cases')
 counts=Counter();frames={};last_calls=0;previous_bucket=-1;maxima={};K=prov['declared_actor_camera']['K'];D=prov['declared_actor_camera']['distortion'];expected_camera={'fx':K[0][0],'fy':K[1][1],'cx':K[0][2],'cy':K[1][2],'distortion':D}
 own_keys={'ammo','base_odom_vxyw','base_odom_xyyaw','camera_optical_from_pitchlink_rotation','camera_position_pitchlink_m','heat','hp','joint_positions','joint_velocities','muzzle_position_pitchlink_m','pitchlink_angular_velocity_local_rad_s','pitchlink_angular_velocity_world_rad_s','pitchlink_to_world_quaternion_wxyz','yaw_origin_world_m'}
 for step,a,e in zip(steps,rows['actor'],rows['environment']):
  ns=step*500000;t=ns/1e9;scoring=case['warmup_s']<=t<case['scoring_end_s'];require(type(a['step']) is int and type(e['step']) is int and a['step']==e['step']==step and equal_float(a['time_s'],t) and equal_float(e['time_s'],t),'Missing/duplicate/reordered tick')
  request=a['request'];response=a['response'];require(set(request)=={'episode','control_time_ns','frame'} and type(request['episode']) is int and request['episode']==0 and type(request['control_time_ns']) is int and request['control_time_ns']==ns,'Invalid actor request envelope/clock')
  require(response['status']=='ok' and response['runner_identity']=='rmcs-sync-rebuild-v2' and response['direction_frame']=='world' and type(response['episode']) is int and response['episode']==0,'Invalid actor response identity/status')
  require(type(response['clock_time_ns']) is int and response['clock_time_ns']==ns and type(response['control_time_ns']) is int and response['control_time_ns']==ns and equal_float(response['time_s'],t),'Invalid native response clock')
  require(type(response['tracking']) is bool and type(response['should_shoot']) is bool and type(response['detector_executed']) is bool,'Missing native booleans')
  if response['tracking']:require(len(response['direction'])==3 and all(isinstance(v,(int,float)) and math.isfinite(v) for v in response['direction']),'Tracked source direction invalid')
  calls=response['inference_calls'];require(type(calls) is int and calls-last_calls in (0,1) and response['detector_executed']==(calls>last_calls),'Invalid actual inference sequence');last_calls=calls
  require(set(a['own'])==own_keys,'Unexpected control own-state envelope')
  for command in ('command','raw_command'):
   require(set(a[command])=={'force_x','force_y','yaw_torque','gimbal_yaw','gimbal_pitch','fire'} and type(a[command]['fire']) is bool,'Invalid command schema')
   require(all(math.isfinite(a[command][key]) for key in a[command] if key!='fire'),'Nonfinite applied command')
  f=request['frame'];bucket=step*36//2000;frame_due=bucket!=previous_bucket;previous_bucket=bucket
  require((f is not None)==frame_due,'Frame delivery does not match registered integer schedule')
  require(not response['detector_executed'] or f is not None,'Detector execution lacks a delivered image')
  if f is not None:
   require(set(f)=={'schema','episode','frame_id','exposure_timestamp_ns','capture_time_s','own_referee_id','own_team','image','camera','own'},'Unexpected source frame fields')
   require(f['schema']=='rmcs-mujoco-actor-frame-v1' and type(f['episode']) is int and f['episode']==0 and f['own_referee_id']==7 and f['own_team']=='red' and set(f['own'])==own_keys,'Invalid frame/own identity')
   fid=f['frame_id'];require(type(fid) is int and fid==step//25 and fid not in frames and type(f['exposure_timestamp_ns']) is int and f['exposure_timestamp_ns']==fid*12500000<=ns and equal_float(f['capture_time_s'],f['exposure_timestamp_ns']/1e9),'Invalid capture/frame identity')
   require(f['camera']==expected_camera,'Per-frame intrinsics disagree with provenance')
   i=f['image'];require(set(i)=={'encoding','width','height','stride_bytes','bytes','path','sha256'} and i['encoding']=='bgr8' and i['width']==1440 and i['height']==1080 and i['stride_bytes']==4320 and i['bytes']==4665600,'Invalid image byte layout');require(Path(i['path']).name=='current_source_input.bgr','Unexpected native input basename')
   p=d/'input_frames'/f'{fid:06d}.png'
   with Image.open(p) as img:
    require(img.format=='PNG' and img.mode=='RGB' and img.size==(1440,1080),'Invalid original PNG format/shape');img.load();pixel_hash=hashlib.sha256(Image.merge('RGB',img.split()[::-1]).tobytes()).hexdigest()
   require(pixel_hash==i['sha256'],'Decoded original PNG disagrees with actual source BGR hash');frames[fid]=p.name;counts['delivered_frames']+=1;counts['scoring_delivered_frames']+=scoring
  counts['detector_calls']+=response['detector_executed'];counts['scoring_detector_calls']+=bool(scoring and response['detector_executed'])
  if scoring:
   counts['scoring_ticks']+=1;counts['tracking_ticks']+=response['tracking'];counts['source_fire_ticks']+=response['should_shoot'];counts['applied_fire_ticks']+=a['command']['fire'];counts['fire_without_tracking']+=bool(response['should_shoot'] and not response['tracking'])
   age=response.get('target_age_s');counts['fire_with_stale_target']+=bool(response['should_shoot'] and age is not None and (not math.isfinite(age) or age<0 or age>.1+1e-9))
  m=verify_geometry(e['dynamic_state'],case,ns)
  for k,v in m.items():maxima[k]=max(maxima.get(k,0),v)
 require(len(frames)==expected_inputs and set(p.name for p in (d/'input_frames').iterdir())==set(frames.values()),'Input frame set missing, renamed or unexpected')
 require(summary['source_calls']==len(steps),'Summary source call count')
 for k,v in counts.items():require(summary['counts'][k]==v,'Summary counter disagrees: '+k)
 require(equal_float(summary['tracking_fraction'],counts['tracking_ticks']/counts['scoring_ticks']),'Tracking fraction mismatch')
 return {'decoded_and_hashed_input_frames':len(frames),'validated_control_ticks':len(steps),'recomputed_counts':dict(counts),'maximum_dynamic_residual':maxima,'scene_sha256':H(d/'scene.xml'),'provenance_sha256':H(d/'provenance.json')}
