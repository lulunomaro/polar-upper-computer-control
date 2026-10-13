"""Read-only UID fire-time and actual own-pose checks; does not run any actor."""
from pathlib import Path
import gzip,json,math,sys
import numpy as np

def read(p):
 with gzip.open(p,'rt') as f:return json.load(f)
def rotation(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def verify(d):
 d=Path(d)
 with gzip.open(d/'actor.jsonl.gz','rt') as f:rows={x['step']:x for x in map(json.loads,f)}
 launches=read(d/'launches.json.gz');events=read(d/'fire_transport.json.gz');attempts=read(d/'fire_attempts.json.gz')
 released={e['sequence']:e for x in events for e in x.get('released_events',[])}
 delays=[];tail=[];errors=[]
 for l in launches:
  e=l['transport_event'];r=rows[e['decision_step']];assert e==released[e['sequence']]
  assert e['level'] and r['response']['should_shoot'] and r['response']['tracking']
  assert e['decision_ns']==r['request']['control_time_ns']
  assert e['due_ns']-e['decision_ns']==40000000
  assert e['release_ns']==e['due_ns']
  assert l['launch_ns']>=e['release_ns']
  delays.append(l['launch_ns']-e['decision_ns']);tail.append(l['launch_ns']-e['release_ns'])
  # Native launch pose is independent of event's enqueue pose.
  if l['physics_step'] in rows:
   o=rows[l['physics_step']]['own'];R=rotation(o['pitchlink_to_world_quaternion_wxyz']);offset=R@np.array(o['muzzle_position_pitchlink_m'])
   p=np.array(o['yaw_origin_world_m'])+offset
   v=np.r_[o['base_odom_vxyw'][:2],0.]+np.cross(o['pitchlink_angular_velocity_world_rad_s'],offset)
   errors.append({'uid':l['uid'],'position_m':float(np.max(np.abs(p-l['muzzle_position_world_m']))),'axis':float(np.max(np.abs(R[:,0]-l['muzzle_axis_world']))),'own_velocity_mps':float(np.max(np.abs(v-l['muzzle_velocity_world_mps'])))})
 actual=[x for x in attempts if x['launched']]
 assert [x['uid'] for x in actual]==[x['uid'] for x in launches]
 assert all(x['referee_allowed'] and x['feeder_ready'] and x['applied_level'] for x in actual)
 assert all(x['position_m']<1e-12 and x['axis']<1e-12 and x['own_velocity_mps']<1e-10 for x in errors)
 return {'run':str(d),'uid_count':len(launches),'all_released_levels_exactly_40ms':True,'min_max_actual_decision_to_launch_ns':[min(delays),max(delays)],'min_max_feeder_wait_ns':[min(tail),max(tail)],'actual_pose_checked_control_aligned_launches':len(errors),'maximum_pose_error_m':max(x['position_m'] for x in errors),'maximum_axis_error':max(x['axis'] for x in errors),'maximum_own_velocity_error_mps':max(x['own_velocity_mps'] for x in errors),'per_uid_pose_errors':errors}
if __name__=='__main__':print(json.dumps([verify(x) for x in sys.argv[1:]],indent=2))
