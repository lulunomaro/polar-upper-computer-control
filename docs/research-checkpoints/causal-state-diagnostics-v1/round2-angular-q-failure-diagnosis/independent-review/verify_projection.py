from pathlib import Path
import json,math,hashlib,xml.etree.ElementTree as ET,sys
import numpy as np
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-continuous-q-failure-diagnosis-v1';O=Path(__file__).resolve().parent;run=W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071'
j=json.load(open(R/'RECONSTRUCTED_234.json'));reported=json.load(open(R/'TRUE_PROJECTION_234.json'));p=json.load(open(run/'provenance.json'));assert hashlib.sha256((run/'scene.xml').read_bytes()).hexdigest()==p['scene_sha256']
request=next(json.loads(l)for l in open(W/'autoaim-angular-continuous-q-candidate-v1/inputs/development03.jsonl')if json.loads(l)['control_time_ns']==2340000000);own=request['frame']['own'];assert j['camera_q_wxyz']==own['pitchlink_to_world_quaternion_wxyz']
def rot(q):
 w,x,y,z=q;return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
camrot=rot(own['pitchlink_to_world_quaternion_wxyz']);camp=camrot@own['camera_position_pitchlink_m'];assert np.max(abs(camp-j['camera_p_m']))<1e-14
K=np.array(p['actual_camera']['K']);D=p['actual_camera']['distortion'];assert K.reshape(-1).tolist()==j['K'] and D==j['D'];origin=np.array(own['yaw_origin_world_m']);camworld=origin+camp
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'));from dynamic_revision.motion import motion_spec,sample_at_ns
spec=motion_spec(json.load(open(run/'case.json')));truth=sample_at_ns(spec,j['exposure_ns']);theta=truth['theta_rad'];zrot=np.array([[math.cos(theta),-math.sin(theta),0],[math.sin(theta),math.cos(theta),0],[0,0,1]])
root=ET.parse(run/'scene.xml').getroot();target=root.find('.//body[@name="blue_infantry__robot"]');base=np.fromstring(target.get('pos'),sep=' ');base[2]+=truth['center_lift_m'];opt=np.array(own['camera_optical_from_pitchlink_rotation'])
def project(points):
 c=(opt@camrot.T@(np.array(points)-camworld).T).T;x=c[:,0]/c[:,2];y=c[:,1]/c[:,2];r=x*x+y*y;k1,k2,p1,p2,k3=D;a=1+k1*r+k2*r*r+k3*r*r*r;xd=x*a+2*p1*x*y+p2*(r+2*x*x);yd=y*a+p1*(r+2*y*y)+2*p2*x*y;return np.c_[K[0,0]*xd+K[0,2],K[1,1]*yd+K[1,2]]
blue=next(a for a in j['raw_armors2d']if a['color']==2);obs=np.array(blue['corners'])[[0,3,1,2]];rows=[]
for label in ['front','left','back','right']:
 b=target.find('./body[@name="blue_infantry__visual_'+label+'"]');center=base+zrot@np.fromstring(b.get('pos'),sep=' ');br=zrot@rot(np.fromstring(b.get('quat'),sep=' '));landmarks=[]
 for y in [-.0675,.0675]:
  for z in [.028,-.028]:landmarks.append(center+br@np.array([0,y,z]))
 uv=project(landmarks);err=obs-uv;nominal=float(np.sqrt(np.mean(err*err)))
 # Physical luminous-core axial endpoints, with recorded capsule radius at top/bottom.
 cores=[g for g in b.findall('geom')if g.get('material','').endswith('_luminous_core')];cores.sort(key=lambda g:float(g.get('fromto').split()[1]));actual=[]
 for g in cores:
  ft=np.fromstring(g.get('fromto'),sep=' ');rad=float(g.get('size'));upper=ft[3:].copy();upper[2]+=rad;lower=ft[:3].copy();lower[2]-=rad
  actual.extend([center+br@upper,center+br@lower])
 core_rms=float(np.sqrt(np.mean((obs-project(actual))**2)));rows.append({'plate':label,'nominal_landmark_coordinate_rms_px':nominal,'luminous_core_axial_extreme_rms_px':core_rms})
best=min(rows,key=lambda x:x['nominal_landmark_coordinate_rms_px']);expected=next(x for x in reported['detection_comparisons']if x['detector_color']==2)['best_single_frame_evaluation_match'];assert best['plate']=='left'and abs(best['nominal_landmark_coordinate_rms_px']-expected['coordinate_RMS_px'])<1e-4
out={'status':'PASS_BOUNDED_ONE_FRAME_XML_CAMERA_GEOMETRY','exposure_ns':j['exposure_ns'],'control_ns':j['control_ns'],'scene_sha256':p['scene_sha256'],'camera_pose_from_original_own_frame_verified':True,'K_D_match_captured_provenance':True,'results':rows,'best_nominal_rms_vs_author_difference_px':best['nominal_landmark_coordinate_rms_px']-expected['coordinate_RMS_px'],'limits':['Nominal landmark RMS is not exact rendered capsule silhouette RMS; both are shown.','Single archived simulation exposure only; not real-camera calibration or global detector accuracy.','Physical identity is offline evaluation only; phase qualification is not waived.']}
(O/'PROJECTION_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
