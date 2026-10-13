"""Independent saved-output/geometry review; no actor, detector or renderer invocation."""
from pathlib import Path
import json,hashlib,math,difflib
import numpy as np
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-horizontal-init-candidate-v1';O=Path(__file__).resolve().parent
read=lambda p:json.loads(Path(p).read_text());sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=read(R/'BUILD_MANIFEST_REV02.json');drift=[]
for group in ['files','binaries']:
 for p,h in m[group].items():
  if sha(p)!=h:drift.append(p)
assert not drift,drift
amend=read(R/'FOCUS_IDENTITY_AMENDMENT.json')
for p,h in amend['files'].items():
 assert sha(p)==h,p
base=W/'autoaim-adjacent-visibility-recovery-v1/baseline_source/module/tracker/model/robot.cpp'
a=base.read_text();b=(R/'source/module/tracker/model/robot.cpp').read_text()
actual=''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='frozen_t2/robot.cpp',tofile='horizontal_init/robot.cpp'))
assert actual==(R/'CANDIDATE_VS_T2.patch').read_text()
f=read(R/'FOCUS_INPUT.json');q=f['source_request'];rec=q['observation_replay'];p=np.array(rec['armors3d'][0]['p']);pq=rec['armors3d'][0]['q']
# Re-read the original input, without using author-produced reductions.
original=next(json.loads(l)for l in (W/'autoaim-angular-continuous-q-candidate-v1/inputs/development03.jsonl').open()if json.loads(l).get('control_time_ns')==8530000000)
assert original==q
fixture=(R/'focus_main_rev02.cpp').read_text()
assert len(rec['armors2d'])==1
assert rec['armors2d'][0]['id']==4 and rec['armors2d'][0]['color']==2 and rec['armors2d'][0]['shape']==1
assert 'static_cast<DeviceId>(4)'in fixture
assert 'a.color=ArmorColor::BLUE;a.shape=ArmorShape::SMALL' in fixture
reset=f['actual_reset'];source=W/'autoaim-observation-conditioned-numeric-v1/runs/development03/candidate/events.jsonl'
assert any(json.loads(l)==reset for l in source.open() if l.lstrip().startswith('{'))
def rotation(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def rz(t):return np.array([[math.cos(t),-math.sin(t),0],[math.sin(t),math.cos(t),0],[0,0,1]])
def ry(t):return np.array([[math.cos(t),0,math.sin(t)],[0,1,0],[-math.sin(t),0,math.cos(t)]])
# R(q) Ry(-15deg) X equals rotation about local qY applied to qX.
direction=rotation(pq)@ry(-math.pi/12)@np.array([1.,0,0]);old=p+.2*direction
h=direction.copy();h[2]=0;h/=math.hypot(*h[:2]);new=p+.2*h
yaw=math.atan2(-direction[1],-direction[0]);results={}; maxerr=0
meas=np.array(rec['armors2d'][0]['corners']);K=np.array(reset['K']).reshape(3,3);D=reset['D'];Cq=rotation(reset['camera_q']);Cp=np.array(reset['camera_p'])
def project(v):
 cam=Cq.T@(v-Cp);x,y,z=-cam[1],-cam[2],cam[0];assert z>.1
 x/=z;y/=z;r=x*x+y*y;k1,k2,p1,p2,k3=D;factor=1+k1*r+k2*r*r+k3*r*r*r
 return np.array([K[0,0]*(x*factor+2*p1*x*y+p2*(r+2*x*x))+K[0,2],K[1,1]*(y*factor+p1*(r+2*y*y)+2*p2*x*y)+K[1,2]])
for label,center in [('baseline',old),('isolation',old),('candidate',new)]:
 out=read(R/'focus_rev02'/label/'stdout.json');err=float(np.max(np.abs(center-out['model_center'])));maxerr=max(maxerr,err)
 assert err<2e-15 and abs(yaw-out['yaw'])<2e-15
 assert out['actual_pnp_position_difference']==0 and out['actual_pnp_quaternion_difference']==0
 angles=[yaw,yaw+math.pi/2,yaw+math.pi,yaw-math.pi/2]
 centers=[center+.2*np.array([math.cos(t),math.sin(t),0])for t in angles]
 idx=min(range(4),key=lambda i:np.linalg.norm(centers[i]-p));gap=float(np.linalg.norm(centers[idx]-p))
 assert abs(gap-out['min_four_board_center_gap_m'])<2e-15
 rot=rz(yaw+[math.pi,-math.pi/2,0,math.pi/2][idx])@ry(math.pi/12)
 yaxis,zaxis=rot[:,1],rot[:,2];corners=[centers[idx]+sy*.0675*yaxis+sz*.028*zaxis for sy,sz in [(1,1),(-1,1),(-1,-1),(1,-1)]]
 pred=np.array([project(c)for c in corners]);rms=float(np.sqrt(np.sum((pred-meas)**2)/4));diff=abs(rms-out['corner_vector_rms_px']);assert diff<1e-4
 results[label]={'independent_center':center.tolist(),'independent_four_set_nearest_gap_m':gap,'independent_float64_pixel_vector_rms':rms,'cpp_float32_projection_rms':out['corner_vector_rms_px'],'float64_vs_source_float32_rms_delta_px':diff,'nearest_model_index_not_physical_id':idx}
# Every trace result agrees with source-solved p/q and selected center. No GT file loaded.
for label in ['isolation','candidate']:
 evt=next(json.loads(l)for l in (R/'focus_rev02'/label/'stderr.jsonl').open()if json.loads(l).get('event')=='init_geometry')
 assert evt['pnp_p']==rec['armors3d'][0]['p'] and evt['pnp_q']==rec['armors3d'][0]['q']
 assert evt['orig_count']==evt['alt_count']==1
r={'verdict':'PASS_SOURCE_AND_SINGLE_FRAME_MECHANISM_ONLY','source_files_and_binaries_checked':sum(len(m[g])for g in ['files','binaries']),'drift':drift,'diff_matches':True,'input_and_original_reset_exact':True,'actual_source_pnp_outputs_match_recorded':True,'geometry':results,'max_center_reconstruction_error_m':maxerr,'helper_author_log':(R/'helper_unit.log').read_text().strip(),'scope':'No GT, no independent native/inference/render replay; independent quaternion/horizontal/four-board/Brown formula on saved actual source output. Does not establish reversals, stable tracking, fire or closed-loop improvement.','hashes':{str(p.relative_to(W)):sha(p)for p in [R/'CONTRACT.md',R/'FOCUS_IDENTITY_AMENDMENT.json',R/'FOCUS_REV02_PRECOMPILE_SEAL.json',R/'focus_main_rev02.cpp',R/'BUILD_MANIFEST_REV02.json',R/'FOCUS_INPUT.json',R/'FOCUS_RESULT_REV02.json',R/'CANDIDATE_VS_T2.patch',R/'source/module/tracker/horizontal_initialization.hpp',R/'source/module/tracker/model/robot.cpp',Path(__file__)]}}
(O/'SOURCE_FOCUS_REVIEW.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
