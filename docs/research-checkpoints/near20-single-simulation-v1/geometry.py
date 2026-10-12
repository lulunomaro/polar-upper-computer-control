from pathlib import Path
import sys,json,math,hashlib,os,subprocess
import numpy as np,cv2,yaml
R=Path(__file__).resolve().parent;W=R.parent;B=W/'autoaim-benchmark-repro-timing-v4-latest';sys.path.insert(0,str(B/'vendor'))
from rm_match.camera_profile import SourceCameraProfile
p=SourceCameraProfile(overscan_pixels=64);K=p.K;D=np.array(p.distortion);C=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
pts=np.array([[-.0675,-.028,0],[.0675,-.028,0],[.0675,.028,0],[-.0675,.028,0]])
def ry(d):
 a=math.radians(d);return np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
def rz(d):
 a=math.radians(d);return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1.]])
def inside(q,m):return bool(np.isfinite(q).all()and(q[:,0]>=m).all()and(q[:,0]<=1439-m).all()and(q[:,1]>=m).all()and(q[:,1]<=1079-m).all())
def project(d,x,pitch=15,yaw=0):
 rot=C.T@rz(yaw)@ry(pitch)@C;trans=np.array([x,0,d]);q=cv2.projectPoints(pts,cv2.Rodrigues(rot)[0],trans,K,D)[0].reshape(4,2).astype(np.float32);return q,rot,trans
# Fixed finite cases, sealed before native execution.
cases=[]
for d in [.2,.3,.5]:
 for x in [-.02,0,.02]:cases.append(dict(name=f'd{d:.2f}_x{x:+.3f}_p15',d=d,x=x,pitch=15,yaw=0,camera_pitch=0))
for x in [-.015,.015]:cases.append(dict(name=f'd0.20_x{x:+.3f}_p15',d=.2,x=x,pitch=15,yaw=0,camera_pitch=0))
for yaw in [-30,30]:cases.append(dict(name=f'd0.20_yaw{yaw:+}',d=.2,x=0,pitch=15,yaw=yaw,camera_pitch=0))
for pitch in [-60,-30,0,55,60]:cases.append(dict(name=f'd0.20_pitch{pitch:+}',d=.2,x=0,pitch=pitch,yaw=0,camera_pitch=0))
for cp in [-60,60]:cases.append(dict(name=f'd0.20_same2d_cameraPitch{cp:+}',d=.2,x=0,pitch=15,yaw=0,camera_pitch=cp))
cv2.imwrite(str(R/'blank.png'),np.zeros((1080,1440,3),np.uint8))
def frame(path,ns,cp=0):
 a=math.radians(cp)/2
 return {'schema':'rmcs-mujoco-actor-frame-v1','exposure_timestamp_ns':ns,'image':{'encoding':'bgr8','path':str(path),'width':1440,'height':1080,'stride_bytes':4320,'bytes':4665600},'camera':dict(fx=p.fx,fy=p.fy,cx=p.cx,cy=p.cy,distortion=list(p.distortion)),'own':{'pitchlink_to_world_quaternion_wxyz':[math.cos(a),0,math.sin(a),0],'pitchlink_angular_velocity_local_rad_s':[0,0,0],'camera_position_pitchlink_m':[0,0,0]},'own_team':'red'}
req=[];rows=[]
for i,c in enumerate(cases):
 q,rot,t=project(c['d'],c['x'],c['pitch'],c['yaw']);ns=1_000_000_000+i*30_000_000
 # Check all raw IPPE branches with same original three pruning predicates.
 ok,rv,tv,err=cv2.solvePnPGeneric(pts[[0,3,2,1]].astype(np.float32),q[[0,3,2,1]],K,D,flags=cv2.SOLVEPNP_IPPE)
 branches=[]
 for r,tt,e in zip(rv,tv,err):
  rr=cv2.Rodrigues(r)[0];ros=C@rr@C.T;odom=ry(c['camera_pitch'])@ros;pitch=math.asin(np.clip(-odom[2,0],-1,1));backdot=float((ros@np.array([1,0,0]))@(C@tt[:,0]/np.linalg.norm(tt)))
  branches.append(dict(z=float(tt[2,0]),backdot=backdot,odom_pitch_deg=math.degrees(pitch),pitch_gate=abs(pitch-math.radians(15))<=math.radians(40),error=float(e[0])))
 n=rot@np.array([0,0,-1.]);row=dict(c,unit='metre',distance_definition='board centre optical Z; centred case lens-to-plane normal distance differs by cos(pitch/yaw), frontal-normal case exact .20m; actual measured test plane angle unknown',center_ray_m=float(np.linalg.norm(t)),normal_plane_distance_m=float(abs(n@t)),corners=q.tolist(),min_corner_depth_m=float((pts@rot.T+t)[:,2].min()),projected_width_px=float(np.ptp(q[:,0])),inside_image=inside(q,0),inside_tracker_margin=inside(q,10),raw_ippe_branches=branches)
 rows.append(row);req.append({'control_time_ns':ns,'time_s':ns/1e9,'frame':frame(R/'blank.png',ns,c['camera_pitch']),'diagnostic_armors':[{'genre':8,'color':2,'confidence':.9,'corners':q.tolist()}]})
(R/'GEOMETRY_INPUT.json').open('x').write(json.dumps({'camera':p.manifest(),'cases':rows,'unit_note':'Synthetic corners, no detector; original PnP/tracker then run. No GT enters runtime except explicit manufactured measurement.'},indent=2));(R/'geometry_requests.jsonl').open('x').write(''.join(json.dumps(x)+'\n'for x in req))
print('prepared',len(rows));
if __name__=='__main__':
 env=dict(os.environ,AUTOAIM_CONFIG=str(R/'config.yaml'),ORT_DISABLE_TELEMETRY='1',RMCS_HEADLESS_SHARE=str(B/'headless_rebuild/candidate'))
 libs=B/'headless_rebuild/deps';env['LD_LIBRARY_PATH']=':'.join(str(libs/x)for x in['usr/lib/x86_64-linux-gnu','openvino_cpp/runtime/lib/intel64','openvino_cpp/runtime/3rdparty/tbb/lib'])
 with(R/'geometry_requests.jsonl').open()as fi,(R/'geometry_responses.jsonl').open('x')as out,(R/'geometry_stderr.log').open('x')as err:p1=subprocess.run([str(R/'native_single'),str(R/'executor.yaml')],stdin=fi,stdout=out,stderr=err,cwd=R,env=env)
 print('native exit',p1.returncode)
 out=[json.loads(x)for x in(R/'geometry_responses.jsonl').read_text().splitlines()]
 for r,o in zip(rows,out):print(r['name'],o.get('pose_estimated3d'),o.get('frame_stats'),o.get('tracking'))
 (R/'GEOMETRY_RESULT.json').open('x').write(json.dumps({'exit':p1.returncode,'count':len(out),'rows':[dict(case=r,response=o)for r,o in zip(rows,out)]},indent=2))
