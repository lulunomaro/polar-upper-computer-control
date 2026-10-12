from pathlib import Path
import json,os,subprocess,math,hashlib
import numpy as np,cv2,mujoco
R=Path(__file__).resolve().parent;B=R.parent/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';cfg=json.loads((R/'RENDER_DETECTION_RESULT.json').read_text());K=np.array(cfg['camera']['K']);D=np.array(cfg['camera']['distortion']);rows=[];libs=B/'deps';env=dict(os.environ,AUTOAIM_CONFIG=str(R/'config.yaml'),RMCS_HEADLESS_SHARE=str(B/'candidate'),ORT_DISABLE_TELEMETRY='1');env['LD_LIBRARY_PATH']=':'.join(str(libs/x)for x in['usr/lib/x86_64-linux-gnu','openvino_cpp/runtime/lib/intel64','openvino_cpp/runtime/3rdparty/tbb/lib']);qdir=R/'exact_geometry';qdir.mkdir()
# Actual immutable scene transforms; nominal optical tips .006,+/-.0675,+/-.028.
for base in cfg['cases']:
 m=mujoco.MjModel.from_xml_path(str(R/'frames'/(base['name']+'.xml')));d=mujoco.MjData(m);mujoco.mj_forward(m,d);bid=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'single_plate');rot=d.xmat[bid].reshape(3,3);center=d.xpos[bid]
 # outward plate local +Y maps screen right at frontal view, so left=-Y.
 pts=np.array([[.006,-.0675,.028],[.006,.0675,.028],[.006,.0675,-.028],[.006,-.0675,-.028]])@rot.T+center
 cvpts=np.column_stack([-pts[:,1],-pts[:,2],pts[:,0]]);uv=cv2.projectPoints(cvpts,np.zeros(3),np.zeros(3),K,D)[0].reshape(4,2).astype(np.float32)
 cases=[(base['name'],uv,[1,0,0,0])]
 if base['name']=='center20':
  for cp in [-60,60]:a=math.radians(cp)/2;cases.append((f'center20_cameraPitch{cp:+}',uv,[math.cos(a),0,math.sin(a),0]))
  for shift in [-.015,-.01,.01,.015]:
   q=cvpts.copy();q[:,0]+=shift;u=cv2.projectPoints(q,np.zeros(3),np.zeros(3),K,D)[0].reshape(4,2).astype(np.float32);cases.append((f'center20_offset{shift:+.3f}',u,[1,0,0,0]))
 for name,u,quat in cases:
  req=json.loads((R/'frames'/(base['name']+'.request.jsonl')).read_text());req['frame']['own']['pitchlink_to_world_quaternion_wxyz']=quat;req['diagnostic_armors']=[{'genre':4,'color':2,'confidence':.9,'corners':u.tolist()}];rp=qdir/(name+'.request.jsonl');rp.write_text(json.dumps(req)+'\n')
  with rp.open()as fi,(qdir/(name+'.response.jsonl')).open('x')as fo,(qdir/(name+'.stderr.log')).open('x')as fe:p=subprocess.run([str(R/'native_single'),str(R/'executor.yaml')],stdin=fi,stdout=fo,stderr=fe,cwd=R,env=env)
  r=json.loads((qdir/(name+'.response.jsonl')).read_text());row=dict(name=name,source_scene=base['name'],face_plane_distance_m=base['actual_plane_distance_m'],core_plane_distance_m=base['luminous_plane_distance_m'],corners=u.tolist(),min_pixel=u.min(axis=0).tolist(),max_pixel=u.max(axis=0).tolist(),response=r,exit=p.returncode);rows.append(row);print(name,r.get('pose_estimated3d'),r.get('frame_stats'),r.get('tracking'))
(R/'EXACT_GEOMETRY_RESULT.json').open('x').write(json.dumps({'cases':rows,'scope':'Fresh native process each. Ideal projected optical tips from actual rendered scene, no detector; paired actual image detections separately retained. Nominal 56mm endpoints vs capsule core axis54.7mm mismatch explicitly retained. No guessed real camera pose.'},indent=2))
