"""Read-only checks of immutable original XML/image geometry and preprocessing."""
from pathlib import Path
import sys,json,hashlib
import cv2,mujoco,numpy as np
R=Path(__file__).resolve().parent;S=R.parent/'near20-single-simulation-v1'
profile=json.loads((S/'RENDER_PREREGISTRATION.json').read_text())['camera'];K=np.array(profile['K']);D=np.array(profile['distortion'])
rows=[]
for name in ['center20','center30','center50']:
 m=mujoco.MjModel.from_xml_path(str(S/'frames'/(name+'.xml')));d=mujoco.MjData(m);mujoco.mj_forward(m,d)
 cid=m.camera('lens').id;bid=m.body('single_plate').id;normal=d.xmat[bid].reshape(3,3)[:,0];center=d.xpos[bid];camera=d.cam_xpos[cid]
 face=center+normal*.0015;core=center+normal*.006
 points=np.array([[.006,-.0675,.028],[.006,.0675,.028],[.006,.0675,-.028],[.006,-.0675,-.028]])@d.xmat[bid].reshape(3,3).T+center
 optical=(d.cam_xmat[cid].reshape(3,3).T@(points-camera).T).T*np.array([1,-1,-1])
 uv=cv2.projectPoints(optical,np.zeros(3),np.zeros(3),K,D)[0].reshape(4,2)
 image=cv2.imread(str(S/'frames'/(name+'.png')));blue=(image[:,:,0].astype(int)>image[:,:,2].astype(int)+60)&(image[:,:,0]>160)
 n,labels,stats,_=cv2.connectedComponentsWithStats(blue.astype(np.uint8),8)
 components=[dict(x=int(x),y=int(y),width=int(w),height=int(h),area=int(a)) for x,y,w,h,a in stats[1:] if a>=50]
 widths=uv.max(axis=0)-uv.min(axis=0)
 rows.append(dict(name=name,
  camera_world_position=camera.tolist(),body_center_world=center.tolist(),normal_world=normal.tolist(),
  lens_to_face_signed_normal_m=float((camera-face)@normal),lens_to_core_axis_signed_normal_m=float((camera-core)@normal),near_clip_m=float(m.vis.map.znear*m.stat.extent),
  true_optical_tips=uv.tolist(),span_raw_px=widths.tolist(),span_input640_px=(widths*4/9).tolist(),input_width_fraction=float(widths[0]/1440),
  visible_blue_components=components,physical_point_depth_range_m=[float(optical[:,2].min()),float(optical[:,2].max())]))
(R/'ORIGINAL_GEOMETRY_AUDIT.json').open('x').write(json.dumps(dict(cases=rows,calibration_association=profile['calibration_resolution_association'],
 preprocessing=dict(original_resolution=[1440,1080],input_tensor=[640,640],scaled_image=[640,480],offset=[0,0],bottom_padding=160,scale=4/9,roi=False),
 color_chain='MuJoCo RGB -> cv2 RGB2BGR PNG -> imread BGR -> OpenVINO BGR2RGB /255',
 appearance='Generic arc-mesh numeral 3; approximate AM02 geometry; uncalibrated materials/emission; no measured focus/blur/exposure response/noise'),indent=2))
print(json.dumps(rows,indent=2))
