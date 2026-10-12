# Evaluation-only projection of the frozen kinematic fixture at this one exposure.
from pathlib import Path
import ast,json,math,sys,hashlib
import numpy as np
import cv2
R=Path(__file__).resolve().parent;W=R.parent
j=json.loads((R/'RECONSTRUCTED_234.json').read_text());K=np.array(j['K']).reshape(3,3);D=np.array(j['D']);camp=np.array(j['camera_p_m']);pitch=math.pi/12
# Reuse exactly the already log-validated pure projection helper, without running its I/O.
tree=ast.parse((R/'reconstruct_234.py').read_text());functions=ast.Module(body=[n for n in tree.body if isinstance(n,ast.FunctionDef)],type_ignores=[]);exec(compile(functions,'validated_projection_helpers','exec'))
camq=quat(j['camera_q_wxyz']);blue=next(x for x in j['raw_armors2d']if x['color']==2);measurements={4:np.array([*blue['corners'][0],*blue['corners'][3]]),5:np.array([*blue['corners'][1],*blue['corners'][2]])}
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'));from dynamic_revision.motion import motion_spec,sample_at_ns
casefile=W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071/case.json';spec=motion_spec(json.loads(casefile.read_text()));truth=sample_at_ns(spec,j['exposure_ns']);req=next(json.loads(l)for l in(W/'autoaim-angular-continuous-q-candidate-v1/inputs/development03.jsonl').open()if json.loads(l)['control_time_ns']==j['control_ns']);own=req['frame']['own']
# Wrapper uses full world orientation and pivot-relative coordinates; do NOT remove tiny chassis yaw.
if any(spec.plate_height_offsets_m):raise RuntimeError('This evaluator supports this fixed equal-height case03 only')
origin=np.array(own['yaw_origin_world_m']);center=np.array([spec.distance_m,spec.center_y_m,spec.center_z_m+truth['center_lift_m']+spec.plate_local_z_m])-origin
state=[*center,0,0,truth['center_vz_m_s'],truth['theta_rad'],truth['omega_rad_s'],.31,.26,0]
bars,boards=geometry(state);matches=[]
for a in j['raw_armors2d']:
 obs=np.array(a['corners']);mleft=np.array([*obs[0],*obs[3]]);mright=np.array([*obs[1],*obs[2]]);errors=[]
 for i in range(4):
  residual=np.r_[mleft-bars[2*i],mright-bars[2*i+1]];errors.append({'physical_plate_index':i,'eight_coordinate_residual_px':residual.tolist(),'squared_error_px2':float(residual@residual),'coordinate_RMS_px':float(np.sqrt(np.mean(residual**2)))})
 best=min(errors,key=lambda e:e['squared_error_px2']);matches.append({'detector_color':a['color'],'detector_id':a['id'],'confidence':a['confidence'],'best_single_frame_evaluation_match':best,'all_four_physical_plate_errors':errors,'not_used_for_actor_or_generation_gauge':True})
out={'scope':'One-frame analytical fixture/camera projection audit, no inference/render, no changes to existing phase-qualification gate','control_ns':j['control_ns'],'exposure_ns':j['exposure_ns'],'own_origin_world_m':origin.tolist(),'true_state_in_native_coordinate_frame':state,'true_physical_plate_projections':boards,'detection_comparisons':matches,'limitations':['Analytical plant identity and captured own-camera transform are the existing frozen fixture assumptions.','This is one image-frame geometric evaluation, not global detector calibration or a learned/online physical label.','No GT projected coordinate, label, angular rate or score is provided to the actor.','All prior control-stage phase identity blockers remain, not retroactively waived.'],'source_hashes':{str(p):hashlib.sha256(p.read_bytes()).hexdigest()for p in [casefile,R/'RECONSTRUCTED_234.json',R/'reconstruct_234.py',Path(__file__)]}}
(R/'TRUE_PROJECTION_234.json').open('x').write(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))
