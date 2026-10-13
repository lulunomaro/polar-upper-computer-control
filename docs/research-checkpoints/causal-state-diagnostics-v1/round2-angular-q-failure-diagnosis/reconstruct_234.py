from pathlib import Path
import json,math,hashlib,sys
import numpy as np
import cv2
R=Path(__file__).resolve().parent;W=R.parent;rows=json.loads((R/'FOCUSED_GAIN_ROWS.json').read_text());r=next(x for x in rows if x['control_ns']==2340000000)
all_events=[json.loads(l)for l in(R/'replay/events.jsonl').open()if l.startswith('{')];tr=next(x for x in all_events if x['event']=='transaction_decision'and x['control_ns']==2340000000);fr=next(x for x in all_events if x['event']=='tracker_frame'and x['control_ns']==2340000000)
def quat(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1.]])
def ry(a):return np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
camq=quat(tr['camera_q']);camp=np.array(tr['camera_p']);K=np.array(tr['K']).reshape(3,3);D=np.array(tr['D']);pitch=math.pi/12
blue=[a for a in fr['armors2d']if a['id']==4 and a['color']==2]
if len(blue)!=1:raise RuntimeError('This exact frame no longer has one eligible BLUE armor')
b=blue[0];measurements={4:np.array([*b['corners'][0],*b['corners'][3]]),5:np.array([*b['corners'][1],*b['corners'][2]])}
def geometry(state):
 center=np.array(state[:3]);a=state[6];rf,rl,hl=state[8:11];q=rz(a);px=q[:,0];py=q[:,1];centers=[center+rf*px,center+rl*py+[0,0,hl],center-rf*px,center-rl*py+[0,0,hl]];deltas=[math.pi,-math.pi/2,0,math.pi/2];bars=[];boards=[]
 for i,(c,d)in enumerate(zip(centers,deltas)):
  rot=rz(d)@q@ry(pitch);y=rot[:,1];z=rot[:,2];face=-rot[:,0];tocam=(camp-c)/np.linalg.norm(camp-c);yaw=math.acos(np.clip(face@tocam,-1,1));vis='full'if yaw<math.radians(70)else('partial'if yaw<math.pi/2 else'not_front_visible');board=[]
  for sign in[1,-1]:
   upper=c+sign*.135/2*y+.056/2*z;lower=c+sign*.135/2*y-.056/2*z;pts=[]
   for p in[upper,lower]:
    cros=camq.T@(p-camp);pts.append([-cros[1],-cros[2],cros[0]])
   uv=cv2.projectPoints(np.array(pts,dtype=np.float32),np.zeros(3),np.zeros(3),K,D)[0].reshape(-1).astype(float);bars.append(uv);board.append(uv.tolist())
  boards.append({'model_board':i,'prior_facing_angle_deg':math.degrees(yaw),'prior_visibility':vis,'lightbars_upper_lower_px':board,'blue_eight_coordinate_squared_error_px2':float(np.sum((bars[-2]-measurements[4])**2)+np.sum((bars[-1]-measurements[5])**2))})
 return bars,boards
variants={};maxerr=0
for v,rr in r['variants'].items():
 us=rr['selected_trial_updates'];details=[]
 for u in us:
  idx=u['model_lightbar'];pred,boards=geometry(u['prior_state']);m=measurements[idx];reconstructed=m-pred[idx];error=float(np.max(np.abs(reconstructed-np.array(u['innovation_px']))));maxerr=max(maxerr,error)
  details.append({'model_lightbar':idx,'actual_same_blue_measurement_px':m.tolist(),'prediction_before_this_sequential_update_px':pred[idx].tolist(),'logged_innovation_px':u['innovation_px'],'reconstructed_innovation_px':reconstructed.tolist(),'reconstruction_error_px':error,'omega_gain_rad_s_per_px':u['omega_gain_rad_s_per_px'],'omega_correction_rad_s':u['omega_correction_rad_s'],'raw_gain_omega_correction_rad_s':u['raw_gain_omega_correction_rad_s'],'omega_clamp_residual_rad_s':u['omega_clamp_residual_rad_s'],'normalized_innovation_squared':u['normalized_innovation_squared']})
 final,boardsfinal=geometry(us[-1]['posterior_state']);post=[]
 for u in us:
  idx=u['model_lightbar'];res=measurements[idx]-final[idx];energy=float(res@res/40);post.append({'model_lightbar':idx,'final_prediction_px':final[idx].tolist(),'final_residual_px':res.tolist(),'energy_residual_squared_over_R':energy,'output_consistency_bound':13.2767041359876,'consistent':energy<=13.2767041359876})
 variants[v]={'predicted_prior_state':us[0]['prior_state'],'all_prior_board_projections_and_visibility':geometry(us[0]['prior_state'])[1],'sequential_updates':details,'final_posterior_state':us[-1]['posterior_state'],'post_all_updates_residuals':post,'logged_consistent':rr['commit']['correction_consistent'],'logged_association_candidates':rr['association_candidates']}
if maxerr>1e-3:raise RuntimeError('Independent forward projection differs from logged innovation >.001px')
# Fixed-row counterexample to blanket rollback: keep every inconsistent frame.
tl=json.loads((R/'ALL_OMEGA_TIMELINE.json').read_text());groups=[]
for v in['t2','candidate']:
 for consistent in [True,False]:
  rs=[x for x in tl if x[v+'_consistent']==consistent];prior=[x[v+'_omega_before']-x['true_omega_rad_s']for x in rs];post=[x[v+'_omega_after']-x['true_omega_rad_s']for x in rs];groups.append({'variant':v,'correction_consistent':consistent,'n':len(rs),'prior_omega_rmse_rad_s':math.sqrt(sum(z*z for z in prior)/len(rs)),'posterior_omega_rmse_rad_s':math.sqrt(sum(z*z for z in post)/len(rs)),'updates_closer_to_GT':sum(abs(a)<abs(b)for a,b in zip(post,prior)),'scope':'Descriptive same-prior one-step diagnostic only, not recursively replayed rollback candidate'})
source_paths=[W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/utility/math/robot.cpp',W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/utility/math/reprojection.cpp',W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/utility/robot/armor.hpp',W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/module/tracker/observation_consistency.hpp',W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/kernel/tracker.cpp',W/'association-transaction-candidate/LEGAL_REVERSAL_PRIOR_VALIDITY.json',W/'association-transaction-candidate/LEGAL_REVERSAL_TRANSIENT.json',W/'association-trusted-prior-candidate/PREREGISTERED_CONTRACT.md']
x={'status':'PASS_RECONSTRUCTED_ACTUAL_234_MEASUREMENT_PREDICTION_RESIDUAL','control_ns':r['control_ns'],'exposure_ns':r['exposure_ns'],'raw_armors2d':fr['armors2d'],'raw_armors3d':fr['armors3d'],'color_enum':{'0':'DARK','1':'RED','2':'BLUE','3':'MIX'},'eligible_same_BLUE_measurement_count':len(blue),'camera_q_wxyz':tr['camera_q'],'camera_p_m':tr['camera_p'],'K':tr['K'],'D':tr['D'],'both_variants_same_blue_pixel_input_verified_by_single_eligible_armor_and_fixed_assignment':True,'max_forward_projection_vs_logged_innovation_error_px':maxerr,'variants':variants,'blanket_inconsistency_rollback_counterevidence':groups,'remaining_gap':'This verifies the selected model projection and actual pixel association, not which physical GT plate each image detection represents. Do not label DARK as a valid enemy or a false detector output without further correspondence evidence.','source_hashes':{str(p):hashlib.sha256(p.read_bytes()).hexdigest()for p in source_paths}}
(R/'RECONSTRUCTED_234.json').open('x').write(json.dumps(x,indent=2)+'\n');print(json.dumps({k:v for k,v in x.items()if k not in ['variants','raw_armors2d','raw_armors3d','source_hashes']},indent=2))
for v,z in variants.items():print(v,'boards',[(p['model_board'],p['prior_visibility'],round(p['prior_facing_angle_deg'],2),round(p['blue_eight_coordinate_squared_error_px2'],2))for p in z['all_prior_board_projections_and_visibility']],'final_energy',[p['energy_residual_squared_over_R']for p in z['post_all_updates_residuals']])
