from pathlib import Path
import json,math,runpy,numpy as np
O=Path(__file__).resolve().parent;env=runpy.run_path(str(O/'verify_projection.py'));R=env['R'];j=env['j'];camworld=env['camworld'];origin=env['origin'];project=env['project'];rows=[]
def rz(a):return np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]])
a=math.pi/12;ry=np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
obs=np.array(j['raw_armors2d'][1]['corners'])[[0,3,1,2]];assert j['raw_armors2d'][1]['color']==2
for variant,data in j['variants'].items():
 prior=np.array(data['predicted_prior_state']);q=rz(prior[6]);centers=[prior[:3]+q@np.array(x) for x in [(prior[8],0,0),(0,prior[9],prior[10]),(-prior[8],0,0),(0,-prior[9],prior[10])]];boards=[]
 for k,(c,delta)in enumerate(zip(centers,[math.pi,-math.pi/2,0,math.pi/2])):
  rot=rz(delta)@q@ry;normal=-rot[:,0];v=camworld-(origin+c);angle=math.degrees(math.acos(float(np.clip(normal@v/np.linalg.norm(v),-1,1))));pts=[origin+c+rot@np.array([0,y,z]) for y in [.0675,-.0675]for z in [.028,-.028]];uv=project(pts);sq=float(np.sum((obs-uv)**2));reported=data['all_prior_board_projections_and_visibility'][k];assert abs(angle-reported['prior_facing_angle_deg'])<1e-10 and abs(sq-reported['blue_eight_coordinate_squared_error_px2'])<.2
  boards.append({'board':k,'facing_deg':angle,'complete_prior_visible':angle<70,'partial_prior_visible':70<=angle<90,'squared_pixel_error':sq})
 selected=[b for b in boards if b['complete_prior_visible']];best=min(boards,key=lambda b:b['squared_pixel_error']);assert len(selected)==1 and selected[0]['board']==2 and best['board']==3 and best['facing_deg']>=90
 residuals=[]
 for update in data['sequential_updates']:
  residual=np.array(update['actual_same_blue_measurement_px'])-np.array(update['prediction_before_this_sequential_update_px']);assert np.max(abs(residual-update['logged_innovation_px']))<1e-12;residuals.append(residual.tolist())
 rows.append({'variant':variant,'boards':boards,'selected_complete_board':2,'closest_pixel_hypothesis':3,'closest_rejected_by_backface':True,'logged_sequential_innovations':residuals})
out={'status':'PASS_HARD_VISIBILITY_EXCLUDES_CLOSER_MODEL_HYPOTHESIS_ON_ONE_FRAME','variants':rows,'source_policy':'complete requires both visible; partial-view alternate requires XOR; >=90 degrees has neither and is excluded','limits':['Closest projection is a counterfactual model hypothesis, not proven physical correspondence or repaired performance.','Large first sequential residual is verified, not an aggregate error for all image observations.']};(O/'VISIBILITY_REVIEW.json').write_text(json.dumps(out,indent=2)+'\n');print('VISIBILITY_PASS')
