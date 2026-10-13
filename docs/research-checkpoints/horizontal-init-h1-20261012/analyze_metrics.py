"""All frozen rows; fixed geometry gate and explanatory component strata. GT offline only."""
from pathlib import Path
import json,math,sys,collections
import numpy as np
import evaluate_geometry as base
from geometry import authoritative_lifecycle
R=Path(__file__).resolve().parent;W=R.parent
from dynamic_revision.motion import motion_spec,sample_at_ns,PLATE_RADII_M,PLATE_YAWS_RAD
base.check_seal();inputs=json.loads((W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json').read_text())['streams'];main=json.loads((R/'RESULT.json').read_text());summaries={x['stream']:x for x in main['streams']};output=[];maxres=0
for stream in inputs:
 name=stream['name'];spec=motion_spec(json.loads(Path(stream['case']).read_text()));summary=summaries[name];data,origins=base.load_stream(stream);cutcontrols={8530000000};exposure_by_control={v['control_ns']:ex for d in data.values()for ex,v in d['commits'].items()}
 for d in data.values():
  for e in d['lifecycle']['authoritative_reinitializations']:cutcontrols.add(e['control_ns'])
 cutcontrols=sorted(cutcontrols);cutex=sorted({exposure_by_control[c]for c in cutcontrols if c in exposure_by_control})
 terms={}
 for label,filename in [('exposure','EXPOSURE_ROWS.json'),('forecast','FORECAST_ROWS.json')]:
  rr=json.loads((R/'results'/name/filename).read_text());values={v:[] for v in data};cuts=cutex if label=='exposure'else cutcontrols
  for row in rr:
   target=row.get('common_target_ns',row['key_ns']);truth=sample_at_ns(spec,target)
   for v in data:
    val=row['values'].get(v,{})
    if 'set'not in val:continue
    s=val['state'];h=val['horizon_s'];perm=val['set']['bijection'];rp=np.array([s[8],s[9],s[8],s[9]]);rq=np.array(PLATE_RADII_M)[perm]
    theta=s[6]+s[7]*h+np.arange(4)*math.pi/2;gtangle=truth['theta_rad']+np.array(PLATE_YAWS_RAD)[perm];angular=float(np.mean(2*rp*rq*(1-np.cos(theta-gtangle))));radius=float(np.mean((rp-rq)**2))
    zp=np.array([0,s[10],0,s[10]])-s[10]/2;zq=np.array(spec.plate_height_offsets_m);zq=(zq-zq.mean())[perm];height=float(np.mean((zp-zq)**2));delta=val['set']['mean_center_offset_m'];xyz=[x*x for x in delta];total=val['set']['four_center_rms_m']**2;res=abs(sum(xyz)+angular+radius+height-total);maxres=max(maxres,res)
    if res>1e-12:raise RuntimeError('Exact decomposition mismatch')
    values[v].append({'key_ns':row['key_ns'],'segment':sum(row['key_ns']>=c for c in cuts),'centroid_x_m2':xyz[0],'centroid_y_m2':xyz[1],'centroid_z_m2':xyz[2],'radius_mismatch_m2':radius,'angular_alignment_m2':angular,'alternating_height_m2':height,'total_m2':total,'centroid_offset_m':delta,'omega_exposure_error_rad_s':s[7]-sample_at_ns(spec,val['model_ns'])['omega_rad_s'],'omega_target_error_rad_s':s[7]-truth['omega_rad_s'],'state_radii_m':s[8:10],'state_hl_m':s[10],'state_vxyz_m_s':s[3:6]})
  def collect(a):
   keys=['centroid_x_m2','centroid_y_m2','centroid_z_m2','radius_mismatch_m2','angular_alignment_m2','alternating_height_m2','total_m2']
   return {'n':len(a),'mean_squared_contributions':{k:sum(x[k]for x in a)/len(a)for k in keys}if a else{},'mean_signed_centroid_offset_m':np.mean([x['centroid_offset_m']for x in a],axis=0).tolist()if a else None,'max_abs_centroid_offset_m':np.max(np.abs([x['centroid_offset_m']for x in a]),axis=0).tolist()if a else None,'omega_exposure_abs_error_rad_s':base.stat([abs(x['omega_exposure_error_rad_s'])for x in a]),'omega_target_abs_error_rad_s':base.stat([abs(x['omega_target_error_rad_s'])for x in a]),'radii_mean_m':np.mean([x['state_radii_m']for x in a],axis=0).tolist()if a else None,'hl_mean_m':float(np.mean([x['state_hl_m']for x in a]))if a else None}
  terms[label]={'cutpoints_ns':cuts,'all':{v:collect(a)for v,a in values.items()},'paired_segments':{str(i):{v:collect([x for x in a if x['segment']==i])for v,a in values.items()}for i in range(len(cuts)+1)}}
  base.dump(R/'results'/name/(label.upper()+'_COMPONENT_ROWS.json'),values)
 # Every control response, same sequence and timestamp input. No new image/native run.
 rr={v:list(base.rows(p/'responses.jsonl'))for v,p in base.runs(name).items()};trans={k:dict(collections.Counter(f"{int(a[k])}->{int(b[k])}"for a,b in zip(rr['t2'],rr['candidate'])))for k in('tracking','should_shoot')};different=sum(a!=b for a,b in zip(rr['t2'],rr['candidate']));changes={}
 for a,b in zip(rr['t2'],rr['candidate']):
  for k in a:
   if a[k]!=b[k]:changes[k]=changes.get(k,0)+1
 life=summary['lifecycle'];nb=len(life['t2']['authoritative_reinitializations']);nc=len(life['candidate']['authoritative_reinitializations']);ni={v:len(l['first_instances'])for v,l in life.items()};b=summary['fixed_t2_horizon']['t2'];c=summary['fixed_t2_horizon']['candidate'];coverage=not c['unavailable'] and summary['exposure']['candidate']['available']==summary['exposure']['t2']['available'];bv=b['set']['four_center_rms_m']['rmse'];cv=c['set']['four_center_rms_m']['rmse'];gate={'coverage':coverage,'no_extra_actual_reinit_or_instance':nc<=nb and ni['candidate']<=ni['t2'],'four_center_forecast_rmse_nonworse':cv<=bv+1e-9,'strictly_lower_rmse':cv<bv}
 output.append({'stream':name,'native_response_count':{v:len(a)for v,a in rr.items()},'different_responses':different,'field_change_counts':changes,'intent_transitions':trans,'lifecycle':life,'decomposition':terms,'gate':gate})
 print(name,{'t2':bv,'candidate':cv,'gate':gate},flush=True)
passed=all(all(x['gate'][k]for k in ['coverage','no_extra_actual_reinit_or_instance','four_center_forecast_rmse_nonworse'])for x in output)and any(x['gate']['strictly_lower_rmse']for x in output)
base.dump(R/'FULL_COMPARISON.json',{'status':'INITIAL_FIXED_CPU_GATE_PASS_PENDING_REVIEW'if passed else'REJECT_INITIAL_FIXED_CPU_PROMOTION','primary_gate_pass':passed,'maximum_decomposition_identity_error_m2':maxres,'streams':output,'scope':'No hits, no closed-loop or original NJUST comparison claim. All7 previously seen fixed inputs, GT analysis only.'});base.check_seal()
