"""Post-result exact algebraic decomposition requested for failure attribution; no tuning."""
from pathlib import Path
import json,math,hashlib,sys
import numpy as np
R=Path(__file__).resolve().parent;W=R.parent;sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'))
from dynamic_revision.motion import motion_spec,sample_at_ns,PLATE_RADII_M,PLATE_YAWS_RAD

inputs=json.load(open(W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json'))['streams'];main=json.load(open(R/'RESULT.json'));summaries={s['stream']:s for s in main['streams']};result=[];maximum=0.
for stream in inputs:
 name=stream['name'];spec=motion_spec(json.load(open(stream['case'])));summary=summaries[name];origins={}
 for v,life in summary['lifecycle'].items():
  for r in life['authoritative_reinitializations']:origins[r['control_ns']]=r
 rowsout={}
 for label,filename in [('exposure','EXPOSURE_ROWS.json'),('forecast','FORECAST_ROWS.json')]:
  rows=json.load(open(R/'results'/name/filename));terms={v:[]for v in ('t2','candidate')};cutpoints=[]
  for control in sorted(origins):
   if label=='forecast':cutpoints.append(control)
   else:
    # Match lifecycle event to actual committed exposure, never to wall clock.
    evpath=(W/'autoaim-adjacent-visibility-recovery-v1/runs'/name/'baseline/events.jsonl')if name=='development03' else(W/'autoaim-observation-conditioned-numeric-v1/runs'/name/'baseline/events.jsonl')
    for line in evpath.open():
     if line.startswith('{'):
      e=json.loads(line)
      if e['event']=='tracker_frame' and e['control_ns']==control:cutpoints.append(e['exposure_ns']);break
  for row in rows:
   target=row.get('common_target_ns',row['key_ns']);gt=sample_at_ns(spec,target)
   for v in terms:
    val=row['values'].get(v)
    if not val or 'set' not in val:continue
    s=val['state'];h=val['horizon_s'];perm=val['set']['bijection'];rp=np.array([s[8],s[9],s[8],s[9]]);rq=np.array(PLATE_RADII_M)[perm]
    predangles=s[6]+s[7]*h+np.arange(4)*math.pi/2;gtangles=gt['theta_rad']+np.array(PLATE_YAWS_RAD)[perm];angle=float(np.mean(2*rp*rq*(1-np.cos(predangles-gtangles))));radius=float(np.mean((rp-rq)**2))
    zpred=np.array([0,s[10],0,s[10]])-s[10]/2;ztruth=np.array(spec.plate_height_offsets_m);ztruth=(ztruth-ztruth.mean())[perm];height=float(np.mean((zpred-ztruth)**2));delta=val['set']['mean_center_offset_m'];translation=[x*x for x in delta]
    total=val['set']['four_center_rms_m']**2;residual=abs(sum(translation)+radius+angle+height-total);maximum=max(maximum,residual)
    if residual>1e-12:raise RuntimeError('Geometry decomposition identity failed')
    terms[v].append({'key_ns':row['key_ns'],'segment':sum(row['key_ns']>=c for c in cutpoints),'centroid_x_m2':translation[0],'centroid_y_m2':translation[1],'centroid_z_m2':translation[2],'radius_mismatch_m2':radius,'angular_alignment_m2':angle,'alternating_height_m2':height,'total_m2':total,'centroid_offset_m':delta})
  def collect(values):
   keys=['centroid_x_m2','centroid_y_m2','centroid_z_m2','radius_mismatch_m2','angular_alignment_m2','alternating_height_m2','total_m2'];avg={k:sum(x[k]for x in values)/len(values) for k in keys}if values else{};return {'n':len(values),'mean_squared_contributions':avg,'sqrt_mean_squared_components_m':{k.removesuffix('_m2'):math.sqrt(max(0,v))for k,v in avg.items()},'mean_signed_centroid_offset_m':np.mean([x['centroid_offset_m']for x in values],axis=0).tolist()if values else None}
  rowsout[label]={'reset_cutpoints_ns':cutpoints,'all':{v:collect(a)for v,a in terms.items()},'paired_segments':{str(i):{v:collect([x for x in a if x['segment']==i])for v,a in terms.items()}for i in range(len(cutpoints)+1)}}
 result.append({'stream':name,'decomposition':rowsout})
out={'status':'EXACT_SQUARED_ERROR_DECOMPOSITION','scope':'Post-result explanatory algebra under the existing complete-set bijection, not a new qualification gate or unique causal intervention. Translation is centroid bias including estimated velocity extrapolation; angular_alignment includes phase and rate forecasts, not just omega.','maximum_identity_residual_m2':maximum,'source_script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),'main_result_sha256':hashlib.sha256((R/'RESULT.json').read_bytes()).hexdigest(),'streams':result}
with (R/'ERROR_CONTRIBUTIONS.json').open('x')as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
print(json.dumps({'maximum_identity_residual_m2':maximum,'development03':result[0]},indent=2))
