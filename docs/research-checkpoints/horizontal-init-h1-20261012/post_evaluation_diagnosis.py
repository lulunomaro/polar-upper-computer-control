"""Read-only component/guard explanation; no new gate or intervention."""
from pathlib import Path
import json,math
R=Path(__file__).resolve().parent;W=R.parent
paths={'t2':W/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02/motion_baseline/events.jsonl','candidate':R/'fixtures/motion_candidate/events.jsonl'};rows={}
for v,p in paths.items():
 result={};ctx=None;tx=None;full=None;commit=None
 for l in p.open():
  if l.startswith('{'):
   e=json.loads(l)
   if e['event']=='math_input':ctx=(e['scenario'],e['speed'],e['frame'])
   if e['event']=='transaction_decision':tx=e
   if e['event']=='model_correction_commit':commit=e
   if e['event']=='full_model_state' and e['label']=='committed':full=e
  else:
   x=l.strip().split(',')
   if len(x)==15 and x[0].isdigit():
    key=(int(x[0]),float(x[1]),int(x[2]));csv=[float(z)for z in x[3:]]
    if key[0] in(2,5)and key[1]<0 and key[2]in(318,319,320):
     tr=tx['trials'][tx['chosen']];res=[]
     for b in tr['bars']:
      if not b['accepted']:continue
      pred=full['observable'][b['id']][:4];obs=b['upper']+b['lower'];energy=sum((a-c)**2 for a,c in zip(obs,pred))/tx['R'];res.append({'id':b['id'],'energy':energy,'raw_squared_pixel_residual':energy*tx['R']})
     result[str(key)]={'csv':csv,'update_count':full['count'],'consistent':full['consistent'],'Pxy_diag':[full['P'][0],full['P'][12]],'accepted_lightbar_residuals':res,'actual_commit':commit,'R':tx['R']}
 rows[v]=result
comp=json.loads((R/'FULL_COMPARISON.json').read_text());focus=next(x for x in comp['streams']if x['stream']=='dynamic_stage1_04_alternating_plate_heights_3.5m_s131071__old');a=focus['decomposition']['forecast']['all']['t2']['mean_squared_contributions'];b=focus['decomposition']['forecast']['all']['candidate']['mean_squared_contributions'];delta={k:b[k]-a[k]for k in a}
supp=json.loads((R/'RECORDED_SUPPLEMENT_RESULT.json').read_text());life={}
for run in supp['runs']:
 life[run['variant']]=[e for e in run['actual_lifecycle']if e['reason']!='measurement_correction']
out={'scope':'Post-result read-only explanation, not a new gate or unique causal intervention. No threshold or model changed.','noisy_readiness_focus':rows,'existing_posterior_bound':13.2767041359876,'height_case_old_forecast_mean_squared_delta_m2':delta,'height_case_old_conclusion':'Dominated by centroid world-x contribution, not alternating-height mismatch; same initial PnP but old/combined camera histories differ. This does not uniquely prove a calibration or detector error.','recorded_supplement_lifecycle':life,'recorded_reset_counting_note':'The harness keeps two identical model clones. Both gain the same0.17s internal reset; do not count them as two independent scenarios. Explicit end-of-test reinitialization is separate.'}
with(R/'POST_EVALUATION_DIAGNOSIS.json').open('x')as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
print(json.dumps({'04old_component_delta':delta,'guard':{v:{k:[x['energy']for x in a['accepted_lightbar_residuals']]for k,a in rs.items()if ', 319)'in k}for v,rs in rows.items()}},indent=2))
