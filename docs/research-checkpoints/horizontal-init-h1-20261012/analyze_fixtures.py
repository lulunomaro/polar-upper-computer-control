from pathlib import Path
import json,math
import numpy as np
from geometry import source_geometry,PERMUTATIONS
R=Path(__file__).resolve().parent;W=R.parent
paths={'t2':W/'autoaim-adjacent-visibility-recovery-v1/prerequisites_rev02/motion_baseline/events.jsonl','isolation':R/'fixtures/motion_isolation/events.jsonl','candidate':R/'fixtures/motion_candidate/events.jsonl'}
rows={};counts={}
for v,p in paths.items():
 a={};events={}
 for l in p.open():
  if l.startswith('{'):
   e=json.loads(l);n=e['event'];events[n]=events.get(n,0)+1;continue
  x=l.strip().split(',')
  if len(x)==15 and x[0].isdigit():a[(int(x[0]),float(x[1]),int(x[2]))]=[float(z)for z in x[3:]]
 rows[v]=a;counts[v]=events
 if len(a)!=6498:raise RuntimeError('Lost original fixture rows')
if rows['t2']!=rows['isolation']:raise RuntimeError('Fixture isolation state/ready changed')
results=[]
for sc in range(6):
 for w in [0.,4*math.pi,-4*math.pi]:
  item={'scenario':sc,'initial_omega':w,'variants':{}}
  for v,a in rows.items():
   terms={k:[]for k in ['four_center_m2','centroid_x_m2','centroid_y_m2','centroid_z_m2','omega_m2','vx_m2','vy_m2','vz_m2','radius_m2','height_m2']};series=[a[(sc,w,f)]for f in range(361)]
   for f,x in enumerate(series):
    t=f/36;theta=w*t if f<=180 else w*(10-t);ww=w if f<=180 else-w;c=np.array([2.5,.6*math.sin(3*t),-.35]);angles=theta+np.arange(4)*math.pi/2;truth=c+np.column_stack((.23*np.cos(angles),.23*np.sin(angles),np.zeros(4)));pred=source_geometry(x[:11])['centers'];d2=np.sum((pred[:,None,:]-truth[None,:,:])**2,axis=2);error=float(d2[np.arange(4)[None,:],PERMUTATIONS].sum(axis=1).min()/4);dc=pred.mean(axis=0)-c
    for k,z in zip(['four_center_m2','centroid_x_m2','centroid_y_m2','centroid_z_m2','omega_m2','vx_m2','vy_m2','vz_m2','radius_m2','height_m2'],[error,*dc**2,(x[7]-ww)**2,x[3]**2,(x[4]-1.8*math.cos(3*t))**2,x[5]**2,((x[8]-.23)**2+(x[9]-.23)**2)/2,(x[10]/2)**2]):terms[k].append(float(z))
   item['variants'][v]={'frames':len(series),'rmse':{k.replace('_m2',''):math.sqrt(sum(vals)/len(vals))for k,vals in terms.items()},'max_abs':{k.replace('_m2',''):math.sqrt(max(vals))for k,vals in terms.items()},'ready_total':sum(x[11]for x in series),'ready181_216':sum(series[f][11]for f in range(181,217)),'first_correct_sign_after_reversal':next((f for f,x in enumerate(series)if f>=181 and x[7]*(-w)>0),None),'frame185_omega_abs_error':abs(series[185][7]+w),'transient179_195':{str(f):series[f]for f in range(179,196)}}
  results.append(item)
new_delays=[]
for x in results:
 if x['initial_omega']==0:continue
 b=x['variants']['t2']['first_correct_sign_after_reversal'];c=x['variants']['candidate']['first_correct_sign_after_reversal']
 if b is not None and(c is None or c>b):new_delays.append({'scenario':x['scenario'],'initial_omega':x['initial_omega'],'t2':b,'candidate':c})
out={'scope':'18 old synthetic motion cases, all6498frames; state geometry/correct-sign transients, never physical plate ID certification','isolation_exact':True,'new_reversal_delays':new_delays,'events':counts,'cases':results,'old_accuracy_assertions':json.loads((R/'FIXTURE_RUNS.json').read_text())}
with(R/'FIXTURE_COMPARISON.json').open('x')as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
print(json.dumps({'cases':18,'frames':6498,'new_reversal_delays':new_delays},indent=2))
