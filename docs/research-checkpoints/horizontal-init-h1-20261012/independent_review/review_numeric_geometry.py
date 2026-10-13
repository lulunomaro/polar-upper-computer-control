"""Independent saved-state and analytic-center evaluator. Never drives an actor."""
from pathlib import Path
import json,hashlib,math,itertools,collections
import numpy as np
W=Path(__file__).resolve().parent.parent;R=W/'autoaim-horizontal-init-candidate-v1';O=Path(__file__).resolve().parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
streams=read(W/'autoaim-angular-continuous-q-candidate-v1/INPUTS.json')['streams'];summary=read(R/'RESULT.json');perms=np.array(list(itertools.permutations(range(4))))
def events(path):
 for line in path.open():
  if line.startswith('{'):yield json.loads(line)
def truth(case,ns):
 t=ns/1e9;c=case['trajectory'];k=2*math.pi*c['rotation_frequency_hz'];phase=c['rotation_phase_rad']
 theta=case['initial_target_yaw_rad']+c['rotation_rate_bias_rad_s']*t+(c['rotation_rate_amplitude_rad_s']/k*(math.cos(phase)-math.cos(k*t+phase))if k else 0.)
 a=theta+np.array([0,math.pi/2,math.pi,-math.pi/2]);rad=np.array([.31,.26,.31,.26]);z=.35+c['vertical_amplitude_m']*math.sin(2*math.pi*c['vertical_frequency_hz']*t+c['vertical_phase_rad'])+np.array(c['plate_height_offsets_m'])
 return np.column_stack((case['distance_m']+rad*np.cos(a),-1.8+rad*np.sin(a),z))
def model(s,dt,origin):
 s=np.array(s);a=s[6]+s[7]*dt+np.array([0,math.pi/2,math.pi,3*math.pi/2]);r=s[[8,9,8,9]]
 return s[:3]+s[3:6]*dt+origin+np.column_stack((r*np.cos(a),r*np.sin(a),[0,s[10],0,s[10]]))
def lifecycle(ev):
 seen={};initial=0;reset=[]
 for e in ev:
  if e.get('genre')!=4 or e.get('speculative') or not e.get('accepted') or e['event']not in ('model_initialization','model_correction_commit'):continue
  instance=e['instance_epoch'];basis=e['basis_epoch']
  if instance not in seen:initial+=1
  elif basis!=seen[instance]:reset.append({'control_ns':e['control_ns'],'reason':e['reason'],'from':seen[instance],'to':basis})
  seen[instance]=basis
 return {'initializations':initial,'resets':reset}
allrows=[];nvalues=0;maxmetricdiff=0;hashes={}
for stream,declared in zip(streams,summary['streams']):
 name=stream['name'];assert name==declared['stream'];case=read(stream['case']);origins={};latest=None
 for line in Path(stream['requests']).open():
  q=json.loads(line)
  if q.get('frame'):latest=np.array(q['frame']['own']['yaw_origin_world_m'])
  if latest is not None:origins[q['control_time_ns']]=latest
 models={};fires={};life={}
 for v in ['t2','candidate']:
  b=(W/'autoaim-adjacent-visibility-recovery-v1'if name=='development03'else W/'autoaim-observation-conditioned-numeric-v1')/'runs'/name/'baseline'if v=='t2'else R/'runs'/name/'candidate'
  ee=list(events(b/'events.jsonl'));frames={e['control_ns']:e for e in ee if e['event']=='tracker_frame'}
  models[v]={frames[e['control_ns']]['exposure_ns']:(e,origins[e['control_ns']])for e in ee if e['event']=='full_model_state'and e['label']=='committed'and e['genre']==4}
  fires[v]={e['control_ns']:e for e in ee if e['event']=='fire_horizon'};life[v]=lifecycle(ee)
  response=[json.loads(l)for l in (b/'responses.jsonl').open()];assert len(response)==2501 and all(len(q)==21 and q['inference_calls']==0 and q['detector_executed']is False for q in response)
  hashes[str((b/'responses.jsonl').relative_to(W))]=sha(b/'responses.jsonl')
 rec={'stream':name,'lifecycle':life,'metrics':{}}
 for filename,key in [('EXPOSURE_ROWS.json','exposure'),('FORECAST_ROWS.json','fixed_t2_horizon')]:
  path=R/'results'/name/filename;rows=read(path);hashes[str(path.relative_to(W))]=sha(path);values={v:[]for v in models};bias={v:[]for v in models};missing={v:[]for v in models}
  for row in rows:
   target=row.get('common_target_ns',row['key_ns'])
   if key=='fixed_t2_horizon':
    f=fires['t2'][row['key_ns']];assert target==f['model_ns']+round((f['increment']+f['iterations'][-1]['time_in'])*1e9)
   gt=truth(case,target)
   for v in models:
    x=row['values'][v]
    if 'set'not in x:missing[v].append(row['key_ns']);continue
    full,origin=models[v][x['model_ns']];assert x['state']==full['state'];dt=(target-x['model_ns'])/1e9;assert dt==x['horizon_s']
    pred=model(full['state'],dt,origin);d2=np.sum((pred[:,None,:]-gt[None,:,:])**2,axis=2);cost=d2[np.arange(4)[None,:],perms].sum(axis=1);idx=int(np.argmin(cost));rms=math.sqrt(float(cost[idx])/4)
    delta=abs(rms-x['set']['four_center_rms_m']);maxmetricdiff=max(maxmetricdiff,delta);assert delta<2e-12
    assert perms[idx].tolist()==x['set']['bijection'];values[v].append(rms);bias[v].append((pred.mean(axis=0)-gt.mean(axis=0)).tolist());nvalues+=1
  rec['metrics'][key]={}
  for v in models:
   val=values[v];rmse=math.sqrt(sum(x*x for x in val)/len(val));expected=declared[key][v];assert len(val)==expected['available']and missing[v]==expected['unavailable'];assert abs(rmse-expected['set']['four_center_rms_m']['rmse'])<2e-12
   rec['metrics'][key][v]={'denominator':len(rows),'available':len(val),'missing':missing[v],'rmse_m':rmse,'max_m':max(val),'mean_signed_center_offset_m':np.mean(bias[v],axis=0).tolist()}
 rec['nondegradation_pass']=rec['metrics']['fixed_t2_horizon']['candidate']['rmse_m']<=rec['metrics']['fixed_t2_horizon']['t2']['rmse_m']+1e-9
 allrows.append(rec)
r={'status':'FAIL_PREREGISTERED_PER_STREAM_NONDEGRADATION','verified_center_metric_values':nvalues,'max_independent_metric_difference_m':maxmetricdiff,'streams':allrows,'passed_primary_nondegradation':sum(x['nondegradation_pass']for x in allrows),'total_streams':len(allrows),'candidate_output_hashes_and_metric_inputs':hashes,'scope':'Independent 24-bijection four-center geometry; own fixed T2 forecast time and denominator; no original NJUST comparison, hit-rate or hardware qualification. GT only this saved-output analyzer.'}
assert sum(x['nondegradation_pass']for x in allrows)==6
(O/'NUMERIC_GEOMETRY_REVIEW.json').write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2))
