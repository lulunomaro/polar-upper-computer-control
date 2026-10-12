from pathlib import Path
import argparse,collections,gzip,hashlib,json,math,statistics,sys
import numpy as np
from geometry import source_geometry,planes,geometry_error,authoritative_lifecycle
R=Path(__file__).resolve().parent;W=R.parent
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'))
from dynamic_revision.motion import motion_spec,plate_states
Q=W/'autoaim-angular-continuous-q-candidate-v1';N=W/'autoaim-observation-conditioned-numeric-v1';A=W/'autoaim-adjacent-visibility-recovery-v1'
def sha(path):
 h=hashlib.sha256()
 with Path(path).open('rb') as f:
  for data in iter(lambda:f.read(1024*1024),b''):h.update(data)
 return h.hexdigest()
def rows(path):
 with Path(path).open() as f:
  for line in f:
   if line.startswith('{'):yield json.loads(line)
def dump(path,data):
 with Path(path).open('x') as f:json.dump(data,f,indent=2,allow_nan=False);f.write('\n')
def runs(name):return {'t2':A/'runs'/name/'baseline' if name=='development03' else N/'runs'/name/'baseline','candidate':N/'runs'/name/'candidate'}
def check_seal():
 seal=json.loads((R/'PRE_EVALUATION_SEAL.json').read_text());bad=[p for p,h in seal['files'].items() if sha(W/p)!=h]
 if bad:raise RuntimeError('Frozen identity drift: '+str(bad))
 return seal

def load_stream(stream):
 data={};origins={};latest=None
 for q in rows(stream['requests']):
  if q.get('frame'):latest=q['frame']['own']['yaw_origin_world_m']
  if latest is not None:origins[q['control_time_ns']]=np.array(latest)
 if not origins or any(not np.array_equal(x,next(iter(origins.values()))) for x in origins.values()):raise RuntimeError('Current contract requires recorded stationary yaw origin')
 for variant,path in runs(stream['name']).items():
  ev=[e for e in rows(path/'events.jsonl') if e['event'] in ('model_initialization','model_correction_commit','full_model_state','tracker_frame','fire_horizon')]
  frames={e['control_ns']:e for e in ev if e['event']=='tracker_frame'};full={e['control_ns']:e for e in ev if e['event']=='full_model_state' and e['label']=='committed' and e['genre']==4};commits={}
  for e in ev:
   if e['event']!='model_correction_commit' or e.get('genre')!=4:continue
   ns=e['control_ns'];f=frames[ns];s=full[ns]
   if s['state'][6]!=e['theta_after'] or s['state'][7]!=e['omega_after'] or s['count']!=e['update_count']:raise RuntimeError('Commit/full-state disagreement')
   ex=f['exposure_ns'];commits[ex]={'event':e,'full':s,'control_ns':ns,'exposure_ns':ex,'token':(e['instance_epoch'],e['basis_epoch']),'origin':origins[ns]}
  data[variant]={'frames':frames,'commits':commits,'fires':{e['control_ns']:e for e in ev if e['event']=='fire_horizon'},'lifecycle':authoritative_lifecycle(ev)}
 return data,origins

def reconstruct(stream,data):
 result={}
 for name,d in data.items():
  mxinput=mxiteration=mxcenter=0.;checked=iterations=0;unavailable=[]
  for ns,f in d['fires'].items():
   if f['genre']!=4 or len(f['input_points'])!=4:continue
   model=d['commits'].get(f['model_ns'])
   if model is None:unavailable.append(ns);continue
   s=model['full']['state'];g=source_geometry(s);ps=np.array([x['position'] for x in f['input_points']]);mxinput=max(mxinput,float(np.abs(ps-g['centers']).max()));mxcenter=max(mxcenter,float(np.abs(np.array(f['input_center'])-np.array(s[:3])).max()));checked+=1
   for step in f['iterations']:
    if len(step['points'])!=4:raise RuntimeError('Four-point iteration changed topology')
    h=f['increment']+step['time_in'];g=source_geometry(s,h);pp=np.array([x['position'] for x in step['points']]);mxiteration=max(mxiteration,float(np.abs(pp-g['centers']).max()));iterations+=1
  result[name]={'input_rows':checked,'iteration_rows':iterations,'missing_state_controls':unavailable,'max_input_component_m':mxinput,'max_input_center_component_m':mxcenter,'max_iteration_component_m':mxiteration,'pass':not unavailable and max(mxinput,mxcenter,mxiteration)<=1e-9,'lifecycle':d['lifecycle']}
 return {'stream':stream['name'],'variants':result}

def true_geometry(spec,ns):
 ps=plate_states(spec,int(ns));centers=np.array([p['center_world_m'] for p in ps]);normals=np.array([p['rotation_world_from_local'][:,0] for p in ps]);corners=np.array([[p['center_world_m']+sy*.0675*p['rotation_world_from_local'][:,1]+sz*.028*p['rotation_world_from_local'][:,2] for sy,sz in [(-1,-1),(-1,1),(1,1),(1,-1)]] for p in ps]);return {'centers':centers,'normals':normals,'corners':corners}

def stat(values):
 if not values:return {'n':0}
 v=sorted(values);return {'n':len(v),'rmse':math.sqrt(sum(x*x for x in v)/len(v)),'mean':statistics.mean(v),'median':statistics.median(v),'p95':v[math.ceil(.95*len(v))-1],'max':v[-1]}

def summarize(rows,variant):
 vals=[x['values'][variant] for x in rows if variant in x['values'] and 'set' in x['values'][variant]];out={'row_denominator':len(rows),'available':len(vals),'unavailable':[x['key_ns'] for x in rows if 'set' not in x['values'].get(variant,{})]}
 for key in ('set','locked_segment'):
  good=[v[key] for v in vals if key in v];out[key]={'four_center_rms_m':stat([v['four_center_rms_m'] for v in good]),'center_hausdorff_m':stat([v['center_hausdorff_m'] for v in good]),'max_matched_board_m':stat([v['matched_max_center_m'] for v in good]),'normal_angle_deg':stat([a for v in good for a in v['outward_normal_error_deg']]),'corner_hausdorff_m':stat([a for v in good for a in v['corner_hausdorff_by_board_m']])}
 out['by_basis']={str(token):{'n':sum(v['token']==token for v in vals),'set_four_center_rms_m':stat([v['set']['four_center_rms_m'] for v in vals if v['token']==token]),'locked_segment_four_center_rms_m':stat([v['locked_segment']['four_center_rms_m'] for v in vals if v['token']==token and 'locked_segment'in v])} for token in dict.fromkeys(tuple(v['token']) for v in vals)}
 changes=[];previous=None
 for row in rows:
  v=row['values'].get(variant,{})
  if 'set' not in v:continue
  current=(tuple(v['token']),v['set']['bijection'])
  if previous is not None and current[1]!=previous[1]:changes.append({'key_ns':row['key_ns'],'from':previous[1],'to':current[1],'cross_basis':current[0]!=previous[0]})
  previous=current
 out['bijection_changes']=changes;out['multi_exact_tie_rows']=sum(len(v['set']['exact_tie_permutations'])>1 for v in vals);return out

def evaluate_stream(stream,data,origins):
 spec=motion_spec(json.loads(Path(stream['case']).read_text()));anchors={};allanchors=[]
 for variant,d in data.items():
  anchors[variant]={}
  for ns,m in sorted(d['commits'].items()):
   token=m['token']
   if token in anchors[variant]:continue
   metric=geometry_error(source_geometry(m['full']['state'],0,m['origin']),true_geometry(spec,ns));anchor={'variant':variant,'token':token,'exposure_ns':ns,'control_ns':m['control_ns'],'bijection':metric['bijection'],'match':metric,'scope':'Local first-commit geometry anchor only; no certified physical ID or cross-reset fixed phase'};anchors[variant][token]=anchor;allanchors.append(anchor)
 def value(variant,m,target_ns,fire=None):
  if m is None:return {'unavailable':'missing_committed_model_state'}
  dt=(target_ns-m['exposure_ns'])/1e9
  if dt<0:return {'unavailable':'negative_horizon'}
  g=source_geometry(m['full']['state'],dt,m['origin']);truth=true_geometry(spec,target_ns);token=m['token'];a=anchors[variant].get(token);v={'token':token,'model_ns':m['exposure_ns'],'horizon_s':dt,'state':m['full']['state'],'set':geometry_error(g,truth),'locked_segment':geometry_error(g,truth,a['bijection']) if a else None}
  if fire is not None:v.update(controller_full_four=len(fire['input_points'])==4,controller_branch='intercept'if fire['intercept_used'] else 'boundary'if fire['boundary'] else 'degraded'if fire['degraded'] else 'direct')
  return v
 exposure=[]
 for ns in sorted(data['t2']['commits']):exposure.append({'key_ns':ns,'values':{v:value(v,d['commits'].get(ns),ns) for v,d in data.items()}})
 forecast=[];own=[];bycontrol={}
 for ns,f in sorted(data['t2']['fires'].items()):
  if f['genre']!=4 or len(f['input_points'])!=4 or not f['iterations']:continue
  if abs(f['increment']-(ns-f['model_ns'])/1e9-.04)>1e-12:raise RuntimeError('Changed delay/horizon contract')
  target=f['model_ns']+round((f['increment']+f['iterations'][-1]['time_in'])*1e9);row={'key_ns':ns,'common_target_ns':target,'baseline_intercept_used':f['intercept_used'],'values':{}}
  for v,d in data.items():
   vf=d['fires'].get(ns);row['values'][v]=value(v,d['commits'].get(vf['model_ns']),target,vf) if vf else {'unavailable':'missing_fire'}
  forecast.append(row);bycontrol[ns]=row
 for v,d in data.items():
  for ns,f in sorted(d['fires'].items()):
   row={'variant':v,'key_ns':ns,'point_count':len(f['input_points']),'intercept_used':f['intercept_used'],'branch':'boundary' if f['boundary'] else 'degraded' if f['degraded'] else 'direct'}
   if f['genre']!=4 or len(f['input_points'])!=4 or not f['iterations'] or f['intercept_used']:row['unavailable']='not_recorded_final_four_plane_geometry';own.append(row);continue
   target=f['model_ns']+round((f['increment']+f['iterations'][-1]['time_in'])*1e9);m=d['commits'][f['model_ns']];g=source_geometry(m['full']['state'],(target-m['exposure_ns'])/1e9,m['origin']);g['centers']=np.array([p['position'] for p in f['iterations'][-1]['points']])+m['origin'];row.update(target_ns=target,set=geometry_error(g,true_geometry(spec,target)));own.append(row)
 shots=json.load(gzip.open(Path(stream['source_run'])/'launches.json.gz','rt'));shotrows=[{'uid':s['uid'],'decision_ns':s['transport_event']['decision_ns'],'fixed_horizon_row':bycontrol.get(s['transport_event']['decision_ns']),'unavailable':None if s['transport_event']['decision_ns'] in bycontrol else 'no_original_T2_four_point_horizon'} for s in shots]
 out=R/'results'/stream['name'];out.mkdir(parents=True);dump(out/'EXPOSURE_ROWS.json',exposure);dump(out/'FORECAST_ROWS.json',forecast);dump(out/'OWN_RECORDED_GEOMETRY.json',own);dump(out/'ORIGINAL_SHOT_ROWS.json',shotrows);dump(out/'LOCAL_ANCHORS.json',allanchors)
 summary={'stream':stream['name'],'exposure':{v:summarize(exposure,v) for v in data},'fixed_t2_horizon':{v:summarize(forecast,v) for v in data},'lifecycle':{v:d['lifecycle']for v,d in data.items()},'local_geometry_anchor_counts':{v:len(a)for v,a in anchors.items()},'original_shots':len(shots),'original_shots_without_common_horizon':sum(x['fixed_horizon_row']is None for x in shotrows),'own_recorded':{v:{'total_fire_rows':sum(x['variant']==v for x in own),'available_four_board_rows':sum(x['variant']==v and 'set'in x for x in own),'four_center_rms_m':stat([x['set']['four_center_rms_m']for x in own if x['variant']==v and 'set'in x]),'unavailable_by_point_count':dict(collections.Counter(str(x['point_count']) for x in own if x['variant']==v and 'set'not in x))} for v in data},'promotion_allowed':False};dump(out/'SUMMARY.json',summary);return summary

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--reconstruct',action='store_true');ap.add_argument('--evaluate',action='store_true');args=ap.parse_args()
 if args.reconstruct==args.evaluate:raise SystemExit('Choose one explicit stage')
 seal=check_seal();streams=json.loads((Q/'INPUTS.json').read_text())['streams'];results=[]
 if args.evaluate:
  proof=json.loads((R/'RECONSTRUCTION_RESULT.json').read_text())
  if not proof['all_pass']:raise RuntimeError('Source reconstruction failed; no aggregate evaluation')
 for stream in streams:
  data,origins=load_stream(stream)
  result=reconstruct(stream,data) if args.reconstruct else evaluate_stream(stream,data,origins);results.append(result);print(json.dumps({'stream':stream['name'],'stage':'reconstruction'if args.reconstruct else 'evaluation','summary':result if args.reconstruct else {v:result['fixed_t2_horizon'][v]['set']['four_center_rms_m'] for v in data}}),flush=True)
 check_seal()
 if args.reconstruct:dump(R/'RECONSTRUCTION_RESULT.json',{'all_pass':all(v['pass']for x in results for v in x['variants'].values()),'streams':results})
 else:dump(R/'RESULT.json',{'status':'INDEPENDENT_OFFLINE_GEOMETRY_DIAGNOSTIC_OLD_GATE_UNCHANGED','streams':results,'promotion_allowed':False})
if __name__=='__main__':main()
