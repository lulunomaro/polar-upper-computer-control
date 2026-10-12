from pathlib import Path
import json,gzip,hashlib,math,statistics,struct,collections,sys
R=Path(__file__).resolve().parent;W=R.parent
sys.path.insert(0,str(W/'autoaim-t2-stage1-regression/runtime'))
from dynamic_revision.motion import motion_spec,sample_at_ns
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:[json.loads(l)for l in Path(p).open()if l.startswith('{')]
Q=W/'autoaim-angular-continuous-q-candidate-v1'
if not (R/'CANDIDATE_RUNS_DONE.json').exists():raise RuntimeError('All fixed candidate runs must finish before GT evaluation')
inputs=json.loads((Q/'INPUTS.json').read_text())
def source_output(stream,variant):
 return (Q/'runs'/stream/variant)if variant in('t2','t3b')else(R/'runs'/stream/'candidate')
runresult={'input_drift':[p for p,h in inputs['files'].items()if sha(p)!=h],'runs':[]}
for stream in inputs['streams']:
 for variant in('t2','t3b','candidate'):
  path=source_output(stream['name'],variant);item=json.loads((path/'RESULT.json').read_text());runresult['runs'].append(dict(item,variant=variant,stream=stream['name']))

if runresult['input_drift']:raise RuntimeError('Input drift')
for x in runresult['runs']:
 out=source_output(x['stream'],x['variant'])
 if sha(out/'responses.jsonl')!=x['responses_sha256']or sha(out/'events.jsonl')!=x['events_sha256']:raise RuntimeError('Run output drift')
def stats(values):
 a=sorted(values)
 if not a:return {'n':0}
 return {'n':len(a),'min':a[0],'median':statistics.median(a),'p95_abs':sorted(abs(x)for x in a)[math.ceil(.95*len(a))-1],'max_abs':max(abs(x)for x in a),'rmse':math.sqrt(sum(x*x for x in a)/len(a))}
def bits(x):return struct.pack('>d',float(x)).hex()
def token(x):return (x['instance_epoch'],x['basis_epoch'])
def leafdiff(a,b,path=''):
 if type(a)is not type(b):return [{'path':path,'a':a,'b':b,'type_change':True}]
 if isinstance(a,dict):return [d for k in sorted(set(a)|set(b))for d in leafdiff(a.get(k),b.get(k),path+'.'+k if path else k)]
 if isinstance(a,list):
  if len(a)!=len(b):return [{'path':path,'a':a,'b':b,'length_change':True}]
  return [d for i,(x,y)in enumerate(zip(a,b))for d in leafdiff(x,y,f'{path}[{i}]')]
 if (bits(a)==bits(b)if isinstance(a,float)else a==b):return []
 return [{'path':path,'a':a,'b':b,**({'a_hex':a.hex(),'b_hex':b.hex(),'abs_difference':abs(a-b)}if isinstance(a,float)else{})}]
def model_data(events):
 frames={e['control_ns']:e for e in events if e['event']=='tracker_frame'}
 fires={e['control_ns']:e for e in events if e['event']=='fire_horizon'}
 initial=[];updates={};commits={}
 for e in events:
  if e.get('genre')!=4 or e['event']not in('model_initialization','model_correction_commit'):continue
  if e['event']=='model_initialization'and not e['accepted']:continue
  f=frames.get(e['control_ns'])
  if not f:raise RuntimeError('Model event lacks frame')
  v=dict(e,exposure_ns=f['exposure_ns'])
  if e['event']=='model_initialization':initial.append(v)
  else:commits[v['exposure_ns']]=v
  updates[v['exposure_ns']]=v
 return {'frames':frames,'fires':fires,'initial':initial,'updates':updates,'commits':commits}
def initkey(x):return(x['control_ns'],x['exposure_ns'],x['genre'],bits(x['theta_after']),bits(x['omega_after']))
def alignment(data,truth):
 base=data['t2'];gauges={};records=[];keymap={}
 for x in base['initial']:
  theta=sample_at_ns(truth,x['exposure_ns'])['theta_rad'];dist=[abs(math.remainder(x['theta_after']-theta-k*math.pi/2,2*math.pi))for k in range(4)];k=min(range(4),key=lambda i:(dist[i],i));gauges[token(x)]=k;keymap[initkey(x)]=(token(x),k)
  records.append({'variant':'t2','token':token(x),'initial_control_ns':x['control_ns'],'initial_exposure_ns':x['exposure_ns'],'distance_to_discrete_offsets_rad':dist,'k':k,'physical_plate_identity_certified':False})
 maps={'t2':gauges}
 for name in('t3b','candidate'):
  maps[name]={}
  for x in data[name]['initial']:
   match=keymap.get(initkey(x));maps[name][token(x)]=match[1]if match else None
   records.append({'variant':name,'token':token(x),'initial_control_ns':x['control_ns'],'initial_exposure_ns':x['exposure_ns'],'matched_t2_token':match[0]if match else None,'k':match[1]if match else None,'unavailable_reason':None if match else'extra_or_different_initialization_no_GT_realign','physical_plate_identity_certified':False})
 return maps,records
summaries=[];evaluated=R/'evaluation';evaluated.mkdir()
for stream in inputs['streams']:
 name=stream['name'];out=evaluated/name;out.mkdir();truth=motion_spec(json.loads(Path(stream['case']).read_text()));responses={};data={};events={};request_rows=read(stream['requests'])
 for variant in('t2','t3b','candidate'):
  responses[variant]=read(source_output(name,variant)/'responses.jsonl');events[variant]=read(source_output(name,variant)/'events.jsonl');data[variant]=model_data(events[variant])
 gauges,gauge_records=alignment(data,truth);(out/'GAUGES.json').open('x').write(json.dumps(gauge_records,indent=2)+'\n')
 native=[]
 for a,b in [('t2','t3b'),('t2','candidate'),('t3b','candidate')]:
  counts=collections.Counter();transitions=collections.Counter();tracking_transitions=collections.Counter();maximum={};different=0
  with(out/f'NATIVE_DIFF_{a}_vs_{b}.jsonl').open('x')as f:
   for i,(x,y)in enumerate(zip(responses[a],responses[b])):
    ds=leafdiff(x,y);transitions[f"{int(x['should_shoot'])}->{int(y['should_shoot'])}"]+=1;tracking_transitions[f"{int(x['tracking'])}->{int(y['tracking'])}"]+=1
    if ds:different+=1;f.write(json.dumps({'request_index':i,'control_ns':request_rows[i]['control_time_ns'],'differences':ds},allow_nan=False)+'\n')
    for d in ds:
     top=d['path'].split('.')[0].split('[')[0];counts[top]+=1
     if 'abs_difference'in d:maximum[top]=max(maximum.get(top,0),d['abs_difference'])
  native.append({'a':a,'b':b,'total_requests':len(request_rows),'different_response_count':different,'differing_leaf_fields':dict(counts),'maximum_absolute_float_difference_by_field':maximum,'shoot_intent_transitions':dict(transitions),'tracking_transitions':dict(tracking_transitions)})
 exposure_rows=[];exposure_stats={};base_ex=set(data['t2']['commits']);common=base_ex & set(data['candidate']['commits'])
 for variant in('t2','t3b','candidate'):
  rows=[]
  for ns,x in sorted(data[variant]['updates'].items()):
   gt=sample_at_ns(truth,ns);g=gauges[variant].get(token(x));row={'variant':variant,'exposure_ns':ns,'control_ns':x['control_ns'],'token':token(x),'is_commit':x['event']=='model_correction_commit','omega_error_rad_s':x['omega_after']-gt['omega_rad_s'],'theta_fixed_gauge_error_rad':math.remainder(x['theta_after']-gt['theta_rad']-g*math.pi/2,2*math.pi)if g is not None else None,'gauge_available':g is not None,'k':g};rows.append(row)
  exposure_rows.extend(rows)
  exposure_stats[variant]={'all_update_omega_error_rad_s':stats([x['omega_error_rad_s']for x in rows]),'own_commit_omega_error_rad_s':stats([x['omega_error_rad_s']for x in rows if x['is_commit']]),'common_t2_candidate_commit_omega_error_rad_s':stats([x['omega_error_rad_s']for x in rows if x['is_commit']and x['exposure_ns']in common]),'all_update_fixed_gauge_phase_error_rad':stats([x['theta_fixed_gauge_error_rad']for x in rows if x['theta_fixed_gauge_error_rad']is not None]),'missing_t2_committed_exposures':sorted(base_ex-set(data[variant]['commits'])),'extra_committed_exposures':sorted(set(data[variant]['commits'])-base_ex),'accepted_initializations':len(data[variant]['initial']),'distinct_committed_generation_tokens':len({token(x)for x in data[variant]['updates'].values()}),'failed_commits':sum(e['event']=='model_correction_commit'and not e['accepted']and e.get('genre')==4 for e in events[variant]),'unmapped_generation_count':sum(g is None for g in gauges[variant].values())}
 (out/'EXPOSURE_ROWS.json').open('x').write(json.dumps(exposure_rows,indent=2)+'\n')
 forecast_rows=[];forecast_stats={};bycontrol={}
 for ns,f in sorted(data['t2']['fires'].items()):
  row={'control_ns':ns,'baseline_model_ns':f['model_ns'],'baseline_intercept_used':f.get('intercept_used',False),'values':{},'physical_absolute_phase_qualification':'unavailable_physical_plate_labels_not_verified'}
  if f['genre']!=4 or len(f['input_points'])!=4 or not f['iterations']:
   row['baseline_unavailable_reason']='non_four_point_or_no_iteration';forecast_rows.append(row);bycontrol[ns]=row;continue
  age=(ns-f['model_ns'])/1e9
  if abs(f['increment']-age-.04)>1e-12:raise RuntimeError('Horizon delay contract differs')
  H=f['increment']+f['iterations'][-1]['time_in'];future=f['model_ns']+round(H*1e9);gtfuture=sample_at_ns(truth,future)
  row.update(common_future_ns=future,baseline_horizon_s=H,baseline_age_s=age,baseline_delay_s=f['increment']-age,baseline_geometric_flight_time_s=f['iterations'][-1]['time_in'])
  for variant in('t2','t3b','candidate'):
   vf=data[variant]['fires'].get(ns)
   if vf is None or vf['genre']!=4 or len(vf['input_points'])!=4:row['values'][variant]={'unavailable_reason':'missing_fire_or_four_point_model'};continue
   tv=vf['model_ns'];model=data[variant]['updates'].get(tv)
   if model is None:row['values'][variant]={'unavailable_reason':'missing_model_identity'};continue
   dt=(future-tv)/1e9;gt=sample_at_ns(truth,tv);rate=vf['omega']
   if not math.isfinite(rate)or dt<0:row['values'][variant]={'unavailable_reason':'invalid_rate_or_time'};continue
   g=gauges[variant].get(token(model));increment_error=rate*dt-(gtfuture['theta_rad']-gt['theta_rad'])
   v={'model_ns':tv,'horizon_to_same_future_s':dt,'omega_rad_s':rate,'rotation_increment_error_rad':increment_error,'rotation_increment_wrapped_error_rad':math.remainder(increment_error,2*math.pi),'fixed_gauge_phase_error_rad':math.remainder(model['theta_after']+rate*dt-gtfuture['theta_rad']-g*math.pi/2,2*math.pi)if g is not None else None,'token':token(model),'k':g,'gauge_available':g is not None,'candidate_shoot_bit_not_used':True}
   row['values'][variant]=v
  forecast_rows.append(row);bycontrol[ns]=row
 for variant in('t2','t3b','candidate'):
  wanted=[r for r in forecast_rows if 'common_future_ns'in r];valid=[r['values'][variant]for r in wanted if 'rotation_increment_error_rad'in r['values'].get(variant,{})];missing=[r['control_ns']for r in wanted if 'rotation_increment_error_rad'not in r['values'].get(variant,{})];gmissing=[r['control_ns']for r in wanted if r['values'].get(variant,{}).get('fixed_gauge_phase_error_rad')is None]
  forecast_stats[variant]={'baseline_horizon_rows':len(wanted),'missing_baseline_horizon_controls':missing,'unmapped_phase_controls':gmissing,'rotation_increment_error_rad':stats([r['rotation_increment_error_rad']for r in valid]),'rotation_increment_wrapped_error_rad':stats([r['rotation_increment_wrapped_error_rad']for r in valid]),'fixed_gauge_phase_error_rad':stats([r['fixed_gauge_phase_error_rad']for r in valid if r['fixed_gauge_phase_error_rad']is not None]),'physical_absolute_phase_error':'UNAVAILABLE_NOT_SUBSTITUTED_BY_FIXED_GAUGE'}
 (out/'FORECAST_ROWS.json').open('x').write(json.dumps(forecast_rows,indent=2)+'\n')
 launches_path=Path(stream['source_run'])/'launches.json.gz';launches=json.load(gzip.open(launches_path,'rt'));shots=[]
 for shot in launches:
  ns=shot['transport_event']['decision_ns'];shots.append({'uid':shot['uid'],'launch_ns':shot['launch_ns'],'decision_ns':ns,'original_source_shot':True,'forecast_row':bycontrol.get(ns),'unavailable_reason':None if ns in bycontrol else'no_baseline_fire_horizon_at_original_shot_time'})
 (out/'ORIGINAL_SHOT_TIMES.json').open('x').write(json.dumps(shots,indent=2)+'\n')
 candidate_native=next(x for x in native if x['a']=='t2'and x['b']=='candidate');cs=exposure_stats['candidate'];bs=exposure_stats['t2'];cf=forecast_stats['candidate'];bf=forecast_stats['t2'];tol=1e-9
 cmp=lambda a,b:a.get('n',0)>0 and b.get('n',0)>0 and a['rmse']<=b['rmse']+tol
 strict=lambda a,b:a.get('n',0)>0 and b.get('n',0)>0 and a['rmse']<b['rmse']
 dev=name=='development03';ratepass=(strict if dev else cmp)(cs['common_t2_candidate_commit_omega_error_rad_s'],bs['common_t2_candidate_commit_omega_error_rad_s']);phaseaux=(strict if dev else cmp)(cf['fixed_gauge_phase_error_rad'],bf['fixed_gauge_phase_error_rad'])
 coverage=not cs['missing_t2_committed_exposures']and not cf['missing_baseline_horizon_controls']and not cf['unmapped_phase_controls']and cs['accepted_initializations']<=bs['accepted_initializations']and cs['distinct_committed_generation_tokens']<=bs['distinct_committed_generation_tokens']and candidate_native['tracking_transitions'].get('1->0',0)==0
 summary={'stream':name,'input_scope':stream['kind'],'native_comparison':native,'exposure':exposure_stats,'fixed_t2_horizon_forecast':forecast_stats,'original_shots_retained':len(shots),'original_shots_missing_baseline_forecast':sum(s['forecast_row']is None for s in shots),'original_shots_sha256':sha(launches_path),'gate':{'rate_rmse_required_improve_on_dev_otherwise_no_regression':ratepass,'fixed_gauge_auxiliary_phase_criterion_only':phaseaux,'no_lost_coverage_or_extra_initialization':coverage,'absolute_physical_plate_phase_criterion':'BLOCKED_IDENTIFICATION_NOT_ESTABLISHED','promotion_allowed':False},'scope_limits':['Fixed input offline predictions only, no new projectile/hit result.','All original requests and emitted-shot times retained; fire-intent counts are not hits.','GT only in evaluation, physical plate identity is not proven, fixed gauge cannot substitute for it.']}
 (out/'RESULT.json').open('x').write(json.dumps(summary,indent=2)+'\n');summaries.append(summary);print(json.dumps({'stream':name,'rate_rmse_t2':bs['common_t2_candidate_commit_omega_error_rad_s'],'rate_rmse_candidate':cs['common_t2_candidate_commit_omega_error_rad_s'],'fixed_gauge_forecast_t2':bf['fixed_gauge_phase_error_rad'],'fixed_gauge_forecast_candidate':cf['fixed_gauge_phase_error_rad'],'gate':summary['gate']}),flush=True)
(R/'EVALUATION_RESULT.json').open('x').write(json.dumps({'status':'COMPLETED_BOUNDED_FALSIFICATION_NO_CLOSED_LOOP_QUALIFICATION','streams':summaries,'all_preregistered_rate_criteria_pass':all(x['gate']['rate_rmse_required_improve_on_dev_otherwise_no_regression']for x in summaries),'all_coverage_criteria_pass':all(x['gate']['no_lost_coverage_or_extra_initialization']for x in summaries),'physical_phase_gate_blocked':True,'promotion_allowed':False},indent=2)+'\n')
