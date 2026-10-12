"""Independent read-only identity, full-response and fire-trace arithmetic review."""
from pathlib import Path
import collections, datetime, gzip, hashlib, json, math, re
import numpy as np
D=Path(__file__).resolve().parent; T=D.parent; W=T.parent
H=lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
J=lambda p: json.loads(Path(p).read_text())
checked={}
def bind(p,h=None):
 p=Path(p); actual=H(p)
 if h is not None: assert actual==h,(str(p),'hash')
 checked[str(p.relative_to(W)) if p.is_relative_to(W) else str(p)]=actual
 return actual
def close(a,b,tol=2e-10):
 assert np.max(np.abs(np.asarray(a,dtype=float)-np.asarray(b,dtype=float)))<=tol,(a,b)
def typed(a,b):
 if type(a) is not type(b): return False
 if isinstance(a,dict):return a.keys()==b.keys() and all(typed(a[k],b[k]) for k in a)
 if isinstance(a,list):return len(a)==len(b) and all(typed(x,y) for x,y in zip(a,b))
 return a==b
def angle(c,p):
 a=-np.asarray(c)[:2];b=np.asarray(p)[:2]-np.asarray(c)[:2]
 if np.linalg.norm(a)*np.linalg.norm(b)<1e-6:return 0.
 return math.atan2(a[0]*b[1]-a[1]*b[0],float(a@b))
def rotation(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def dynamic_window(e,mv,ma):
 o=abs(e['omega'])
 if len(e['selection_points'])!=4 or o<.1:return math.pi/3
 if o>12:return math.nan
 c=e['selection_center'];p=e['selection_points'][0]['position'];r=math.hypot(p[0]-c[0],p[1]-c[1]);d=math.hypot(*c[:2])
 if r<=0 or d<=0:return math.pi/3
 length=math.sqrt(d*d+r*r-2*d*r*math.cos(math.pi/4));stroke=2*math.asin(r*math.sin(math.pi/4)/length)
 vtrack=stroke/(math.pi/(2*o));vmax=mv*.8;amax=ma*.8
 if math.sqrt(stroke*amax)<=vmax+vtrack:stable=stroke-2*vtrack*math.sqrt(stroke/amax)
 else:stable=vmax*stroke/(vmax+vtrack)-vtrack*(vmax+vtrack)/amax
 phi=max(stable,0)*.5;s=(d/r)*math.sin(phi)
 return min(math.pi/3,math.inf if s>=1 else math.asin(s)-phi)
seal=J(T/'PRETRACE_SEAL.json');manifest=J(T/'TRACE_BUILD_MANIFEST.json')
bind(T/'PRETRACE_SEAL.json');bind(T/'TRACE_BUILD_MANIFEST.json')
for p,h in seal['files'].items():bind(p,h)
for p,h in manifest['files'].items():bind(p,h)
bind(T/'bin/fire_trace_t2',seal['binary_sha256']);assert seal['binary_sha256']==manifest['binary_sha256']
source=(T/'source/kernel/fire_control.cpp').read_text()
base=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/kernel/fire_control.cpp'
stripped=re.sub(r'#ifdef RMCS_FIRE_HORIZON_TRACE\n.*?#endif\n','',source,flags=re.S)
assert [l for l in stripped.splitlines() if l.strip()]==[l for l in base.read_text().splitlines() if l.strip()]
assert source.count('evaluate_armor(*future)')==base.read_text().count('evaluate_armor(*future)')==1
config=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate_executor.yaml';bind(config)
for line in ['bullet_speed: 22.5','shoot_delay: 0.04','attack_window: 120.0','window_redundancy: 0.8','window_hysteresis: 0.2']:assert line in config.read_text(),line
for p in ['main.cpp','candidate/src/kernel/command_safety.hpp','candidate/src/module/tracker/trackable.hpp']:
 bind(W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'/p)
signed=J(W/'autoaim-t2-stage1-analysis/independent_review/FINAL_REVIEW_SIGNOFF.json')
replay=J(T/'TRACE_REPLAY_RESULTS.json');reports=[];pngtotal=0
for item,result in zip(seal['inputs'],replay):
 name=item['name'];assert result['name']==name
 run=Path(item['run']);out=T/'trace'/name;idx=int(name.split('_')[2])
 rp=W/'autoaim-t2-stage1-analysis/independent_review'/f'FORMAL_CASE{idx:02}_RAW_REVIEW.json'
 bind(rp,item['review_sha256']);assert item['review_sha256']==signed['review_files']['independent_review/'+rp.name]
 original_review=J(rp)
 for p,h in original_review['raw_files'].items():bind(run/p,h)
 assert item['pngs']==original_review['png_files'] and len(item['pngs'])==901
 for p,h in item['pngs'].items():assert H(run/'input_frames'/p)==h,(name,p)
 pngtotal+=len(item['pngs'])
 bind(run/'actor.jsonl.gz',item['actor_sha256']);bind(out/'responses.jsonl',result['response_sha256']);bind(out/'events.jsonl',result['trace_sha256']);bind(out/'result.json')
 old=[json.loads(l) for l in gzip.open(run/'actor.jsonl.gz','rt')];new=[json.loads(l) for l in (out/'responses.jsonl').open()]
 assert len(old)==len(new)==2501
 events=[json.loads(l) for l in (out/'events.jsonl').open() if l.startswith('{')]
 fires={x['control_ns']:x for x in events if x['event']=='fire_horizon'}
 assert len(fires)==sum(x['event']=='fire_horizon' for x in events)
 mv=3.;ma=100.;lastvel=None;laststamp=0;mat=np.eye(3);gyro=np.zeros(3);gstamp=0
 counts=collections.Counter(); itcount=0; rawshootmasked=0; centers=[]; example=[]
 for original,response in zip(old,new):
  expected={k:v for k,v in original['response'].items() if k not in ('episode','control_time_ns','should_control')}
  assert len(expected)==21 and typed(expected,response),(name,original['step'],'full typed equality')
  req=original['request'];assert set(req)=={'control_time_ns','episode','frame'}
  ns=req['control_time_ns'];assert original['response']['control_time_ns']==ns and response['clock_time_ns']==ns
  assert original['response']['episode']==req['episode'] and original['response']['should_control']==response['tracking']
  f=req['frame']
  if f:assert set(f)=={'camera','capture_time_s','episode','exposure_timestamp_ns','frame_id','image','own','own_referee_id','own_team','schema'}
  if response['frame_accepted']:
   assert f is not None;mat=rotation(f['own']['pitchlink_to_world_quaternion_wxyz']);gyro=np.asarray(f['own']['pitchlink_angular_velocity_local_rad_s']);gstamp=f['exposure_timestamp_ns']
  if gstamp and gstamp!=laststamp:
   velocity=float((mat@gyro)[2]);mv=max(mv,abs(velocity))
   if lastvel is not None:
    dt=(gstamp-laststamp)/1e9
    if dt>1e-6:ma=max(ma,abs((velocity-lastvel)/dt))
   laststamp=gstamp;lastvel=velocity
  if ns not in fires:
   assert not response['tracking'],(name,ns,'untraced tracked output')
   continue
  e=fires[ns];assert response['tracking'];counts['fire_events']+=1
  assert e['genre']==4 and e['model_ns']<=ns
  close(e['increment'],.04+(ns-e['model_ns'])/1e9)
  close(response['target_age_s'],(ns-e['model_ns'])/1e9)
  close(e['initial_fly_time'],np.linalg.norm(e['input_center'])/22.5)
  direction=mat[:,0];close(e['state_yaw'],math.atan2(direction[1],direction[0]));close(e['state_pitch'],math.atan2(-direction[2],math.hypot(*direction[:2])))
  close(e['target'],response['direction']);close(e['center'],response['robot_center'])
  close(e['target'],[math.cos(e['aim_pitch'])*math.cos(e['aim_yaw']),math.cos(e['aim_pitch'])*math.sin(e['aim_yaw']),-math.sin(e['aim_pitch'])])
  assert response['should_shoot']==(e['shoot'] and response['observation_shoot_allowed'])
  rawshootmasked+=bool(e['shoot'] and not response['should_shoot'])
  hw=dynamic_window(e,mv,ma);angles=[angle(e['selection_center'],p['position']) for p in e['selection_points']]
  last=e['last_idx_before']
  if math.isnan(hw):selected=127
  elif 0<=last<len(angles) and abs(angles[last])<=hw*1.2:selected=last
  else:
   possible=[i for i,a in enumerate(angles) if abs(a)<=hw*.8]
   selected=min(possible,key=lambda i:abs(angles[i])) if possible else -128
  assert selected==e['selected'],(name,ns,selected,e['selected'],hw,angles,mv,ma)
  assert e['boundary']==(selected==-128) and e['degraded']==(selected==127) and not e['center_hold'] and e['pre_aim']==e['boundary']
  if e['boundary']:close(e['pre_aim_offset'],hw if e['omega']<0 else -hw)
  else:close(e['pre_aim_offset'],0)
  branch='boundary' if e['boundary'] else 'degraded' if e['degraded'] else 'direct';counts[branch]+=1
  counts['single_point' if len(e['input_points'])==1 else 'four_points']+=1
  its=e['iterations'];assert 1<=len(its)<=5;itcount+=len(its);close(its[0]['time_in'],e['initial_fly_time'])
  for i,it in enumerate(its):
   assert len(it['points'])==len(e['input_points'])
   if i:close(it['time_in'],its[i-1]['time_out']);assert abs(its[i-1]['time_in']-its[i-1]['time_out'])>=.001
   if e['degraded']:close(it['attack'],it['center'])
   elif not e['boundary']:close(it['attack'],it['points'][selected]['position'])
   else:
    c=it['center'];off=e['pre_aim_offset'];pts=it['points'];aa=[angle(c,p['position']) for p in pts];candidate=[j for j,a in enumerate(aa) if (off>0)==(a>0)]
    incoming=min(candidate,key=lambda j:abs(aa[j])) if candidate else None
    p=pts[incoming if incoming is not None else 0]['position'];rad=math.hypot(p[0]-c[0],p[1]-c[1]);z=p[2] if incoming is not None else c[2];a=math.atan2(-c[1],-c[0])+off
    close(it['attack'],[c[0]+rad*math.cos(a),c[1]+rad*math.sin(a),z])
   # Complete four-point rotation/offset invariance, without using any physical target truth.
   if len(e['input_points'])==4:
    a=e['omega']*(it['time_in']+e['increment']);co=math.cos(a);si=math.sin(a);rot=np.array([[co,-si,0],[si,co,0],[0,0,1]])
    for p,p0 in zip(it['points'],e['input_points']):close(np.asarray(p['position'])-it['center'],rot@(np.asarray(p0['position'])-e['input_center']))
  if len(its)<5:assert abs(its[-1]['time_in']-its[-1]['time_out'])<.001
  close(e['final_fly_time'],its[-1]['time_out'])
  if not e['intercept_used']:close(e['attack'],its[-1]['attack']);close(e['center'],its[-1]['center'])
  else:counts['intercept_used']+=1;assert e['degraded'];close(e['attack'],e['center'])
  if ns in (6750000000,7000000000,8750000000):
   example.append({'control_ns':ns,'branch':branch,'point_count':len(e['input_points']),'intercept_used':e['intercept_used'],'coarse_to_iteration_delta_ms':1000*(e['final_fly_time']-e['initial_fly_time']),'selection_half_window_rad':hw,'initial_angles_rad':angles,'last_iteration_angles_rad':[angle(its[-1]['center'],p['position']) for p in its[-1]['points']],'no_point_in_original_selection_enter_window_at_last_iteration':all(abs(angle(its[-1]['center'],p['position']))>hw*.8 for p in its[-1]['points'])})
 reports.append({'case':name,'ticks':len(old),'exact_typed_native_fields':21,'pngs_hashed':901,'counts':dict(counts),'iteration_checks':itcount,'raw_fire_suppressed_by_observation_gate':rawshootmasked,'focus_examples':example})
 bind(out/'events.jsonl',result['trace_sha256']);bind(out/'responses.jsonl',result['response_sha256'])
result={'status':'PASS_OBSERVATIONAL_TRACE_WITH_EXPLICIT_SEMANTIC_LIMITS','created_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'native_runs_or_rendering_in_this_review':0,'pngs_hashed':pngtotal,'native_ticks_compared':sum(x['ticks'] for x in reports),'source_macro_stripped_nonblank_lines_equal_original':True,'selection_call_count_unchanged':True,'inputs_no_ground_truth_keys':True,'rows':reports,'limitations':['The instrumented final_fly_time field is the ordinary fixed-point loop time. With intercept_used=true it is NOT the adopted intercept flight time, which is not logged.','Last iteration points are predicted at time_in + increment, not time_out + increment.','Trace shoot precedes the unchanged observation_shoot_allowed AND guard; it is not necessarily final should_shoot.','One-point fallback input_center is the single tracked aimpoint, not a four-plate robot center.','Full typed equality covers these three fixed archived streams, not production overhead, other streams or arbitrary platforms.','The trace does not log runtime loader resolution. This review binds saved build inputs and reference streams; it does not claim a complete new-host runtime freeze.','No candidate policy change, counterfactual damage score, improved performance or deployment is qualified by this observational review.'],'files':checked,'review_script_sha256':H(__file__)}
with (D/'TRACE_INDEPENDENT_REVIEW.json').open('x') as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps({k:v for k,v in result.items() if k!='files'},indent=2))
