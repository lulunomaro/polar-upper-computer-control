from pathlib import Path
import json,gzip,hashlib,copy
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
I=W/'autoaim-round2-independent-controls-v1';m=json.loads((I/'SOURCE_FREEZE.json').read_text())
for p in m['files']:
 if sha(I/p['path'])!=p['sha256']:raise RuntimeError('Control freeze drift')
inv=json.loads((I/'INPUT_INVENTORY.json').read_text());streams=[];files={str(I/'SOURCE_FREEZE.json'):sha(I/'SOURCE_FREEZE.json')}
inputs=R/'inputs';inputs.mkdir()
dev=W/'autoaim-covariance-symmetry-fix-v1/REQUESTS.jsonl';devsource=W/'autoaim-t3b-stage1-regression/formal_results/dynamic_stage1_03_sine_reversing_3.5m_s131071'
(inputs/'development03.jsonl').write_bytes(dev.read_bytes());streams.append({'name':'development03','kind':'fully_inspected_development','requests':str(inputs/'development03.jsonl'),'source_run':str(devsource),'case':str(devsource/'case.json'),'original_actor':str(devsource/'actor.jsonl.gz')})
files[str(dev)]=sha(dev)
for item in inv['regression_controls']:
 name=item['name'];run=W/item['source_run'];trace=W/item['measurement_trace'];actor=run/'actor.jsonl.gz'
 if sha(actor)!=item['actor_sha256']or sha(trace)!=item['measurement_trace_sha256']:raise RuntimeError('Input identity drift')
 events=[json.loads(l)for l in trace.open()if l.startswith('{')];obs={x['exposure_ns']:x for x in events if x['event']=='tracker_frame'}
 if len(obs)!=900:raise RuntimeError('Measurement count')
 requests=[];framecount=0
 for l in gzip.open(actor,'rt'):
  row=json.loads(l);req=copy.deepcopy(row['request']);req['time_s']=row['time_s'];f=req.get('frame')
  if f:
   png=run/'input_frames'/f'{f["frame_id"]:06}.png';f['image']['path']=str(png);ns=f['exposure_timestamp_ns']
   if not png.is_file():raise RuntimeError('Missing image for original shape metadata')
   if ns:
    x=obs[ns]
    if x['control_ns']!=req['control_time_ns']or x['own_q']!=f['own']['pitchlink_to_world_quaternion_wxyz']or x['lightbars']:raise RuntimeError('Observation alignment')
    req['observation_replay']={k:x[k]for k in item['measurement_fields_allowed']};framecount+=1
   else:req['observation_replay']={'exposure_ns':0,'armors2d':[],'armors3d':[],'lightbars':[]}
  requests.append(req)
 if len(requests)!=2501 or framecount!=900:raise RuntimeError('Counts differ')
 p=inputs/(name+'.jsonl');p.open('x').write(''.join(json.dumps(x,allow_nan=False)+'\n'for x in requests))
 streams.append({'name':name,'kind':item['use'],'requests':str(p),'source_run':str(run),'case':str(run/'case.json'),'original_actor':str(actor),'measurement_trace':str(trace),'original_response_schema_field_count':len(row['response']),'note':'Original source controller response is not current T2; compare all current21 native fields among three variants, no false original-output identity claim'})
 files[str(trace)]=sha(trace)
for stream in streams:
 for key in ['requests','case','original_actor']:files[stream[key]]=sha(stream[key])
 # The inherited numeric wrapper decodes these only for image dimensions, never inference.
 for l in Path(stream['requests']).open():
  q=json.loads(l);frame=q.get('frame')
  if frame:files[frame['image']['path']]=sha(frame['image']['path'])
(R/'INPUTS.json').open('x').write(json.dumps({'streams':streams,'files':files,'inference_allowed':False,'scope':'Immutable original measurements and own pose; only local image path, original outer time_s and numeric sensor whitelist materialized'},indent=2)+'\n')
print('Prepared',len(streams),'streams; files hashed',len(files),'no actor run')
