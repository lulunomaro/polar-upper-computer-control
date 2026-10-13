"""Read-only capture identity gate; outputs require new directory."""
if not __debug__:raise SystemExit('Refuses optimized Python before output/imports')
from pathlib import Path
import argparse,hashlib,json,sys
W=Path(__file__).resolve().parents[2];R=Path(__file__).resolve().parents[1]
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb')as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
def validate(rows):
 if len(rows)!=2501:raise ValueError('Expected2501 control rows')
 ns=-1;frames=[]
 for row in rows:
  t=row['control_time_ns']
  if type(t)is not int or t<0 or t<=ns:raise ValueError('Control clock')
  ns=t
  if row['time_s']!=t/1e9:raise ValueError('Human clock')
  frame=row.get('frame')
  if frame is None:continue
  if frame['episode']!=row['episode']:raise ValueError('Episode')
  re=row['observation_replay'];ex=frame['exposure_timestamp_ns']
  if type(ex)is not int or re['exposure_ns']!=ex or ex>t:raise ValueError('Exposure identity')
  if re['lightbars']:raise ValueError('Existing schema cannot preserve nonempty auxiliary bars')
  frames.append(row)
 if len(frames)!=901 or frames[0]['observation_replay']!={'exposure_ns':0,'armors2d':[],'armors3d':[],'lightbars':[]}:raise ValueError('901 schedule with explicit empty t0 required')
 if len({x['frame']['exposure_timestamp_ns']for x in frames})!=901:raise ValueError('Duplicate exposure')
 return frames

def main():
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);a=p.parse_args()
 if a.out.exists():raise SystemExit('Use a new input seal directory')
 source=W/'autoaim-pixel-pnp-replay-v1/INPUTS.json';manifest=json.loads(source.read_text());files={str(source.relative_to(W)):sha(source)};streams=[];converted=[]
 for s in manifest['streams']:
  request=Path(s['requests']);pnp=Path(s['pnp_input']);original_rows=[json.loads(l)for l in request.open()]
  missing=sum('time_s' not in row for row in original_rows)
  if missing not in (0,2501):raise ValueError('Mixed human-clock schema')
  rows=[dict(row,time_s=row['control_time_ns']/1e9)if 'time_s'not in row else row for row in original_rows]
  for old,new in zip(original_rows,rows):
   if any(new[k]!=v for k,v in old.items()):raise ValueError('Original request modified')
  frames=validate(rows);prows=[json.loads(l)for l in pnp.open()]
  selected=request
  if missing:
   selected=a.out/(s['name']+'.requests.jsonl');converted.append((selected,rows))
  if len(prows)!=901:raise ValueError('PnP input count')
  for row,pr in zip(frames,prows):
   f=row['frame'];o=row['observation_replay']
   if pr['exposure_ns']!=f['exposure_timestamp_ns']or pr['original2d']!=o['armors2d']or pr['original3d']!=o['armors3d']:raise ValueError('PnP/original mismatch '+s['name'])
   if Path(pr['image']).resolve()!=Path(f['image']['path']).resolve():raise ValueError('Wrong PNG mapping')
   image=Path(pr['image']);files[str(image.relative_to(W))]=sha(image)
  for file in [request,pnp,Path(s['case'])]:files[str(file.relative_to(W))]=sha(file)
  # Known original seven T2 references are compared, four additional streams are NEW T2 baselines.
  old=W/'autoaim-observation-conditioned-numeric-v1/runs'/s['name']/'baseline'
  if s['name']=='development03':old=W/'autoaim-adjacent-visibility-recovery-v1/runs'/s['name']/'baseline'
  old_response=old/'responses.jsonl';old_events=old/'events.jsonl'
  if not old_response.exists():
   old=W/'autoaim-angular-continuous-q-candidate-v1/runs'/s['name']/'t2';old_response=old/'responses.jsonl';old_events=old/'events.jsonl'
  refs={}
  if old_response.is_file():
   for key,file in [('responses',old_response),('events',old_events)]:
    if file.is_file():refs[key]=str(file.relative_to(W));files[str(file.relative_to(W))]=sha(file)
  streams.append({'name':s['name'],'requests':str(selected.resolve().relative_to(W)),'original_requests':str(request.relative_to(W)),'original_requests_sha256':sha(request),'added_time_s_alias_rows':missing,'pnp_original_input':str(pnp.relative_to(W)),
    'existing_T2_reference':refs,'control_rows':2501,'scheduled_frames':901,'time0_explicit_empty':True,'actual_positive_exposures':900,
    'original_input_armors':sum(len(x['observation_replay']['armors2d'])for x in frames),'no_inference':True})
 if len(streams)!=11:raise ValueError('Expected11 streams')
 a.out.mkdir()
 for selected,rows in converted:
  with selected.open('x')as f:
   for row in rows:f.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
  files[str(selected.resolve().relative_to(W))]=sha(selected)
 for s in streams:s['requests_sha256']=sha(W/s['requests'])
 value={'status':'INPUTS_FROZEN_NO_ACTOR_RUN','streams':streams,'files':files,'images_hashed':sum(k.endswith('.png')for k in files),
   'scope':'PNG file hashes locked here; decoded BGR identity relies on previously independently qualified source manifests and is retained in each original frame. No new detections.'}
 (a.out/'INPUTS.json').write_text(json.dumps(value,indent=2)+'\n');print(json.dumps({'streams':11,'files':len(files),'images':value['images_hashed'],'sha256':sha(a.out/'INPUTS.json')}))
if __name__=='__main__':main()
