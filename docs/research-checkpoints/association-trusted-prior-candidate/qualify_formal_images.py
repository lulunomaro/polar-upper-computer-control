"""Original PNG detector + formal wrapper comparison, no rendering or feedback."""
from pathlib import Path
import gzip,json,hashlib,subprocess,os,time
r=Path(__file__).resolve().parent;w=r.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';out=r/'formal_actor';name='dynamic_stage1_03_sine_reversing_3.5m_s131071__combined'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
s=next(x for x in json.loads((r/'INPUT_STREAMS.json').read_text()) if x['name']==name);run=Path(s['run']);assert sha(run/'actor.jsonl.gz')==s['actor_sha256']
manifest=json.loads((out/'FORMAL_BUILD_MANIFEST.json').read_text());binaries={'baseline':head/'build/rmcs_rebuild_candidate','isolation':out/'rmcs_formal_isolation','candidate':out/'rmcs_formal_candidate'}
expect={'baseline':manifest['baseline_binary_sha256'],**{x['name']:x['binary_sha256'] for x in manifest['variants']}}
spec=json.loads((head/'configs/candidate_spec.json').read_text());env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')}
responses={};summaries={};requests=[];pngs={}
for l in gzip.open(run/'actor.jsonl.gz','rt'):
 a=json.loads(l);req=a['request'];req['time_s']=a['time_s'];assert 'observation_replay' not in req
 if req.get('frame'):
  f=req['frame'];p=run/'input_frames'/f'{f["frame_id"]:06}.png';f['image']['path']=str(p);pngs[str(p)]=sha(p)
 requests.append(req)
for variant,binary in binaries.items():
 assert sha(binary)==expect[variant];cwd=out/'image_replay'/variant;cwd.mkdir(parents=True,exist_ok=True);(cwd/'tracking_mode').write_text(spec['runtime_mode_contents']);start=time.monotonic()
 with (cwd/'stderr.log').open('w') as err,(cwd/'responses.jsonl').open('w') as response:
  proc=subprocess.Popen(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,cwd=cwd,env=env)
  rows=[]
  for req in requests:
   proc.stdin.write(json.dumps(req)+'\n');proc.stdin.flush();line=proc.stdout.readline();assert line,(variant,'early process exit');got=json.loads(line);assert got['status']=='ok';response.write(line);rows.append(got)
  proc.stdin.close();assert proc.wait()==0
 assert len(rows)==2501;responses[variant]=rows
 numeric=[json.loads(l) for l in (r/'runs'/name/variant/'responses.jsonl').open()]
 shared=sorted((set(rows[0])&set(numeric[0]))-{'runner_identity'});missing=sorted(set(rows[0])-set(numeric[0]));errs=[]
 for j,(a,b,req) in enumerate(zip(rows,numeric,requests)):
  assert a['clock_time_ns']==req['control_time_ns']
  fields=[k for k in shared if a[k]!=b[k]]
  if fields:errs.append({'index':j,'time_s':a['time_s'],'fields':fields})
 summaries[variant]={'binary_sha256':sha(binary),'responses_sha256':sha(cwd/'responses.jsonl'),'ticks':len(rows),'elapsed_s_including_detector_and_io':time.monotonic()-start,'shared_response_fields':shared,'formal_only_fields':missing,'shared_field_differences':errs,'inference_calls':rows[-1]['inference_calls']}
 print(variant,'finished',len(rows),'shared differences',len(errs),flush=True)
assert responses['baseline']==responses['isolation'],'formal isolation changed an output'
for variant in ['isolation','candidate']:
 for a,b in zip(responses['baseline'],responses[variant]):
  assert a['episode']==b['episode'] and a['control_time_ns']==b['control_time_ns']
  assert b['should_control']==b['tracking']
result={'status':'PASS_FORMAL_FIXED_PNG_INTERFACE' if not any(x['shared_field_differences'] for x in summaries.values()) else 'FAIL_FORMAL_NUMERIC_INTERFACE','input_actor_sha256':s['actor_sha256'],'input_pngs':pngs,'image_requests':len(pngs),'variant_results':summaries,'baseline_isolation_exact_response_objects':2501,'formal_envelope_mapping':'episode/control_time_ns match baseline original wrapper and should_control equals tracking','limits':['One complete known archived camera stream, fixed900 nonzero-exposure frames. No renderer or feedback.','Detector and wrapper behavior checked here, but neither hit rate nor real-time control deadline qualified.','No truth or numeric-observation injection entered any formal actor.']}
(out/'FORMAL_IMAGE_RESULT.json').write_text(json.dumps(result,indent=2)+'\n');assert result['status'].startswith('PASS'),result['status'];print(result['status'])
