"""Formal macro-off actor only: exact original protocol and reviewed fixed inputs.
No renderer, feedback, online target truth, downloads, hardware or paid APIs.
"""
from pathlib import Path
import copy,gzip,hashlib,json,os,select,subprocess,sys,time
P=Path(__file__).resolve().parent;W=P.parent;T2=W/'autoaim-t2-stage1-regression';C=W/'fire-horizon-consistency-candidate';HEAD=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
sys.path.insert(0,str(P));from python_runtime_identity import command,require_current
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def read(p):return json.loads(Path(p).read_text())
def need(v,m):
 if not v:raise ValueError(m)
def write(p,j):Path(p).write_text(json.dumps(j,indent=2,allow_nan=False)+'\n')
def actor(binary,requests,out,spec):
 need(not out.exists(),'Prior replay preserved: '+str(out));out.mkdir(parents=True);(out/'tracking_mode').write_text(spec['runtime_mode_contents'])
 env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':spec['autoaim_config'],'RMCS_HEADLESS_SHARE':spec['model_share'],'ORT_DISABLE_TELEMETRY':'1'}
 rows=[];started=time.monotonic()
 with (out/'stderr.log').open('x') as stderr,(out/'responses.jsonl').open('x') as stdout:
  proc=subprocess.Popen(['nice','-n','10',str(binary),spec['executor_yaml']],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr,text=True,cwd=out,env=env)
  try:
   for i,req in enumerate(requests):
    need('observation_replay' not in req,'Numeric input forbidden');proc.stdin.write(json.dumps(req,allow_nan=False)+'\n');proc.stdin.flush();ready,_,_=select.select([proc.stdout],[],[],120);need(ready,'Actor timed out at '+str(i));line=proc.stdout.readline();need(line,'Actor closed at '+str(i));stdout.write(line);z=json.loads(line);need(z['status']=='ok' and z['clock_time_ns']==req['control_time_ns'],'Clock/status mismatch');need(z['time_s']==req['control_time_ns']/1e9,'Float time mismatch');rows.append(z)
   proc.stdin.close();need(proc.wait(timeout=120)==0,'Actor failed')
  finally:
   if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
 return rows,{'binary_sha256':H(binary),'responses_sha256':H(out/'responses.jsonl'),'stderr_sha256':H(out/'stderr.log'),'ticks':len(rows),'elapsed_s':time.monotonic()-started}
def main():
 require_current();sys.path.insert(0,str(P/'runtime'));from benchmark.runner import resolve_spec
 spec,assets=resolve_spec(P/'runtime/configs/t3b_incoming_intercept_spec.json');out=P/'actor_qualification';need(not out.exists(),'Qualification already exists, preserve');out.mkdir()
 manifest=P/'FORMAL_ACTOR_BINDING.json';binding=read(manifest)
 for p,h in binding['files'].items():need(H(p)==h,'Changed formal build input '+p)
 seal=read(C/'PRETRACE_SEAL.json');review=C/'independent_review/T3B_FIXED_REPLAY_REVIEW.json';need(H(review)=='d4812a50ee9ee8ad4a248e298c247b56012426cfd9f3254e294089c07c3d85ba','Wrong prior replay review')
 # Exact original request constructor, redirected only to a new blank-file destination.
 smoke=out/'protocol';smoke.mkdir();source=(HEAD/'smoke_test.py').read_text();prefix=source[:source.index('ap=argparse.ArgumentParser()')];prefix=prefix.replace('ROOT=pathlib.Path(__file__).resolve().parent','ROOT=pathlib.Path('+repr(str(HEAD))+')').replace("TEST=ROOT/'smoke';TEST.mkdir(exist_ok=True)","TEST=pathlib.Path("+repr(str(smoke))+");TEST.mkdir(exist_ok=True)");ns={'__file__':str(HEAD/'smoke_test.py')};exec(compile(prefix,'<unchanged-original-smoke-constructor>','exec'),ns)
 requests=ns['requests'];cases=ns['cases'];responses={};protocol={}
 write(smoke/'requests.json',requests)
 for role,binary in [('frozen_t2',T2/'headless_rebuild/build/rmcs_t2_candidate'),('formal_t3b',Path(spec['binary']))]:
  rows,meta=actor(binary,requests,smoke/role,spec);need(len(rows)==15,'Wrong protocol count')
  for q,z,c in zip(requests,rows,cases):need(z['runner_identity']=='rmcs-sync-rebuild-v2' and not z['tracking'] and not z['should_shoot'] and z['frame_accepted']==c[2] and z['runtime_mode_observed_config']=='multi_ekf','Protocol admission mismatch')
  need(rows[-1]['inference_calls']==sum(c[2] for c in cases),'Wrong inference count');responses[role]=rows;protocol[role]=meta
 need(responses['frozen_t2']==responses['formal_t3b'],'Protocol response objects differ')
 write(out/'FORMAL_PROTOCOL_RESULT.json',{'status':'PASS_FORMAL_WRAPPER_TIMING_SMOKE','all_response_fields_exact':True,'original_constructor_sha256':H(HEAD/'smoke_test.py'),'variants':protocol})
 print('Protocol15 exact PASS',flush=True)
 from PIL import Image
 import numpy as np
 results=[]
 for s in seal['inputs']:
  run=Path(s['run']);need(H(run/'actor.jsonl.gz')==s['actor_sha256'],'Actor input archive changed');requests=[];pngs={}
  for line in gzip.open(run/'actor.jsonl.gz','rt'):
   a=json.loads(line);req=copy.deepcopy(a['request']);need(set(req)=={'episode','control_time_ns','frame'},'Unexpected request field');req['time_s']=a['time_s'];f=req.get('frame')
   if f:
    png=run/'input_frames'/f'{f["frame_id"]:06}.png';need(H(png)==s['pngs'][png.name],'PNG changed');rgb=np.asarray(Image.open(png).convert('RGB'));bgr=np.ascontiguousarray(rgb[...,::-1]);need(hashlib.sha256(bgr.tobytes()).hexdigest()==f['image']['sha256'],'Decoded pixels differ');f['image']['path']=str(png);pngs[str(png)]=H(png)
   requests.append(req)
  expected_path=C/'t3b/replay'/s['name']/'candidate/responses.jsonl';expected=[json.loads(l) for l in expected_path.read_text().splitlines()];need(len(requests)==len(expected)==2501,'Input count differs');dest=out/'fixed_png'/s['name'];rows,meta=actor(spec['binary'],requests,dest,spec)
  with gzip.open(dest/'requests.jsonl.gz','wt') as f:
   for q in requests:f.write(json.dumps(q,allow_nan=False)+'\n')
  diffs=[]
  for i,(actual,want) in enumerate(zip(rows,expected)):
   need(set(actual)==set(want) and len(actual)==21,'Formal response fields differ')
   changed=[k for k in actual if actual[k]!=want[k]]
   if changed:diffs.append({'tick':i,'fields':changed})
  result={**meta,'name':s['name'],'input_actor_sha256':s['actor_sha256'],'input_pngs':pngs,'png_count':len(pngs),'request_sha256':H(dest/'requests.jsonl.gz'),'diagnostic_expected_response_sha256':H(expected_path),'formal_macro_off_all21_fields_exact':not diffs,'differences':diffs,'inference_calls':rows[-1]['inference_calls']};write(dest/'result.json',result);results.append(result);write(out/'PROGRESS.json',results);need(not diffs,'Macro-off differs from reviewed diagnostic candidate');print(s['name'],'2501 ×21 exact PASS',flush=True)
 for p,h in binding['files'].items():need(H(p)==h,'Changed formal build input after replay '+p)
 write(out/'FORMAL_IMAGE_RESULT.json',{'status':'PASS_MACRO_OFF_ALL_THREE_FIXED_PNG_STREAMS','variants':results,'actor_assets':assets,'formal_binding_sha256':H(manifest),'previous_review_sha256':H(review),'scope':'Input/output identity only. Macro-off formal binary equals reviewed diagnostic T3B candidate on all3 known T2 fixed input streams. No new feedback/score/real-time or state/P equality claim.'})
if __name__=='__main__':
 if not sys.flags.isolated:
  cmd=command()+[str(Path(__file__).resolve())];os.execv(cmd[0],cmd)
 main()
