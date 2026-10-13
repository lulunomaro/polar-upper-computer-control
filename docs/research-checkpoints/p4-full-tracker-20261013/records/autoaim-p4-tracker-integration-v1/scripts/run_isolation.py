"""One sealed R0/RI stream per invocation. No candidate mode or image inference."""
if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import argparse,gzip,hashlib,json,os,shutil,signal,subprocess,sys,threading,time
R=Path(__file__).resolve().parents[1];W=R.parent
sys.path.insert(0,str(R/'scripts'))
from compare import responses,trace,equal,compare_outputs

def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb')as f:
  for x in iter(lambda:f.read(1048576),b''):h.update(x)
 return h.hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def check(files):
 for p,h in files.items():
  if sha(W/p)!=h:raise ValueError('Frozen byte drift '+p)

def invoke(command,stdin,stdout,events,env):
 child=None;cancelled=None;thread=None;record={'pump_errors':[]};previous={s:signal.getsignal(s)for s in [signal.SIGINT,signal.SIGTERM]}
 def cancelled_error(sig):raise RuntimeError('Cancelled signal '+str(sig))
 def handler(sig,frame):
  nonlocal cancelled
  cancelled=sig
  if child is not None:cancelled_error(sig)
 def kill(sig):
  if child is not None:
   try:os.killpg(child.pid,sig)
   except ProcessLookupError:pass
 def pump(pipe):
  h=hashlib.sha256();n=0
  try:
   with events.open('xb')as disk,gzip.GzipFile(fileobj=disk,mode='wb',filename='',mtime=0,compresslevel=1)as z:
    while True:
     b=pipe.read(65536)
     if not b:break
     h.update(b);n+=len(b);z.write(b)
   record.update(raw_stderr_sha256=h.hexdigest(),raw_stderr_bytes=n)
  except BaseException as e:record['pump_errors'].append(repr(e))
  finally:pipe.close()
 for sig in previous:signal.signal(sig,handler)
 try:
  child=subprocess.Popen(command,stdin=stdin,stdout=stdout,stderr=subprocess.PIPE,env=env,cwd=events.parent,start_new_session=True)
  thread=threading.Thread(target=pump,args=(child.stderr,),daemon=True);thread.start()
  if cancelled:cancelled_error(cancelled)
  try:record['exit']=child.wait(timeout=300)
  except subprocess.TimeoutExpired:record['timeout']=True;kill(signal.SIGTERM)
  if 'exit'not in record:
   try:record['exit']=child.wait(timeout=2)
   except subprocess.TimeoutExpired:kill(signal.SIGKILL);record['exit']=child.wait(timeout=2)
 finally:
  for sig in previous:signal.signal(sig,signal.SIG_IGN)
  try:
   kill(signal.SIGKILL)
   if child is not None:child.wait(timeout=2)
   if thread is not None:
    thread.join(timeout=5);record['pump_joined']=not thread.is_alive()
  finally:
   for sig,h in previous.items():signal.signal(sig,h)
 return record

def main():
 p=argparse.ArgumentParser();p.add_argument('--source-seal',required=True);p.add_argument('--mode',choices=['R0','RI'],required=True);p.add_argument('--stream',required=True);a=p.parse_args()
 seal_path=R/'PRERUN_SEAL.json'
 if sha(seal_path)!=a.source_seal:raise ValueError('Wrong final source seal')
 seal=json.loads(seal_path.read_text());check(seal['files'])
 gate=json.loads((R/'INDEPENDENT_PRERUN_PASS.json').read_text())
 if gate.get('status')!='PASS_R0_RI_PRERUN_ONLY'or gate.get('source_seal_sha256')!=a.source_seal:raise ValueError('Missing independent pre-run gate')
 inputs=json.loads((R/'evidence/inputs-001/INPUTS.json').read_text());stream=next(s for s in inputs['streams']if s['name']==a.stream)
 # Per-start request/frame identity; all input hashes were checked in the final pre-run gate.
 if sha(W/stream['requests'])!=stream['requests_sha256']:raise ValueError('Request changed')
 if shutil.disk_usage(R).free<1073741824:raise RuntimeError('Less than1GiB; preserve and stop')
 out=R/'runs'/a.stream/a.mode
 if out.exists():raise ValueError('Run directory exists; no retry/overwrite')
 if a.mode=='RI':
  old=json.loads((R/'runs'/a.stream/'R0/RESULT.json').read_text())
  if old.get('status')!='PASS_R0_ORIGINAL_NUMERIC':raise ValueError('R0 not qualified')
 out.mkdir(parents=True);(out/'tracking_mode').write_text('multi_ekf\n')
 H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
 env={**os.environ,'P4_INTEGRATION_MODE':a.mode,'AUTOAIM_CONFIG':str(H/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','ORT_DISABLE_TELEMETRY':'1','LD_PRELOAD':'','LD_LIBRARY_PATH':''}
 start=time.monotonic()
 try:
  with(W/stream['requests']).open('rb')as inp,(out/'responses.jsonl').open('xb')as stdout:
   process=invoke([str(W/seal['actor']),str(H/'configs/candidate_executor.yaml')],inp,stdout,out/'events.jsonl.gz',env)
  dump(out/'PROCESS.json',dict(process,elapsed_s=time.monotonic()-start))
  if process['exit']or process.get('timeout')or process['pump_errors']or not process['pump_joined']:raise RuntimeError('Native process failed')
  rows=responses(out/'responses.jsonl');state=trace(out/'events.jsonl.gz')
  if state['frontend_exposures']!=900:raise ValueError('Expected900 accepted frontend exposures')
  c=state['coverage']
  if not c['robot_full_state_nonempty']or not c['init_state_nonempty']or c['kernel_count']!=900 or c['wrapper_count']!=2501:raise ValueError('Missing deterministic state coverage')
  if a.mode=='RI'and(state['init_lookup_calls']==0 or state['cache_selected_hits']==0):raise ValueError('No actual cache use; cannot qualify empty isolation')
  result={'status':'PASS_R0_ORIGINAL_NUMERIC'if a.mode=='R0'else'PASS_RI_ORIGINAL_EXACT','mode':a.mode,'stream':a.stream,'source_seal_sha256':a.source_seal,'requests':2501,'fields':21,'inference_calls':0,'trace':state,'comparison':None}
  if a.mode=='R0'and stream['existing_T2_reference']:
   ref=stream['existing_T2_reference'];oldrows=responses(W/ref['responses']);oldstate=trace(W/ref['events'])
   mismatch=[i for i,(x,y)in enumerate(zip(rows,oldrows))if not equal(x,y)]
   result['comparison']={'response_mismatch_indices':mismatch,'old_event_sha_equal':state['hashes']['all_original_json']==oldstate['hashes']['all_original_json'],'old_full_state_sha_equal':state['hashes']['full_robot_state']==oldstate['hashes']['full_robot_state']}
   if mismatch or not result['comparison']['old_event_sha_equal']or not result['comparison']['old_full_state_sha_equal']:raise RuntimeError('Original T2 output/state drift '+json.dumps(result['comparison']))
  if a.mode=='RI':
   result['comparison']=compare_outputs(out,R/'runs'/a.stream/'R0',same_new_state=True)
   if not result['comparison']['pass']or state['preflight_exposures']!=900:raise RuntimeError('Isolation gate failed')
  result['hashes']={x:sha(out/x)for x in ['responses.jsonl','events.jsonl.gz']};dump(out/'RESULT.json',result)
  print(json.dumps({'stream':a.stream,'mode':a.mode,'status':result['status'],'seconds':time.monotonic()-start}),flush=True)
 except BaseException as e:
  dump(out/'FAILURE.json',{'error':repr(e),'elapsed_s':time.monotonic()-start,'source_seal_sha256':a.source_seal});raise
 check(seal['files'])
if __name__=='__main__':main()
