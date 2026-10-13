if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import argparse,json,os,sys,time,shutil,hashlib
R=Path(__file__).resolve().parents[1];W=R.parent;A=W/'autoaim-p4-tracker-integration-v1'
sys.path.insert(0,str(R/'scripts'));from compare import responses,trace,equal,compare_outputs
sys.path.insert(0,str(A/'scripts'));from run_isolation import invoke

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def check(seal):
 for p,h in seal['files'].items():
  if sha(W/p)!=h:raise RuntimeError('Frozen byte drift '+p)
def main():
 p=argparse.ArgumentParser();p.add_argument('--source-seal',required=True);p.add_argument('--stream',required=True);p.add_argument('--mode',choices=['RI','RC'],required=True);a=p.parse_args();sp=R/'PRE_RUN_SEAL.json'
 if sha(sp)!=a.source_seal:raise RuntimeError('Wrong source seal')
 seal=json.loads(sp.read_text());check(seal)
 gate=json.loads((R/'INDEPENDENT_PRE_RUN_PASS.json').read_text())
 if gate.get('source_seal_sha256')!=a.source_seal or gate.get('status')!='PASS_NEW_MAIN_RI_PRERUN':raise RuntimeError('Missing new-main independent gate')
 if a.mode=='RC':
  gate=json.loads((R/'INDEPENDENT_NEW_RI_PASS.json').read_text())
  if gate.get('source_seal_sha256')!=a.source_seal or gate.get('status')!='PASS_ALL_NEW_RI_ALLOW_REGISTERED_RC':raise RuntimeError('New-main full RI not signed')
 inputs=json.loads((A/'evidence/inputs-001/INPUTS.json').read_text());s=next(x for x in inputs['streams']if x['name']==a.stream)
 if sha(W/s['requests'])!=s['requests_sha256']:raise RuntimeError('Wrong input')
 if shutil.disk_usage(R).free<1073741824:raise RuntimeError('Less than1GiB; preserve and stop')
 out=R/'runs'/a.stream/a.mode
 if out.exists():raise RuntimeError('Output exists; no retry/overwrite')
 out.mkdir(parents=True);(out/'tracking_mode').write_text('multi_ekf\n');H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
 env={**os.environ,'P4_INTEGRATION_MODE':a.mode,'AUTOAIM_CONFIG':str(H/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','LD_PRELOAD':'','LD_LIBRARY_PATH':''};start=time.monotonic()
 try:
  with(W/s['requests']).open('rb')as inp,(out/'responses.jsonl').open('xb')as f:proc=invoke([str(R/'build-003/actor'),str(H/'configs/candidate_executor.yaml')],inp,f,out/'events.jsonl.gz',env)
  dump(out/'PROCESS.json',dict(proc,elapsed_s=time.monotonic()-start))
  if proc['exit']or proc.get('timeout')or proc['pump_errors']or not proc['pump_joined']:raise RuntimeError('Process failed')
  rr=responses(out/'responses.jsonl')
  if a.mode=='RI':
   t=trace(out/'events.jsonl.gz');cmp=compare_outputs(out,A/'runs'/a.stream/'R0',same_new_state=True)
   if not cmp['pass']or t['frontend_exposures']!=900 or t['preflight_exposures']!=900 or t['cache_selected_hits']==0:raise RuntimeError('New RI isolation failed')
   result={'status':'PASS_NEW_MAIN_RI_EXACT','comparison':cmp,'trace':t}
  else:
   # Candidate trace is never run through a validator that requires original selection.
   import gzip,collections
   counts=collections.Counter();select=collections.Counter();late=0;frontend=0
   with gzip.open(out/'events.jsonl.gz','rt')as f:
    for line in f:
     if not line.startswith('{'):continue
     e=json.loads(line);counts[e['event']]+=1
     if e['event']=='p4_frontend':frontend+=1;select[e['selected_frame']]+=1
     if e['event']=='p4_init_usage':late+=e['fatal']
   if frontend!=900 or late or counts['p4_wrapper_state']!=2501 or counts['p4_kernel_state']!=900:raise RuntimeError('Missing or unsafe RC trace')
   result={'status':'COMPLETE_RC_NUMERIC_NO_PERFORMANCE_CLAIM','trace_counts':dict(counts),'frame_selection':dict(select)}
  result.update(stream=a.stream,mode=a.mode,controls=len(rr),fields=21,inference_calls=0,source_seal_sha256=a.source_seal,elapsed_s=time.monotonic()-start);check(seal);dump(out/'RESULT.json',result);print(json.dumps({k:v for k,v in result.items()if k not in ('comparison','trace')}),flush=True)
 except BaseException as e:dump(out/'FAILURE.json',{'error':repr(e),'source_seal_sha256':a.source_seal});raise
if __name__=='__main__':main()
