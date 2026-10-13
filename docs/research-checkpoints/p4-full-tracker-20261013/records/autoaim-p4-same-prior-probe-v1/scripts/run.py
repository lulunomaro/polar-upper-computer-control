if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import argparse,hashlib,json,os,shutil,time
from process import invoke
from compare import compare
R=Path(__file__).resolve().parents[1];W=R.parent
STREAM='dynamic_stage1_06_combined_3.5m_s131071__combined'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def verify(seal):
 for p,h in seal['files'].items():
  if sha(W/p)!=h:raise RuntimeError('Frozen input drift '+p)
def main():
 p=argparse.ArgumentParser();p.add_argument('--arm',choices=['identity','single_original'],required=True);p.add_argument('--source-seal',required=True);a=p.parse_args();sp=R/'PRE_RUN_SEAL.json'
 if sha(sp)!=a.source_seal:raise RuntimeError('Wrong seal')
 seal=json.loads(sp.read_text());verify(seal)
 gate=json.loads((R/'INDEPENDENT_PRE_RUN_PASS.json').read_text())
 if gate.get('source_seal_sha256')!=a.source_seal or gate.get('status')!='PASS_FIXED_TWO_ARM_PRERUN':raise RuntimeError('Missing independent pre-run gate')
 if a.arm=='single_original':
  prior=json.loads((R/'runs/identity/RESULT.json').read_text())
  if prior.get('status')!='PASS_IDENTITY_EXACT' or prior.get('source_seal_sha256')!=a.source_seal:raise RuntimeError('Identity arm failed/not run')
  # Revalidate saved actual raw files, never trust a success label alone.
  compare(R/'runs/identity',W/'autoaim-p4-tracker-rc-v1/runs'/STREAM/'RC','identity')
 if shutil.disk_usage(R).free<1073741824:raise RuntimeError('Less than1GiB; no deletion/retry')
 out=R/'runs'/a.arm
 if out.exists():raise RuntimeError('Existing output; do not rerun')
 out.mkdir(parents=True);(out/'tracking_mode').write_text('multi_ekf\n');H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
 env={**os.environ,'P4_INTEGRATION_MODE':'RC','P4_FIXED_PROBE_ARM':a.arm,'AUTOAIM_CONFIG':str(H/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','ORT_DISABLE_TELEMETRY':'1','LD_PRELOAD':'','LD_LIBRARY_PATH':''};start=time.monotonic()
 try:
  with(W/'autoaim-p4-same-prior-probe-plan-v1/fixed-prefix.jsonl').open('rb')as inp,(out/'responses.jsonl').open('xb')as stdout:proc=invoke([str(R/'build-001/actor'),str(H/'configs/candidate_executor.yaml')],inp,stdout,out/'events.jsonl.gz',env)
  dump(out/'PROCESS.json',dict(proc,elapsed_s=time.monotonic()-start))
  if proc['exit']or proc.get('timeout')or proc['pump_errors']or not proc['pump_joined']:raise RuntimeError('Process failed')
  ref=W/'autoaim-p4-tracker-rc-v1/runs'/STREAM/'RC'if a.arm=='identity'else R/'runs/identity'
  result=compare(out,ref,a.arm);result.update(source_seal_sha256=a.source_seal,controls=1388,inference_calls=0,elapsed_s=time.monotonic()-start,raw_hashes={n:sha(out/n)for n in ['responses.jsonl','events.jsonl.gz']});verify(seal);dump(out/'RESULT.json',result);print(json.dumps({k:v for k,v in result.items()if k not in ['frames','same_prior','history','coverage']}),flush=True)
 except BaseException as e:dump(out/'FAILURE.json',{'error':repr(e),'source_seal_sha256':a.source_seal});raise
if __name__=='__main__':main()
