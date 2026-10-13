"""Run only the frozen 6.01s candidate qualifier after user-side materialization.

No score sweep, downloads, installs, SSH or credential handling. This new-host
probe never asserts compatibility with the prior CPU execution lock.
"""
from pathlib import Path
import argparse,datetime,hashlib,json,os,sys
P=Path(__file__).resolve().parent
H=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
def require(v,m):
 if not v:raise ValueError(m)
def run(args):
 preflight=json.loads(args.preflight.read_text());require(preflight.get('nvidia_gl_reported') is True and preflight.get('egl_smoke',{}).get('returncode')==0,'Actual NVIDIA EGL capability probe missing; do not infer GPU rendering from CUDA availability');require(preflight.get('python')==sys.version,'Preflight used a different Python');require(preflight.get('actor',{}).get('matches_frozen') is True and preflight.get('model',{}).get('matches_frozen') is True,'Preflight must bind exact actor and model')
 require(sys.flags.isolated and sys.flags.dont_write_bytecode and not sys.flags.optimize,'Launch with python -I -B; no optimized assertions')
 manifest=json.loads((P/'REQUIRED_INPUTS.json').read_text());root=args.runtime_root.resolve();specpath=args.spec.resolve();spec=json.loads(specpath.read_text());case=json.loads((P/'SHORT_CASE.json').read_text());require(case['qualification_only'] and case['settlement_end_s']==6.01,'Short case altered');require(H(P/'SHORT_CASE.json')==manifest['short_case_file_sha256'],'Short case bytes changed')
 require(not args.output.exists(),'Never overwrite or silently rerun an episode')
 require(not (root/'registration/EXECUTION_LOCK.json').exists(),'Use a fresh remote qualifier directory without the old CPU execution lock')
 for name,h in manifest['runtime_files'].items():require(H(root/name)==h,'Fixture/runtime changed: '+name)
 require(spec['id']=='dynamic_t2_trusted_prior','Wrong source role')
 for name,h in manifest['assets'].items():
  p=Path(spec[name]);p=p if p.is_absolute() else specpath.parent/p
  if name=='model_share':p=p/'shenzhen-0526.onnx'
  require(H(p)==h,'Actor/config/model identity mismatch: '+name)
 require(spec.get('runtime_mode_contents')=='multi_ekf\n','Unexpected runtime mode')
 require(spec.get('adapter_contract',{}).get('target_truth_input') is False,'Unexpected actor input contract')
 require(os.environ.get('MUJOCO_GL')=='egl','Set MUJOCO_GL=egl explicitly for this new-host qualifier')
 record={'schema':'remote-short-qualification-attempt-v1','started_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'python':sys.version,'new_environment':True,'not_a_scored_six_case_run':True,'cpu_result_reuse_allowed':False,'case_sha256':case['case_sha256'],'spec_sha256':H(specpath),'expected_assets':manifest['assets'],'preflight_sha256':H(args.preflight),'qualification_equivalence':'not yet established'}
 attempt=args.output.parent/(args.output.name+'_attempt.json');require(not attempt.exists(),'Earlier attempt is preserved');attempt.parent.mkdir(parents=True,exist_ok=True);attempt.write_text(json.dumps(record,indent=2)+'\n')
 sys.path.insert(0,str(root));from benchmark.runner import run as episode
 episode(case,specpath,args.output,diagnostic=True,archive_inputs=True)
 summary=json.loads((args.output/'summary.json').read_text());require(summary['status']=='completed' and summary['source_calls']==601 and summary['counts']['delivered_frames']==217,'Incomplete short episode')
 # Full pixel/geometry/UID audit and same-host repeat must be run independently;
 # a completed simulation alone is deliberately not marked qualified.
 for name,h in manifest['runtime_files'].items():require(H(root/name)==h,'Runtime changed during short episode: '+name)
 for name,h in manifest['assets'].items():
  p=Path(spec[name]);p=p if p.is_absolute() else specpath.parent/p
  if name=='model_share':p=p/'shenzhen-0526.onnx'
  require(H(p)==h,'Asset changed during short episode: '+name)
 require(H(specpath)==record['spec_sha256'],'Spec changed during short episode')
 record.update(completed_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),raw_summary_sha256=H(args.output/'summary.json'),requires_independent_pixel_uid_audit=True,requires_repeat_and_reference_comparison=True)
 attempt.write_text(json.dumps(record,indent=2)+'\n');print('Short raw episode retained. Equivalence/qualification remains pending independent audit; do not score.')
if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--preflight',type=Path,required=True);a.add_argument('--runtime-root',type=Path,required=True);a.add_argument('--spec',type=Path,required=True);a.add_argument('--output',type=Path,required=True);run(a.parse_args())
