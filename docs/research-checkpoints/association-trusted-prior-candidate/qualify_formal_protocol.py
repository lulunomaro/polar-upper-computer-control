"""Unchanged official fifteen-request timing smoke on three formal wrappers."""
from pathlib import Path
import json,hashlib,os,subprocess
r=Path(__file__).resolve().parent;w=r.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';out=r/'formal_actor';smoke=out/'protocol';smoke.mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
# Reuse exact input construction and cases, without running or writing the
# frozen original smoke entrypoint. Its source hash is recorded below.
source=(head/'smoke_test.py').read_text();prefix=source[:source.index('ap=argparse.ArgumentParser()')]
prefix=prefix.replace('ROOT=pathlib.Path(__file__).resolve().parent','ROOT=pathlib.Path('+repr(str(head))+')')
prefix=prefix.replace("TEST=ROOT/'smoke';TEST.mkdir(exist_ok=True)","TEST=pathlib.Path("+repr(str(smoke))+");TEST.mkdir(exist_ok=True)")
ns={'__file__':str(head/'smoke_test.py')};exec(compile(prefix,'<unchanged-smoke-input-prefix>','exec'),ns)
requests=ns['requests'];cases=ns['cases'];spec=json.loads((head/'configs/candidate_spec.json').read_text());responses={};identities={}
for name,binary in [('baseline',head/'build/rmcs_rebuild_candidate'),('isolation',out/'rmcs_formal_isolation'),('candidate',out/'rmcs_formal_candidate')]:
 cwd=smoke/name;cwd.mkdir(exist_ok=True);(cwd/'tracking_mode').write_text(spec['runtime_mode_contents']);env={**os.environ,**spec['environment'],'AUTOAIM_CONFIG':str(head/'configs/candidate.yaml')}
 proc=subprocess.run(['nice','-n','10',str(binary),str(head/'configs/candidate_executor.yaml')],input=''.join(json.dumps(q)+'\n' for q in requests),text=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,cwd=cwd,env=env,timeout=180)
 (cwd/'responses.jsonl').write_text(proc.stdout);(cwd/'stderr.log').write_text(proc.stderr);assert proc.returncode==0,(name,proc.returncode,proc.stderr[-2000:])
 rows=[json.loads(l) for l in proc.stdout.splitlines()];assert len(rows)==15
 for req,row,c in zip(requests,rows,cases):
  assert row['status']=='ok' and row['time_s']==req['time_s'] and row['clock_time_ns']==req['control_time_ns']
  assert row['runner_identity']=='rmcs-sync-rebuild-v2' and not row['tracking'] and not row['should_shoot']
  assert row['frame_accepted']==c[2] and row['runtime_mode_observed_config']=='multi_ekf'
 assert rows[-1]['inference_calls']==sum(c[2] for c in cases)
 responses[name]=rows;identities[name]={'binary_sha256':sha(binary),'responses_sha256':sha(cwd/'responses.jsonl'),'requests':15,'real_inference_calls':rows[-1]['inference_calls']}
assert responses['baseline']==responses['isolation']==responses['candidate']
result={'status':'PASS_FORMAL_WRAPPER_TIMING_SMOKE','original_input_constructor_sha256':sha(head/'smoke_test.py'),'variants':identities,'all_response_fields_exact':True,'limits':['Blank-image protocol/admission/timestamp check only; no target tracking or hit-rate qualification.','Untraced release actor is a different binary from the diagnostic fixed-input candidate and still needs actual-image interface comparison and independent qualification before controlled closed-loop.','No altered firing/source/target/calibration configuration, external rendering, hardware or production deployment.']}
(out/'FORMAL_PROTOCOL_RESULT.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
