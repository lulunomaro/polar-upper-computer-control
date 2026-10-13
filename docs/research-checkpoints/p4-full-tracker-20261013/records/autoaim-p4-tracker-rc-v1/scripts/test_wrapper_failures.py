if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import sys,json,os,gzip,hashlib
R=Path(__file__).resolve().parents[1];W=R.parent;A=W/'autoaim-p4-tracker-integration-v1';sys.path.insert(0,str(A/'scripts'))
from run_cpu_qualification import execute,events,digest
from compare import equal
from build import sha,dump
out=R/'evidence/wrapper-failures-001'
if out.exists():raise SystemExit('Output exists')
# This seal and the fixed110input bind before any fault-only actor execution.
request=A/'evidence/cpu-inputs-001/late-fault-prefix.jsonl';binary=R/'build-003/fault_main';H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';baseline=A/'runs/development03/R0'
files=[*(A/'scripts'/n for n in ['run_cpu_qualification.py','run_isolation.py','compare.py','build.py']),H/'configs/candidate.yaml',H/'configs/candidate_executor.yaml',Path(__file__),R/'CPU_FAILURE_CONTRACT.md',R/'wrapper/main.cpp',R/'build-003/BUILD_MANIFEST.json',binary,request,baseline/'responses.jsonl',baseline/'events.jsonl.gz']
files += [W/f for f in json.loads((A/'PRERUN_SEAL.json').read_text())['files']]
files=list(dict.fromkeys(files))
out.mkdir();dump(out/'PRE_RUN_SEAL.json',{'files':{str(p):sha(p)for p in files},'modes':['proposed','original','late_feature','late_key'],'input_count':110,'scope':'Fault-only CPU, no candidate performance, no NN/GL.'})
last=json.loads(request.read_text().splitlines()[-1])['control_time_ns'];oldrows=[json.loads(l)for l in(baseline/'responses.jsonl').read_text().splitlines()[:110]]
ignore={'p4_frontend','p4_preflight','p4_init_usage','p4_init_transaction'}
oldhash=digest([l for l,e in events(baseline/'events.jsonl.gz')if e.get('control_ns',0)<=last and e['event']not in ignore])
env={**os.environ,'P4_INTEGRATION_MODE':'RC','AUTOAIM_CONFIG':str(H/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','LD_PRELOAD':'','LD_LIBRARY_PATH':''}
result={}
for mode in ['proposed','original','late_feature','late_key']:
 extra={'P4_TEST_PRE_TABLE_FAULT':mode}if mode in ['proposed','original']else{'P4_TEST_LATE_FEATURE_FAULT'if mode=='late_feature'else'P4_TEST_LATE_KEY_FAULT':'1'}
 p,ev=execute(binary,[H/'configs/candidate_executor.yaml'],out/mode,{**env,**extra},request)
 rr=[json.loads(l)for l in(out/mode/'stdout.jsonl').read_text().splitlines()];tx=[e for _,e in ev if e['event']=='p4_init_transaction'];wrapper=[e for _,e in ev if e['event']=='p4_wrapper_state'];fatal=[e for _,e in ev if e['event']=='p4_init_usage'and e['fatal']]
 r={'exit':p['exit'],'responses':len(rr),'transaction_routes':dict(__import__('collections').Counter(e['cache_selected']for e in tx)),'fatal_events':fatal,'wrapper_results':len(wrapper)}
 if mode in ['proposed','original']:
  r['all21_exact']=equal(rr,oldrows);r['all_state_exact']=digest([l for l,e in ev if e['event']not in ignore])==oldhash
  r['pass']=p['exit']==0 and r['all21_exact']and r['all_state_exact']and tx and all(e['frame_selected']=='original'for e in tx)
 else:
  r['error_records']=[x for x in rr if x.get('status')=='error'];r['pass']=p['exit']==2 and len(rr)==4 and len(wrapper)==3 and len(fatal)==1 and len(r['error_records'])==1 and all(len(x)==21 and x['status']=='ok'for x in rr[:3])and len(rr[-1])!=21
  if fatal:
   idx=next(i for i,(_,e)in enumerate(ev)if e['event']=='p4_init_usage'and e['fatal']);r['no_fire_after_fatal']=not any(e['event']in ['fire_horizon','p4_wrapper_state']for _,e in ev[idx+1:]);r['pass']&=r['no_fire_after_fatal']
 result[mode]=r;dump(out/(mode+'_RESULT.json'),r)
 if not r['pass']:raise SystemExit('FAIL '+mode)
for p in files:
 frozen=json.loads((out/'PRE_RUN_SEAL.json').read_text())['files'][str(p)]
 if sha(p)!=frozen:raise RuntimeError('Input drift')
dump(out/'RESULT.json',{'pass':True,'cases':result});print('PASS4 fixed wrapper failure cases')
