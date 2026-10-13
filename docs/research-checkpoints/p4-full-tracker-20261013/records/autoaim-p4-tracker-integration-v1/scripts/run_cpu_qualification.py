"""Execute only sealed CPU fixture pairs, fixed kernel gap and late-fatal prefix."""
if not __debug__:raise SystemExit('Refuses -O/-OO')
from pathlib import Path
import argparse,json,os,sys,time,hashlib,gzip
R=Path(__file__).resolve().parents[1];W=R.parent;sys.path.insert(0,str(R/'scripts'))
from run_isolation import invoke,sha,dump,check
from compare import equal,raw_open

def events(path):
 with raw_open(path)as f:return [(line,json.loads(line))for line in f if line.startswith(b'{')]
def digest(lines):return hashlib.sha256(b''.join(lines)).hexdigest()
def execute(binary,args,out,env,request=None):
 out.mkdir(parents=True);(out/'tracking_mode').write_text('multi_ekf\n')
 with(open(request,'rb')if request else open(os.devnull,'rb'))as inp,(out/'stdout.jsonl').open('xb')as stdout:
  process=invoke([str(binary),*map(str,args)],inp,stdout,out/'events.jsonl.gz',env)
 dump(out/'PROCESS.json',process)
 if process.get('timeout')or process['pump_errors']or not process.get('pump_joined'):raise RuntimeError('Process transport/cleanup failure')
 return process,events(out/'events.jsonl.gz')

def main():
 p=argparse.ArgumentParser();p.add_argument('--source-seal',required=True);a=p.parse_args()
 sp=R/'PRERUN_SEAL.json'
 if sha(sp)!=a.source_seal:raise RuntimeError('Wrong seal')
 seal=json.loads(sp.read_text());check(seal['files'])
 gate=json.loads((R/'INDEPENDENT_PRERUN_PASS.json').read_text())
 if gate.get('source_seal_sha256')!=a.source_seal or gate.get('status')!='PASS_R0_RI_PRERUN_ONLY':raise RuntimeError('No independent CPU/R0RI gate')
 out=R/'evidence/cpu-qualified-001'
 if out.exists():raise RuntimeError('New output required')
 out.mkdir();H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';b=W/seal['build'];m=W/seal['mechanical_build']
 env={**os.environ,'AUTOAIM_CONFIG':str(H/'configs/candidate.yaml'),'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1','MKL_NUM_THREADS':'1','LD_PRELOAD':'','LD_LIBRARY_PATH':'','ASAN_OPTIONS':'detect_leaks=0'}
 result={'scope':'Only fixed CPU fixture qualification. No NN/GL. Original motion accuracy failures remain failures, never relabeled.','source_seal_sha256':a.source_seal,'mechanics':{},'gap':{},'late_fault':{}}
 for n in ['lifecycle','recorded','motion']:
  records=[]
  for mode in ['direct','cache']:
   d=out/(n+'-'+mode);args=[]
   if n=='lifecycle':args=[H/'configs/candidate.yaml',d]
   if n=='recorded':args=[W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json']
   q,ev=execute(m/n,args,d,{**env,'P4_FIXTURE_CACHE':'1'if mode=='cache'else'0'})
   guard=[x for _,x in ev if x['event']=='p4_fixture_guard'];full=[line for line,x in ev if x['event']!='p4_fixture_guard']
   records.append({'exit':q['exit'],'stdout':(d/'stdout.jsonl').read_text(),'model_events_sha256':digest(full),'model_events':len(full),'guard_calls':len(guard),'ready_calls':sum(x['ready']for x in guard),'lookup_calls':sum(x['lookups']for x in guard),'hits':sum(x['hits']for x in guard),'fatal':sum(x['fatal']for x in guard),'ready_false_direct_fallback':sum(not x['ready']for x in guard)if mode=='cache'else 0,'lifecycle_reasons':{reason:sum(x.get('reason')==reason for _,x in ev)for reason in ['new_model_init','external_reinitialization','reinit_no_associated_complete_armor','reinit_zero_accepted_corrections']}})
  r={'direct':records[0],'cache':records[1],'same_stdout':records[0]['stdout']==records[1]['stdout'],'same_all_model_events':records[0]['model_events_sha256']==records[1]['model_events_sha256']}
  r['pass']=r['same_stdout']and r['same_all_model_events']and records[0]['exit']==records[1]['exit']==0 and records[1]['hits']>0 and records[1]['fatal']==0
  result['mechanics'][n]=r
  dump(out/(n+'_RESULT.json'),r)
  if not r['pass']:raise RuntimeError('Mechanical parity failure '+n)
 gaps=[]
 for mode in ['R0','RI']:
  d=out/('kernel-gap-'+mode);q,ev=execute(b/'actor',[H/'configs/candidate_executor.yaml'],d,{**env,'P4_INTEGRATION_MODE':mode},R/'evidence/cpu-inputs-001/kernel-gap.jsonl')
  raw=[line for line,x in ev if x['event']not in {'p4_frontend','p4_preflight','p4_init_usage'}];init=[x for _,x in ev if x['event']=='model_initialization'];usage=[x for _,x in ev if x['event']=='p4_init_usage'];rows=[json.loads(l)for l in(d/'stdout.jsonl').read_text().splitlines()]
  gaps.append({'exit':q['exit'],'rows':rows,'state_sha256':digest(raw),'initializations':init,'hits':sum(sum(x['hits'])for x in usage)})
 result['gap']={'R0':gaps[0],'RI':gaps[1],'pass':gaps[0]['exit']==gaps[1]['exit']==0 and equal(gaps[0]['rows'],gaps[1]['rows'])and gaps[0]['state_sha256']==gaps[1]['state_sha256']and any(x.get('reason')=='external_reinitialization'for x in gaps[1]['initializations'])and gaps[1]['hits']>=2}
 dump(out/'GAP_RESULT.json',result['gap'])
 if not result['gap']['pass']:raise RuntimeError('Fixed kernel gap coverage/parity failed')
 d=out/'late-fault';q,ev=execute(b/'actor_fault_test',[H/'configs/candidate_executor.yaml'],d,{**env,'P4_INTEGRATION_MODE':'RI','P4_TEST_LATE_FEATURE_FAULT':'1'},R/'evidence/cpu-inputs-001/late-fault-prefix.jsonl')
 rows=[json.loads(l)for l in(d/'stdout.jsonl').read_text().splitlines()];faults=[x for _,x in ev if x['event']=='p4_init_usage'and x['fatal']]
 result['late_fault']={'exit':q['exit'],'rows':rows,'fatal_events':faults,'pass':q['exit']!=0 and len(faults)==1 and len(rows)==4 and all(x.get('status')=='ok'for x in rows[:3])and rows[-1].get('status')=='error'and len(rows[-1])!=21}
 dump(out/'LATE_FAULT_RESULT.json',result['late_fault'])
 if not result['late_fault']['pass']:raise RuntimeError('Late fault did not suppress normal control result')
 check(seal['files']);result['status']='PASS_CPU_MECHANICS_AND_BOUNDARIES';dump(out/'RESULT.json',result);print(result['status'])
if __name__=='__main__':main()
