from pathlib import Path
import json,subprocess,os,time,hashlib,re,struct
R=Path(__file__).resolve().parent;W=R.parent;OLD=W/'autoaim-adjacent-visibility-recovery-v1';sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();m=json.loads((R/'BUILD_MANIFEST.json').read_text())
for p,h in m['files'].items():assert sha(p)==h,p
config=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate.yaml';outbase=R/'prerequisites';outbase.mkdir();runs=[]
for fixture in ['micro','recorded','lifecycle','motion']:
 for v in ['isolation','candidate']:
  out=outbase/(fixture+'_'+v);out.mkdir();args=[]
  if fixture=='recorded':args=[str(W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json')]
  if fixture=='lifecycle':args=[str(config),str(out)]
  cmd=[str(R/'bin'/(fixture+'_'+v)),*args];t=time.monotonic()
  with(out/'stdout.log').open('x')as so,(out/'events.jsonl').open('x')as se:p=subprocess.run(cmd,stdout=so,stderr=se,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'),timeout=90)
  rec={'fixture':fixture,'variant':v,'cmd':cmd,'exit':p.returncode,'elapsed_s':time.monotonic()-t,'stdout':(out/'stdout.log').read_text(),'hashes':{x.name:sha(x)for x in out.iterdir()if x.is_file()}};runs.append(rec);(R/'PREREQUISITE_RUNS.json').write_text(json.dumps(runs,indent=2)+'\n');print(fixture,v,p.returncode,rec['stdout'].splitlines()[-1],flush=True)
  if p.returncode:raise RuntimeError('Fixture failed; STOP')
 # Reject on micro/recorded/lifecycle gate before running motion.
 if fixture=='lifecycle':subprocess.run(['python',str(R/'analyze_prerequisites.py')],check=True)
subprocess.run(['python',str(R/'analyze_motion.py')],check=True)
