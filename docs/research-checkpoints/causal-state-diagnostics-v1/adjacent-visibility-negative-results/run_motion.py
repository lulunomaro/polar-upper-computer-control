from pathlib import Path
import json,subprocess,time,os,hashlib
R=Path(__file__).resolve().parent
assert json.loads((R/'PREREQUISITE_RESULT.json').read_text())['passed']
records=[]
for v in ['baseline','isolation','candidate']:
 out=R/'prerequisites_rev02'/('motion_'+v);out.mkdir();cmd=[str(R/'bin'/('motion_'+v))];t=time.monotonic()
 with(out/'stdout.log').open('x')as so,(out/'events.jsonl').open('x')as se:p=subprocess.run(cmd,stdout=so,stderr=se,timeout=90,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'))
 records.append({'variant':v,'cmd':cmd,'exit':p.returncode,'elapsed_s':time.monotonic()-t,'stdout':(out/'stdout.log').read_text(),'hashes':{x.name:hashlib.sha256(x.read_bytes()).hexdigest()for x in out.iterdir()}})
 (R/'MOTION_RUNS.json').write_text(json.dumps(records,indent=2)+'\n');print(v,p.returncode,records[-1]['stdout'].splitlines()[-1],flush=True)
 if p.returncode:raise RuntimeError('Motion fixture failed; stop')
