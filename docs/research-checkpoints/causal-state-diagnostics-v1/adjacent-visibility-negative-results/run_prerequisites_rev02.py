from pathlib import Path
import json,subprocess,os,time,hashlib
R=Path(__file__).resolve().parent;W=R.parent;sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
manifest=json.loads((R/'BUILD_MANIFEST.json').read_text())
fixture_rev=json.loads((R/'MICRO_FIXTURE_REV02.json').read_text())
for p,h in manifest['files'].items():
 expected=fixture_rev['source_sha'] if p==str(R/'micro_main.cpp') else h
 assert sha(p)==expected,p
for x in fixture_rev['links']:assert sha(x['cmd'][-1])==x['binary_sha']
config=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate.yaml'
outputs=R/'prerequisites_rev02';outputs.mkdir(exist_ok=True);records=[]
for fixture in ['micro','recorded','lifecycle']:
 for v in ['baseline','isolation','candidate']:
  out=outputs/(fixture+'_'+v);out.mkdir();args=[]
  if fixture=='recorded':args=[str(W/'tracking-prediction-review/guarded_source/test/tracker_projection/fixtures/initial_association.json')]
  if fixture=='lifecycle':args=[str(config),str(out)]
  cmd=[str(R/'bin'/((fixture+'_rev02_' if fixture=='micro' else fixture+'_')+v)),*args];start=time.monotonic()
  with(out/'stdout.log').open('x')as so,(out/'events.jsonl').open('x')as se:p=subprocess.run(cmd,stdout=so,stderr=se,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'),timeout=30)
  rec={'fixture':fixture,'variant':v,'cmd':cmd,'exit':p.returncode,'elapsed_s':time.monotonic()-start,'stdout':(out/'stdout.log').read_text(),'hashes':{x.name:sha(x)for x in out.iterdir()if x.is_file()}};records.append(rec)
  (R/'PREREQUISITE_RUNS_REV02.json').write_text(json.dumps(records,indent=2)+'\n');print(fixture,v,p.returncode,flush=True)
  if p.returncode:raise RuntimeError('Fixture nonzero; stop performance')
