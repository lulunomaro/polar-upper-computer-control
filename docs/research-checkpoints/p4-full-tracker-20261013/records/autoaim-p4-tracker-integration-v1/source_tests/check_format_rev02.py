from pathlib import Path
import json,hashlib,re,subprocess,os,time
R=Path(__file__).resolve().parents[1];T=R/'source_tests';S=R/'source';D=T/'format_rev02';D.mkdir(exist_ok=False)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
a=S/'p4_init_cache.cpp';b=S/'p4_init_cache_rev02.cpp'
if re.sub(r'\s+','',a.read_text())!=re.sub(r'\s+','',b.read_text()):raise SystemExit('Not whitespace-only')
old=json.loads((T/'BUILD_AND_TEST.json').read_text());jobs=[]
for item in old:
 name=item['name'];cmd=[x.replace(str(a),str(b)).replace(str(T/'test_cache_logic'),str(D/'test_cache_logic')).replace(str(T/'test_cache_source'),str(D/'test_cache_source')) for x in item['command']]
 # Test sources themselves remain frozen original files; only executable destinations change.
 cmd=[x.replace(str(D/'test_cache_logic.cpp'),str(T/'test_cache_logic.cpp')).replace(str(D/'test_cache_source.cpp'),str(T/'test_cache_source.cpp')) for x in cmd]
 if name=='compile_logic':cmd[1:1]=['-Wall','-Wextra','-Wpedantic'] # full Werror is checked on production TU below, stub is not production.
 t=time.monotonic()
 with (D/(name+'.stdout')).open('w') as out,(D/(name+'.stderr')).open('w') as err:
  with (T/'SOURCE_PROBE_INPUT.jsonl').open() as source_input:
   p=subprocess.run(cmd,stdin=source_input if name=='run_source' else subprocess.DEVNULL,stdout=out,stderr=err,timeout=120,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1'))
 jobs.append(dict(name=name,command=cmd,exit=p.returncode,seconds=time.monotonic()-t));(D/'RESULT.json').write_text(json.dumps(jobs,indent=2)+'\n')
 if p.returncode:raise SystemExit(name+' failed')
# Reproduce exact production warning flags with syntax-only, no object shared with actor.
pre=json.loads((R/'build-002/PREBUILD_SEAL.json').read_text())['jobs'];cmd=next(x['command'] for x in pre if x['name']=='init_cache');cmd=[x.replace(str(a),str(b)) for x in cmd];oi=cmd.index('-o');cmd=cmd[:oi];cmd=[x for x in cmd if x!='-c']+['-fsyntax-only'];t=time.monotonic()
with (D/'production_werror.stdout').open('w') as out,(D/'production_werror.stderr').open('w') as err:p=subprocess.run(cmd,stdout=out,stderr=err,timeout=120)
jobs.append(dict(name='production_werror_syntax',command=cmd,exit=p.returncode,seconds=time.monotonic()-t));(D/'RESULT.json').write_text(json.dumps(jobs,indent=2)+'\n')
if p.returncode:raise SystemExit('production Werror failed')
print(json.dumps(dict(status='PASS_WHITESPACE_ONLY_SOURCE_REVISION',original_sha256=sha(a),revised_sha256=sha(b),logic=json.loads((D/'run_logic.stdout').read_text()),source=json.loads((D/'run_source.stdout').read_text()))))
