import os, json, subprocess, hashlib, time
from pathlib import Path
R=Path(__file__).resolve().parents[1]; W=R.parent; S=R/'source'; T=R/'source_tests'; B=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
manifest=[]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def run(name,cmd,stdin=None):
    start=time.monotonic();env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    with (T/(name+'.stdout')).open('w') as out,(T/(name+'.stderr')).open('w') as err:
        result=subprocess.run(list(map(str,cmd)),stdin=stdin,stdout=out,stderr=err,env=env,timeout=120)
    manifest.append(dict(name=name,command=list(map(str,cmd)),exit=result.returncode,seconds=time.monotonic()-start));(T/'BUILD_AND_TEST.json').write_text(json.dumps(manifest,indent=2)+'\n')
    if result.returncode:raise SystemExit(f'{name} failed: see retained logs')
includes=['-I'+str(S),'-I'+str(B/'shims'),'-I'+str(B/'candidate/src'),'-I'+str(B/'candidate/src/kernel')]
for p in ['deps/usr/include','deps/usr/include/opencv4','deps/usr/include/eigen3']:includes+=['-isystem',str(B/p)]
common=['g++','-std=c++23']+includes
run('compile_logic',common+['-O1','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer',T/'test_cache_logic.cpp',S/'p4_init_cache.cpp','-o',T/'test_cache_logic'])
run('run_logic',[T/'test_cache_logic'])
# Existing source P4 object is reused exactly, not a new algorithm build.
old=json.loads((W/'autoaim-pnp-refinement-scoped-rank-v1/BUILD_MANIFEST_REV03.json').read_text())['commands'][-1]['command']
objects=[p for p in old if str(p).endswith('.o')]
libs=[p for p in old if str(p).endswith('.so.4.10.0') or '.so.0.8' in str(p)]
run('compile_source',common+['-O2',T/'test_cache_source.cpp',S/'p4_init_cache.cpp']+objects+libs+['-o',T/'test_cache_source'])
inputs=json.loads((W/'autoaim-pixel-pnp-replay-v1/INPUTS.json').read_text())['streams'];selected=[];identities=[]
# Fixed first 16 nonempty recorded frames of each stream, all labels retained, no metric selection.
for item in inputs:
    p=Path(item['pnp_input']);actual=sha(p)
    if actual!=item['input_sha256']:raise RuntimeError('input hash mismatch')
    rows=[]
    for line in p.read_text().splitlines():
        if json.loads(line)['original2d']:
            rows.append(line)
            if len(rows)==16:break
    selected.extend(rows);identities.append(dict(stream=item['name'],path=str(p),sha256=actual,selected_nonempty_frames=len(rows)))
(T/'SOURCE_PROBE_INPUT.jsonl').write_text('\n'.join(selected)+'\n')
(T/'SOURCE_PROBE_INPUT_SEAL.json').write_text(json.dumps(dict(rule='first 16 nonempty frames per each of frozen 11 streams, all observations and both input variants',inputs=identities,selected_sha256=sha(T/'SOURCE_PROBE_INPUT.jsonl'),objects=[dict(path=p,sha256=sha(p)) for p in objects],libraries=[dict(path=p,sha256=sha(p)) for p in libs]),indent=2)+'\n')
with (T/'SOURCE_PROBE_INPUT.jsonl').open() as inp:run('run_source',[T/'test_cache_source'],inp)
print(json.dumps(dict(status='PASS_SOURCE_CACHE_MECHANICS_AND_ACTUAL_DEFAULT_PNP_PARITY',commands=len(manifest),logic=json.loads((T/'run_logic.stdout').read_text()),source=json.loads((T/'run_source.stdout').read_text()))))
