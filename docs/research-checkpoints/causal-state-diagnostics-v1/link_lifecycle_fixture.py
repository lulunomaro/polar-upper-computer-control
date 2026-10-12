from pathlib import Path
import json,subprocess,os,time,hashlib,collections
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
objects=[W/'association-shadow-audit/lifecycle_main.o',*[W/'tracking-prediction-review/guarded-clean-verification'/f'model_{i}.o'for i in range(2,6)]]
config=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate.yaml'
libs=['/usr/lib/x86_64-linux-gnu/libopencv_calib3d.so.4.10.0','/usr/lib/x86_64-linux-gnu/libopencv_core.so.4.10.0','/usr/lib/x86_64-linux-gnu/libyaml-cpp.so.0.8.0'];results=[]
for variant in ('off','on'):
 out=R/('lifecycle_'+variant);out.mkdir(exist_ok=False);binary=R/'bin'/('lifecycle_'+variant)
 command=['/usr/bin/g++','-fsanitize=address,undefined',str(objects[0]),str(R/(variant+'.o')),*map(str,objects[1:]),*libs,'-o',str(binary)]
 start=time.monotonic()
 with (out/'link.log').open('x')as f:subprocess.run(command,stdout=f,stderr=f,check=True)
 elapsed=time.monotonic()-start
 with (out/'stdout.log').open('x')as stdout,(out/'stderr.jsonl').open('x')as stderr:
  p=subprocess.run([str(binary),str(config),str(out)],stdout=stdout,stderr=stderr,timeout=20,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1'))
 events=[]
 for line in (out/'stderr.jsonl').read_text().splitlines():
  if line.startswith('{'):events.append(json.loads(line))
 result={'variant':variant,'link':command,'link_elapsed_s':elapsed,'binary_sha256':sha(binary),'exit_code':p.returncode,'stdout':(out/'stdout.log').read_text(),'event_counts':dict(collections.Counter(x['event']for x in events)),
 'initialization_outcomes':dict(collections.Counter(str(x['accepted'])for x in events if x['event']=='model_initialization')),
 'commit_reasons':dict(collections.Counter(x['reason']for x in events if x['event']=='model_correction_commit')),
 'failed_commits':sum(not x['accepted']for x in events if x['event']=='model_correction_commit'),'stderr_sha256':sha(out/'stderr.jsonl')}
 results.append(result)
 if p.returncode!=0:raise RuntimeError('Existing lifecycle fixture failed: '+variant)
if results[0]['stdout']!=results[1]['stdout']or 'checks=90'not in results[0]['stdout']:raise RuntimeError('Unexpected existing lifecycle result')
report={'scope':'Existing 90-check actual RobotModel numeric lifecycle fixture, relink only; no additional TU compilation/inference/render','limitations':'Reused fixture/geometry objects carry their existing ASan/UBSan instrumentation; new off/on RobotModel objects are the non-sanitized native-actor objects. Not full sanitizer coverage.','input_files':{str(p):sha(p)for p in [*objects,config,W/'association-shadow-audit/lifecycle_shadow.cpp',R/'off.o',R/'on.o']},'variants':results}
(R/'LIFECYCLE_RESULT.json').open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
