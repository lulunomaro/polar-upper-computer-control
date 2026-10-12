from pathlib import Path
import json,subprocess,os,hashlib
r=Path(__file__).resolve().parent;w=r.parent;t=w/'tracking-prediction-review';old=w/'association-shadow-audit';deps=w/'autoaim-benchmark-repro-geometry-v3/headless_rebuild/deps/usr'
flags=['-std=c++23','-O1','-g0','-Wall','-Wextra','-Wpedantic','-Werror','-fsanitize=address,undefined','-fno-omit-frame-pointer','-DRMCS_ASSOCIATION_TRANSACTION_TRACE','-I'+str(r/'source'),'-I'+str(t/'guarded_source/test/tracker_projection/shims'),'-I'+str(t/'guarded_source/src')]
for d in ['include','include/eigen3','include/opencv4']:flags+=['-isystem',str(deps/d)]
libs=['/usr/lib/x86_64-linux-gnu/libopencv_calib3d.so.4.10.0','/usr/lib/x86_64-linux-gnu/libopencv_core.so.4.10.0','/usr/lib/x86_64-linux-gnu/libyaml-cpp.so.0.8.0']
commands=[]
def run(label,cmd):
 commands.append({'label':label,'command':cmd})
 with (r/(label+'.log')).open('w') as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
for variant,defs in [('candidate',[]),('isolation',['-DRMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL'])]:
 source=r/'source/module/tracker/model/robot.cpp';obj=r/f'fixture_{variant}.o';f=flags+defs
 run('fixture_'+variant+'_syntax',['g++',*f,'-fsyntax-only',str(source)])
 run('fixture_'+variant+'_compile',['g++',*f,'-c',str(source),'-o',str(obj)])
 objects=[str(obj),*[str(t/'guarded-clean-verification'/f'model_{i}.o') for i in range(2,6)]]
 for name,args in [('motion',[]),('recorded',[str(t/'guarded_source/test/tracker_projection/fixtures/initial_association.json')]),('lifecycle',[str(w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/configs/candidate.yaml'),str(r)])]:
  binary=r/f'{name}_{variant}';run(name+'_'+variant+'_link',['g++',*f,str(old/f'{name}_main.o'),*objects,*libs,'-o',str(binary)])
  with (r/f'{name}_{variant}_stdout.log').open('w') as stdout,(r/f'{name}_{variant}_trace.jsonl').open('w') as stderr:
   result=subprocess.run(['nice','-n','10',str(binary),*args],stdout=stdout,stderr=stderr,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1'))
  print(name,variant,'exit',result.returncode,flush=True)
  commands.append({'case':name,'variant':variant,'exit_code':result.returncode,'binary_sha256':hashlib.sha256(binary.read_bytes()).hexdigest()})
(r/'FIXTURE_MANIFEST.json').write_text(json.dumps(commands,indent=2)+'\n')
