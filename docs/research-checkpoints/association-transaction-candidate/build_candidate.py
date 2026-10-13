from pathlib import Path
import json,subprocess,hashlib,os
r=Path(__file__).resolve().parent;w=r.parent
m=json.loads((w/'association-shadow-audit/combined_build_manifest.json').read_text())
source=r/'source/module/tracker/model/robot.cpp';man=[]
for name,defs in [('candidate',['-DRMCS_ASSOCIATION_TRANSACTION_TRACE']),('isolation',['-DRMCS_ASSOCIATION_TRANSACTION_TRACE','-DRMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL'])]:
 obj=r/(name+'.o');cmd=m['compile'].copy();cmd[1:1]=['-I'+str(r/'source'),*defs];cmd[cmd.index('-c')+1]=str(source);cmd[cmd.index('-o')+1]=str(obj)
 for label,c in [('syntax',cmd[:cmd.index('-c')]+['-fsyntax-only',str(source)]),('compile',cmd)]:
  with (r/f'{name}_{label}.log').open('w') as f:subprocess.run(['nice','-n','10',*c],stdout=f,stderr=f,check=True)
 link=[str(obj) if x.endswith('/shadow_robot_combined.o') else x for x in m['link']];link[link.index('-o')+1]=str(r/name)
 with (r/f'{name}_link.log').open('w') as f:subprocess.run(['nice','-n','10',*link],stdout=f,stderr=f,check=True)
 man.append({'name':name,'compile':cmd,'link':link,'binary_sha256':hashlib.sha256((r/name).read_bytes()).hexdigest()});print(name,'built',flush=True)
(r/'BUILD_MANIFEST.json').write_text(json.dumps(man,indent=2)+'\n')
deps=w/'autoaim-benchmark-repro-geometry-v3/headless_rebuild/deps/usr'
flags=['-std=c++23','-O1','-g0','-Wall','-Wextra','-Wpedantic','-Werror','-fsanitize=address,undefined','-fno-omit-frame-pointer','-I'+str(r/'source'),'-isystem',str(deps/'include/eigen3')]
test=r/'tests/association_transaction_test.cpp'
for label,c in [('syntax',['g++',*flags,'-fsyntax-only',str(test)]),('build',['g++',*flags,str(test),'-o',str(r/'association_transaction_test')])]:
 with (r/f'unit_{label}.log').open('w') as f:subprocess.run(['nice','-n','10',*c],stdout=f,stderr=f,check=True)
with (r/'UNIT_TESTS.log').open('w') as f:subprocess.run(['nice','-n','10',str(r/'association_transaction_test')],stdout=f,stderr=f,check=True,env=dict(os.environ,ASAN_OPTIONS='detect_leaks=0',UBSAN_OPTIONS='halt_on_error=1'))
print('unit tests passed',flush=True)
