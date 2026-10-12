from pathlib import Path
import json,subprocess,hashlib,os
r=Path(__file__).resolve().parent;w=r.parent.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';build=r/'test_build';build.mkdir(exist_ok=True)
old=w/'ballistic-fire-review/build-candidate';lib=w/'autoaim-benchmark-repro/headless_rebuild/deps/usr/lib/x86_64-linux-gnu'
common=['g++','-std=c++23','-O1','-g','-fsanitize=address,undefined','-fno-omit-frame-pointer','-Wall','-Wextra','-Wpedantic','-Werror','-Wno-unused-function','-I'+str(r/'source'),'-I'+str(head/'candidate/src'),'-I'+str(head/'shims'),'-I'+str(head/'candidate/src/kernel'),'-I'+str(head/'candidate/test')]
for p in ['include','include/opencv4','include/eigen3']:common+=['-isystem',str(head/'deps/usr'/p)]
files={'test':r/'test/incoming_test.cpp','candidate':r/'source/kernel/fire_control.cpp','baseline':head/'candidate/src/kernel/fire_control.cpp','trajectory':r/'source/module/fire_control/trajectory_solution.cpp'};commands=[]
for name,src in files.items():
 for mode,extra in [('syntax',['-fsyntax-only',str(src)]),('compile',['-c',str(src),'-o',str(build/(name+'.o'))])]:
  cmd=common+extra;commands.append(cmd)
  with (build/f'{name}_{mode}.log').open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
for variant in ['baseline','candidate']:
 cmd=['g++','-fsanitize=address,undefined',str(build/'test.o'),str(build/(variant+'.o')),str(build/'trajectory.o'),*[str(old/(x+'.o')) for x in ['shoot_evaluator.cpp','printer.cpp']],'-L'+str(lib),'-Wl,-rpath,'+str(lib),'-lyaml-cpp','-lopencv_core','-lpthread','-o',str(build/variant)];commands.append(cmd)
 with (build/f'{variant}_link.log').open('w') as log:subprocess.run(cmd,stdout=log,stderr=log,check=True)
(run:=build/'commands.json').write_text(json.dumps(commands,indent=2)+'\n');print('BUILD_OK')
