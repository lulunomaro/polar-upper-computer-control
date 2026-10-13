from pathlib import Path
import hashlib,json,subprocess
r=Path(__file__).resolve().parent;w=r.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';t2=w/'association-trusted-prior-candidate';(r/'bin').mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
source=r/'source/kernel/fire_control.cpp';original=head/'candidate/src/kernel/fire_control.cpp';commands=json.loads((head/'build/candidate/compile_commands.json').read_text());base=next(c['arguments'] for c in commands if c['file']==str(original))
cc=base.copy();cc[1:1]=['-Werror','-DRMCS_FIRE_HORIZON_TRACE'];obj=r/'fire_trace.o';cc[cc.index('-c')+1]=str(source);cc[cc.index('-o')+1]=str(obj)
for label,cmd in [('syntax',cc[:cc.index('-c')]+['-fsyntax-only',str(source)]),('compile',cc)]:
 with (r/f'trace_{label}.log').open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
formal=json.loads((t2/'formal_actor/FORMAL_BUILD_MANIFEST.json').read_text());row=next(x for x in formal['variants'] if x['name']=='candidate');link=row['link'].copy();oldfire=base[base.index('-o')+1];oldrobot=row['compile'][row['compile'].index('-o')+1];robot=t2/'candidate.o'
assert oldfire in link and oldrobot in link;link=[str(obj) if x==oldfire else str(robot) if x==oldrobot else x for x in link];link[link.index('-o')+1]=str(r/'bin/fire_trace_t2')
assert sha(t2/'source/module/tracker/model/robot.cpp')=='4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e'
if not (r/'deps').exists():(r/'deps').symlink_to(head/'deps',target_is_directory=True)
with (r/'trace_link.log').open('w') as log:subprocess.run(['nice','-n','10',*link],stdout=log,stderr=log,check=True)
files=set([original,source,t2/'source/module/tracker/model/robot.cpp',t2/'source/module/tracker/association_transaction.hpp',t2/'candidate.o',r/'TRACE_CONTRACT.md',r/'instrument_fire.py',r/'build_trace.py'])
for arg in cc+link:
 p=Path(arg)
 if p.is_absolute() and p.is_file():files.add(p)
out={'scope':'T2 read-only fire horizon and RobotModel transaction trace, original formal wrapper and all other objects','compile':cc,'link':link,'binary_sha256':sha(r/'bin/fire_trace_t2'),'files':{str(p):sha(p) for p in sorted(files)}}
(r/'TRACE_BUILD_MANIFEST.json').write_text(json.dumps(out,indent=2)+'\n');print(out['binary_sha256'])
