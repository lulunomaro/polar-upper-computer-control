from pathlib import Path
import json,subprocess,hashlib
r=Path(__file__).resolve().parent;stage=r.parent;w=stage.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';t2=w/'association-trusted-prior-candidate';out=r/'formal_actor';out.mkdir(exist_ok=True);sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((r/'MECHANISM_PRETEST_SEAL.json').read_text())
for p,h in seal['files'].items():assert sha(w/p if not Path(p).is_absolute() else p)==h,p
formal=json.loads((t2/'formal_actor/FORMAL_BUILD_MANIFEST.json').read_text());originalrow=next(x for x in formal['variants'] if x['name']=='candidate');commands=json.loads((head/'build/candidate/compile_commands.json').read_text());link=originalrow['link'].copy();compiled=[];files=set()
for relative in ['kernel/fire_control.cpp','module/fire_control/trajectory_solution.cpp']:
 old=head/'candidate/src'/relative;src=r/'source'/relative;base=next(x['arguments'] for x in commands if x['file']==str(old));cc=base.copy();cc[1:1]=['-Werror','-I'+str(r/'source')];obj=out/(Path(relative).stem+'.o');cc[cc.index('-c')+1]=str(src);cc[cc.index('-o')+1]=str(obj)
 assert not any('TRACE' in x or 'PRESERVE' in x or 'DIAGNOSTIC' in x for x in cc)
 for mode,cmd in [('syntax',cc[:cc.index('-c')]+['-fsyntax-only',str(src)]),('compile',cc)]:
  with (out/(Path(relative).stem+'_'+mode+'.log')).open('w') as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
 oldobj=base[base.index('-o')+1];assert oldobj in link;link=[str(obj) if x==oldobj else x for x in link];compiled.append({'source':str(src),'original_source':str(old),'compile':cc,'object':str(obj),'object_sha256':sha(obj)});files|={old,src,obj}
binary=out/'rmcs_formal_t3b';link[link.index('-o')+1]=str(binary)
with (out/'link.log').open('w') as f:subprocess.run(['nice','-n','10',*link],stdout=f,stderr=f,check=True)
for x in link:
 p=Path(x)
 if p.is_absolute() and p.is_file():files.add(p)
files|={r/'source/module/fire_control/incoming_intercept.hpp',r/'source/module/fire_control/trajectory_solution.hpp',r/'build_formal.py',r/'MECHANISM_PRETEST_SEAL.json',stage/'T3B_CONTRACT.md',stage/'T3B_PREREGISTRATION.json',t2/'source/module/tracker/model/robot.cpp',t2/'source/module/tracker/association_transaction.hpp',t2/'formal_actor/FORMAL_BUILD_MANIFEST.json'}
for p in (head/'configs').glob('*'):
 if p.is_file():files.add(p)
manifest={'scope':'Formal T3B actor, no diagnostic or preserve-original macros. Minimal module rebuild, NOT full clean rebuild. Original formal wrapper/detector/tracker objects reused; T2 robot object identical; only fire_control and trajectory_solution translation units recompiled. Incoming helper is header-only.','binary':str(binary),'binary_sha256':sha(binary),'compiled_translation_units':compiled,'link':link,'files':{str(p):sha(p) for p in sorted(files)},'modified_source_sha256':{str(p.relative_to(r/'source')):sha(p) for p in sorted((r/'source').rglob('*')) if p.is_file()},'robot_object':next(x for x in link if 'robot.o' in x or '__model__robot.cpp.o' in x),'dependency_layout':'binary in t3b/formal_actor uses original $ORIGIN/../deps rpath; t3b/deps links original headless deps. Copy matching dependency tree or preserve this layout.'}
(out/'FORMAL_BUILD_MANIFEST.json').write_text(json.dumps(manifest,indent=2)+'\n');print(json.dumps({k:manifest[k] for k in ['binary','binary_sha256','modified_source_sha256','robot_object']},indent=2))
