"""Local untraced formal actor link; no frozen-tree edits, renderer or deployment."""
from pathlib import Path
import json,hashlib,subprocess
r=Path(__file__).resolve().parent;w=r.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';out=r/'formal_actor';out.mkdir(exist_ok=True)
dependency_link=r/'deps'
if not dependency_link.exists():dependency_link.symlink_to(head/'deps',target_is_directory=True)
assert dependency_link.resolve()==(head/'deps').resolve()
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
seal=json.loads((r/'PREREPLAY_SEAL.json').read_text())
for p,h in seal['files'].items():assert sha(p)==h,p
m=json.loads((head/'build/candidate/build_manifest.json').read_text());official=head/'build/rmcs_rebuild_candidate';assert sha(official)==m['binary_sha256']=='a35355c8c1f6daccdc55297656e3289520a7adbe3584ddf40145f61ca951a8be'
commands=json.loads((head/'build/candidate/compile_commands.json').read_text());original_source=head/'candidate/src/module/tracker/model/robot.cpp'
cc=next(x['arguments'] for x in commands if x['file']==str(original_source));original_object=cc[cc.index('-o')+1]
inputs={str(p):sha(p) for p in [head/'main.cpp',head/'build/candidate/main.cpp.o',head/'build/candidate/build_manifest.json',head/'build/candidate/compile_commands.json',original_source,r/'source/module/tracker/model/robot.cpp',r/'source/module/tracker/association_transaction.hpp']}
for arg in m['link']:
 p=Path(arg)
 if p.is_absolute() and p.is_file():inputs[str(p)]=sha(p)
rows=[]
for name,defs in [('candidate',[]),('isolation',['-DRMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL'])]:
 cmd=cc.copy();cmd[1:1]=['-Werror','-I'+str(r/'source'),*defs];cmd[cmd.index('-c')+1]=str(r/'source/module/tracker/model/robot.cpp');obj=out/(name+'.o');cmd[cmd.index('-o')+1]=str(obj)
 assert not any('TRANSACTION_TRACE' in x for x in cmd)
 for label,args in [('syntax',cmd[:cmd.index('-c')]+['-fsyntax-only',str(r/'source/module/tracker/model/robot.cpp')]),('compile',cmd)]:
  with (out/f'{name}_{label}.log').open('w') as log:subprocess.run(['nice','-n','10',*args],stdout=log,stderr=log,check=True)
 link=[str(obj) if x==original_object else x for x in m['link']];binary=out/('rmcs_formal_'+name);link[link.index('-o')+1]=str(binary)
 # The original relocatable rpath refers to its original layout. Runtime uses
 # a research-only deps symlink preserves that layout and the same signed libraries.
 with (out/f'{name}_link.log').open('w') as log:subprocess.run(['nice','-n','10',*link],stdout=log,stderr=log,check=True)
 rows.append({'name':name,'compile':cmd,'link':link,'binary_sha256':sha(binary),'object_sha256':sha(obj),'diagnostic_trace_macro':False,'formal_wrapper_main_object_sha256':sha(head/'build/candidate/main.cpp.o')})
for p,h in inputs.items():assert sha(p)==h,p
(out/'FORMAL_BUILD_MANIFEST.json').write_text(json.dumps({'scope':'Source-identical T2, trace disabled, unchanged original formal main.cpp and all other combined079a objects/configs. Build identity only, not closed-loop approval.','dependency_layout_link':str(dependency_link),'dependency_layout_target':str(head/'deps'),'baseline_binary_sha256':sha(official),'input_files':inputs,'variants':rows,'launch_environment_source':str(head/'configs/candidate_spec.json'),'launch_environment_source_sha256':sha(head/'configs/candidate_spec.json')},indent=2)+'\n')
print('built formal actor variants',flush=True)
