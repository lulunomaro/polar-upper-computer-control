from pathlib import Path
import json,subprocess,time,hashlib,os,difflib
R=Path(__file__).resolve().parent;W=R.parent;src=R/'source/module/tracker/model/robot.cpp';base=W/'association-trusted-prior-candidate/source/module/tracker/model/robot.cpp'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
if sha(base)!='4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e':raise RuntimeError('Frozen T2 source changed')
manifest=json.loads((W/'association-shadow-audit/combined_build_manifest.json').read_text()); records=[]
(R/'bin').mkdir(exist_ok=True)
# Existing actor $ORIGIN dependency layout, not new dependency installation.
(R/'deps').symlink_to(W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/deps',target_is_directory=True)
flags=['/usr/bin/g++','-std=c++23','-O2','-Wall','-Wextra','-Werror','-I'+str(R/'source')]
start=time.monotonic();cmd=flags+[str(R/'tests/audit_state_test.cpp'),'-o',str(R/'bin/audit_state_test')]
with (R/'unit_build.log').open('x') as f:subprocess.run(cmd,stdout=f,stderr=f,check=True)
with (R/'UNIT.log').open('x') as f:subprocess.run([str(R/'bin/audit_state_test')],stdout=f,stderr=f,check=True)
records.append({'name':'standalone_metadata_unit','command':cmd,'elapsed_s':time.monotonic()-start})
for variant,defs in [('off',[]),('on',['-DRMCS_CAUSAL_STATE_TRACE'])]:
 obj=R/(variant+'.o');cmd=manifest['compile'].copy();cmd[1:1]=['-I'+str(R/'source'),*defs];cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
 start=time.monotonic()
 with (R/(variant+'_compile.log')).open('x') as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
 elapsed=time.monotonic()-start
 link=[str(obj)if x.endswith('/shadow_robot_combined.o')else x for x in manifest['link']]
 # Reuse the already-qualified T3B fire-horizon object; no fire/control rebuild.
 link=[str(W/'t3b-postformal-diagnosis-v1/fire_trace.o')if x.endswith('/candidate__src__kernel__fire_control.cpp.o')else x for x in link]
 binary=R/'bin'/('numeric_'+variant);link[link.index('-o')+1]=str(binary);start=time.monotonic()
 with (R/(variant+'_link.log')).open('x') as f:subprocess.run(['nice','-n','10',*link],stdout=f,stderr=f,check=True)
 records.append({'name':variant,'compile':cmd,'link':link,'compile_elapsed_s':elapsed,'link_elapsed_s':time.monotonic()-start,'object_sha256':sha(obj),'binary_sha256':sha(binary)})
 (R/'BUILD_PROGRESS.json').write_text(json.dumps(records,indent=2)+'\n');print(variant,'compiled/linked',round(elapsed,3),flush=True)
allinputs={str(p.relative_to(W)):sha(p)for p in [base,src,R/'source/module/tracker/causal_audit_state.hpp',R/'source/module/tracker/association_transaction.hpp',W/'reversal-tracking-diagnosis/numeric_trace_main.cpp']}
for item in records:
 for x in item.get('link',[]):
  p=Path(x)
  if p.is_file() and (p.suffix=='.o' or '.so' in p.name):allinputs[str(p)]=sha(p)
result={'scope':'Two serial RobotModel translation-unit builds only; metadata switch off/on; existing numeric wrapper/tracker/T3B fire trace/all other objects reused','source_macro_default':'off','numerical_source_after_removing_new_guards_exact':True,'input_files':allinputs,'builds':records}
(R/'BUILD_MANIFEST.json').write_text(json.dumps(result,indent=2)+'\n')
(R/'DIAGNOSTIC_ONLY.patch').write_text(''.join(difflib.unified_diff(base.read_text().splitlines(True),src.read_text().splitlines(True),fromfile='a/src/module/tracker/model/robot.cpp',tofile='b/src/module/tracker/model/robot.cpp')))
