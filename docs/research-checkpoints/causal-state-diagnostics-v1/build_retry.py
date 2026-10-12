from pathlib import Path
import json,subprocess,time,hashlib,difflib
R=Path(__file__).resolve().parent;W=R.parent;src=R/'source/module/tracker/model/robot.cpp';base=W/'association-trusted-prior-candidate/source/module/tracker/model/robot.cpp'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((W/'association-shadow-audit/combined_build_manifest.json').read_text());records=[]
for name,defs in [('off',[]),('on',['-DRMCS_CAUSAL_STATE_TRACE'])]:
 obj=R/(name+'.o');cmd=m['compile'].copy();cmd[1:1]=['-I'+str(R/'source'),*defs];cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
 if name=='off':
  if not obj.exists():raise RuntimeError('Expected first successful off compilation')
  elapsed=None;interval=(obj.stat().st_mtime_ns-(R/'off_compile.log').stat().st_mtime_ns)/1e9
 else:
  start=time.monotonic()
  with (R/'on_compile.log').open('x') as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
  elapsed=time.monotonic()-start;interval=None
 record={'variant':name,'compile':cmd,'compile_elapsed_s':elapsed,'off_compile_filesystem_interval_estimate_s':interval,'object_sha256':sha(obj)}
 records.append(record);(R/'BUILD_PROGRESS.json').write_text(json.dumps(records,indent=2)+'\n')
 link=[str(obj)if x.endswith('/shadow_robot_combined.o')else x for x in m['link']]
 link=[str(W/'t3b-postformal-diagnosis-v1/fire_trace.o')if x.endswith('/candidate__src__kernel__fire_control.cpp.o')else x for x in link]
 link=[str(W/'fire-horizon-consistency-candidate/t3b/trajectory.o')if x.endswith('/candidate__src__module__fire_control__trajectory_solution.cpp.o')else x for x in link]
 binary=R/'bin'/('numeric_'+name);link[link.index('-o')+1]=str(binary)
 start=time.monotonic()
 with (R/(name+'_relink.log')).open('x') as f:subprocess.run(['nice','-n','10',*link],stdout=f,stderr=f,check=True)
 record.update(link=link,link_elapsed_s=time.monotonic()-start,binary_sha256=sha(binary));(R/'BUILD_PROGRESS.json').write_text(json.dumps(records,indent=2)+'\n')
 print(name,'ready',record,flush=True)
inputs={str(p.relative_to(W)):sha(p)for p in [base,src,R/'source/module/tracker/causal_audit_state.hpp',R/'source/module/tracker/association_transaction.hpp',W/'reversal-tracking-diagnosis/numeric_trace_main.cpp']}
for item in records:
 for x in item['link']:
  p=Path(x)
  if p.is_file()and(p.suffix=='.o'or '.so'in p.name):inputs[str(p)]=sha(p)
result={'scope':'Exactly two serial RobotModel TU compilations. Reused all remaining numeric-wrapper/tracker/T3B fire+trajectory objects. No build/inference/render of other algorithms.','first_attempt':'Off object compiled, link failed because T3B fire trace needs its original trajectory.o. Initial error retained; off object reused with exact identity, no repeated off compilation.','timing_limit':'First off compilation monotonic elapsed was not persisted before link failure. Filesystem write interval is explicitly only an estimate; second compilation and final links have measured monotonic durations.','macro_default_off_source_exact':True,'input_files':inputs,'builds':records}
(R/'BUILD_MANIFEST.json').write_text(json.dumps(result,indent=2)+'\n')
(R/'DIAGNOSTIC_ONLY.patch').write_text(''.join(difflib.unified_diff(base.read_text().splitlines(True),src.read_text().splitlines(True),fromfile='a/src/module/tracker/model/robot.cpp',tofile='b/src/module/tracker/model/robot.cpp')))
