from pathlib import Path
import hashlib,json,subprocess,time
R=Path(__file__).resolve().parent;W=R.parent
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
base=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/main.cpp';src=R/'capture_main.cpp'
text=src.read_text();a=text.index('#ifdef RMCS_MEASURED_OBSERVATION_TRACE\n');b=text.index('#endif\n',a)+len('#endif\n')
if text[:a]+text[b:]!=base.read_text():raise RuntimeError('Wrapper changed original source')
old=json.loads((W/'t3b-postformal-diagnosis-v1/BUILD_MANIFEST.json').read_text()); ours=json.loads((W/'autoaim-causal-state-diagnostics-v1/BUILD_MANIFEST.json').read_text())
original_obj=W/'association-trusted-prior-candidate/formal_actor/candidate.o';off=W/'autoaim-causal-state-diagnostics-v1/off.o';on=W/'autoaim-causal-state-diagnostics-v1/on.o'
if sha(original_obj)!=sha(off):raise RuntimeError('T3B model mismatch')
for p,h in old['files'].items():
 if sha(p)!=h:raise RuntimeError('T3B input identity drift '+p)
obj=R/'capture_main.o';cmd=ours['builds'][0]['compile'].copy();cmd[1:1]=['-DRMCS_MEASURED_OBSERVATION_TRACE','-I'+str(base.parent)];cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
start=time.monotonic()
with (R/'compile_retry.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
elapsed=time.monotonic()-start
link=old['link'].copy();original_main=next(x for x in link if x.endswith('/main.cpp.o'));link=[str(obj)if x==original_main else str(on)if x==str(original_obj)else x for x in link];binary=R/'capture_actor';link[link.index('-o')+1]=str(binary)
# Same local runtime library search paths as the qualified numeric actors.
link.extend(x for x in ours['builds'][1]['link'] if x.startswith('-Wl,-rpath,/workspace/'))
start=time.monotonic()
with (R/'link_retry.log').open('x')as f:subprocess.run(['nice','-n','10',*link],stdout=f,stderr=f,check=True)
link_elapsed=time.monotonic()-start
files={str(p):sha(p)for p in [base,src,original_obj,off,on,Path(__file__),R/'CONTRACT.md']}
for x in link:
 p=Path(x)
 if p.is_file() and(p.suffix=='.o'or '.so'in p.name):files[str(p)]=sha(p)
result={'scope':'One new capture wrapper TU; zero RobotModel or other TU recompiles; existing T3B object set except wrapper and macro-on diagnostics model','original_wrapper_sha256':sha(base),'capture_wrapper_sha256':sha(src),'strip_trace_restores_original_wrapper':True,'default_off_object_identical_to_original_t3b':True,'original_main_object':{'path':original_main,'sha256':sha(original_main)},'compile':cmd,'compile_elapsed_s':elapsed,'link':link,'link_elapsed_s':link_elapsed,'files':files,'binary_sha256':sha(binary)}
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items()if k not in['compile','link','files']},indent=2))
