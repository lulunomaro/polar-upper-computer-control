"""Serial changed-TU build only. Never starts an actor or detector."""
if not __debug__:raise SystemExit('Refuses -O/-OO before imports/output')
from pathlib import Path
import argparse,hashlib,json,subprocess,time,os,sys
W=Path(__file__).resolve().parents[2];R=Path(__file__).resolve().parents[1];H=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x):
 with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n')
def commands(out):
 old=json.loads((W/'autoaim-causal-state-diagnostics-v1/BUILD_MANIFEST.json').read_text())['builds'][0]['compile']
 prefix=old[:old.index('-c')]
 prefix=[x for x in prefix if not x.startswith('-I'+str(W/'autoaim-causal-state-diagnostics-v1/source'))]
 prefix[1:1]=['-I'+str(H),'-I'+str(R/'source'),'-I'+str(R/'wrapper'),'-I'+str(W/'autoaim-pixel-lightbar-refinement-v1/source'),'-I'+str(H/'candidate/src/utility/math/solve_pnp')]
 targets=[('main',R/'wrapper/main.cpp',[]),('tracker',R/'wrapper/tracker_trace.cpp',['-DRMCS_P4_TRACKER_TRACE']),
          ('pnp',R/'source/pnp_solution.cpp',[]),('init_cache',R/'source/p4_init_cache_rev02.cpp',[]),
          ('robot',R/'source/module/tracker/model/robot.cpp',['-DRMCS_CAUSAL_STATE_TRACE','-DRMCS_ASSOCIATION_TRANSACTION_TRACE','-DRMCS_FULL_MODEL_STATE_TRACE'])]
 jobs=[{'name':name,'command':prefix+flags+['-c',str(src),'-o',str(out/(name+'.o'))]}for name,src,flags in targets]
 link=json.loads((W/'autoaim-angular-continuous-q-candidate-v1/BUILD_MANIFEST.json').read_text())['links'][0]['command']
 mapping={str(W/'reversal-tracking-diagnosis/numeric_trace_main.o'):str(out/'main.o'),str(W/'autoaim-causal-state-diagnostics-v1/on.o'):str(out/'robot.o'),
   str(H/'build/candidate/candidate__src__kernel__tracker.cpp.o'):str(out/'tracker.o'),
   str(H/'build/candidate/candidate__src__utility__math__solve_pnp__pnp_solution.cpp.o'):str(out/'pnp.o')}
 if not set(mapping)<=set(link):raise ValueError('Original link structure drift')
 new=[mapping.get(x,x)for x in link];new[new.index('-o')+1]=str(out/'actor');new.insert(2,str(out/'init_cache.o'))
 jobs.append({'name':'link','command':new})
 jobs.append({'name':'main_fault_test','command':prefix+['-DRMCS_P4_TEST_FAULTS','-c',str(R/'wrapper/main.cpp'),'-o',str(out/'main_fault_test.o')]})
 fault=[str(out/'main_fault_test.o')if x==str(out/'main.o')else x for x in new];fault[fault.index('-o')+1]=str(out/'actor_fault_test')
 jobs.append({'name':'link_fault_test','command':fault})
 fixture_manifest=json.loads((W/'autoaim-adjacent-visibility-recovery-v1/BUILD_MANIFEST.json').read_text())
 for name in ['lifecycle','recorded','motion']:
  c=next(x['command']for x in fixture_manifest['commands']if x['name']==name+'_baseline_link')
  c=[str(out/'robot.o')if x==str(W/'autoaim-adjacent-visibility-recovery-v1/baseline.o')else x for x in c]
  c.insert(2,str(out/'init_cache.o'));c[c.index('-o')+1]=str(out/('fixture_'+name))
  jobs.append({'name':'link_fixture_'+name,'command':c})
 return jobs,link

def main():
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,required=True);p.add_argument('--plan-only',action='store_true');p.add_argument('--reuse',type=Path);a=p.parse_args();out=a.out.resolve()
 if out.exists():raise SystemExit('Build output must be a new directory')
 jobs,oldlink=commands(out);files={}
 for folder in [R/'wrapper',R/'source',H/'shims',H/'candidate/src',W/'autoaim-pixel-lightbar-refinement-v1/source']:
  for f in folder.rglob('*'):
   if f.is_file()and '__pycache__'not in f.parts:files[str(f)]=sha(f)
 for x in oldlink+[arg for job in jobs for arg in job['command']]:
  f=Path(x)
  if f.is_file()and(f.suffix=='.o'or'.so'in f.name):files[str(f)]=sha(f)
 for f in [H/'adapter_clock.hpp',Path(__file__),R/'CONTRACT.md',R/'evidence/inputs-001/INPUTS.json',H/'configs/candidate.yaml',H/'configs/candidate_executor.yaml']:
  files[str(f)]=sha(f)
 if a.reuse:
  for name in ['PREBUILD_SEAL.json','BUILD_FAILURE.json','main.o','tracker.o','pnp.o']:files[str((a.reuse/name).resolve())]=sha(a.reuse/name)
 out.mkdir(parents=False);dump(out/'PREBUILD_SEAL.json',{'status':'BEFORE_ANY_NEW_COMPILATION','files':files,'jobs':jobs,'scope':'5 production changedTUs plus1 test-only fault wrapperTU;3 original fixture relinks preserve original O1 PnP/geometry; all other original T2 numerical objects/config reused. No detector/actor/GL run.'})
 if a.plan_only:print(json.dumps({'status':'PLAN_ONLY','files':len(files),'jobs':jobs}));return
 results=[]
 reuse_manifest=json.loads((a.reuse/'PREBUILD_SEAL.json').read_text())if a.reuse else None
 reuse_results=json.loads((a.reuse/'BUILD_FAILURE.json').read_text())['jobs']if a.reuse else []
 for job in jobs:
  if a.reuse and job['name'] in {'main','tracker','pnp'}:
   previous=next((j for j in reuse_results if j['name']==job['name']and j['exit']==0),None)
   if previous is None:raise ValueError('Requested reuse has no successful original object')
   oldcmd=previous['command'].copy();newcmd=job['command'].copy()
   oldcmd[oldcmd.index('-o')+1]='<OBJECT>';newcmd[newcmd.index('-o')+1]='<OBJECT>'
   if oldcmd!=newcmd:raise ValueError('Reuse command changed')
   source=job['command'][job['command'].index('-c')+1]
   for file,h in reuse_manifest['files'].items():
    fp=Path(file)
    if (fp.suffix in {'.h','.hpp','.inc'}or file==source)and sha(file)!=h:raise ValueError('Reuse source/header changed '+file)
   original=a.reuse/(job['name']+'.o');destination=out/(job['name']+'.o')
   import shutil
   shutil.copyfile(original,destination)
   results.append(dict(job,exit=0,elapsed_s=0,reused_from=str(original),reused_sha256=sha(original),original_elapsed_s=previous['elapsed_s']))
   continue
  t=time.monotonic()
  with(out/(job['name']+'.log')).open('x')as log:
   p=subprocess.run(['nice','-n','10',*job['command']],stdout=log,stderr=subprocess.STDOUT,timeout=180)
  results.append(dict(job,exit=p.returncode,elapsed_s=time.monotonic()-t))
  if p.returncode:dump(out/'BUILD_FAILURE.json',{'jobs':results});raise SystemExit('Build failed; preserved '+job['name'])
 for file,h in files.items():
  if sha(file)!=h:raise RuntimeError('Source changed during build: '+file)
 dump(out/'BUILD_MANIFEST.json',{'status':'BUILD_ONLY_NOT_RUNTIME_QUALIFICATION','jobs':results,'input_seal_sha256':sha(out/'PREBUILD_SEAL.json'),
     'outputs':{str(p):sha(p)for p in out.iterdir()if p.suffix=='.o'or p.name.startswith('actor')or p.name.startswith('fixture_')}})
 print(json.dumps({'status':'BUILD_SUCCESS_NO_ACTOR_RUN','elapsed_s':sum(x['elapsed_s']for x in results),'actor_sha256':sha(out/'actor')}))
if __name__=='__main__':main()
