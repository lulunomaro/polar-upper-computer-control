from pathlib import Path
import json,subprocess,hashlib
r=Path(__file__).resolve().parent;stage=r.parent;w=stage.parent;head=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';t2=w/'association-trusted-prior-candidate';(r/'bin').mkdir(exist_ok=True);(r/'diagnostic_source').mkdir(exist_ok=True)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
source=r/'source/kernel/fire_control.cpp';original=head/'candidate/src/kernel/fire_control.cpp';commands=json.loads((head/'build/candidate/compile_commands.json').read_text());base=next(c['arguments'] for c in commands if c['file']==str(original));formal=json.loads((t2/'formal_actor/FORMAL_BUILD_MANIFEST.json').read_text());row=next(x for x in formal['variants'] if x['name']=='candidate');manifest={'scope':'Instrumented offline native replay, original detector/wrapper and exact formal T2 robot object; timing diagnostic only','variants':[]}
trajectory_original=head/'candidate/src/module/fire_control/trajectory_solution.cpp';trajectory_source=r/'source/module/fire_control/trajectory_solution.cpp';trajectory_base=next(c['arguments'] for c in commands if c['file']==str(trajectory_original));trajectory_cmd=trajectory_base.copy();trajectory_cmd[1:1]=['-Werror','-I'+str(r/'source')];trajectory_obj=r/'trajectory.o';trajectory_cmd[trajectory_cmd.index('-c')+1]=str(trajectory_source);trajectory_cmd[trajectory_cmd.index('-o')+1]=str(trajectory_obj)
for mode,cmd in [('syntax',trajectory_cmd[:trajectory_cmd.index('-c')]+['-fsyntax-only',str(trajectory_source)]),('compile',trajectory_cmd)]:
 with (r/('trajectory_'+mode+'.log')).open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
manifest['trajectory_compile']=trajectory_cmd
for variant in ['baseline','isolation','candidate']:
 s=(original if variant=='baseline' else source).read_text();s=s.replace('#include "fire_control.hpp"','#include "fire_control.hpp"\n#include <chrono>\n#include <cstdio>')
 entry='    auto aim(const Trackable& trackable) -> std::optional<Aimed> {';s=s.replace(entry,entry+'\n        const auto diagnostic_start=std::chrono::steady_clock::now();')
 trial=''
 if variant!='baseline':
  a=s.index('#ifdef RMCS_T3A_TRACE\n        std::fprintf');b=s.index('#endif',a)+len('#endif');trial=s[a:b];s=s[:a]+s[b:]
 needle='        return Aimed {';timing='''        const auto diagnostic_elapsed=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-diagnostic_start).count();
        std::fprintf(stderr,"{\\\"event\\\":\\\"fire_timing\\\",\\\"control_ns\\\":%lld,\\\"elapsed_ns\\\":%lld}\\n",static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(state.timestamp.time_since_epoch()).count()),static_cast<long long>(diagnostic_elapsed));
''';s=s.replace(needle,timing+trial+'\n'+needle)
 src=r/'diagnostic_source'/(variant+'.cpp');src.write_text(s);cc=base.copy();cc[1:1]=['-Werror','-I'+str(r/'source'),'-DRMCS_T3A_TRACE']+(['-DRMCS_T3A_PRESERVE_ORIGINAL'] if variant=='isolation' else []);obj=r/(variant+'_fire.o');cc[cc.index('-c')+1]=str(src);cc[cc.index('-o')+1]=str(obj)
 for label,cmd in [('syntax',cc[:cc.index('-c')]+['-fsyntax-only',str(src)]),('compile',cc)]:
  with (r/f'{variant}_{label}.log').open('w') as log:subprocess.run(['nice','-n','10',*cmd],stdout=log,stderr=log,check=True)
 link=row['link'].copy();oldfire=base[base.index('-o')+1];oldtrajectory=trajectory_base[trajectory_base.index('-o')+1];assert oldfire in link and oldtrajectory in link;link=[str(obj) if x==oldfire else str(trajectory_obj) if x==oldtrajectory else x for x in link];binary=r/'bin'/variant;link[link.index('-o')+1]=str(binary)
 if not (r/'deps').exists():(r/'deps').symlink_to(head/'deps',target_is_directory=True)
 with (r/f'{variant}_link.log').open('w') as log:subprocess.run(['nice','-n','10',*link],stdout=log,stderr=log,check=True)
 files=set([source,original,r/'source/module/fire_control/incoming_intercept.hpp',stage/'T3A_CONTRACT.md',stage/'T3A_GEOMETRY_TRACE_AMENDMENT.md',stage/'T3B_CONTRACT.md',stage/'T3B_PREREGISTRATION.json',trajectory_source,r/'source/module/fire_control/trajectory_solution.hpp',r/'build_replay.py'])
 for arg in cc+link:
  p=Path(arg)
  if p.is_absolute() and p.is_file():files.add(p)
 manifest['variants'].append({'name':variant,'compile':cc,'link':link,'binary_sha256':sha(binary),'files':{str(p):sha(p) for p in sorted(files)}});print(variant,sha(binary),flush=True)
(r/'REPLAY_BUILD_MANIFEST.json').write_text(json.dumps(manifest,indent=2)+'\n')
