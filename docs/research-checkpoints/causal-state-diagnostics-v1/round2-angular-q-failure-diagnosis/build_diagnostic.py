from pathlib import Path
import json,hashlib,subprocess,time,difflib
R=Path(__file__).resolve().parent;W=R.parent;I=W/'autoaim-ekf-angular-observability-v1';Q=W/'autoaim-angular-continuous-q-candidate-v1';old=I/'source/module/tracker/model/robot.cpp';s=old.read_text()
s='#include "module/tracker/angular_process_noise.hpp"\n'+s
needle='        context.posteriors_state = next;\n        context.posteriors_covariance =\n            jacobian * context.posteriors_covariance * jacobian.transpose() + context.noise_process;'
rep='''        auto process_noise = context.noise_process;
        const auto angular_q = angular_q_research::covariance(dt);
        process_noise(kStateA, kStateA) = angular_q.aa;
        process_noise(kStateA, kStateW) = angular_q.aw;
        process_noise(kStateW, kStateA) = angular_q.aw;
        process_noise(kStateW, kStateW) = angular_q.ww;
#ifdef RMCS_EKF_INNOVATION_TRACE
        audit_effective_process_q = process_noise;
#endif
        context.posteriors_state = next;
        context.posteriors_covariance =
            jacobian * context.posteriors_covariance * jacobian.transpose() + process_noise;'''
if s.count(needle)!=1:raise RuntimeError('Unexpected source')
s=s.replace(needle,rep).replace('    double audit_dt=0.0;','    double audit_dt=0.0;\n    ProcessNoise audit_effective_process_q = ProcessNoise::Zero();')
s=s.replace('audit_matrix("process_Q",context.noise_process);','audit_matrix("process_Q",audit_effective_process_q);')
s=s.replace('        audit_matrix("innovation_px",innovation);\n', '        audit_matrix("innovation_px",innovation);\n        Eigen::Vector4d audit_measurement; audit_measurement << upper.x(),upper.y(),lower.x(),lower.y();\n        audit_matrix("measurement_px",audit_measurement);\n')
# Both replacements are in separate preprocessor/local blocks but same update scope:
# attempt and accepted log declarations need distinct names.
needle='        audit_matrix("R",context.noise_observation);'
# Name second diagnostic vector independently to avoid a redeclaration.
start=s.index('        audit_update_prefix("ekf_measurement_update",id);');s=s[:start]+s[start:].replace('audit_measurement','audit_accepted_measurement',1).replace('audit_measurement <<','audit_accepted_measurement <<',1).replace('"measurement_px",audit_measurement','"measurement_px",audit_accepted_measurement',1)
kept=[];depth=0
for line in s.splitlines(True):
 if not depth and line.strip()=='#ifdef RMCS_EKF_INNOVATION_TRACE':depth=1
 elif depth:
  if line.strip()=='#endif':depth=0
 else:kept.append(line)
if ''.join(kept).split()!=(Q/'source/module/tracker/model/robot.cpp').read_text().split():raise RuntimeError('Non-diagnostic change versus frozen Q candidate')
src=R/'source/module/tracker/model/robot.cpp';src.open('x').write(s)
for n in ['association_transaction.hpp','causal_audit_state.hpp','angular_process_noise.hpp']:(R/'source/module/tracker'/n).write_bytes((Q/'source/module/tracker'/n).read_bytes())
(R/'SOURCE_DELTA_FROM_BASELINE_INNOVATION.patch').open('x').write(''.join(difflib.unified_diff(old.read_text().splitlines(True),s.splitlines(True),fromfile='a/baseline_innovation.cpp',tofile='b/failed_q_diagnostic.cpp')))
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest();im=json.loads((I/'BUILD_MANIFEST.json').read_text());qm=json.loads((Q/'BUILD_MANIFEST.json').read_text());cmd=im['compile'].copy();cmd=[('-I'+str(R/'source'))if x=='-I'+str(I/'source')else x for x in cmd];cmd[1:1]=['-DRMCS_ASSOCIATION_TRANSACTION_TRACE'];obj=R/'diagnostic.o';cmd[cmd.index('-c')+1]=str(src);cmd[cmd.index('-o')+1]=str(obj)
files={str(p):sha(p)for p in [src,Q/'source/module/tracker/model/robot.cpp',old,Path(__file__),R/'CONTRACT.md',R/'source/module/tracker/angular_process_noise.hpp',Q/'SOURCE_FREEZE.json']}
(R/'PRECOMPILE_SEAL.json').open('x').write(json.dumps({'command':cmd,'files':files,'default_off_tokens_equal_frozen_candidate':True},indent=2)+'\n');start=time.monotonic()
with(R/'compile.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
elapsed=time.monotonic()-start
(R/'COMPILE_RESULT.json').open('x').write(json.dumps({'elapsed_s':elapsed,'object_sha256':sha(obj)},indent=2)+'\n');link=next(x['command']for x in qm['links']if x['name']=='candidate');link=[str(obj)if x==str(Q/'candidate.o')else x for x in link];binary=R/'bin/diagnostic';link[link.index('-o')+1]=str(binary)
with(R/'link.log').open('x')as f:subprocess.run(link,stdout=f,stderr=f,check=True)
for x in link:
 p=Path(x)
 if p.is_file()and(p.suffix=='.o'or'.so'in p.name):files[str(p)]=sha(p)
(R/'BUILD_MANIFEST.json').open('x').write(json.dumps({'command':cmd,'compile_elapsed_s':elapsed,'link':link,'binary_sha256':sha(binary),'files':files},indent=2)+'\n');print('One diagnostic TU complete',elapsed,'s',sha(binary))
