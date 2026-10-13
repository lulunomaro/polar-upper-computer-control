from pathlib import Path
import json,hashlib,difflib,subprocess,time
R=Path(__file__).resolve().parent;W=R.parent;oldroot=W/'autoaim-causal-state-diagnostics-v1';base=oldroot/'source/module/tracker/model/robot.cpp';s=base.read_text();original=s
helper=r'''
#ifdef RMCS_EKF_INNOVATION_TRACE
    double audit_dt=0.0;
    std::size_t audit_trial_index=0,audit_update_index=0;
    template<class M> static void audit_matrix(const char* name,const M& m) noexcept {
        std::fprintf(stderr,",\"%s\":[",name);
        for(int row=0;row<m.rows();++row)for(int col=0;col<m.cols();++col){if(row||col)std::fprintf(stderr,",");audit_number(m(row,col));}
        std::fprintf(stderr,"]");
    }
    void audit_update_prefix(const char* event,int lightbar) const noexcept {
        std::fprintf(stderr,"{\"event\":\"%s\",\"control_ns\":%lld,\"instance_epoch\":%llu,\"basis_epoch\":%llu,\"commits\":%llu,\"trial_index\":%zu,\"update_index\":%zu,\"genre\":%d,\"lightbar_id\":%d,\"dt_s\":%.17g",
            event,static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()),
            static_cast<unsigned long long>(audit_state.instance),static_cast<unsigned long long>(audit_state.basis),static_cast<unsigned long long>(audit_state.commits),audit_trial_index,audit_update_index,static_cast<int>(genre),lightbar,audit_dt);
    }
#endif
'''
s=s.replace('\nprivate:\n    static auto squared_distance',helper+'\nprivate:\n    static auto squared_distance',1)
s=s.replace('    auto predict(double dt) noexcept -> void {\n','    auto predict(double dt) noexcept -> void {\n#ifdef RMCS_EKF_INNOVATION_TRACE\n        audit_dt=dt;\n#endif\n',1)
needle='            lower.x() - pred_lower.x(), lower.y() - pred_lower.y();\n'
s=s.replace(needle,needle+r'''
#ifdef RMCS_EKF_INNOVATION_TRACE
        ++audit_update_index;
        audit_update_prefix("ekf_observation_attempt",id);
        audit_matrix("innovation_px",innovation);
        std::fprintf(stderr,"}\n");
#endif
''',1)
needle='        context.posteriors_covariance = posterior_covariance;\n'
s=s.replace(needle,needle+r'''
#ifdef RMCS_EKF_INNOVATION_TRACE
        audit_update_prefix("ekf_measurement_update",id);
        audit_matrix("prior_state",prior_state);
        audit_matrix("posterior_state",posterior_state);
        audit_matrix("prior_P",prior_covariance);
        audit_matrix("posterior_P",posterior_covariance);
        audit_matrix("H",jacobian);
        audit_matrix("K",kalman_gain);
        audit_matrix("innovation_px",innovation);
        audit_matrix("S",innovation_covariance);
        audit_matrix("R",context.noise_observation);
        audit_matrix("process_Q",context.noise_process);
        std::fprintf(stderr,"}\n");
#endif
''',1)
needle='        const bool original_result = trials[0].correct_trial'
s=s.replace(needle,'#ifdef RMCS_EKF_INNOVATION_TRACE\n        trials[0].audit_trial_index=0;trials[0].audit_update_index=0;\n#endif\n'+needle,1)
needle='                    auto trial = prior;\n'
s=s.replace(needle,needle+'#ifdef RMCS_EKF_INNOVATION_TRACE\n                    trial.audit_trial_index=trials.size();trial.audit_update_index=0;\n#endif\n',1)
# Remove only newly inserted guarded blocks to establish byte-exact previous diagnostic base.
kept=[];depth=0
for line in s.splitlines(True):
 if not depth and line.strip()=='#ifdef RMCS_EKF_INNOVATION_TRACE':depth=1
 elif depth:
  if line.strip()=='#endif':depth=0
 else:kept.append(line)
# Added blank separators outside guards are formatting-only; verify default preprocessor paths later by normalized blank-line comparison.
if ''.join(kept).split()!=original.split():raise RuntimeError('Non-diagnostic source token change')
src=R/'source/module/tracker/model/robot.cpp';src.write_text(s)
for name in ['causal_audit_state.hpp','association_transaction.hpp']:(R/'source/module/tracker'/name).write_bytes((oldroot/'source/module/tracker'/name).read_bytes())
(R/'DIAGNOSTIC_ONLY.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile='a/causal_state_robot.cpp',tofile='b/innovation_trace_robot.cpp')))
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
m=json.loads((oldroot/'BUILD_MANIFEST.json').read_text());cmd=m['builds'][0]['compile'].copy();cmd=[('-I'+str(R/'source'))if x=='-I'+str(oldroot/'source')else x for x in cmd];cmd[1:1]=['-DRMCS_CAUSAL_STATE_TRACE','-DRMCS_EKF_INNOVATION_TRACE'];cmd[cmd.index('-c')+1]=str(src);obj=R/'innovation.o';cmd[cmd.index('-o')+1]=str(obj)
(R/'PRECOMPILE_SEAL.json').write_text(json.dumps({'diagnostic_source_sha256':sha(src),'base_sha256':sha(base),'default_off_tokens_identical':True,'command':cmd},indent=2)+'\n')
start=time.monotonic()
with(R/'compile.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
elapsed=time.monotonic()-start
(R/'COMPILE_RESULT.json').write_text(json.dumps({'elapsed_s':elapsed,'object_sha256':sha(obj)},indent=2)+'\n')
link=m['builds'][0]['link'].copy();link=[str(obj)if x==str(oldroot/'off.o')else x for x in link];binary=R/'bin/innovation_actor';link[link.index('-o')+1]=str(binary)
with(R/'link.log').open('x')as f:subprocess.run(link,stdout=f,stderr=f,check=True)
files={str(p):sha(p)for p in[src,base,Path(__file__),R/'CONTRACT.md']}
for x in link:
 p=Path(x)
 if p.is_file() and(p.suffix=='.o'or '.so'in p.name):files[str(p)]=sha(p)
(R/'BUILD_MANIFEST.json').write_text(json.dumps({'scope':'Diagnostic only; single RobotModel TU; no numerical/policy change','compile':cmd,'compile_elapsed_s':elapsed,'link':link,'files':files,'binary_sha256':sha(binary)},indent=2)+'\n')
print('Built diagnostic in',elapsed,'s',sha(binary))
