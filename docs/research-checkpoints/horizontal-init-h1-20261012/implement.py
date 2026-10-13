from pathlib import Path
import shutil,hashlib,json,difflib
r=Path(__file__).resolve().parent;w=r.parent
old=w/'autoaim-adjacent-visibility-recovery-v1/baseline_source'
shutil.copytree(old,r/'source')
p=r/'source/module/tracker/model/robot.cpp';s=p.read_text();original=s
s=s.replace('#include "module/tracker/association_transaction.hpp"','#include "module/tracker/association_transaction.hpp"\n#include "module/tracker/horizontal_initialization.hpp"',1)
needle='        auto center = Eigen::Vector3d { translation + 0.2 * armor2center };\n'
repl=needle+'''        const auto horizontal = util::horizontal_initial_center(
            {translation.x(), translation.y(), translation.z()},
            {armor2center.x(), armor2center.y(), armor2center.z()}, 0.2);
#ifdef RMCS_CAUSAL_STATE_TRACE
        const auto original_center = center;
#endif
#ifndef RMCS_HORIZONTAL_INIT_PRESERVE_ORIGINAL
        if (horizontal) center = Eigen::Vector3d {
            horizontal->center[0], horizontal->center[1], horizontal->center[2]};
#endif
'''
assert s.count(needle)==1;s=s.replace(needle,repl)
needle='        context.posteriors_state[kStateA] = yaw;\n        observable.update(center, yaw, 0.2, 0.2, 0.0, genre);'
repl='''#ifdef RMCS_CAUSAL_STATE_TRACE
        std::fprintf(stderr,"{\\\"event\\\":\\\"init_geometry\\\",\\\"control_ns\\\":%lld,\\\"speculative\\\":%s,\\\"pnp_p\\\":[%.17g,%.17g,%.17g],\\\"pnp_q\\\":[%.17g,%.17g,%.17g,%.17g],\\\"old_direction\\\":[%.17g,%.17g,%.17g],\\\"old_center\\\":[%.17g,%.17g,%.17g],\\\"proposal_valid\\\":%s,\\\"chosen_center\\\":[%.17g,%.17g,%.17g],\\\"yaw\\\":%.17g,\\\"orig_count\\\":%zu,\\\"alt_count\\\":%zu}\\n",
            static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()), audit_state.trial?"true":"false",
            translation.x(),translation.y(),translation.z(),orientation.w(),orientation.x(),orientation.y(),orientation.z(),
            armor2center.x(),armor2center.y(),armor2center.z(),original_center.x(),original_center.y(),original_center.z(),horizontal?"true":"false",
            center.x(),center.y(),center.z(),yaw,orig_count,alt_count);
#endif
'''+needle
assert s.count(needle)==1;s=s.replace(needle,repl);p.write_text(s)
(r/'CANDIDATE_VS_T2.patch').write_text(''.join(difflib.unified_diff(original.splitlines(True),s.splitlines(True),fromfile='frozen_t2/robot.cpp',tofile='horizontal_init/robot.cpp')))
