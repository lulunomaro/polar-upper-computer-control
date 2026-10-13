from pathlib import Path
import shutil,difflib
r=Path(__file__).resolve().parent;w=r.parent
shutil.copytree(w/'autoaim-causal-state-diagnostics-v1/source',r/'baseline_source')
trace=(r/'full_state_trace.inc').read_text()
for directory in ['baseline_source','source']:
 p=r/directory/'module/tracker/model/robot.cpp';s=p.read_text()
 needle='    auto jacobian_observation(' # insert before known private function? use config declaration earlier
 needle='    Config config { };'
 assert s.count(needle)==1;s=s.replace(needle,trace+'\n'+needle)
 needle='        *this = std::move(trials[chosen]);'
 before='''#ifdef RMCS_FULL_MODEL_STATE_TRACE
        trials[chosen].full_state_trace("selected_trial");
#endif
'''
 if directory=='source':before+='''#ifdef RMCS_FULL_MODEL_STATE_TRACE
        trials[t2_chosen].full_state_trace("t2_winner");
#endif
'''
 s=s.replace(needle,before+needle+'''
#ifdef RMCS_FULL_MODEL_STATE_TRACE
        full_state_trace("committed");
#endif''')
 p.write_text(s)
(r/'BASELINE_LOG_ONLY.patch').write_text(''.join(difflib.unified_diff((w/'autoaim-causal-state-diagnostics-v1/source/module/tracker/model/robot.cpp').read_text().splitlines(True),(r/'baseline_source/module/tracker/model/robot.cpp').read_text().splitlines(True),fromfile='T2_causal/robot.cpp',tofile='T2_full_trace/robot.cpp')))
(r/'CANDIDATE.patch').write_text(''.join(difflib.unified_diff((r/'baseline_source/module/tracker/model/robot.cpp').read_text().splitlines(True),(r/'source/module/tracker/model/robot.cpp').read_text().splitlines(True),fromfile='T2_full_trace/robot.cpp',tofile='candidate/robot.cpp')))
