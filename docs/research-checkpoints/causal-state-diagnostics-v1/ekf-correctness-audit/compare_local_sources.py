from pathlib import Path
import json,hashlib,difflib
R=Path(__file__).resolve().parent;W=R.parent;head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
man=json.loads((head/'SOURCE_MANIFEST.json').read_text());up=head/'upstream/src/module/tracker/model/robot.cpp';cur=W/'association-trusted-prior-candidate/source/module/tracker/model/robot.cpp';u=up.read_text();c=cur.read_text()
entry=next(x for x in man['upstream_files']if x['path']=='src/module/tracker/model/robot.cpp')
if sha(up)!=entry['sha256']:raise RuntimeError('Upstream snapshot identity mismatch')
line='posterior_covariance = 0.5 * (posterior_covariance + posterior_covariance.transpose());'
if u.count(line)!=1 or c.count(line)!=1:raise RuntimeError('Alias bug not shared as expected')
fixed=c.replace(line,'posterior_covariance = (0.5 * (posterior_covariance + posterior_covariance.transpose())).eval();')
(R/'PROPOSED_SYMMETRY_ONLY.patch').open('x').write(''.join(difflib.unified_diff(c.splitlines(True),fixed.splitlines(True),fromfile='a/src/module/tracker/model/robot.cpp',tofile='b/src/module/tracker/model/robot.cpp')))
def block(s,start,end):return s[s.index(start):s.index(end,s.index(start))]
fstart='        auto jacobian               = Covariance { Covariance::Identity() };';fend='\n        context.posteriors_state = next;'
Q='jacobian * context.posteriors_covariance * jacobian.transpose() + context.noise_process;'
report={'scope':'Pinned local upstream source compared, no network lookup or upstream freshness claim','upstream_repository':man['upstream_repository'],'upstream_commit':man['upstream_commit'],'upstream_robot_file_matches_frozen_source_manifest':True,'upstream_robot_sha256':sha(up),'current_t2_robot_sha256':sha(cur),'F_entries_upstream_and_current_identical':block(u,fstart,fend)==block(c,fstart,fend),'Q_per_call_formula_present_in_both':Q in u and Q in c,'symmetrization_alias_line_present_in_both':True,'upstream_alias_line':u[:u.index(line)].count('\n')+1,'current_alias_line':c[:c.index(line)].count('\n')+1,'original_noise_units_documented_as_per_second':False,'current_changes_relevant_to_scope':['Distorted projection Jacobian is the already-fixed current implementation; upstream used pinhole approximation.','Current predict/correct adds bounded-state clamps and symmetric allowed angular speed; the interior CV F and Q-per-call expression remain inherited.','Current tracker discards a failed correction after prediction, updates stamps only for accepted model, and rebuilds after gaps >0.25 s. No new double-dt error found in the checked trace.'],'new_patch_applied_to_production':False,'files':{str(p.relative_to(W)):sha(p)for p in[head/'SOURCE_MANIFEST.json',up,cur,head/'candidate/src/kernel/tracker.cpp',head/'candidate/src/utility/math/angle.hpp',head/'candidate/src/utility/math/projection_jacobian.hpp',head/'candidate/src/utility/math/robot.cpp',Path(__file__)]}}
(R/'SOURCE_COMPARISON.json').open('x').write(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))
