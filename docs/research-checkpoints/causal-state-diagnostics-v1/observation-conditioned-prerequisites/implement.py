from pathlib import Path
import shutil,difflib,json,hashlib
R=Path(__file__).resolve().parent;W=R.parent;old=W/'autoaim-adjacent-visibility-recovery-v1';shutil.copytree(old/'source',R/'source',dirs_exist_ok=True)
p=R/'source/module/tracker/model/robot.cpp';s=p.read_text();s=s.replace('#include "module/tracker/adjacent_visibility_recovery.hpp"','#include "module/tracker/adjacent_visibility_recovery.hpp"\n#include "module/tracker/observation_visibility.hpp"\n#include "module/tracker/frozen_observation_config.hpp"')
a='''                if (!best) continue;
                tried[board] = true;
                auto trial = prior;'''
b='''                if (!best) continue;
                const auto& observed_armor = armors[*best];
                const util::ObservationQuad observed_quad {{{observed_armor.tl.x,observed_armor.tl.y},
                    {observed_armor.tr.x,observed_armor.tr.y},{observed_armor.br.x,observed_armor.br.y},
                    {observed_armor.bl.x,observed_armor.bl.y}}};
                if (!util::complete_observation_quad(observed_quad)
                    || !util::observation_score_accepted(observed_armor.confidence,util::kRecoveryScoreFloor))
                    continue;
                tried[board] = true;
                auto trial = prior;'''
assert s.count(a)==1;s=s.replace(a,b)
a='''                // Observable was refreshed by the actual last correction; no phase
                // rotation, radius exchange or observation reorder is performed here.
                if (util::adjacent_posterior_eligible(result, record.regular_update,
                        record.valid_fit, record.accepted_mask == records[0].accepted_mask,
                        trial.correction_consistent, trial.observable.visible[left],
                        trial.observable.visible[right], trial.observable.projection_valid[left],
                        trial.observable.projection_valid[right])
                    && util::valid_association_covariance(trial.context.posteriors_covariance)) {'''
b='''                // NEW observation-conditioned recovery: actual posterior front half-space
                // and complete correctly ordered observed/projected corners. The original
                // T2 predicted70/90 enumeration is untouched; no phase/state repair occurs.
                const auto& geometry = trial.observable;
                const util::ObservationQuad projected_quad {{{static_cast<float>(geometry.upper2d[left].x()),static_cast<float>(geometry.upper2d[left].y())},
                    {static_cast<float>(geometry.upper2d[right].x()),static_cast<float>(geometry.upper2d[right].y())},
                    {static_cast<float>(geometry.lower2d[right].x()),static_cast<float>(geometry.lower2d[right].y())},
                    {static_cast<float>(geometry.lower2d[left].x()),static_cast<float>(geometry.lower2d[left].y())}}};
                const auto posterior_armor = trial.full()[board];
                const Eigen::Vector3d outward = -(posterior_armor.orientation.make<Eigen::Quaterniond>() * Eigen::Vector3d::UnitX());
                const Eigen::Vector3d toward_camera = (trial.camera_feature.translation.make<Eigen::Vector3d>()
                    - posterior_armor.translation.make<Eigen::Vector3d>()).normalized();
                const bool front = util::resolved_front_halfspace({outward.x(),outward.y(),outward.z()},
                    {toward_camera.x(),toward_camera.y(),toward_camera.z()});
                const bool depth = util::observation_projection_depth(geometry.upper3d[left].x())
                    && util::observation_projection_depth(geometry.lower3d[left].x())
                    && util::observation_projection_depth(geometry.upper3d[right].x())
                    && util::observation_projection_depth(geometry.lower3d[right].x());
                const bool projected_complete = util::complete_observation_quad(projected_quad);
                auto observed_support = std::vector<util::AcceptedObservedBar> {};
                observed_support.reserve(record.bars.size());
                for(const auto& bar : record.bars) observed_support.push_back({bar.assigned_id,
                    {static_cast<float>(bar.upper.x()),static_cast<float>(bar.upper.y())},
                    {static_cast<float>(bar.lower.x()),static_cast<float>(bar.lower.y())},bar.accepted});
                const bool complete_accepted = util::complete_anchor_observation_accepted(observed_quad,board,observed_support);
                if (result && record.regular_update && record.valid_fit
                    && record.accepted_mask == records[0].accepted_mask && trial.correction_consistent
                    && front && depth && projected_complete && complete_accepted
                    && geometry.projection_valid[left] && geometry.projection_valid[right]
                    && util::valid_association_covariance(trial.context.posteriors_covariance)) {'''
assert s.count(a)==1;s=s.replace(a,b)
needle='''#ifdef RMCS_CAUSAL_STATE_TRACE
                audit_results.push_back(result);
#endif
                trials.push_back(std::move(trial));'''
replacement='''#ifdef RMCS_CAUSAL_STATE_TRACE
                std::fprintf(stderr,"{\\"event\\":\\"observation_recovery_geometry\\",\\"control_ns\\":%lld,\\"anchor\\":%d,\\"observed_index\\":%zu,\\"confidence\\":%.17g,\\"front\\":%s,\\"depth\\":%s,\\"projected_complete\\":%s,\\"complete_accepted\\":%s,\\"regular\\":%s,\\"consistent\\":%s}\\n",
                    static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()),board,*best,observed_armor.confidence,
                    front?"true":"false",depth?"true":"false",projected_complete?"true":"false",complete_accepted?"true":"false",record.regular_update?"true":"false",trial.correction_consistent?"true":"false");
                audit_results.push_back(result);
#endif
                trials.push_back(std::move(trial));'''
assert s.count(needle)==1;s=s.replace(needle,replacement);p.write_text(s)
(R/'NEW_RULE_VS_FAILED_RULE.patch').open('x').write(''.join(difflib.unified_diff((old/'source/module/tracker/model/robot.cpp').read_text().splitlines(True),s.splitlines(True),fromfile='failed70rule/robot.cpp',tofile='observation_conditioned/robot.cpp')))
files={str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest()for p in(R/'source').rglob('*')if p.is_file()}
(R/'IMPLEMENTATION_SEAL.json').open('x').write(json.dumps({'status':'New source before native build; helper224 already passed','files':files},indent=2)+'\n');print(hashlib.sha256((R/'IMPLEMENTATION_SEAL.json').read_bytes()).hexdigest())
