from pathlib import Path
import shutil,difflib
r=Path(__file__).resolve().parent; w=r.parent
src=w/'autoaim-causal-state-diagnostics-v1/source'
shutil.copytree(src,r/'source')
p=r/'source/module/tracker/model/robot.cpp'
s=p.read_text();s=s.replace('#include "module/tracker/association_transaction.hpp"','#include "module/tracker/association_transaction.hpp"\n#include "module/tracker/adjacent_visibility_recovery.hpp"',1)
a='''        [[maybe_unused]] const std::size_t suggested = util::unique_association_dominator(scores).value_or(0);
#ifdef RMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL
        const std::size_t chosen = 0;
#else
        const std::size_t chosen = suggested;
#endif'''
b='''        const std::size_t t2_chosen = util::unique_association_dominator(scores).value_or(0);
        const std::size_t t2_count = trials.size();
        const bool recovery_eligible = util::adjacent_recovery_eligible(prior.update_count,
            prior.correction_consistent, original_result, records[0].regular_update,
            util::valid_association_score(scores[0]), records[t2_chosen].regular_update,
            trials[t2_chosen].correction_consistent);
        if (recovery_eligible) {
            std::array<bool, 4> tried {};
            for (const auto& record : records)
                if (record.anchor >= 0 && record.anchor < 4) tried[record.anchor] = true;
            for (int board = 0; board < 4; ++board) {
                const int left = board * 2, right = left + 1;
                if (!util::adjacent_anchor_eligible(records[0].anchor, board, tried,
                        prior.observable.visible[left], prior.observable.visible[right],
                        prior.observable.projection_valid[left], prior.observable.projection_valid[right]))
                    continue;
                std::optional<std::size_t> best;
                double best_error = std::numeric_limits<double>::infinity();
                for (std::size_t i = 0; i < armors.size(); ++i) {
                    const auto& a = armors[i];
                    const double error = squared_distance({a.tl.x,a.tl.y},prior.observable.upper2d[left])
                        + squared_distance({a.bl.x,a.bl.y},prior.observable.lower2d[left])
                        + squared_distance({a.tr.x,a.tr.y},prior.observable.upper2d[right])
                        + squared_distance({a.br.x,a.br.y},prior.observable.lower2d[right]);
                    if (error < best_error) { best_error = error; best = i; }
                }
                if (!best) continue;
                tried[board] = true;
                auto trial = prior;
                auto record = TrialRecord {};
                const bool result = trial.correct_trial(armors, lightbars, board, *best, record);
                util::AssociationTrialScore score;
                // Observable was refreshed by the actual last correction; no phase
                // rotation, radius exchange or observation reorder is performed here.
                if (util::adjacent_posterior_eligible(result, record.regular_update,
                        record.valid_fit, record.accepted_mask == records[0].accepted_mask,
                        trial.correction_consistent, trial.observable.visible[left],
                        trial.observable.visible[right], trial.observable.projection_valid[left],
                        trial.observable.projection_valid[right])
                    && util::valid_association_covariance(trial.context.posteriors_covariance)) {
                    const auto motion = util::association_motion_cost(state,
                        trial.context.posteriors_state, prior.context.posteriors_covariance);
                    if (motion) score = {record.fit, *motion};
                }
#ifdef RMCS_CAUSAL_STATE_TRACE
                audit_results.push_back(result);
#endif
                trials.push_back(std::move(trial));
                records.push_back(std::move(record));
                scores.push_back(score);
            }
        }
        [[maybe_unused]] const std::size_t suggested =
            util::adjacent_recovery_choice(scores, t2_count, t2_chosen);
#ifdef RMCS_ADJACENT_RECOVERY_PRESERVE_T2
        const std::size_t chosen = t2_chosen;
#else
        const std::size_t chosen = suggested;
#endif
#ifdef RMCS_CAUSAL_STATE_TRACE
        std::fprintf(stderr,"{\\"event\\":\\"adjacent_recovery\\",\\"control_ns\\":%lld,\\"eligible\\":%s,\\"t2_count\\":%zu,\\"t2_chosen\\":%zu,\\"trial_count\\":%zu,\\"suggested\\":%zu,\\"chosen\\":%zu}\\n",
            static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()),
            recovery_eligible?"true":"false",t2_count,t2_chosen,trials.size(),suggested,chosen);
#endif'''
assert s.count(a)==1;s=s.replace(a,b)
# Evidence only: preserve final geometry and consistency for both old and extra trials.
a='''            std::fprintf(stderr,"],\\"state\\":[");'''
b='''            std::fprintf(stderr,"],\\"consistent\\":%s,\\"visible\\":[",trials[i].correction_consistent?"true":"false");
            for(int j=0;j<8;++j)std::fprintf(stderr,"%s%s",j?",":"",trials[i].observable.visible[j]?"true":"false");
            std::fprintf(stderr,"],\\"projection_valid\\":[");
            for(int j=0;j<8;++j)std::fprintf(stderr,"%s%s",j?",":"",trials[i].observable.projection_valid[j]?"true":"false");
            std::fprintf(stderr,"],\\"state\\":[");'''
assert s.count(a)==1;s=s.replace(a,b)
p.write_text(s)
(r/'CANDIDATE.patch').write_text(''.join(difflib.unified_diff((src/'module/tracker/model/robot.cpp').read_text().splitlines(True),s.splitlines(True),fromfile='T2_causal/robot.cpp',tofile='candidate/robot.cpp')))
