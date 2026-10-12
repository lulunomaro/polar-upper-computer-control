from pathlib import Path
import json,hashlib
r=Path(__file__).resolve().parent;w=r.parent
original=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/module/tracker/model/robot.cpp'
s=original.read_text().replace('#include "robot.hpp"','#include "module/tracker/model/robot.hpp"\n#include "module/tracker/association_transaction.hpp"\n#ifdef RMCS_ASSOCIATION_TRANSACTION_TRACE\n#include <cstdio>\n#endif')
needle='    auto correct(std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars) noexcept -> bool {'
assert s.count(needle)==1
replacement='''    struct TrialRecord {
        bool regular_update = false;
        int anchor = -1;
        std::vector<bool> accepted_mask;
        double fit = std::numeric_limits<double>::infinity();
    };

    auto correct_trial(std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars,
        int forced_anchor, std::size_t forced_observation, TrialRecord& record) noexcept -> bool {'''
s=s.replace(needle,replacement)
needle='        // 可见性预测与当前完整板都无法关联时'
insert='''        if (forced_anchor >= 0) {
            if (forced_anchor >= 4 || forced_observation >= armors.size()) return false;
            anchor_armor_id = forced_anchor;
            anchor_armor = &armors[forced_observation];
        }
        record.anchor = anchor_armor_id;

'''
assert needle in s;s=s.replace(needle,insert+needle)
needle='        update_count += 1;'
insert='''        record.regular_update = true;
        record.fit = 0.0;
        record.accepted_mask.reserve(sorted.size());
        for (const auto& entry : sorted) {
            record.accepted_mask.push_back(entry.accepted);
            if (!entry.accepted) continue;
            const Eigen::Vector2d upper = entry.upper - observable.upper2d[entry.assigned_id];
            const Eigen::Vector2d lower = entry.lower - observable.lower2d[entry.assigned_id];
            record.fit += (upper.squaredNorm() + lower.squaredNorm()) / config.noise_observation;
        }
'''
assert s.count(needle)==1;s=s.replace(needle,insert+needle)
needle='    auto converge() const -> bool {'
wrapper=r'''
    auto correct(std::span<const Armor2d> armors, std::span<const Lightbar2d> lightbars) noexcept -> bool {
        // All speculative correction paths start at the identical predicted prior.
        // None is allowed to mutate the live model before one entire trial is chosen.
        auto prior = *this;
        const auto& state = prior.context.posteriors_state;
        prior.observable.update({ state[kStateX], state[kStateY], state[kStateZ] },
            state[kStateA], state[kStateRF], state[kStateRL], state[kStateHL], prior.genre);
        auto trials = std::vector<Impl> { prior };
        auto records = std::vector<TrialRecord>(1);
        const bool original_result = trials[0].correct_trial(armors, lightbars, -1, 0, records[0]);
        auto scores = std::vector<util::AssociationTrialScore>(1);
        if (original_result && records[0].regular_update && prior.update_count >= 10) {
            const auto original_motion = util::association_motion_cost(state,
                trials[0].context.posteriors_state, prior.context.posteriors_covariance);
            if (original_motion) scores[0] = { records[0].fit, *original_motion };
            if (util::valid_association_score(scores[0])) {
                for (int board = 0; board < 4; ++board) {
                    const int left = board * 2, right = left + 1;
                    // The original complete-board visibility policy is unchanged.
                    // A current complete observation may support a separate partial-view trial.
                    if (prior.observable.visible[left] == prior.observable.visible[right]) continue;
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
                    auto trial = prior;
                    auto record = TrialRecord { };
                    const bool result = trial.correct_trial(armors, lightbars, board, *best, record);
                    util::AssociationTrialScore score;
                    if (result && record.regular_update && record.accepted_mask == records[0].accepted_mask) {
                        const auto motion = util::association_motion_cost(state,
                            trial.context.posteriors_state, prior.context.posteriors_covariance);
                        if (motion) score = { record.fit, *motion };
                    }
                    trials.push_back(std::move(trial));
                    records.push_back(std::move(record));
                    scores.push_back(score);
                }
            }
        }
#ifdef RMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL
        const std::size_t chosen = 0;
#else
        const std::size_t chosen = util::unique_association_dominator(scores).value_or(0);
#endif
#ifdef RMCS_ASSOCIATION_TRANSACTION_TRACE
        std::fprintf(stderr,"{\"event\":\"transaction_decision\",\"control_ns\":%lld,\"genre\":%d,\"prior_count\":%zu,\"chosen\":%zu,\"prior_state\":[",static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()),static_cast<int>(genre),prior.update_count,chosen);
        for(int i=0;i<11;++i)std::fprintf(stderr,"%s%.17g",i?",":"",state[i]);
        std::fprintf(stderr,"],\"trials\":[");
        for(std::size_t i=0;i<trials.size();++i){
            std::fprintf(stderr,"%s{\"anchor\":%d,\"regular\":%s,\"count\":%zu,\"ready\":%s,\"fit\":",i?",":"",records[i].anchor,records[i].regular_update?"true":"false",trials[i].update_count,trials[i].converge()?"true":"false");
            if(std::isfinite(scores[i].fit))std::fprintf(stderr,"%.17g",scores[i].fit);else std::fprintf(stderr,"null");
            std::fprintf(stderr,",\"motion\":");
            if(std::isfinite(scores[i].motion))std::fprintf(stderr,"%.17g",scores[i].motion);else std::fprintf(stderr,"null");
            std::fprintf(stderr,",\"accepted_mask\":[");
            for(std::size_t j=0;j<records[i].accepted_mask.size();++j)std::fprintf(stderr,"%s%s",j?",":"",records[i].accepted_mask[j]?"true":"false");
            std::fprintf(stderr,"],\"state\":[");
            for(int j=0;j<11;++j)std::fprintf(stderr,"%s%.17g",j?",":"",trials[i].context.posteriors_state[j]);
            std::fprintf(stderr,"]}");
        }
        std::fprintf(stderr,"]}\n");
#endif
        *this = std::move(trials[chosen]);
        return chosen == 0 ? original_result : true;
    }

'''
assert s.count(needle)==1;s=s.replace(needle,wrapper+needle)
p=r/'source/module/tracker/model/robot.cpp';p.write_text(s)
(r/'IMPLEMENTATION_IDENTITY.json').write_text(json.dumps({'base':str(original),'base_sha256':hashlib.sha256(original.read_bytes()).hexdigest(),'candidate_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'helper_sha256':hashlib.sha256((r/'source/module/tracker/association_transaction.hpp').read_bytes()).hexdigest()},indent=2)+'\n')
