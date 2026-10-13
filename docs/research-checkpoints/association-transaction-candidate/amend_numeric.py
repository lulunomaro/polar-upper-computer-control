from pathlib import Path
import hashlib,json
r=Path(__file__).resolve().parent;p=r/'source/module/tracker/model/robot.cpp';s=p.read_text()
s=s.replace('        std::array<bool, 8> visible;','        std::array<bool, 8> visible;\n        std::array<bool, 8> projection_valid;')
s=s.replace('            std::ranges::fill(visible, false);','            std::ranges::fill(visible, false);\n            std::ranges::fill(projection_valid, false);')
s=s.replace('                if (upper_opt && lower_opt) {','                if (upper_opt && lower_opt) {\n                    projection_valid[i] = util::valid_association_projection(upper_camera, lower_camera, upper_opt->make<Eigen::Vector2d>(), lower_opt->make<Eigen::Vector2d>());')
s=s.replace('''        bool regular_update = false;
        int anchor = -1;''','''        struct ObservedBar {
            int assigned_id;
            Eigen::Vector2d upper;
            Eigen::Vector2d lower;
            bool accepted;
        };
        bool regular_update = false;
        bool valid_fit = true;
        std::vector<ObservedBar> bars;
        int anchor = -1;''')
s=s.replace('''            record.accepted_mask.push_back(entry.accepted);
            if (!entry.accepted) continue;''','''            record.accepted_mask.push_back(entry.accepted);
            record.bars.push_back({entry.assigned_id,entry.upper,entry.lower,entry.accepted});
            if (!entry.accepted) continue;
            if (!observable.projection_valid[entry.assigned_id]) record.valid_fit = false;''')
s=s.replace('''            if (original_motion) scores[0] = { records[0].fit, *original_motion };''','''            if (original_motion && records[0].valid_fit
                && util::valid_association_covariance(trials[0].context.posteriors_covariance))
                scores[0] = { records[0].fit, *original_motion };''')
s=s.replace('''                    if (result && record.regular_update && record.accepted_mask == records[0].accepted_mask) {''','''                    if (result && record.regular_update && record.valid_fit
                        && util::valid_association_covariance(trial.context.posteriors_covariance)
                        && record.accepted_mask == records[0].accepted_mask) {''')
s=s.replace('''#ifdef RMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL
        const std::size_t chosen = 0;
#else
        const std::size_t chosen = util::unique_association_dominator(scores).value_or(0);
#endif''','''        [[maybe_unused]] const std::size_t suggested = util::unique_association_dominator(scores).value_or(0);
#ifdef RMCS_ASSOCIATION_TRANSACTION_PRESERVE_ORIGINAL
        const std::size_t chosen = 0;
#else
        const std::size_t chosen = suggested;
#endif''')
s=s.replace('''        std::fprintf(stderr,"],\\\"trials\\\":[");''',r'''        std::fprintf(stderr,"],\"suggested\":%zu,\"R\":%.17g,\"prior_covariance\":[",suggested,config.noise_observation);
        for(int j=0;j<121;++j)std::fprintf(stderr,"%s%.17g",j?",":"",prior.context.posteriors_covariance(j/11,j%11));
        const auto camera_q = camera_feature.orientation.make<Eigen::Quaterniond>();
        const auto camera_p = camera_feature.translation.make<Eigen::Vector3d>();
        std::fprintf(stderr,"],\"camera_q\":[%.17g,%.17g,%.17g,%.17g],\"camera_p\":[%.17g,%.17g,%.17g],\"K\":[",camera_q.w(),camera_q.x(),camera_q.y(),camera_q.z(),camera_p.x(),camera_p.y(),camera_p.z());
        for(int j=0;j<9;++j)std::fprintf(stderr,"%s%.17g",j?",":"",camera_feature.camera_matrix[j/3][j%3]);
        std::fprintf(stderr,"],\"D\":[");
        for(int j=0;j<5;++j)std::fprintf(stderr,"%s%.17g",j?",":"",camera_feature.distort_coeff[j]);
        std::fprintf(stderr,"],\"trials\":[");''')
s=s.replace('''            std::fprintf(stderr,"],\\\"state\\\":[");''',r'''            std::fprintf(stderr,"],\"valid_fit\":%s,\"bars\":[",records[i].valid_fit?"true":"false");
            for(std::size_t j=0;j<records[i].bars.size();++j){const auto& b=records[i].bars[j];std::fprintf(stderr,"%s{\"id\":%d,\"upper\":[%.17g,%.17g],\"lower\":[%.17g,%.17g],\"accepted\":%s}",j?",":"",b.assigned_id,b.upper.x(),b.upper.y(),b.lower.x(),b.lower.y(),b.accepted?"true":"false");}
            std::fprintf(stderr,"],\"covariance\":[");
            for(int j=0;j<121;++j)std::fprintf(stderr,"%s%.17g",j?",":"",trials[i].context.posteriors_covariance(j/11,j%11));
            std::fprintf(stderr,"],\"state\":[");''')
assert 'prior_covariance\\' in s
p.write_text(s)
(r/'AMENDED_SOURCE_IDENTITY.json').write_text(json.dumps({'candidate_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'helper_sha256':hashlib.sha256((r/'source/module/tracker/association_transaction.hpp').read_bytes()).hexdigest(),'contract_sha256':hashlib.sha256((r/'PREREGISTERED_CONTRACT.md').read_bytes()).hexdigest(),'amendment_sha256':hashlib.sha256((r/'AMENDMENT_01_NUMERIC_VALIDITY.md').read_bytes()).hexdigest()},indent=2)+'\n')
