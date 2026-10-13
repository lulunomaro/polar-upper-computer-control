#ifdef RMCS_FULL_MODEL_STATE_TRACE
    void full_state_trace(const char* label) const noexcept {
        std::fprintf(stderr,"{\"event\":\"full_model_state\",\"label\":\"%s\",\"control_ns\":%lld,\"init_ns\":%lld,\"count\":%zu,\"consistent\":%s,\"genre\":%d,\"color\":%d,\"state\":[", label,
            static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count()),
            static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(init_timestamp.time_since_epoch()).count()),update_count,correction_consistent?"true":"false",static_cast<int>(genre),static_cast<int>(color));
        for(int i=0;i<11;++i)std::fprintf(stderr,"%s%.17g",i?",":"",context.posteriors_state[i]);
        std::fprintf(stderr,"],\"P\":[");
        for(int i=0;i<121;++i)std::fprintf(stderr,"%s%.17g",i?",":"",context.posteriors_covariance(i/11,i%11));
        std::fprintf(stderr,"],\"Q\":[");
        for(int i=0;i<121;++i)std::fprintf(stderr,"%s%.17g",i?",":"",context.noise_process(i/11,i%11));
        std::fprintf(stderr,"],\"R\":[");
        for(int i=0;i<16;++i)std::fprintf(stderr,"%s%.17g",i?",":"",context.noise_observation(i/4,i%4));
        const auto q=camera_feature.orientation.make<Eigen::Quaterniond>();const auto p=camera_feature.translation.make<Eigen::Vector3d>();
        std::fprintf(stderr,"],\"camera_pose\":[%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g],\"K\":[",q.w(),q.x(),q.y(),q.z(),p.x(),p.y(),p.z());
        for(int i=0;i<9;++i)std::fprintf(stderr,"%s%.17g",i?",":"",camera_feature.camera_matrix[i/3][i%3]);
        std::fprintf(stderr,"],\"D\":[");for(int i=0;i<5;++i)std::fprintf(stderr,"%s%.17g",i?",":"",camera_feature.distort_coeff[i]);
        std::fprintf(stderr,"],\"observable\":[");
        for(int i=0;i<8;++i)std::fprintf(stderr,"%s[%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%s,%s]",i?",":"",observable.upper2d[i].x(),observable.upper2d[i].y(),observable.lower2d[i].x(),observable.lower2d[i].y(),observable.upper3d[i].x(),observable.upper3d[i].y(),observable.upper3d[i].z(),observable.lower3d[i].x(),observable.lower3d[i].y(),observable.lower3d[i].z(),observable.visible[i]?"true":"false",observable.projection_valid[i]?"true":"false");
        std::fprintf(stderr,"],\"addition_tracked\":[");
        for(std::size_t i=0;i<addition.tracked.size();++i){const auto& x=addition.tracked[i];std::fprintf(stderr,"%s[%d,%.17g,%.17g]",i?",":"",x.lightbar_id,x.point.x,x.point.y);}
        std::fprintf(stderr,"],\"addition_armors\":[");
        for(int i=0;i<4;++i){const auto& a=addition.armors[i];std::fprintf(stderr,"%s[%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g]",i?",":"",static_cast<int>(a.genre),static_cast<int>(a.color),static_cast<int>(a.shape),static_cast<double>(a.confidence),static_cast<double>(a.tl.x),static_cast<double>(a.tl.y),static_cast<double>(a.tr.x),static_cast<double>(a.tr.y),static_cast<double>(a.br.x),static_cast<double>(a.br.y),static_cast<double>(a.bl.x),static_cast<double>(a.bl.y),static_cast<double>(a.center.x),static_cast<double>(a.center.y));}
        std::fprintf(stderr,"]}\n");
    }
#endif
