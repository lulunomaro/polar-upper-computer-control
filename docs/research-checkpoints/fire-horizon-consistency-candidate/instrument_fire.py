from pathlib import Path
import hashlib,json
r=Path(__file__).resolve().parent;w=r.parent;src=w/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild/candidate/src/kernel/fire_control.cpp';s=src.read_text()
s=s.replace('#include "fire_control.hpp"','#include "fire_control.hpp"\n#ifdef RMCS_FIRE_HORIZON_TRACE\n#include <cstdio>\n#include <array>\n#endif')
needle='    auto aim(const Trackable& trackable) -> std::optional<Aimed> {'
assert s.count(needle)==1
s=s.replace(needle,needle+'''\n#ifdef RMCS_FIRE_HORIZON_TRACE
        const auto trace_last_idx_before = last_idx;
        const auto trace_input_points = trackable.get_aimpoints();
        const auto trace_input_omega = trackable.get_rotation_speed();
        AimPoints trace_selection_points;
        Point3d trace_selection_center;
#endif
''')
needle='            future->jump_into(fly_time + increment);';assert s.count(needle)==1
s=s.replace(needle,needle+'''\n#ifdef RMCS_FIRE_HORIZON_TRACE
            trace_selection_points = future->get_aimpoints();
            trace_selection_center = future->get_direction();
#endif
''')
needle='        auto new_time  = double { fly_time };';assert s.count(needle)==1
s=s.replace(needle,needle+'''\n#ifdef RMCS_FIRE_HORIZON_TRACE
        struct TraceIteration { double time_in=0, time_out=0; Point3d attack, center; AimPoints points; };
        std::array<TraceIteration,kMaxIterate> trace_iterations;
        std::size_t trace_count=0;
#endif
''')
needle='            const auto prev = new_time;';assert s.count(needle)==1
s=s.replace(needle,'''#ifdef RMCS_FIRE_HORIZON_TRACE
            trace_iterations[trace_count++] = { new_time, result->fly_time, attack, center, clone->get_aimpoints() };
#endif
'''+needle)
needle='        return Aimed {';assert s.count(needle)==1
s=s.replace(needle,'''#ifdef RMCS_FIRE_HORIZON_TRACE
        const auto trace_number=[](double v){ if(std::isfinite(v))std::fprintf(stderr,"%.17g",v);else std::fprintf(stderr,"null"); };
        const auto trace_point=[&](const auto& p){ std::fprintf(stderr,"[");trace_number(p.x);std::fprintf(stderr,",");trace_number(p.y);std::fprintf(stderr,",");trace_number(p.z);std::fprintf(stderr,"]"); };
        const auto trace_points=[&](const AimPoints& pts){std::fprintf(stderr,"[");for(std::size_t j=0;j<pts.size();++j){const auto& p=pts[j];std::fprintf(stderr,"%s{\\"position\\":",j?",":"");trace_point(p);std::fprintf(stderr,",\\"velocity\\":");trace_point(p.ff_v);std::fprintf(stderr,",\\"acceleration\\":");trace_point(p.ff_a);std::fprintf(stderr,",\\"valid\\":%s}",p.valid?"true":"false");}std::fprintf(stderr,"]");};
        std::fprintf(stderr,"{\\"event\\":\\"fire_horizon\\",\\"control_ns\\":%lld,\\"model_ns\\":%lld,\\"genre\\":%d,\\"last_idx_before\\":%d,\\"selected\\":%d,\\"pre_aim\\":%s,\\"boundary\\":%s,\\"center_hold\\":%s,\\"degraded\\":%s,\\"shoot\\":%s,\\"state_yaw\\":",static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(state.timestamp.time_since_epoch()).count()),static_cast<long long>(std::chrono::duration_cast<std::chrono::nanoseconds>(trackable.get_timestamp().time_since_epoch()).count()),static_cast<int>(trackable.id()),static_cast<int>(trace_last_idx_before),static_cast<int>(aim_selected),pre_aim?"true":"false",aim_boundary?"true":"false",center_hold?"true":"false",degraded?"true":"false",should_shoot?"true":"false");
        trace_number(state.yaw);std::fprintf(stderr,",\\"state_pitch\\":");trace_number(state.pitch);
        std::fprintf(stderr,",\\"omega\\":");trace_number(trace_input_omega);std::fprintf(stderr,",\\"increment\\":");trace_number(increment);std::fprintf(stderr,",\\"initial_fly_time\\":");trace_number(fly_time);std::fprintf(stderr,",\\"final_fly_time\\":");trace_number(new_time);std::fprintf(stderr,",\\"pre_aim_offset\\":");trace_number(pre_aim_offset);
        std::fprintf(stderr,",\\"input_center\\":");trace_point(direction);std::fprintf(stderr,",\\"input_points\\":");trace_points(trace_input_points);
        std::fprintf(stderr,",\\"selection_center\\":");trace_point(trace_selection_center);std::fprintf(stderr,",\\"selection_points\\":");trace_points(trace_selection_points);
        std::fprintf(stderr,",\\"iterations\\":[");for(std::size_t j=0;j<trace_count;++j){const auto& it=trace_iterations[j];std::fprintf(stderr,"%s{\\"time_in\\":",j?",":"");trace_number(it.time_in);std::fprintf(stderr,",\\"time_out\\":");trace_number(it.time_out);std::fprintf(stderr,",\\"center\\":");trace_point(it.center);std::fprintf(stderr,",\\"attack\\":");trace_point(it.attack);std::fprintf(stderr,",\\"points\\":");trace_points(it.points);std::fprintf(stderr,"}");}std::fprintf(stderr,"]");
        std::fprintf(stderr,",\\"aim_yaw\\":");trace_number(yaw);std::fprintf(stderr,",\\"aim_pitch\\":");trace_number(pitch);std::fprintf(stderr,",\\"attack\\":");trace_point(attack);std::fprintf(stderr,",\\"center\\":");trace_point(center);std::fprintf(stderr,",\\"target\\":");trace_point(target);std::fprintf(stderr,",\\"intercept_used\\":%s}\\n",intercept?"true":"false");
#endif
'''+needle)
(r/'source/kernel/fire_control.cpp').write_text(s)
(r/'TRACE_SOURCE_IDENTITY.json').write_text(json.dumps({'original_fire_source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'instrumented_source_sha256':hashlib.sha256(s.encode()).hexdigest(),'scope':'Conditional logging only; all original non-macro control statements unchanged'},indent=2)+'\n')
