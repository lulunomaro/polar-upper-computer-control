#pragma once
#include "module/fire_control/trajectory_solution.hpp"
#include "module/tracker/trackable.hpp"
#include "utility/robot/constant.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace rmcs {
enum class IncomingStatus { not_attempted, invalid_time, missing_incoming, identity_changed, trajectory_failed, back_facing, final_identity_changed, final_back_facing, nonconvergent, unbracketed_entry, success };
struct IncomingTrace { IncomingStatus status=IncomingStatus::not_attempted; std::size_t iterations=0; int index=-1; };
inline auto incoming_status_name(IncomingStatus s)->const char* {
    switch(s) {
#define RMCS_INCOMING_CASE(x) case IncomingStatus::x: return #x;
    RMCS_INCOMING_CASE(not_attempted) RMCS_INCOMING_CASE(invalid_time) RMCS_INCOMING_CASE(missing_incoming)
    RMCS_INCOMING_CASE(identity_changed) RMCS_INCOMING_CASE(trajectory_failed) RMCS_INCOMING_CASE(back_facing)
    RMCS_INCOMING_CASE(final_identity_changed) RMCS_INCOMING_CASE(final_back_facing) RMCS_INCOMING_CASE(nonconvergent) RMCS_INCOMING_CASE(unbracketed_entry) RMCS_INCOMING_CASE(success)
#undef RMCS_INCOMING_CASE
    }
    return "invalid_status";
}
struct IncomingIntercept {
    TrajectorySolution::Output launch;
    Point3d center;
    Point3d armor;
    std::size_t armor_index = 0;
    std::size_t iterations = 0;
    double prediction_time = 0.0;
};
namespace incoming_detail {
inline auto finite_point(const auto& p) -> bool {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}
inline auto incoming_index(const Point3d& center, const AimPoints& points, double offset)
    -> std::optional<std::size_t> {
    if (!finite_point(center) || !std::isfinite(offset) || points.size() != 4) return std::nullopt;
    auto best=std::numeric_limits<double>::infinity();
    auto index=std::optional<std::size_t>{};
    for(std::size_t i=0;i<points.size();++i) {
        const auto& p=points[i];
        if(!finite_point(p)) return std::nullopt;
        const auto ax=-center.x, ay=-center.y, bx=p.x-center.x, by=p.y-center.y;
        const auto norm=std::hypot(ax,ay)*std::hypot(bx,by);
        if(!std::isfinite(norm) || norm<1e-6) return std::nullopt;
        // Same signed-angle and zero convention as the original boundary_point.
        const auto absolute=std::acos(std::clamp((ax*bx+ay*by)/norm,-1.0,1.0));
        const auto delta=ax*by-ay*bx>=0.0?absolute:-absolute;
        if(((offset>0.0)==(delta>0.0)) && std::abs(delta)<best) {
            best=std::abs(delta);index=i;
        }
    }
    if(index && !points[*index].valid) return std::nullopt;
    return index;
}
inline auto front_entry(const Point3d& center,const Point3d& armor,
    const TrajectorySolution::Output& launch,const Point3d& muzzle) -> bool {
    if(!finite_point(center)||!finite_point(armor)||!std::isfinite(launch.yaw)
        ||!std::isfinite(launch.pitch)||!std::isfinite(launch.fly_time)||launch.fly_time<=0.0) return false;
    const auto radius=std::hypot(armor.x-center.x,armor.y-center.y);
    if(!std::isfinite(radius)||radius<=0.0) return false;
    const auto cp=std::cos(kPredictedOtherArmorPitch),nz=std::sin(kPredictedOtherArmorPitch);
    const auto nx=(armor.x-center.x)/radius*cp,ny=(armor.y-center.y)/radius*cp;
    const auto origin=TrajectorySolution::muzzle_origin(muzzle,launch.yaw,launch.pitch);
    return finite_point(origin) && (origin.x-armor.x)*nx+(origin.y-armor.y)*ny+(origin.z-armor.z)*nz>0.0
        && std::cos(launch.pitch)*(nx*std::cos(launch.yaw)+ny*std::sin(launch.yaw))-nz*std::sin(launch.pitch)<0.0;
}
}
// Pure bounded attempt; failure leaves the caller's complete original aim intact.
// No evaluate_armor call or controller hysteresis state is available here.
inline auto solve_incoming_intercept(const Trackable& target, double increment,
    TrajectorySolution::Input input,double boundary_offset,double seed_time,IncomingTrace* diagnostic=nullptr)
    -> std::optional<IncomingIntercept> {
    IncomingTrace trace;
    const auto fail=[&](IncomingStatus why)->std::optional<IncomingIntercept>{trace.status=why;if(diagnostic)*diagnostic=trace;return std::nullopt;};
    if(!std::isfinite(increment)||!std::isfinite(seed_time)||seed_time<=0.0
        ||!std::isfinite(increment+seed_time)) return fail(IncomingStatus::invalid_time);
    auto time=seed_time;
    auto fixed_index=std::optional<std::size_t>{};
    TrajectorySolution trajectory{.input=input};
    for(std::size_t iteration=0;iteration<5;++iteration) {
        trace.iterations=iteration+1;
        if(!std::isfinite(time+increment)) return fail(IncomingStatus::invalid_time);
        auto future=target.clone();future->jump_into(time+increment);
        const auto center=future->get_direction();const auto points=future->get_aimpoints();
        const auto index=incoming_detail::incoming_index(center,points,boundary_offset);
        if(!index) return fail(IncomingStatus::missing_incoming);
        trace.index=static_cast<int>(*index);
        if(fixed_index && *index!=*fixed_index) return fail(IncomingStatus::identity_changed);
        fixed_index=index;
        trajectory.input.point=points[*index];
        const auto launch=trajectory.solve();
        if(!launch) return fail(IncomingStatus::trajectory_failed);
        if(!incoming_detail::front_entry(center,points[*index],*launch,input.muzzle_offset))return fail(IncomingStatus::back_facing);
        if(std::abs(launch->fly_time-time)<0.001) {
            // Recheck identity/validity/front side at the output flight time too.
            auto final=target.clone();final->jump_into(increment+launch->fly_time);
            const auto final_center=final->get_direction();const auto final_points=final->get_aimpoints();
            const auto final_index=incoming_detail::incoming_index(final_center,final_points,boundary_offset);
            if(!final_index || *final_index!=*fixed_index)return fail(IncomingStatus::final_identity_changed);
            if(!incoming_detail::front_entry(final_center,final_points[*final_index],*launch,input.muzzle_offset))return fail(IncomingStatus::final_back_facing);
            // A near-tangent center solution need not cross the moving plate.
            // Require a forward-entry bracket on the original integration cell.
            const auto dt=TrajectorySolution::integration_step();
            const auto cell_start=std::floor(launch->fly_time/dt)*dt;
            double signed_distance[2]{};
            for(int endpoint=0;endpoint<2;++endpoint) {
                const auto sample_time=cell_start+endpoint*dt;
                const auto projectile=trajectory.position_at_time(*launch,sample_time);
                if(!projectile)return fail(IncomingStatus::unbracketed_entry);
                auto sample_target=target.clone();sample_target->jump_into(increment+sample_time);
                const auto sample_center=sample_target->get_direction();
                const auto sample_points=sample_target->get_aimpoints();
                const auto sample_index=incoming_detail::incoming_index(sample_center,sample_points,boundary_offset);
                if(!sample_index||*sample_index!=*fixed_index
                    ||!incoming_detail::front_entry(sample_center,sample_points[*sample_index],*launch,input.muzzle_offset))
                    return fail(IncomingStatus::unbracketed_entry);
                const auto& armor=sample_points[*sample_index];
                const auto radius=std::hypot(armor.x-sample_center.x,armor.y-sample_center.y);
                const auto cp=std::cos(kPredictedOtherArmorPitch),sp=std::sin(kPredictedOtherArmorPitch);
                signed_distance[endpoint]=((projectile->x-armor.x)*(armor.x-sample_center.x)
                    +(projectile->y-armor.y)*(armor.y-sample_center.y))/radius*cp+(projectile->z-armor.z)*sp;
            }
            if(!std::isfinite(signed_distance[0])||!std::isfinite(signed_distance[1])
                ||!(signed_distance[0]>0.0&&signed_distance[1]<=0.0))return fail(IncomingStatus::unbracketed_entry);
            trace.status=IncomingStatus::success;if(diagnostic)*diagnostic=trace;
            return IncomingIntercept{.launch=*launch,.center=center,.armor=points[*index],
                .armor_index=*index,.iterations=iteration+1,.prediction_time=time};
        }
        time=launch->fly_time;
    }
    return fail(IncomingStatus::nonconvergent);
}
}
