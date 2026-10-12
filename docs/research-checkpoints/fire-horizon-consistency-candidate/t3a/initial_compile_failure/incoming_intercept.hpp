#pragma once
#include "module/fire_control/trajectory_solution.hpp"
#include "module/tracker/trackable.hpp"
#include <cmath>
#include <limits>
#include <optional>

namespace rmcs {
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
    const auto nx=(armor.x-center.x)/radius,ny=(armor.y-center.y)/radius;
    const auto origin=TrajectorySolution::muzzle_origin(muzzle,launch.yaw,launch.pitch);
    return finite_point(origin) && (origin.x-armor.x)*nx+(origin.y-armor.y)*ny>0.0
        && nx*std::cos(launch.yaw)+ny*std::sin(launch.yaw)<0.0;
}
}
// Pure bounded attempt; failure leaves the caller's complete original aim intact.
// No evaluate_armor call or controller hysteresis state is available here.
inline auto solve_incoming_intercept(const Trackable& target, double increment,
    TrajectorySolution::Input input,double boundary_offset,double seed_time)
    -> std::optional<IncomingIntercept> {
    if(!std::isfinite(increment)||!std::isfinite(seed_time)||seed_time<=0.0
        ||!std::isfinite(increment+seed_time)) return std::nullopt;
    auto time=seed_time;
    auto fixed_index=std::optional<std::size_t>{};
    TrajectorySolution trajectory{.input=input};
    for(std::size_t iteration=0;iteration<5;++iteration) {
        if(!std::isfinite(time+increment)) return std::nullopt;
        auto future=target.clone();future->jump_into(time+increment);
        const auto center=future->get_direction();const auto points=future->get_aimpoints();
        const auto index=incoming_detail::incoming_index(center,points,boundary_offset);
        if(!index || (fixed_index && *index!=*fixed_index)) return std::nullopt;
        fixed_index=index;
        trajectory.input.point=points[*index];
        const auto launch=trajectory.solve();
        if(!launch || !incoming_detail::front_entry(center,points[*index],*launch,input.muzzle_offset))return std::nullopt;
        if(std::abs(launch->fly_time-time)<0.001) {
            // Recheck identity/validity/front side at the output flight time too.
            auto final=target.clone();final->jump_into(increment+launch->fly_time);
            const auto final_center=final->get_direction();const auto final_points=final->get_aimpoints();
            const auto final_index=incoming_detail::incoming_index(final_center,final_points,boundary_offset);
            if(!final_index || *final_index!=*fixed_index
                || !incoming_detail::front_entry(final_center,final_points[*final_index],*launch,input.muzzle_offset))return std::nullopt;
            return IncomingIntercept{.launch=*launch,.center=center,.armor=points[*index],
                .armor_index=*index,.iterations=iteration+1,.prediction_time=time};
        }
        time=launch->fly_time;
    }
    return std::nullopt;
}
}
