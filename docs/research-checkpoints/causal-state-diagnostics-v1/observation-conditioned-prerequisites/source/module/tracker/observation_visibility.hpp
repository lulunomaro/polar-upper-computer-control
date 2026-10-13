#pragma once
#include <array>
#include <cmath>
#include <limits>
#include <span>

namespace rmcs::util {
using ObservationPixel = std::array<float,2>;
using ObservationQuad = std::array<ObservationPixel,4>; // Original TL,TR,BR,BL; never reordered.
struct PixelInterval { double lo,hi; };
inline auto interval_down(double x) noexcept -> double {return std::nextafter(x,-std::numeric_limits<double>::infinity());}
inline auto interval_up(double x) noexcept -> double {return std::nextafter(x,std::numeric_limits<double>::infinity());}
inline auto pixel_interval(float x) noexcept -> PixelInterval {
    return {std::nextafter(x,-std::numeric_limits<float>::infinity()),
            std::nextafter(x,std::numeric_limits<float>::infinity())};
}
inline auto interval_sub(PixelInterval a,PixelInterval b) noexcept -> PixelInterval {
    return {interval_down(a.lo-b.hi),interval_up(a.hi-b.lo)};
}
inline auto interval_add(PixelInterval a,PixelInterval b) noexcept -> PixelInterval {
    return {interval_down(a.lo+b.lo),interval_up(a.hi+b.hi)};
}
inline auto interval_mul(PixelInterval a,PixelInterval b) noexcept -> PixelInterval {
    const std::array<double,4> q{a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};
    double lo=q[0],hi=q[0];for(double x:q){if(x<lo)lo=x;if(x>hi)hi=x;}
    return {interval_down(lo),interval_up(hi)};
}
inline auto resolved_positive(PixelInterval x) noexcept -> bool {
    return std::isfinite(x.lo)&&std::isfinite(x.hi)&&x.lo>0;
}
inline auto complete_observation_quad(const ObservationQuad& q) noexcept -> bool {
    std::array<std::array<PixelInterval,2>,4> p{};
    for(int i=0;i<4;++i)for(int j=0;j<2;++j){
        if(!std::isfinite(q[i][j]))return false;
        p[i][j]=pixel_interval(q[i][j]);
        if(!std::isfinite(p[i][j].lo)||!std::isfinite(p[i][j].hi))return false;
    }
    // Every adjacent edge turn of TL,TR,BR,BL must be strictly positive (image Y down).
    // Full interval arithmetic propagates coordinate units px into determinant units px^2.
    for(int i=0;i<4;++i){const int j=(i+1)%4,k=(i+2)%4;
        const auto ax=interval_sub(p[j][0],p[i][0]),ay=interval_sub(p[j][1],p[i][1]);
        const auto bx=interval_sub(p[k][0],p[j][0]),by=interval_sub(p[k][1],p[j][1]);
        if(!resolved_positive(interval_sub(interval_mul(ax,by),interval_mul(ay,bx))))return false;
    }
    if(!resolved_positive(interval_sub(p[3][1],p[0][1]))
        ||!resolved_positive(interval_sub(p[2][1],p[1][1])))return false;
    // Compare twice the bar midpoint X, avoiding division and preserving units.
    return resolved_positive(interval_sub(interval_add(p[1][0],p[2][0]),interval_add(p[0][0],p[3][0])));
}
struct AcceptedObservedBar {
    int assigned_id;
    ObservationPixel upper,lower;
    bool accepted;
};
inline auto complete_anchor_observation_accepted(const ObservationQuad& q,int anchor,
    std::span<const AcceptedObservedBar> bars) noexcept -> bool {
    if(anchor<0||anchor>=4)return false;
    for(int side=0;side<2;++side){
        const auto& upper=q[side];const auto& lower=q[side==0?3:2];
        int matches=0,accepted_expected=0;
        for(const auto& b:bars)if(b.upper==upper&&b.lower==lower){
            ++matches;if(b.accepted&&b.assigned_id==2*anchor+side)++accepted_expected;
        }
        if(matches!=1||accepted_expected!=1)return false;
    }
    return true;
}
inline auto observation_score_accepted(double score,double frozen_detector_score_floor) noexcept -> bool {
    return std::isfinite(score)&&score>frozen_detector_score_floor&&score<=1.;
}
inline auto resolved_front_halfspace(const std::array<double,3>& outward,
    const std::array<double,3>& toward_camera) noexcept -> bool {
    double dot=0,nn=0,vv=0;
    for(int i=0;i<3;++i){if(!std::isfinite(outward[i])||!std::isfinite(toward_camera[i]))return false;
        dot+=outward[i]*toward_camera[i];nn+=outward[i]*outward[i];vv+=toward_camera[i]*toward_camera[i];}
    constexpr double u=std::numeric_limits<double>::epsilon()/2;
    constexpr double gamma5=5*u/(1-5*u);
    const double bound=gamma5*std::sqrt(nn)*std::sqrt(vv);
    return std::isfinite(dot)&&std::isfinite(bound)&&nn>0&&vv>0&&dot>bound;
}
inline auto observation_projection_depth(double camera_forward_depth) noexcept -> bool {
    // Same existing kMinDepth as projection_jacobian; no new empirical range.
    return std::isfinite(camera_forward_depth)&&camera_forward_depth>=0.1;
}
}
