#pragma once
#include <eigen3/Eigen/Geometry>
#include "kernel/pose_estimator.hpp"
#include "pixel_refinement.hpp"
#include "scope.hpp"
#include "frame_transaction.hpp"
#include "rank_support.hpp"
#include <bit>
#include <chrono>
#include <sstream>
#include <iomanip>

namespace p4front {
using namespace rmcs;
using Steady=std::chrono::steady_clock;
struct Frame {
    Armor2ds original2d, proposed2d;
    Armor3ds original3d, proposed3d;
    std::vector<bool> changed;
    std::vector<std::string> pixel_reasons;
    std::vector<prank::Record> rank_records;
    p4frame::Decision decision;
    bool scope_valid=false;
    std::string exception;
    double original_us=0, pixel_us=0, proposed_us=0;
};
inline std::vector<p4frame::Geometry> geometry(const Armor3ds& v,const Transform& camera) {
    std::vector<p4frame::Geometry> out;
    for(const auto& a:v){
        const auto p=a.translation.make<Eigen::Vector3d>();
        const auto q=a.orientation.make<Eigen::Quaterniond>();
        const Eigen::Vector3d c=camera.orientation.make<Eigen::Quaterniond>().conjugate()*(p-camera.translation.make<Eigen::Vector3d>());
        out.push_back({a.id,static_cast<int>(a.genre),static_cast<int>(a.color),{p.x(),p.y(),p.z()},{q.w(),q.x(),q.y(),q.z()},c.x()});
    }
    return out;
}
inline bool same3d(const Armor3ds& a,const Armor3ds& b,const Transform& camera) {
    const auto x=geometry(a,camera), y=geometry(b,camera);
    if(x.size()!=y.size())return false;
    for(std::size_t i=0;i<x.size();++i) if(!p4frame::same_geometry(x[i],y[i]))return false;
    return true;
}
inline std::string n(double x){if(!std::isfinite(x))return "null";std::ostringstream o;o<<std::setprecision(17)<<x;return o.str();}
inline std::string json2(const Armor2ds& v){std::string o="[";bool sep=false;for(const auto&a:v){if(sep)o+=',';sep=true;o+="{\"id\":"+std::to_string(static_cast<int>(a.genre))+",\"color\":"+std::to_string(static_cast<int>(a.color))+",\"shape\":"+std::to_string(static_cast<int>(a.shape))+",\"confidence\":"+n(a.confidence)+",\"corners\":[";bool sp=false;for(const auto&p:{a.tl,a.tr,a.br,a.bl}){if(sp)o+=',';sp=true;o+='['+n(p.x)+','+n(p.y)+']';}o+="],\"center\":["+n(a.center.x)+','+n(a.center.y)+"]}";}return o+']';}
inline std::string json3(const Armor3ds& v){std::string o="[";bool sep=false;for(const auto&a:v){if(sep)o+=',';sep=true;const auto q=a.orientation.make<Eigen::Quaterniond>();o+="{\"input_id\":"+std::to_string(a.id)+",\"id\":"+std::to_string(static_cast<int>(a.genre))+",\"color\":"+std::to_string(static_cast<int>(a.color))+",\"p\":["+n(a.translation.x)+','+n(a.translation.y)+','+n(a.translation.z)+"],\"q\":["+n(q.w())+','+n(q.x())+','+n(q.y())+','+n(q.z())+"]}";}return o+']';}
inline Frame prepare(kernel::PoseEstimator& persistent,const YAML::Node& config,
    const Armor2ds& original,const Armor3ds* recorded,const cv::Mat& image,
    const std::array<double,9>& K,const std::array<double,5>& D,const Transform& camera,
    bool run_trial) {
    if(p4scope::active || prank::records)throw std::runtime_error("P4 frontend entered with stale context");
    Frame f;f.original2d=original;f.proposed2d=original;
    persistent.configure_camera(K,D);persistent.update_camera_transform(camera);
    auto begin=Steady::now();f.original3d=persistent.estimate_armor(original,image);
    f.original_us=std::chrono::duration<double,std::micro>(Steady::now()-begin).count();
    // Original solve failure remains a failure. Archived3D is a parity oracle ONLY.
    if(recorded&&!same3d(f.original3d,*recorded,camera))throw std::runtime_error("Live original PoseEstimator differs from recorded original3D");
    if(!run_trial){f.decision={false,false,"R0_original"};return f;}
    begin=Steady::now();
    for(std::size_t i=0;i<original.size();++i){
        const auto& a=original[i];
        const auto refined=p1::refine(image,{a.tl,a.tr,a.br,a.bl},static_cast<int>(a.color));
        auto& b=f.proposed2d[i];
        if(refined.accepted){b.tl=refined.corners[0];b.tr=refined.corners[1];b.br=refined.corners[2];b.bl=refined.corners[3];b.center=.25f*(b.tl+b.tr+b.br+b.bl);}
        const auto ak=p4scope::make_key(a),bk=p4scope::make_key(b);
        if(!p4scope::same_metadata(ak,bk))throw std::runtime_error("P1 changed immutable observation metadata");
        const bool changed=ak.corners!=bk.corners;
        if(!changed)b=a; // Unchanged corners retain the entire detector object, including its original center.
        f.changed.push_back(changed);f.pixel_reasons.push_back(refined.reason);
    }
    f.pixel_us=std::chrono::duration<double,std::micro>(Steady::now()-begin).count();
    p4scope::Context context;context.changed=f.changed;
    std::vector<std::pair<int,int>> labels;
    for(const auto& a:f.proposed2d){context.expected.push_back(p4scope::make_key(a));labels.emplace_back(static_cast<int>(a.genre),static_cast<int>(a.color));}
    begin=Steady::now();
    try{
        kernel::PoseEstimator trial;
        if(auto r=trial.initialize(config);!r)throw std::runtime_error(r.error());
        trial.configure_camera(K,D);trial.update_camera_transform(camera);
        p4scope::Guard scope(context);prank::Capture capture(f.rank_records);
        f.proposed3d=trial.estimate_armor(f.proposed2d,image);
    }catch(const std::exception& e){f.exception=e.what();}catch(...){f.exception="nonstd_exception";}
    f.proposed_us=std::chrono::duration<double,std::micro>(Steady::now()-begin).count();
    if(p4scope::active || prank::records)throw std::runtime_error("P4 frontend context leaked after trial");
    f.scope_valid=context.complete();
    f.decision=p4frame::decide(original.size(),f.changed,geometry(f.original3d,camera),geometry(f.proposed3d,camera),!f.exception.empty(),false,labels,f.scope_valid);
    return f;
}
}
