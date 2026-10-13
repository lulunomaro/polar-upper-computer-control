#pragma once
#include <eigen3/Eigen/Geometry>
#include "module/tracker/model/robot.hpp"
#include "p4_init_cache.hpp"
#include <cstdlib>
#include <iostream>
#include <optional>
#include <stdexcept>
namespace rmcs {
// Mechanical fixture proxy only; production wrapper does not include this file.
class CacheModel {
 RobotModel model_;
 util::CameraFeature feature_;
 std::uint64_t sequence_=0;
 bool cached_;
 template<class F> bool operation(std::span<const Armor2d> armor,const char* stage,F&& f) {
  const p4init::FrameId frame{1,++sequence_,static_cast<std::int64_t>(sequence_)};
  std::optional<p4init::PreparedCache> cache;
  std::optional<p4init::RuntimeGuard> guard;
  if(cached_) {
   cache.emplace(p4init::prepare(frame,feature_,armor,std::vector<bool>(armor.size(),false),p4init::Policy::Legacy));
   if(cache->ready)guard.emplace(*cache,frame);
  }
  const bool result=f();
  std::size_t hits=0;if(guard)for(auto h:guard->state().hits)hits+=h;
  std::cerr<<"{\"event\":\"p4_fixture_guard\",\"stage\":\""<<stage<<"\",\"sequence\":"<<sequence_
   <<",\"cache_enabled\":"<<(cached_?"true":"false")<<",\"ready\":"<<(cache&&cache->ready?"true":"false")
   <<",\"hits\":"<<hits<<",\"solve_calls\":"<<(cache?cache->solve_calls:0)<<",\"lookups\":"<<(guard?guard->state().lookups:0)<<",\"fatal\":"<<(guard&&guard->fatal()?"true":"false")
   <<",\"result\":"<<(result?"true":"false")<<"}\n";
  if(guard&&guard->fatal())throw std::runtime_error(guard->reason());
  return result;
 }
 public:
 using Config=RobotModel::Config; using State=RobotModel::State; using Addition=RobotModel::Addition;
 explicit CacheModel(const Config& c):model_(c),cached_(std::getenv("P4_FIXTURE_CACHE")&&std::string(std::getenv("P4_FIXTURE_CACHE"))=="1"){}
 void update_camera(std::array<double,9> k,std::array<double,5>d){feature_.from(k);feature_.from(d);model_.update_camera(k,d);}
 void update_transform(const Transform&t){feature_.orientation=t.orientation;feature_.translation=t.translation;model_.update_transform(t);}
 bool init(std::span<const Armor2d>a){return operation(a,"init",[&]{return model_.init(a);});}
 bool correct(std::span<const Armor2d>a,std::span<const Lightbar2d>b){return operation(a,"correct",[&]{return model_.correct(a,b);});}
 void predict(double dt){model_.predict(dt);}
 bool converge()const{return model_.converge();} bool diverged()const{return model_.diverged();}
 State state()const{return model_.state();} auto full()const{return model_.full();} const Addition&addition()const{return model_.addition();}
};
}
