#include "module/tracker/horizontal_initialization.hpp"
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <stdexcept>
#include <numbers>
using rmcs::util::horizontal_initial_center;
int count=0;
void check(bool good,const char* why){++count;if(!good)throw std::runtime_error(why);}
int main(){
 const double pi=std::numbers::pi,eps=std::numeric_limits<double>::epsilon();
 for(double yaw:{-pi,-2.,-.1,0.,.3,2.,pi})for(double pitch:{-pi/3,-pi/6,-.1,0.,pi/12,.6,pi/3})for(double roll:{-.3,0.,.3})for(double z:{-.4,0.,.6}){
  Eigen::Quaterniond q=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX());
  Eigen::Vector3d old=Eigen::AngleAxisd(-pi/12,q*Eigen::Vector3d::UnitY())*(q*Eigen::Vector3d::UnitX());
  const std::array<double,3> p{3.5,-.2,z};const auto r=horizontal_initial_center(p,{old.x(),old.y(),old.z()},.2);
  check(r.has_value(),"valid grid");check(r->center[2]==z,"z preservation");
  check(std::abs(std::hypot(r->direction[0],r->direction[1])-1)<16*eps,"unit horizontal");
  double theta=std::atan2(-old.y(),-old.x());
  check(std::abs(r->center[0]+.2*std::cos(theta)-p[0])<32*eps,"board x closure");
  check(std::abs(r->center[1]+.2*std::sin(theta)-p[1])<32*eps,"board y closure");
  if(pitch==pi/12 && roll==0){for(int j=0;j<3;++j)check(std::abs(r->center[j]-(p[j]+.2*old[j]))<32*eps,"nominal equivalence");}
 }
 const std::array<double,3> zero{0,0,0};
 for(auto d:{zero,std::array<double,3>{0,0,1},{0,0,-1},{eps,0,1},{0,eps,-1}})check(!horizontal_initial_center(zero,d,.2),"unresolved rejects");
 for(double bad:{std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}){
  check(!horizontal_initial_center({bad,0,0},{1,0,0},.2),"bad position");check(!horizontal_initial_center(zero,{bad,0,0},.2),"bad direction");check(!horizontal_initial_center(zero,{1,0,0},bad),"bad radius");
 }
 check(!horizontal_initial_center(zero,{1,0,0},0),"zero radius");check(!horizontal_initial_center(zero,{1,0,0},-.2),"negative radius");
 check(!horizontal_initial_center({1e308,0,0},{1,0,0},1e308),"overflow");
 check(horizontal_initial_center(zero,{1e-100,0,1e-100},.2).has_value(),"small scale");
 check(horizontal_initial_center(zero,{1e100,0,1e100},.2).has_value(),"large scale");
 for(double a:{-.9,0.,1.8}){
  auto r=horizontal_initial_center({0,0,.1},{std::cos(a),std::sin(a),.3},.2);
  check(std::abs(r->center[0]-.2*std::cos(a))<32*eps,"rotation equivariance");
  auto t=horizontal_initial_center({4,-3,2.1},{std::cos(a),std::sin(a),.3},.2);
  check(std::abs(t->center[0]-r->center[0]-4)<32*eps && std::abs(t->center[1]-r->center[1]+3)<32*eps,"translation equivariance");
 }
 std::cout<<count<<" helper checks passed\n";
}
