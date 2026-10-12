#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
#include "module/fire_control/incoming_intercept.hpp"
#include <iomanip>
int main(){
 auto c=config();c.bullet_speed=22.5;c.muzzle_offset_x=.38;c.muzzle_offset_y=.03;c.muzzle_offset_z=-.02;
 TrajectorySolution trajectory{.input=input(c,Point3d{3.5,0.,-.3})};
 double maximum=0.;
 for(double yaw:{-2.5,-.2,0.,.8,2.5})for(double pitch:{-.5,0.,.5}){
  const auto path=samples(22.5,yaw,pitch,Point3d{.38,.03,-.02},4.);
  for(double t:{0.,.000001,.004999999,.005,.005000001,.071234,.2,1.,3.999,4.}){
   const auto p=trajectory.position_at_time({.fly_time=.2,.yaw=yaw,.pitch=pitch},t);require(bool(p),"position domain");
   std::size_t i=0;while(i+1<path.size()&&path[i+1].time<t)++i;
   const auto expected=t==0?path[0].position:interpolate(path[i],path[i+1],t);
   const auto error=std::sqrt(std::pow(p->x-expected.x,2)+std::pow(p->y-expected.y,2)+std::pow(p->z-expected.z,2));maximum=std::max(maximum,error);require(error<1e-10,"independent 3D integrator/chord equality");
  }
 }
 const auto valid=TrajectorySolution::Output{.fly_time=.2,.yaw=0.,.pitch=0.};
 for(double t:{-.001,4.000001,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()})require(!trajectory.position_at_time(valid,t),"invalid time rejects");
 auto bad=valid;bad.yaw=std::numeric_limits<double>::quiet_NaN();require(!trajectory.position_at_time(bad,.1),"nan yaw rejects");bad=valid;bad.pitch=std::numeric_limits<double>::infinity();require(!trajectory.position_at_time(bad,.1),"inf pitch rejects");
 trajectory.input.v0=0.;require(!trajectory.position_at_time(valid,.1),"zero speed rejects");
 trajectory.input.v0=22.5;trajectory.input.muzzle_offset.z=std::numeric_limits<double>::quiet_NaN();require(!trajectory.position_at_time(valid,.1),"nan muzzle rejects");
 near(TrajectorySolution::integration_step(),.005,0.,"original integration step");
 std::cout<<std::setprecision(17)<<"PASS "<<checks<<" assertions, maximum position difference "<<maximum<<" m\n";
}
