#include "module/tracker/model/robot.hpp"
#include "utility/math/robot.hpp"
#include "utility/math/camera.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/reprojection.hpp"
#include "utility/clock.hpp"
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace rmcs;
int main(){
 const std::array<double,9>K{1722.231837421459,0,701.3056440882832,0,1724.876404292754,564.5821718351237,0,0,1};
 const std::array<double,5>D{-.064232403853946,-.087667493884102,0,0,.792381808294582};
 util::CameraFeature cam;cam.from(K);cam.from(D);cam.orientation=Orientation{Eigen::Quaterniond::Identity()};cam.translation=Translation{.24,0,.06};
 auto generate=[&](double theta){
  RobotSolution scene;scene.input.center=Translation{3.5,0,-.3};scene.input.toward=Orientation{Eigen::Quaterniond{Eigen::AngleAxisd{theta,Eigen::Vector3d::UnitZ()}}};scene.input.radius_forward=.31;scene.input.radius_lateral=.26;scene.input.height_lateral=0;scene.input.genre=DeviceId::INFANTRY_4;scene.input.color=ArmorColor::BLUE;
  const auto boards=scene.solve_armors();const auto bars=scene.solve_lightbars();std::vector<Armor2d> out;
  auto project=[&](Point3d p){return util::reproject_point(Point3d{util::ros2opencv_position(p.make<Eigen::Vector3d>()-cam.translation.make<Eigen::Vector3d>())},cam)->make<cv::Point2f>();};
  for(int i=0;i<4;++i){const Eigen::Vector3d face=-(boards[i].orientation.make<Eigen::Quaterniond>()*Eigen::Vector3d::UnitX());const Eigen::Vector3d view=(cam.translation.make<Eigen::Vector3d>()-boards[i].translation.make<Eigen::Vector3d>()).normalized();if(face.dot(view)<std::cos(70*std::numbers::pi/180.))continue;Armor2d a{};a.genre=DeviceId::INFANTRY_4;a.color=ArmorColor::BLUE;a.shape=ArmorShape::SMALL;a.confidence=.99;a.tl=project(bars[i*2].upper);a.bl=project(bars[i*2].lower);a.tr=project(bars[i*2+1].upper);a.br=project(bars[i*2+1].lower);a.center=.25f*(a.tl+a.tr+a.bl+a.br);out.push_back(a);}
  return out;
 };
 for(const auto* name:{"unchanged","mirror_lr","reverse_tb","same_pixels_opposite_physical_label","large_120deg"}){
  std::cerr<<"{\"event\":\"micro_case\",\"case\":\""<<name<<"\"}\n";
  Clock::injected=Timestamp{std::chrono::nanoseconds{1000000000}};RobotModel model{RobotModel::Config{}};model.update_camera(K,D);model.update_transform({cam.translation,cam.orientation});const auto base=generate(0);if(!model.init(base))throw std::runtime_error("seed init");
  for(int f=1;f<=20;++f){Clock::injected=Timestamp{std::chrono::nanoseconds{1000000000+static_cast<long long>(f/36.*1e9)}};model.predict(1./36);if(!model.correct(base,{}))throw std::runtime_error("seed correction");}
  std::string n=name;const double dt=n=="large_120deg"?1./12:1./36;auto input=n=="large_120deg"?generate(2*std::numbers::pi/3):base;
  for(auto& a:input){if(n=="mirror_lr"){std::swap(a.tl,a.tr);std::swap(a.bl,a.br);}if(n=="reverse_tb"){std::swap(a.tl,a.bl);std::swap(a.tr,a.br);}}
  Clock::injected=Timestamp{std::chrono::nanoseconds{1000000000+static_cast<long long>((20./36+dt)*1e9)}};model.predict(dt);const auto ok=model.correct(input,{});const auto s=model.state();
  std::cout<<std::setprecision(17)<<name<<","<<ok<<","<<s.x<<","<<s.y<<","<<s.z<<","<<s.vx<<","<<s.vy<<","<<s.vz<<","<<s.rotation_angle<<","<<s.rotation_speed<<","<<s.radius_forward<<","<<s.radius_lateral<<","<<s.height_lateral<<","<<model.converge()<<"\n";
 }
}
