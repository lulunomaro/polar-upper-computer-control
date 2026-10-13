import json
from pathlib import Path
r=Path(__file__).resolve().parent;d=json.loads((r/'FOCUS_INPUT.json').read_text());q=d['source_request'];o=q['observation_replay'];e=d['actual_reset'];p=o['armors3d'][0]
v=lambda a:','.join(format(x,'.17g')for x in a)
s='''#include "module/tracker/model/robot.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"
#include "utility/math/robot.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/reprojection.hpp"
#include "utility/clock.hpp"
#include <eigen3/Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace rmcs;
int main(){
'''
s+=f'const std::array<double,9>K{{{v(e["K"])}}};\nconst std::array<double,5>D{{{v(e["D"])}}};\n'
s+=f'util::CameraFeature cam;cam.from(K);cam.from(D);cam.orientation=Orientation{{Eigen::Quaterniond{{{v(e["camera_q"])}}}}};cam.translation=Translation{{{v(e["camera_p"])}}};\n'
s+='std::vector<Armor2d> observed;\n'
for a in o['armors2d']:
 s+=' { Armor2d a{};a.genre=DeviceId::INFANTRY_4;a.color=ArmorColor::BLUE;a.shape=ArmorShape::SMALL;\n'
 for k,xy in zip(['tl','tr','br','bl'],a['corners']):s+=f'a.{k}=cv::Point2f{{{v(xy)}}};\n'
 s+=f'a.confidence={a["confidence"]:.17g};a.center=.25f*(a.tl+a.tr+a.bl+a.br);observed.push_back(a);}}\n'
s+='''const Armor2d* best=nullptr;double width=0;for(const auto& a:observed){double w=std::abs(a.tr.x-a.tl.x);if(w>width){width=w;best=&a;}}if(!best)throw std::runtime_error("missing selected plate");
util::RobustPnpSolution pnp;pnp.input.feature=cam;pnp.input.armor2d=*best;if(!pnp.solve())throw std::runtime_error("PnP failed");
const auto p=pnp.result.armor3d.translation.make<Eigen::Vector3d>();const auto q=pnp.result.armor3d.orientation.make<Eigen::Quaterniond>();
'''
s+=f'const Eigen::Vector3d recorded_p{{{v(p["p"])}}};const Eigen::Quaterniond recorded_q{{{v(p["q"])}}};\n'
s+='''const double dp=(p-recorded_p).cwiseAbs().maxCoeff(),dq=std::min((q.coeffs()-recorded_q.coeffs()).cwiseAbs().maxCoeff(),(q.coeffs()+recorded_q.coeffs()).cwiseAbs().maxCoeff());
if(dp>1e-12 || dq>1e-12)throw std::runtime_error("actual init PnP differs from recorded PnP");
Clock::injected=Timestamp{std::chrono::nanoseconds{8530000000}};RobotModel model{RobotModel::Config{}};model.update_camera(K,D);model.update_transform({cam.translation,cam.orientation});if(!model.init(observed))throw std::runtime_error("model init");const auto state=model.state();
const auto all=model.full();double closest=1e9;int id=-1;for(int i=0;i<4;++i){double distance=(all[i].translation.make<Eigen::Vector3d>()-p).norm();if(distance<closest){closest=distance;id=i;}}
RobotSolution solution;solution.input.center=Translation{state.x,state.y,state.z};solution.input.toward=Orientation{Eigen::Quaterniond{Eigen::AngleAxisd{state.rotation_angle,Eigen::Vector3d::UnitZ()}}};solution.input.radius_forward=state.radius_forward;solution.input.radius_lateral=state.radius_lateral;solution.input.height_lateral=state.height_lateral;solution.input.genre=DeviceId::INFANTRY_4;
const auto bars=solution.solve_lightbars();auto project=[&](Point3d x){Eigen::Vector3d c=cam.orientation.make<Eigen::Quaterniond>().conjugate()*(x.make<Eigen::Vector3d>()-cam.translation.make<Eigen::Vector3d>());return util::reproject_point(Point3d{util::ros2opencv_position(c)},cam)->make<cv::Point2f>();};
double sse=0;std::array<cv::Point2f,4> pred{project(bars[id*2].upper),project(bars[id*2+1].upper),project(bars[id*2+1].lower),project(bars[id*2].lower)};const std::array<cv::Point2f,4> measured{best->tl,best->tr,best->br,best->bl};for(int i=0;i<4;++i){auto r=pred[i]-measured[i];sse+=r.dot(r);}
std::cout<<std::setprecision(17)<<"{\\"actual_pnp_position_difference\\":"<<dp<<",\\"actual_pnp_quaternion_difference\\":"<<dq<<",\\"model_center\\":["<<state.x<<","<<state.y<<","<<state.z<<"],\\"yaw\\":"<<state.rotation_angle<<",\\"min_four_board_center_gap_m\\":"<<closest<<",\\"nearest_model_board_index_not_physical_id\\":"<<id<<",\\"four_corner_pixel_sse\\":"<<sse<<",\\"corner_vector_rms_px\\":"<<std::sqrt(sse/4)<<"}\\n";
}
'''
(r/'focus_main.cpp').write_text(s)
