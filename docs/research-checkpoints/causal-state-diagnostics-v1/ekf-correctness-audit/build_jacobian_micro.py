from pathlib import Path
import subprocess,json,time,hashlib
R=Path(__file__).resolve().parent;W=R.parent;head=W/'autoaim-benchmark-repro-timing-v4-latest/headless_rebuild';s=W/'association-trusted-prior-candidate/source/module/tracker/model/robot.cpp'
text=s.read_text();start=text.index('    auto make_observation_jacobian(');end=text.index('\npublic:\n',start);fn=text[start:end]
preamble=r'''#include "utility/math/camera.hpp"
#include "utility/math/conversion.hpp"
#include "utility/math/projection_jacobian.hpp"
#include "utility/math/robot.hpp"
#include <eigen3/Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <iostream>
#include <stdexcept>
#include <iomanip>
using namespace rmcs;
struct Harness {
 using V=Eigen::Matrix<double,11,1>;
 static constexpr int kStateX=0,kStateY=1,kStateZ=2,kStateVx=3,kStateVy=4,kStateVz=5,kStateA=6,kStateW=7,kStateRF=8,kStateRL=9,kStateHL=10;
 struct {V posteriors_state;} context;
 util::CameraFeature camera_feature;
 ArmorGenre genre=static_cast<ArmorGenre>(4);
 struct {std::array<Eigen::Vector3d,8> upper3d,lower3d;} observable;
 auto bars(const V&s) const {
  RobotSolution sol;sol.input.center=Translation{Eigen::Vector3d{s[0],s[1],s[2]}};
  sol.input.toward=Orientation{Eigen::Quaterniond{Eigen::AngleAxisd{s[6],Eigen::Vector3d::UnitZ()}}};
  sol.input.radius_forward=s[8];sol.input.radius_lateral=s[9];sol.input.height_lateral=s[10];sol.input.genre=genre;
  return sol.solve_lightbars();
 }
 void refresh(){const auto b=bars(context.posteriors_state);const auto q=camera_feature.orientation.make<Eigen::Quaterniond>().conjugate();const auto t=camera_feature.translation.make<Eigen::Vector3d>();for(int i=0;i<8;++i){observable.upper3d[i]=q*(b[i].upper.make<Eigen::Vector3d>()-t);observable.lower3d[i]=q*(b[i].lower.make<Eigen::Vector3d>()-t);}}
 auto forward(const V&s,int id) const -> Eigen::Vector4d{
  const auto b=bars(s);const auto q=camera_feature.orientation.make<Eigen::Quaterniond>().conjugate();const auto t=camera_feature.translation.make<Eigen::Vector3d>();
  std::vector<cv::Point3d> points;for(const auto& v:{b[id].upper,b[id].lower}){const Eigen::Vector3d p=q*(v.make<Eigen::Vector3d>()-t);points.emplace_back(-p.y(),-p.z(),p.x());}
  const auto& K=camera_feature.camera_matrix;const cv::Matx33d km{K[0][0],K[0][1],K[0][2],K[1][0],K[1][1],K[1][2],K[2][0],K[2][1],K[2][2]};
  std::vector<cv::Point2d> out;cv::projectPoints(points,cv::Vec3d{},cv::Vec3d{},km,camera_feature.distort_coeff,out);return {out[0].x,out[0].y,out[1].x,out[1].y};
 }
'''
post=r'''
};
int main(){
 Harness h;h.context.posteriors_state<<3.5,.25,-.3,.2,-.1,.05,0.,6.,.22,.33,.05;
 h.camera_feature.camera_matrix={{{1722.231837421459,0.,701.3056440882832},{0.,1724.876404292754,564.5821718351237},{0.,0.,1.}}};
 h.camera_feature.translation=Translation{Eigen::Vector3d{.24,.01,.06}};
 h.camera_feature.orientation=Orientation{Eigen::Quaterniond{Eigen::AngleAxisd{.2,Eigen::Vector3d::UnitZ()}*Eigen::AngleAxisd{-.1,Eigen::Vector3d::UnitY()}*Eigen::AngleAxisd{.05,Eigen::Vector3d::UnitX()}}};
 double maximum=0;int matrices=0,coefficients=0;
 for(auto distortion:{std::array<double,5>{},std::array<double,5>{-.064232403853946,-.087667493884102,0.,0.,.792381808294582},std::array<double,5>{-.1,.02,.003,-.004,.01}}){
  h.camera_feature.distort_coeff=distortion;
  for(int genre:{1,4}){h.genre=static_cast<ArmorGenre>(genre);
   for(double theta:{-3.141592653589793-1e-7,-3.141592653589793+1e-7,-.5,0.,2.,3.141592653589793+1e-7}){
    h.context.posteriors_state[6]=theta;h.refresh();
    for(int id=0;id<8;++id){const auto actual=h.make_observation_jacobian(id);Eigen::Matrix<double,4,11> finite;
     for(int c=0;c<11;++c){auto plus=h.context.posteriors_state,minus=plus;constexpr double eps=1e-6;plus[c]+=eps;minus[c]-=eps;finite.col(c)=(h.forward(plus,id)-h.forward(minus,id))/(2*eps);}
     const auto err=(actual-finite).cwiseAbs().maxCoeff();maximum=std::max(maximum,err);if(!std::isfinite(err)||err>=1e-3)throw std::runtime_error("full observation Jacobian mismatch");++matrices;coefficients+=44;
    }
   }
  }
 }
 std::cout<<std::setprecision(17)<<"PASS full_H_matrices="<<matrices<<" coefficients="<<coefficients<<" max_abs_pixel_derivative_error="<<maximum<<"\n";
}
'''
(R/'jacobian_micro.cpp').write_text(preamble+fn+post)
m=json.loads((W/'autoaim-causal-state-diagnostics-v1/BUILD_MANIFEST.json').read_text());cmd=m['builds'][0]['compile'].copy();cmd[cmd.index('-c')+1]=str(R/'jacobian_micro.cpp');cmd[cmd.index('-o')+1]=str(R/'jacobian_micro.o')
start=time.monotonic()
with(R/'JACOBIAN_BUILD.log').open('x')as f:subprocess.run(['nice','-n','10',*cmd],stdout=f,stderr=f,check=True)
build_s=time.monotonic()-start
geometry=head/'build/candidate/candidate__src__utility__math__robot.cpp.o';link=['/usr/bin/g++',str(R/'jacobian_micro.o'),str(geometry),'/usr/lib/x86_64-linux-gnu/libopencv_core.so.4.10.0','/usr/lib/x86_64-linux-gnu/libopencv_calib3d.so.4.10.0','-o',str(R/'jacobian_micro')]
with(R/'JACOBIAN_LINK.log').open('x')as f:subprocess.run(link,stdout=f,stderr=f,check=True)
with(R/'JACOBIAN_RESULT.log').open('x')as f:subprocess.run([str(R/'jacobian_micro')],stdout=f,stderr=f,check=True,timeout=10)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
(R/'JACOBIAN_MANIFEST.json').write_text(json.dumps({'scope':'Exact extracted current H method in tiny numeric harness; original geometry object reused; no full model compile','extracted_function_sha256':hashlib.sha256(fn.encode()).hexdigest(),'compile':cmd,'compile_elapsed_s':build_s,'link':link,'files':{str(p):sha(p)for p in[s,R/'jacobian_micro.cpp',geometry,R/'jacobian_micro',R/'jacobian_micro.o',Path(__file__)]}},indent=2)+'\n')
print((R/'JACOBIAN_RESULT.log').read_text())
