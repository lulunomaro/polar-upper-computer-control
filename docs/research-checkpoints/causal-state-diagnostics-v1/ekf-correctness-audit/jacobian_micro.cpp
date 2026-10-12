#include "utility/math/camera.hpp"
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
    auto make_observation_jacobian(int lightbar_id) const noexcept -> Eigen::Matrix<double, 4, 11> {
        constexpr auto kEpsilon = 1e-4;

        const auto& state = context.posteriors_state;
        if (state.hasNaN()) {
            return Eigen::Matrix<double, 4, 11>::Zero();
        }
        const auto theta = state[kStateA];

        const auto fx = camera_feature.camera_matrix[0][0];
        const auto fy = camera_feature.camera_matrix[1][1];

        const auto r_cam2odom =
            camera_feature.orientation.make<Eigen::Quaterniond>().conjugate().toRotationMatrix();

        auto jacobian = Eigen::Matrix<double, 4, 11> { };
        jacobian.setZero();

        const auto projection_jacobian =
            [this, fx, fy](const Eigen::Vector3d& point) -> std::optional<Eigen::Matrix<double, 2, 3>> {
            const auto jacobian_pixel_camera = util::projection_jacobian(
                util::ros2opencv_position(point), fx, fy, camera_feature.distort_coeff);
            if (!jacobian_pixel_camera) return std::nullopt;
            auto jacobian_camera_ros = Eigen::Matrix3d { };
            jacobian_camera_ros << 0, -1, 0, 0, 0, -1, 1, 0, 0;
            return *jacobian_pixel_camera * jacobian_camera_ros;
        };

        auto theta_jacobian = [&](int id, bool is_upper) {
            auto compute = [&](double angle) -> Eigen::Vector3d {
                auto solution                 = RobotSolution { };
                solution.input.center         = Translation { Eigen::Vector3d {
                    state[kStateX], state[kStateY], state[kStateZ] } };
                solution.input.toward         = Orientation { Eigen::Quaterniond {
                    Eigen::AngleAxisd { angle, Eigen::Vector3d::UnitZ() } } };
                solution.input.radius_forward = state[kStateRF];
                solution.input.radius_lateral = state[kStateRL];
                solution.input.height_lateral = state[kStateHL];
                solution.input.genre          = genre;
                const auto lightbars          = solution.solve_lightbars();
                const auto& point = is_upper ? lightbars[id].upper : lightbars[id].lower;
                return Eigen::Vector3d { point.x, point.y, point.z };
            };
            const auto position_plus  = compute(theta + kEpsilon);
            const auto position_minus = compute(theta - kEpsilon);
            if (position_plus.hasNaN()) return Eigen::Vector3d { };
            return ((position_plus - position_minus) / (2.0 * kEpsilon)).eval();
        };

        for (int endpoint = 0; endpoint < 2; ++endpoint) {
            const auto row      = endpoint * 2;
            const auto is_upper = (endpoint == 0);
            const auto& point_ros =
                is_upper ? observable.upper3d[lightbar_id] : observable.lower3d[lightbar_id];

            const auto jacobian_projection_opt = projection_jacobian(point_ros);
            if (!jacobian_projection_opt) continue;

            auto jacobian_position = Eigen::Matrix<double, 3, 11>::Zero().eval();

            jacobian_position(0, kStateX)             = 1.0;
            jacobian_position(1, kStateY)             = 1.0;
            jacobian_position(2, kStateZ)             = 1.0;
            jacobian_position.block<3, 1>(0, kStateA) = theta_jacobian(lightbar_id, is_upper);

            const auto armor_id = int { lightbar_id / 2 };
            const auto direction_forward =
                Eigen::Vector3d { +std::cos(theta), +std::sin(theta), 0.0 };
            const auto direction_right =
                Eigen::Vector3d { -std::sin(theta), +std::cos(theta), 0.0 };

            auto jacobian_forward = jacobian_position.block<3, 1>(0, kStateRF);
            auto jacobian_lateral = jacobian_position.block<3, 1>(0, kStateRL);

            if (armor_id == 0) jacobian_forward = direction_forward;
            if (armor_id == 2) jacobian_forward = -direction_forward;

            if (armor_id == 1) jacobian_lateral = direction_right;
            if (armor_id == 3) jacobian_lateral = -direction_right;

            if (armor_id == 1 || armor_id == 3) jacobian_position(2, kStateHL) = 1.0;

            jacobian.block<2, 11>(row, 0).noalias() =
                *jacobian_projection_opt * r_cam2odom * jacobian_position;
        }

        return jacobian;
    }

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
