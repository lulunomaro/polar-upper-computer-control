#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
int main(int argc,char** argv) {
    const bool before=argc==2 && std::string(argv[1])=="--before";
    int solved=0;
    for(double yaw:{-2.,0.,1.1}) {
        const Point3d point{.89*std::cos(yaw),.89*std::sin(yaw),0.};
        const Point3d muzzle{.38,0.,0.};
        TrajectorySolution trajectory{.input={.v0=22.5,.point=point,.muzzle_offset=muzzle}};
        const auto result=trajectory.solve();
        std::cout<<"convergence yaw="<<yaw<<" solved="<<bool(result);
        if(result) {
            ++solved;
            const auto hit=plane_oracle(samples(22.5,result->yaw,result->pitch,muzzle,.5),point,
                Vector3d{std::cos(yaw),std::sin(yaw),0.});
            const auto residual=std::sqrt(std::pow(hit.position.x-point.x,2)+
                std::pow(hit.position.y-point.y,2)+std::pow(hit.position.z-point.z,2));
            std::cout<<" residual="<<residual;
            require(residual<=1.0001e-5,"fallback converges to actual physical low-arc path");
            near(hit.time,result->fly_time,1e-10,"fallback flight time matches independent replay");
        }
        std::cout<<'\n';
    }
    require(before ? solved==0 : solved==3,"reachable close-range muzzle offset regression");
}
