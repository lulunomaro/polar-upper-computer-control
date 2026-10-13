#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
#include <string_view>
#include <iomanip>
int main(int argc,char**argv) {
    require(argc==2,"pass --before or --fixed");
    const auto arg=std::string_view(argv[1]);require(arg=="--before"||arg=="--fixed","valid expected branch");
    const bool fixed=arg=="--fixed";
    auto c=config();c.bullet_speed=22.5;c.muzzle_offset_x=.38;c.shoot_delay=.0075;
    auto model=Target{.center=Point3d{2.7175,0.,-.3334},.radius=.31,.omega=4.*std::numbers::pi};
    const auto armor=Point3d{model.center.x-model.radius,0.,model.center.z};
    const auto n=Vector3d{-1.,0.,0.};
    const auto independent=[&](double pitch) {
        return plane_oracle(samples(c.bullet_speed,0.,pitch,Point3d{.38,0.,0.},.3),armor,n);
    };
    double lo=.05,hi=.2;
    require(independent(lo).position.z>armor.z&&independent(hi).position.z<armor.z,"independent low pitch bracket");
    for(int k=0;k<45;++k){const auto mid=(lo+hi)/2.;if(independent(mid).position.z>armor.z)lo=mid;else hi=mid;}
    const auto ideal_pitch=(lo+hi)/2.;const auto ideal=independent(ideal_pitch);
    model.phase=std::numbers::pi-model.omega*(c.shoot_delay+ideal.time);
    auto tracked=make_trackable(Timestamp{1000s},model,DeviceId::HERO);FireController fire(c);
    const auto aim=aligned_probe(fire,*tracked,Timestamp{1000s});
    const auto crossing=solve_center_intercept(*tracked,c.shoot_delay,input(c,model.center));
    require(bool(crossing),"before/after controller uses a converged modeled plane");
    require(aim.shoot==fixed,"same modeled high-spin low target reproduces old zero fire and new positive");
    near(aim.aim_yaw,0.,0.,"before and after keep identical center waiting yaw");
    if(fixed) {
        near(crossing->vertical_error,0.,1.0001e-5,"corrected controller reaches plate height");
        const auto path=samples(c.bullet_speed,aim.aim_yaw,aim.pitch,Point3d{.38,0.,0.},.3);
        bool valid=false;
        for(const auto& h:hit_oracle(model,c.shoot_delay,path))valid=valid||(std::abs(h.lateral)<=.07&&std::abs(h.vertical)<=.04);
        require(valid,"real fired command independently fits strict window");
        const auto legacy=TrajectorySolution{.input=input(c,model.center)}.solve();require(bool(legacy),"legacy measured-pose countercheck");
        fire.update({.timestamp=Timestamp{1000s},.yaw=legacy->yaw,.pitch=legacy->pitch});
        const auto old_pose=fire.aim(*tracked);require(bool(old_pose)&&!old_pose->shoot,"new command cannot fire using old center-height measured pitch");
    } else {
        require(crossing->vertical_error>.04,"old zero fire is specifically the unrelaxed vertical-plane gate");
    }
    std::cout<<std::setprecision(17)<<"Real Fire before/after regression: fixed="<<fixed<<" shoot="<<aim.shoot
        <<" yaw="<<aim.aim_yaw<<" pitch="<<aim.pitch<<" vertical="<<crossing->vertical_error
        <<" lateral="<<crossing->lateral_error<<" phase="<<model.phase<<" independently_solved_pitch="<<ideal_pitch<<'\n';
    std::cout<<"PASS: "<<checks<<" before/after regression assertions\n";
}
