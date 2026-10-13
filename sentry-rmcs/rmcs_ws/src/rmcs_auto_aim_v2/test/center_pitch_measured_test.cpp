#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
struct SweepCount { int cases=0,shots=0,misses=0,aligned_shots=0; };
auto check_ray(const Target& model,double increment,const FireController::Config& c,double yaw,double pitch)->bool {
    const auto path=samples(c.bullet_speed,yaw,pitch,Point3d{c.muzzle_offset_x,c.muzzle_offset_y,c.muzzle_offset_z},.7);
    for(const auto& h:hit_oracle(model,increment,path))
        if(std::abs(h.lateral)<=c.yaw_tolerance+2e-5&&std::abs(h.vertical)<=c.pitch_tolerance+2e-5)return true;
    return false;
}

int main() {
    SweepCount total;int high=0,low=0,rejected=0;double worst_height=0.;
    for(double distance:{1.2,2.7,8.})for(double omega:{-4.*std::numbers::pi,4.*std::numbers::pi})
    for(double radius:{.15,.31,.45})for(double height:{-.6,.4})for(double alternate:{-.2,.2})
    for(int phase=0;phase<24;++phase)for(auto muzzle:{Point3d{},Point3d{.38,.06,.03}})
    for(auto calibration:{Point2d{.6,-.3},Point2d{-.6,.3}})
    for(double yaw_fraction:{-.9,0.,.9})for(double pitch_fraction:{-.9,0.,.9}) {
        ++total.cases;
        auto c=config();c.shoot_delay=.02;c.muzzle_offset_x=muzzle.x;c.muzzle_offset_y=muzzle.y;c.muzzle_offset_z=muzzle.z;
        c.offset_yaw=calibration.x;c.offset_pitch=calibration.y;
        auto model=Target{.center=Point3d{distance,.2,height},.velocity=Vector3d{.1,.15,.03},
            .radius=radius,.phase=phase*std::numbers::pi/12.,.omega=omega,
            .alternate_height=alternate,.alternate_radius=.035};
        auto tracked=make_trackable(Timestamp{1000s},model,DeviceId::HERO);FireController fire(c);
        const auto now=Timestamp{1000s}+17ms;
        fire.update({.timestamp=now});const auto command=fire.aim(*tracked);require(bool(command),"vertical matrix retains finite tracking");
        const auto tolerance_distance=std::min(5.,std::hypot(command->center.x,command->center.y));
        const double measured_yaw=command->aim_yaw+yaw_fraction*std::atan2(.07,tolerance_distance);
        const double measured_pitch=command->pitch+pitch_fraction*std::atan2(.04,tolerance_distance);
        fire.update({.timestamp=now,.yaw=measured_yaw,.pitch=measured_pitch});const auto aim=fire.aim(*tracked);
        require(bool(aim),"vertical matrix measured probe retains tracking");
        near(aim->aim_yaw,command->aim_yaw,0.,"measured state never steers command yaw");
        near(aim->pitch,command->pitch,0.,"measured state never steers command pitch");
        const auto solved=solve_center_intercept(*tracked,.037,input(c,model.center),
            calibration.x*std::numbers::pi/180.,calibration.y*std::numbers::pi/180.);
        if(solved) {
            const auto center_launch=TrajectorySolution{.input=input(c,solved->center)}.solve();
            require(bool(center_launch),"accepted center yaw seed remains defined");
            near(solved->launch.yaw,center_launch->yaw+calibration.x*std::numbers::pi/180.,1e-12,
                "final yaw is unchanged center-wait yaw plus original calibration");
            worst_height=std::max(worst_height,std::abs(solved->vertical_error));
        }
        if(!aim->shoot){++rejected;continue;}
        ++total.shots;total.aligned_shots+=(yaw_fraction==0.&&pitch_fraction==0.);
        if(!check_ray(model,.037,c,measured_yaw,measured_pitch))++total.misses;
        const auto path=samples(c.bullet_speed,measured_yaw,measured_pitch,muzzle,.7);
        for(const auto& h:hit_oracle(model,.037,path)) {
            if(std::abs(h.lateral)>.07002||std::abs(h.vertical)>.04002)continue;
            if(h.index%2)++high;else ++low;
            break;
        }
    }
    std::cout<<"Alternating-height combined-error sweep: cases="<<total.cases<<" shots="<<total.shots
        <<" modeled_misses="<<total.misses<<" aligned_shots="<<total.aligned_shots<<" rejected="<<rejected
        <<" even_plate_hits="<<low<<" odd_plate_hits="<<high<<" max_calibrated_vertical="<<worst_height<<'\n';
    require(total.misses==0,"all measured rays retain the joint strict horizontal/vertical budget");
    require(total.shots>0&&total.aligned_shots>0&&high>0&&low>0&&rejected>0,"high/low and positive/negative controls covered");
    std::cout<<"PASS: "<<checks<<" alternating-height measured assertions\n";
}
