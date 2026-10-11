#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
#include <string_view>

struct SweepCount { int cases=0, shots=0, misses=0, aligned_shots=0; };
auto check_ray(const Target& model,double increment,const FireController::Config& c,double yaw,double pitch)->bool{
    const auto path=samples(c.bullet_speed,yaw,pitch,Point3d{c.muzzle_offset_x,c.muzzle_offset_y,c.muzzle_offset_z},0.7);
    for(const auto& hit:hit_oracle(model,increment,path))
        if(std::abs(hit.lateral)<=c.yaw_tolerance+2e-5&&std::abs(hit.vertical)<=c.pitch_tolerance+2e-5)return true;
    return false;
}
auto original_counterexample(bool expect_fixed)->void {
    auto c=config();c.shoot_delay=.02;
    auto target=Target{.center=Point3d{2.,0.,0.},.phase=15.*std::numbers::pi/96.,.omega=-20.};
    auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);
    FireController fire(c);fire.update({.timestamp=Timestamp{1000s}});
    const auto command=fire.aim(*tracked);require(bool(command),"counterexample command solves");
    const double actual_yaw=command->aim_yaw-.9*std::atan2(c.yaw_tolerance,2.);
    fire.update({.timestamp=Timestamp{1000s},.yaw=actual_yaw,.pitch=command->pitch});
    const auto out=fire.aim(*tracked);require(bool(out),"counterexample tracks");
    const bool actual_hit=check_ray(target,c.shoot_delay,c,actual_yaw,command->pitch);
    const auto proposed=solve_center_intercept(*tracked,c.shoot_delay,input(c,target.center));
    require(bool(proposed),"counterexample command intersection");
    std::cout<<"Original counterexample: command_lateral="<<proposed->lateral_error<<" actual_yaw="<<actual_yaw
        <<" actual_ray_hit="<<actual_hit<<" shoot="<<out->shoot<<'\n';
    require(!actual_hit,"counterexample measured ray physically outside configured armor window");
    require(out->shoot==!expect_fixed,"counterexample is rejected only after measured-ray gate");
}
auto reviewer_sweep(bool expect_fixed)->SweepCount {
    SweepCount count;
    for(double d:{2.,4.})for(double omega:{-20.,20.})for(int phase=0;phase<192;++phase)for(double frac:{-.9,0.,.9}){
        ++count.cases;
        auto c=config();c.shoot_delay=.02;
        auto target=Target{.center=Point3d{d,0.,0.},.phase=phase*std::numbers::pi/96.,.omega=omega};
        auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);FireController fire(c);
        fire.update({.timestamp=Timestamp{1000s}});const auto command=fire.aim(*tracked);require(bool(command),"review sweep command solves");
        const double actual_yaw=command->aim_yaw+frac*std::atan2(c.yaw_tolerance,d);
        fire.update({.timestamp=Timestamp{1000s},.yaw=actual_yaw,.pitch=command->pitch});const auto out=fire.aim(*tracked);
        require(bool(out),"review sweep retains tracking");
        if(!out->shoot)continue;
        ++count.shots;count.aligned_shots+=frac==0.;
        if(!check_ray(target,c.shoot_delay,c,actual_yaw,command->pitch))++count.misses;
    }
    std::cout<<"Reviewer sweep: cases="<<count.cases<<" shots="<<count.shots<<" modeled_misses="<<count.misses<<" aligned_shots="<<count.aligned_shots<<'\n';
    require(expect_fixed?count.misses==0:count.misses>0,"review sweep exposes before bug and eliminates after false positives");
    require(count.aligned_shots>0,"perfectly aligned positive cases still fire");
    return count;
}
#ifdef MEASURED_GATE_FIXED
void extended_sweep() {
    SweepCount total;
    for(double distance:{2.,4.,8.})for(double omega:{-20.,20.})for(int phase=0;phase<64;++phase)
    for(auto muzzle:{Point3d{},Point3d{.38,0.,0.},Point3d{.38,.06,.03}})
    for(auto calibration:{Point2d{0.,0.},Point2d{.6,-.3},Point2d{-.6,.3}})
    for(double yaw_fraction:{-.9,0.,.9})for(double pitch_fraction:{-.9,0.,.9}) {
        ++total.cases;
        auto c=config();c.shoot_delay=.02;c.muzzle_offset_x=muzzle.x;c.muzzle_offset_y=muzzle.y;c.muzzle_offset_z=muzzle.z;
        c.offset_yaw=calibration.x;c.offset_pitch=calibration.y;
        auto target=Target{.center=Point3d{distance,.2,0.},.velocity=Vector3d{.1,.15,0.},
            .phase=phase*std::numbers::pi/32.,.omega=omega,.alternate_height=.015,.alternate_radius=.035};
        auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);FireController fire(c);
        const auto now=Timestamp{1000s}+17ms;
        fire.update({.timestamp=now});const auto command=fire.aim(*tracked);require(bool(command),"extended command solves");
        const double tolerance_distance=std::min(5.,std::hypot(command->center.x,command->center.y));
        const double measured_yaw=command->aim_yaw+yaw_fraction*std::atan2(c.yaw_tolerance,tolerance_distance);
        const double measured_pitch=command->pitch+pitch_fraction*std::atan2(c.pitch_tolerance,tolerance_distance);
        fire.update({.timestamp=now,.yaw=measured_yaw,.pitch=measured_pitch});const auto out=fire.aim(*tracked);
        require(bool(out),"extended retains center tracking");
        near(out->aim_yaw,command->aim_yaw,1e-12,"measured pose must not change center command yaw");
        near(out->pitch,command->pitch,1e-12,"measured pose must not change center command pitch");
        if(!out->shoot)continue;
        ++total.shots;total.aligned_shots+=(yaw_fraction==0.&&pitch_fraction==0.);
        if(!check_ray(target,.037,c,measured_yaw,measured_pitch))++total.misses;
    }
    std::cout<<"Extended measured-ray sweep: cases="<<total.cases<<" shots="<<total.shots<<" modeled_misses="<<total.misses<<" aligned_shots="<<total.aligned_shots<<'\n';
    require(total.misses==0,"all fired measured rays fit one shared physical width/height budget");
    require(total.aligned_shots>0,"calibrated and offset fully aligned positives remain");
}
void measured_api_checks() {
    auto c=config();c.muzzle_offset_x=.38;
    struct CountedTarget : Trackable {
        Target model;
        int* jumps;
        explicit CountedTarget(int* counter):jumps(counter){}
        auto get_direction()const->Point3d override{return model.get_direction();}
        auto get_aimpoints()const->AimPoints override{return model.get_aimpoints();}
        auto get_rotation_speed()const->double override{return model.omega;}
        auto get_timestamp()const->Timestamp override{return Timestamp{1000s};}
        auto id()const->DeviceId override{return DeviceId::HERO;}
        auto clone()const->Unique override{return std::make_unique<CountedTarget>(*this);}
        void jump_into(double t)override{++*jumps;model.transition(t);}
    };
    int jumps=0;CountedTarget target(&jumps);
    const auto in=input(c,target.get_direction());
    const auto inf=std::numeric_limits<double>::infinity(),nan=std::numeric_limits<double>::quiet_NaN();
    for(double bad:{nan,inf,-inf}) {
        require(!solve_measured_intercept(target,0.,in,bad,0.,.07,.04),"nonfinite measured yaw fails closed");
        require(!solve_measured_intercept(target,0.,in,0.,bad,.07,.04),"nonfinite measured pitch fails closed");
        require(jumps==0,"nonfinite measured pose rejected before prediction");
    }
    for(double bad:{nan,inf,-inf,-1.,0.}) {
        require(!solve_measured_intercept(target,0.,in,0.,0.,bad,.04),"invalid measured lateral bound fails closed");
        require(!solve_measured_intercept(target,0.,in,0.,0.,.07,bad),"invalid measured vertical bound fails closed");
        require(jumps==0,"invalid measured bound rejected before prediction");
    }
}
#endif
int main(int argc,char**argv) {
    require(argc==2,"pass --expect-before or --expect-fixed");
    const auto mode=std::string_view(argv[1]);require(mode=="--expect-before"||mode=="--expect-fixed","valid expected mode");
    const bool fixed=mode=="--expect-fixed";
    original_counterexample(fixed);reviewer_sweep(fixed);
#ifdef MEASURED_GATE_FIXED
    measured_api_checks();extended_sweep();
#endif
    std::cout<<"PASS: "<<checks<<" measured-ray gate assertions; "<<(fixed?"fixed":"known unsafe counterexample")<<'\n';
}
