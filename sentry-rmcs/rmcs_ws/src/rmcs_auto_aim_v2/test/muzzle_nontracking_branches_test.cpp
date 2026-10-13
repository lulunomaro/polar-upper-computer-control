#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
int main(int argc,char** argv) {
    const bool before=argc==2 && std::string(argv[1])=="--before";
    int count=0;double worst=0.;
    for(bool pre:{false,true}) for(double distance:{1.2,2.5,6.}) for(double height:{-.3,.4})
    for(Point3d muzzle:{Point3d{.38,0.,0.},Point3d{.27,.085,.04}}) {
        auto cfg=config();cfg.bullet_speed=22.5;cfg.attack_preaim=pre;
        cfg.muzzle_offset_x=muzzle.x;cfg.muzzle_offset_y=muzzle.y;cfg.muzzle_offset_z=muzzle.z;
        Target model;model.center=Point3d{distance,0.,height};model.phase=std::numbers::pi+.5;model.omega=0.;
        auto target=make_trackable(Timestamp{1000s},model,DeviceId::HERO);
        FireController fire(cfg);const auto aim=aligned_probe(fire,*target,Timestamp{1000s});
        require(aim.pre_aim,"outside window uses preaim or center hold");
        if(!pre)require(!aim.shoot,"center hold remains prohibited from shooting");
        const auto path=samples(cfg.bullet_speed,aim.aim_yaw,aim.pitch,muzzle,1.);
        const auto hit=plane_oracle(path,aim.attack,Vector3d{-1.,0.,0.});
        const auto error=std::hypot(hit.position.y-aim.attack.y,hit.position.z-aim.attack.z);
        worst=std::max(worst,error);++count;
        if(!before)require(error<.0011,"preaim and center hold honor physical muzzle");
    }
    if(before)require(worst>.08,"frozen nontracking branch extrinsic defect reproduced");
    std::cout<<"muzzle_nontracking_cases="<<count<<" worst_error_m="<<worst<<" baseline="<<before<<" checks="<<checks<<'\n';
}
