#include "kernel/fire_control.hpp"
#include "module/fire_control/center_intercept.hpp"
#include <iostream>
#include <iomanip>
#include <numbers>
using namespace rmcs;using namespace rmcs::kernel;using namespace std::chrono_literals;
struct Model {
    Point3d c;double phase;double omega;
    auto get_direction()const->Point3d{return c;}
    auto get_rotation_speed()const->double{return omega;}
    void transition(double t){c.x+=.1*t;c.y+=.2*t;c.z+=.03*t;phase+=omega*t;}
    auto get_aimpoints()const->AimPoints{
        AimPoints a;
        for(int i=0;i<4;++i){const auto p=phase+i*std::numbers::pi/2.;a.emplace_back(c.x+(.3+i%2*.03)*std::cos(p),c.y+(.3+i%2*.03)*std::sin(p),c.z+i%2*.2);}
        return a;
    }
};
void point(Point3d p){std::cout<<','<<p.x<<','<<p.y<<','<<p.z;}
int main(){
    std::cout<<std::hexfloat;int direct=0,preaim=0,hold=0;
    for(bool pre:{false,true})for(double d:{1.2,2.7,8.})for(double h:{-.6,.4})
    for(double omega:{-3.,0.,3.})for(int p=0;p<96;++p) {
        auto cfg=FireController::Config{};cfg.bullet_speed=18.;cfg.shoot_delay=.02;cfg.rune_idle_duration=.2;cfg.rune_shoot_duration=.2;
        cfg.attack_preaim=pre;cfg.offset_yaw=.6;cfg.offset_pitch=-.3;cfg.muzzle_offset_x=.38;cfg.muzzle_offset_y=.06;cfg.muzzle_offset_z=.03;
        const auto model=Model{Point3d{d,.2,h},p*std::numbers::pi/48.,omega};
        auto target=make_trackable(Timestamp{1000s},model,DeviceId::HERO);FireController fire(cfg);
        const auto now=Timestamp{1000s}+17ms;
        fire.update({.timestamp=now});auto command=fire.aim(*target);if(!command)return 1;
        fire.update({.timestamp=now,.yaw=command->aim_yaw,.pitch=command->pitch});command=fire.aim(*target);if(!command)return 2;
        if(command->pre_aim){if(pre)++preaim;else ++hold;}else ++direct;
        std::cout<<"branch,"<<pre<<','<<d<<','<<h<<','<<omega<<','<<p<<','<<command->aim_yaw<<','<<command->pitch<<','<<command->shoot<<','<<command->pre_aim;
        point(command->center);point(command->attack);point(command->target);point(command->target.ff_v);point(command->target.ff_a);std::cout<<'\n';
    }
    for(double d:{1.2,2.7,8.})for(double h:{-.6,.4})for(double omega:{-20.,20.})for(int p=0;p<64;++p)
    for(double yaw:{-.03,0.,.03})for(double pitch:{-.1,.05,.2}) {
        const auto model=Model{Point3d{d,.2,h},p*std::numbers::pi/32.,omega};
        auto target=make_trackable(Timestamp{1000s},model,DeviceId::HERO);
        const auto r=solve_measured_intercept(*target,.037,TrajectorySolution::Input{.v0=18.,.muzzle_offset=Point3d{.38,.06,.03}},yaw,pitch,.07,.04);
        std::cout<<"measured,"<<d<<','<<h<<','<<omega<<','<<p<<','<<yaw<<','<<pitch<<','<<bool(r);
        if(r){std::cout<<','<<r->fly_time<<','<<r->lateral_error<<','<<r->vertical_error<<','<<r->armor_index;point(r->crossing);point(r->armor);point(r->center);}
        std::cout<<'\n';
    }
    std::cerr<<"branch counts direct="<<direct<<" preaim="<<preaim<<" center_hold="<<hold<<'\n';
}
