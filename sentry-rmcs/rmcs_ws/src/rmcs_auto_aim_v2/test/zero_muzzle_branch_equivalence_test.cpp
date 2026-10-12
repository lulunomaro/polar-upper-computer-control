#include "kernel/fire_control.hpp"
#include <iomanip>
#include <iostream>
#include <numbers>
using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
struct Fixture {
    Point3d c; double phase; double omega;
    auto get_direction() const -> Point3d { return c; }
    auto get_rotation_speed() const -> double { return omega; }
    void transition(double t) { c.x+=.11*t; c.y+=.09*t; c.z+=.03*t; phase+=omega*t; }
    auto get_aimpoints() const -> AimPoints {
        AimPoints a;
        for(int i=0;i<4;++i) {
            const auto angle=phase+i*std::numbers::pi/2.;
            a.emplace_back(c.x+(.28+i%2*.04)*std::cos(angle),c.y+(.28+i%2*.04)*std::sin(angle),c.z+i%2*.1);
        }
        return a;
    }
};
int main() {
    std::cout << std::hexfloat;
    for(bool pre:{false,true}) for(double d:{1.2,2.5,6.}) for(double h:{-.3,.4})
    for(double omega:{-3.,0.,3.,15.}) for(int phase=0;phase<16;++phase) {
        auto cfg=FireController::Config{};
        cfg.bullet_speed=22.5;cfg.shoot_delay=.04;cfg.rune_idle_duration=.2;cfg.rune_shoot_duration=.2;
        cfg.attack_preaim=pre;cfg.offset_yaw=.2;cfg.offset_pitch=-.1;
        Fixture f{Point3d{d,.12,h},phase*std::numbers::pi/8.,omega};
        auto t=make_trackable(Timestamp{1000s},f,DeviceId::HERO);
        FireController fire(cfg);fire.update({.timestamp=Timestamp{1000s}+20ms});
        auto out=fire.aim(*t);
        if(out) {
            fire.update({.timestamp=Timestamp{1000s}+20ms,.yaw=out->aim_yaw,.pitch=out->pitch});out=fire.aim(*t);
        }
        std::cout<<pre<<','<<d<<','<<h<<','<<omega<<','<<phase<<','<<bool(out);
        if(out)std::cout<<','<<out->aim_yaw<<','<<out->pitch<<','<<out->shoot<<','<<out->pre_aim
            <<','<<out->attack.x<<','<<out->attack.y<<','<<out->attack.z
            <<','<<out->center.x<<','<<out->center.y<<','<<out->center.z;
        std::cout<<'\n';
    }
}
