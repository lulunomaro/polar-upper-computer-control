#include "kernel/command_safety.hpp"
#include "module/fire_control/center_intercept.hpp"
#include "utility/rclcpp/parameters.hpp"
#include "utility/rclcpp/node.hpp"

#include <cstdlib>
#include <iostream>
#include <numbers>
#include <string>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock, std::chrono::steady_clock>);
static_assert(std::same_as<decltype(std::declval<const util::RclcppNode&>().params()), const util::IParams&>);

namespace {
int checks = 0;
void require(bool condition, const std::string& why) {
    ++checks;
    if (!condition) { std::cerr << "FAIL: " << why << '\n'; std::exit(1); }
}
void near(double a, double b, double tolerance, const std::string& why) {
    require(std::isfinite(a) && std::isfinite(b) && std::abs(a-b) <= tolerance,
        why + ": " + std::to_string(a) + " vs " + std::to_string(b));
}
struct Target {
    Point3d center { 2.0, 0.0, 0.0 };
    Vector3d velocity { 0.0, 0.0, 0.0 };
    double radius = 0.31;
    double phase = std::numbers::pi;
    double omega = 20.0;
    double alternate_height = 0.0;
    double alternate_radius = 0.0;
    auto get_direction() const -> Point3d { return center; }
    auto get_rotation_speed() const -> double { return omega; }
    void transition(double t) {
        phase += omega*t;
        center.x += velocity.x*t; center.y += velocity.y*t; center.z += velocity.z*t;
    }
    auto get_aimpoints() const -> AimPoints {
        AimPoints result;
        for (int i=0;i<4;++i) {
            double a=phase+i*std::numbers::pi/2.0;
            double r=radius+(i%2)*alternate_radius;
            result.emplace_back(center.x+r*std::cos(a),center.y+r*std::sin(a),
                center.z+(i%2)*alternate_height);
        }
        return result;
    }
};
auto config() -> FireController::Config {
    auto c=FireController::Config{};
    c.bullet_speed=18.0; c.shoot_delay=0.0;
    c.rune_idle_duration=0.2; c.rune_shoot_duration=0.2;
    return c;
}
auto input(const FireController::Config& c, Point3d p) -> TrajectorySolution::Input {
    return {.v0=c.bullet_speed, .point=p,
        .muzzle_offset=Point3d{c.muzzle_offset_x,c.muzzle_offset_y,c.muzzle_offset_z}};
}
// Independent forward replay of the documented 5 ms semi-implicit projectile
// model. It never calls TrajectorySolution::intersect_vertical_plane().
struct Sample { double time; Point3d position; };
auto samples(double v0, double yaw, double pitch, Point3d m, double limit) -> std::vector<Sample> {
    // Independent extrinsic rotation, written out in the test.
    const double cy=std::cos(yaw), sy=std::sin(yaw), cp=std::cos(pitch), sp=std::sin(pitch);
    Point3d p{cy*cp*m.x-sy*m.y+cy*sp*m.z,sy*cp*m.x+cy*m.y+sy*sp*m.z,-sp*m.x+cp*m.z};
    double vx=v0*cp*cy, vy=v0*cp*sy, vz=-v0*sp;
    std::vector<Sample> out{{0.0,p}};
    for (double t=0.005;t<=limit+0.005;t+=0.005) {
        const double speed=std::sqrt(vx*vx+vy*vy+vz*vz);
        vx-=0.003*speed*vx*0.005;
        vy-=0.003*speed*vy*0.005;
        vz-=(9.81+0.003*speed*vz)*0.005;
        p.x+=vx*0.005; p.y+=vy*0.005; p.z+=vz*0.005;
        out.push_back({t,p});
    }
    return out;
}
auto interpolate(const Sample& a,const Sample& b,double t)->Point3d {
    const auto f=(t-a.time)/(b.time-a.time);
    return Point3d{std::lerp(a.position.x,b.position.x,f),std::lerp(a.position.y,b.position.y,f),
        std::lerp(a.position.z,b.position.z,f)};
}
auto plane_oracle(const std::vector<Sample>& path,Point3d p,Vector3d n)->Sample {
    auto dot=[&](Point3d q){return (q.x-p.x)*n.x+(q.y-p.y)*n.y;};
    for (std::size_t i=1;i<path.size();++i) {
        const auto before=dot(path[i-1].position), after=dot(path[i].position);
        if (before*after<=0.0 && before!=after) {
            const double t=std::lerp(path[i-1].time,path[i].time,before/(before-after));
            return {t,interpolate(path[i-1],path[i],t)};
        }
    }
    require(false,"oracle plane crossing exists"); return {};
}
struct Hit { double lateral; double vertical; double t; int index; };
auto hit_oracle(Target original, double increment, const std::vector<Sample>& path) -> std::vector<Hit> {
    std::vector<Hit> hits;
    for (int plate=0;plate<4;++plate) {
        auto signed_distance=[&](double t,Point3d bullet){
            auto target=original; target.transition(increment+t);
            const auto a=target.get_aimpoints()[plate];
            const double theta=target.phase+plate*std::numbers::pi/2.0;
            return (bullet.x-a.x)*std::cos(theta)+(bullet.y-a.y)*std::sin(theta);
        };
        for (std::size_t i=1;i<path.size();++i) {
            double lo=path[i-1].time,hi=path[i].time;
            if (signed_distance(lo,path[i-1].position)<=0.0 || signed_distance(hi,path[i].position)>0.0) continue;
            for (int k=0;k<24;++k) {
                const auto mid=(lo+hi)/2;
                if(signed_distance(mid,interpolate(path[i-1],path[i],mid))>0.0)lo=mid;else hi=mid;
            }
            const double t=(lo+hi)/2;
            const auto bullet=interpolate(path[i-1],path[i],t);
            auto target=original; target.transition(increment+t);
            const auto a=target.get_aimpoints()[plate];
            const double theta=target.phase+plate*std::numbers::pi/2.0;
            const double nx=std::cos(theta), ny=std::sin(theta);
            if ((path[0].position.x-a.x)*nx+(path[0].position.y-a.y)*ny<=0.0)continue;
            hits.push_back({-(bullet.x-a.x)*ny+(bullet.y-a.y)*nx,bullet.z-a.z,t,plate});
        }
    }
    return hits;
}
auto aligned_probe(FireController& fire, const Trackable& t,Timestamp now)->FireController::Aimed {
    fire.update({.timestamp=now});
    auto aim=fire.aim(t);require(bool(aim),"controller retains tracking");
    fire.update({.timestamp=now,.yaw=aim->aim_yaw,.pitch=aim->pitch});
    auto result=fire.aim(t);require(bool(result),"aligned controller retains tracking");
    return *result;
}
struct Params : util::IParams {
    YAML::Node values;
    mutable std::vector<std::string> double_queries;
    explicit Params(YAML::Node data) : values(std::move(data)) { }
    auto contains(const std::string& n) const -> bool override { return values[n].IsDefined(); }
    auto get_string(const std::string& n) const -> std::string override { return values[n].as<std::string>(); }
    auto get_string_array(const std::string& n) const -> std::vector<std::string> override { return values[n].as<std::vector<std::string>>(); }
    auto get_int64(const std::string& n) const -> std::int64_t override { return values[n].as<std::int64_t>(); }
    auto get_int64_array(const std::string& n) const -> std::vector<std::int64_t> override { return values[n].as<std::vector<std::int64_t>>(); }
    auto get_bool(const std::string& n) const -> bool override { return values[n].as<bool>(); }
    auto get_bool_array(const std::string& n) const -> std::vector<bool> override { return values[n].as<std::vector<bool>>(); }
    auto get_double(const std::string& n) const -> double override { double_queries.push_back(n); return values[n].as<double>(); }
    auto get_double_array(const std::string& n) const -> std::vector<double> override { return values[n].as<std::vector<double>>(); }
    auto get_uint8_array(const std::string& n) const -> std::vector<std::uint8_t> override { return values[n].as<std::vector<std::uint8_t>>(); }
};
void test_optional_config() {
    auto node=YAML::Load(R"(
        bullet_speed: 18.0
        shoot_delay: 0.04
        offset_yaw: 0.0
        offset_pitch: 0.0
        attack_window: 60.0
        degraded_angle_speed: 12.0
        window_redundancy: 0.8
        window_hysteresis: 0.2
        yaw_tolerance: 0.07
        pitch_tolerance: 0.04
        attack_preaim: false
        rune_idle_duration: 0.2
        rune_shoot_duration: 0.2
    )");
    auto c=config(); c.muzzle_offset_x=1.0;
    require(bool(c.serialize(node)),"legacy YAML omitting extrinsic still loads");
    near(c.muzzle_offset_x,0.0,0.0,"omitted extrinsic resets to default zero");
    node["muzzle_offset_x"]=0.38;
    require(bool(c.serialize(node)),"partial new extrinsic YAML loads");
    near(c.muzzle_offset_x,0.38,0.0,"explicit new extrinsic loads");
    near(c.muzzle_offset_y,0.0,0.0,"omitted lateral remains zero");
    node["muzzle_offset_x"]="bad";
    require(!c.serialize(node),"malformed optional value is rejected");
    node["muzzle_offset_x"]=std::numeric_limits<double>::quiet_NaN();
    require(!c.serialize(node),"nonfinite YAML extrinsic rejected during deserialization");
    node["muzzle_offset_x"]=0.38;
    YAML::Node flattened;
    for(const auto& v:node)flattened["fire_control."+v.first.as<std::string>()]=v.second;
    auto params=Params(flattened);
    const util::IParams& production_params=params;
    const auto production=util::serialize<FireController::Config>("fire_control",production_params);
    require(bool(production),"IParams production-prefixed optional config loads");
    near(production->muzzle_offset_x,0.38,0.0,"IParams explicit extrinsic");
    flattened.remove("fire_control.muzzle_offset_x");
    params.double_queries.clear();
    require(bool(util::serialize<FireController::Config>("fire_control",production_params)),"legacy exact-static-type IParams config loads");
    require(std::ranges::none_of(params.double_queries,[](const auto& n){return n.find("muzzle_offset")!=std::string::npos;}),
        "absent ROS optional key never invokes get_double");
    flattened["fire_control.muzzle_offset_x"]="wrong type";
    require(!util::serialize<FireController::Config>("fire_control",production_params),"IParams optional wrong type rejected");
    flattened["fire_control.muzzle_offset_x"]=std::numeric_limits<double>::quiet_NaN();
    require(!util::serialize<FireController::Config>("fire_control",production_params),"IParams optional NaN rejected");
    flattened.remove("fire_control.muzzle_offset_x");
    flattened["fire_control.bullet_speed"]="wrong type";
    require(!util::serialize<FireController::Config>("fire_control",production_params),"IParams required wrong type rejected");
    flattened.remove("fire_control.bullet_speed");
    require(!util::serialize<FireController::Config>("fire_control",production_params),"IParams required missing key rejected");
    struct ThrowingParams : Params {
        using Params::Params;
        auto contains(const std::string&) const -> bool override { throw std::runtime_error("adapter lookup failed"); }
    };
    YAML::Node thrown_node;
    for(const auto& v:node)thrown_node["fire_control."+v.first.as<std::string>()]=v.second;
    ThrowingParams throwing(thrown_node);
    const util::IParams& throwing_base=throwing;
    require(!util::serialize<FireController::Config>("fire_control",throwing_base),"adapter contains exception becomes config error");
    node["bullet_speed"]="wrong type";
    require(!c.serialize(node),"YAML required wrong type rejected");
    node.remove("bullet_speed");
    require(!c.serialize(node),"required old setting is still required");
    c=config(); c.muzzle_offset_y=std::numeric_limits<double>::quiet_NaN();
    bool threw=false;
    try { FireController fire(c); } catch(const std::runtime_error&) { threw=true; }
    require(threw,"nonfinite extrinsic rejected");
}
void test_nonfinite_inputs() {
    const auto nan=std::numeric_limits<double>::quiet_NaN();
    const auto inf=std::numeric_limits<double>::infinity();
    const auto now=Timestamp{1000s};
    struct GuardedTarget : Trackable {
        Point3d center;
        bool* jumped;
        GuardedTarget(Point3d p,bool* j):center(p),jumped(j){}
        auto get_direction() const -> Point3d override{return center;}
        auto get_aimpoints() const -> AimPoints override{return Target{}.get_aimpoints();}
        auto get_rotation_speed() const -> double override{return 20.0;}
        auto get_timestamp() const -> Timestamp override{return Timestamp{1000s};}
        auto id() const -> DeviceId override{return DeviceId::HERO;}
        auto clone() const -> Unique override{return std::make_unique<GuardedTarget>(*this);}
        void jump_into(double t) override { *jumped=true;require(std::isfinite(t),"prediction must never receive nonfinite seconds"); }
    };
    for(double value:{nan,inf,-inf}) for(int axis=0;axis<3;++axis) {
        Point3d center{2.0,0.0,0.0};if(axis==0)center.x=value;if(axis==1)center.y=value;if(axis==2)center.z=value;
        bool jumped=false;GuardedTarget target(center,&jumped);
        auto c=config();FireController fire(c);fire.update({.timestamp=now});
        require(!fire.aim(target),"controller rejects nonfinite initial center");
        require(!jumped,"invalid initial center rejected before prediction");
        require(!solve_center_intercept(target,0.0,input(c,center)),"interceptor rejects nonfinite initial center");
    }
    for(double value:{nan,inf,-inf,0.0,-1.0}) {
        bool jumped=false;GuardedTarget target(Point3d{2.0,0.0,0.0},&jumped);
        auto c=config();c.bullet_speed=value;FireController fire(c);fire.update({.timestamp=now});
        require(!fire.aim(target),"invalid muzzle speed fails closed");
        require(!jumped,"invalid speed rejected before prediction");
    }
    for(double value:{nan,inf,-inf}) {
        bool jumped=false;GuardedTarget target(Point3d{2.0,0.0,0.0},&jumped);
        auto c=config();c.shoot_delay=value;FireController fire(c);fire.update({.timestamp=now});
        require(!fire.aim(target),"invalid delay fails closed");require(!jumped,"invalid delay rejected before prediction");
    }
    bool jumped=false;GuardedTarget zero(Point3d{0.0,0.0,0.0},&jumped);
    auto c=config();FireController fire(c);fire.update({.timestamp=now});
    require(!fire.aim(zero)&&!jumped,"zero initial direction fails before prediction");
    for(double value:{nan,inf,-inf}) for(int axis=0;axis<3;++axis) {
        auto trajectory=TrajectorySolution{.input=input(c,Point3d{2.0,0.0,0.0})};
        auto launch=trajectory.solve();require(bool(launch),"valid setup for nonfinite plane tests");
        Point3d point{1.5,0.0,0.0};if(axis==0)point.x=value;if(axis==1)point.y=value;if(axis==2)point.z=value;
        require(!trajectory.intersect_vertical_plane(*launch,point,Vector3d{1.0,0.0,0.0}),"all nonfinite plane-point components rejected");
        Vector3d normal{1.0,0.0,0.0};if(axis==0)normal.x=value;if(axis==1)normal.y=value;if(axis==2)normal.z=value;
        require(!trajectory.intersect_vertical_plane(*launch,Point3d{1.5,0.0,0.0},normal),"all nonfinite normal components rejected");
    }
}
void test_trajectory() {
    auto stalled=TrajectorySolution{.input={.v0=0.05,.point=Point3d{0.1,0.0,0.0}}};
    require(!stalled.intersect_vertical_plane(TrajectorySolution::Output{},
        Point3d{0.1,0.0,0.0},Vector3d{1.0,0.0,0.0}),"unreached plane cannot fabricate a contact");
    for (auto p: {Point3d{1.2,0.0,0.0},Point3d{4.0,1.2,0.2},Point3d{8.0,-1.0,-0.3}}) {
        for(auto m:{Point3d{0.0,0.0,0.0},Point3d{0.38,0.0,0.0},Point3d{0.38,0.06,0.03}}) {
            auto t=TrajectorySolution{.input={.v0=18.0,.point=p,.muzzle_offset=m}};
            const auto launch=t.solve();require(bool(launch),"muzzle trajectory solves");
            const auto path=samples(18.0,launch->yaw,launch->pitch,m,launch->fly_time+0.02);
            const auto hit=plane_oracle(path,p,Vector3d{p.x,p.y,0.0});
            near(hit.position.x,p.x,2e-6,"point solve x");near(hit.position.y,p.y,2e-6,"point solve y");
            near(hit.position.z,p.z,0.0011,"point solve vertical residual");
            near(hit.time,launch->fly_time,2e-7,"muzzle point time");
            const auto armor=Point3d{p.x-0.31,p.y-0.04,p.z};
            const auto normal=Vector3d{0.95,0.31,0.0};
            const auto crossing=t.intersect_vertical_plane(*launch,armor,normal);
            require(bool(crossing),"oblique plane intersects");
            const auto truth=plane_oracle(path,armor,normal);
            near(crossing->fly_time,truth.time,1e-10,"oblique plane same-path time");
            near(crossing->point.z,truth.position.z,1e-10,"oblique plane same-path height");
        }
    }
}
void test_planned_front_crossing() {
    for (double d:{1.2,2.0,4.0,8.0}) for(double r:{0.15,0.31,0.45})
    for(double omega:{-35.0,-20.0,0.0,20.0,35.0}) for(double mx:{0.0,0.38}) {
        auto c=config();c.muzzle_offset_x=mx;
        auto target=Target{.center=Point3d{d,0.0,0.0},.radius=r,.omega=omega};
        auto trajectory=TrajectorySolution{.input=input(c,target.center)};
        const auto launch=trajectory.solve();require(bool(launch),"planned launch");
        const auto truth=plane_oracle(samples(c.bullet_speed,launch->yaw,launch->pitch,
            trajectory.input.muzzle_offset,launch->fly_time+0.02),Point3d{d-r,0.0,0.0},Vector3d{1.0,0.0,0.0});
        // At front contact the board is centered exactly on this same ray.
        const double increment=0.03+0.04;
        target.phase=std::numbers::pi-omega*(truth.time+increment);
        auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);
        const auto intercept=solve_center_intercept(*tracked,increment,input(c,target.center));
        require(bool(intercept),"planned front contact converges");
        near(intercept->fly_time,truth.time,2e-6,"planned front contact time");
        near(intercept->lateral_error,0.0,4e-5,"planned front lateral error");
        near(intercept->vertical_error,truth.position.z,5e-6,"center aim front-plane vertical");
        require(intercept->fly_time<launch->fly_time,"front contact is earlier on same path");
        if (omega!=0.0) {
            c.shoot_delay=0.04;
            FireController fire(c);
            const auto aim=aligned_probe(fire,*tracked,Timestamp{1000s}+30ms);
            require(!aim.pre_aim,"high spin uses center branch");
            near(aim.attack.x,d,1e-9,"center aiming retained");
            require(aim.shoot==(std::abs(truth.position.z)<=c.pitch_tolerance),"front contact gate, age and delay retained");
            fire.update({.timestamp=Timestamp{1000s}+30ms,.yaw=aim.aim_yaw+0.5,.pitch=aim.pitch});
            require(!fire.aim(*tracked)->shoot,"actual yaw gate retained");
            fire.update({.timestamp=Timestamp{1000s}+30ms,.yaw=aim.aim_yaw,.pitch=aim.pitch+0.5});
            require(!fire.aim(*tracked)->shoot,"actual pitch gate retained");
        }
    }
}
void test_sweep() {
    int fired=0,missed=0,false_positive=0;
    for(double d:{1.5,2.0,4.0}) for(double omega:{-35.0,-20.0,20.0,35.0})
    for(auto m:{Point3d{0.0,0.0,0.0},Point3d{0.38,0.0,0.0},Point3d{0.38,0.06,0.03}})
    for(int phase=0;phase<96;++phase) {
        auto c=config();c.muzzle_offset_x=m.x;c.muzzle_offset_y=m.y;c.muzzle_offset_z=m.z;
        c.shoot_delay=0.017;
        const double increment=0.017+0.023;
        auto target=Target{.center=Point3d{d,0.4,0.0},.velocity=Vector3d{0.2,0.4,0.0},
            .phase=phase*std::numbers::pi/48.0,.omega=omega,.alternate_height=0.015,.alternate_radius=0.035};
        auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);
        FireController fire(c);
        const auto aim=aligned_probe(fire,*tracked,Timestamp{1000s}+23ms);
        const auto path=samples(c.bullet_speed,aim.aim_yaw,aim.pitch,m,0.4);
        const auto hits=hit_oracle(target,increment,path);
        bool valid=false,deep_valid=false,near_boundary=false;
        for(const auto& h:hits) {
            valid=valid||(std::abs(h.lateral)<=c.yaw_tolerance+2e-5&&std::abs(h.vertical)<=c.pitch_tolerance+2e-5);
            deep_valid=deep_valid||(std::abs(h.lateral)<c.yaw_tolerance-0.002&&std::abs(h.vertical)<c.pitch_tolerance-0.002);
            near_boundary=near_boundary||std::abs(std::abs(h.lateral)-c.yaw_tolerance)<0.002;
        }
        if(aim.shoot) {++fired;if(!valid)++false_positive;}
        if(!aim.shoot&&deep_valid&&!near_boundary)++missed;
    }
    std::cout<<"Moving/alternating-plate phase sweep: 3456 cases, fired="<<fired
        <<", false-positive="<<false_positive<<", missed interior="<<missed<<'\n';
    require(false_positive==0,"no fired ray misses modeled moving armor");
    require(missed==0,"no well-inside valid crossing omitted");
}
void test_future_not_arrived() {
    auto c=config();c.muzzle_offset_x=0.38;
    auto target=Target{};
    auto trajectory=TrajectorySolution{.input=input(c,target.center)};
    const auto center=trajectory.solve();require(bool(center),"future center solution");
    // This board is front-facing at the center endpoint, but not when the SAME
    // bullet traverses the front armor plane. It must not be fired upon early.
    target.phase=std::numbers::pi-target.omega*center->fly_time;
    auto tracked=make_trackable(Timestamp{1000s},target,DeviceId::HERO);
    FireController fire(c);
    auto aim=aligned_probe(fire,*tracked,Timestamp{1000s});
    require(!aim.shoot,"future board not at the contact plane yet");

    // Rotate the indexing across the 0/3 wrap; identical geometry and outputs.
    auto first=Target{.phase=2.4};
    auto second=first;second.phase+=std::numbers::pi/2.0;
    auto a=make_trackable(Timestamp{1000s},first,DeviceId::HERO);
    auto b=make_trackable(Timestamp{1000s},second,DeviceId::HERO);
    auto ia=solve_center_intercept(*a,0.0,input(c,first.center));
    auto ib=solve_center_intercept(*b,0.0,input(c,second.center));
    require(bool(ia)&&bool(ib),"board index wrap solves");
    near(ia->fly_time,ib->fly_time,1e-8,"board index wrap contact time");
    near(ia->lateral_error,ib->lateral_error,1e-8,"board index wrap lateral");
}
}
int run_center_intercept_test_suite() {
    test_optional_config();test_nonfinite_inputs();test_trajectory();test_planned_front_crossing();test_sweep();test_future_not_arrived();
    std::cout<<"PASS: "<<checks<<" assertions; real FireController/TrajectorySolution, independent forward contact oracle.\n";
    return 0;
}
#ifndef CENTER_INTERCEPT_NO_MAIN
int main() { return run_center_intercept_test_suite(); }
#endif
