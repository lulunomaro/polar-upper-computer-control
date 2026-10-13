#include "kernel/tracker.hpp"
#include "kernel/observation_events.hpp"
#include "module/tracker/model/robot.hpp"
#include "module/tracker/model/rune.hpp"
#include "module/tracker/model/virtual_rune.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock,std::chrono::steady_clock>);
static std::string rune_dump_path;
extern "C" auto __real_fopen(const char*,const char*) -> FILE*;
extern "C" auto __wrap_fopen(const char* path,const char* mode) -> FILE* {
    if(std::string_view { path }=="/tmp/rune_sine_dump.csv") path=rune_dump_path.c_str();
    return __real_fopen(path,mode);
}
int checks=0;
auto require(bool value,const char* text) -> void {
    ++checks; if(!value) throw std::runtime_error { text };
}
auto close(const Point3d& a,const Point3d& b) -> bool {
    return std::hypot(a.x-b.x,a.y-b.y,a.z-b.z)<1e-9;
}
int main(int argc,char** argv) {
    try {
        require(argc==3,"usage: model_observation_contract_test config.yaml fixture_directory");
        const auto cfg=YAML::LoadFile(argv[1]);
        const auto K=cfg["camera_matrix"].as<std::array<double,9>>();
        const auto D=cfg["distort_coeff"].as<std::array<double,5>>();
        const auto tf=Transform { .translation=Translation { .24,0.,.06 },.orientation=Orientation::kIdentity() };
        const auto base=Clock::now();
        rune_dump_path=std::string { argv[2] }+"/model_contract_rune.csv";
        const auto mode=std::string { argv[2] }+"/model_contract_mode";
        { std::ofstream file { mode }; file<<"multi_ekf\n"; require(bool(file),"isolated mode fixture written"); }
        auto armor=Armor2d { .genre=DeviceId::INFANTRY_3,.color=ArmorColor::BLUE,
            .shape=ArmorShape::SMALL,.confidence=.99,.tl={641.6871821f,858.2669566f},.tr={760.9241061f,858.2669566f},
            .br={760.8812117f,907.5572070f},.bl={641.7300765f,907.5572070f},.center={701.3056441f,882.9120818f} };
        auto bad=armor;bad.tl={900.f,100.f};bad.tr={1300.f,100.f};bad.bl={900.f,110.f};bad.br={1300.f,110.f};bad.center={1100.f,105.f};
        util::RobustPnpSolution pnp;pnp.input.feature.from(K);pnp.input.feature.from(D);
        pnp.input.feature.orientation=tf.orientation;pnp.input.feature.translation=tf.translation;
        pnp.input.armor2d=bad;require(!pnp.solve(),"Robot failed-init fixture actually fails PnP");
        RobotModel a { RobotModel::Config { } },b { RobotModel::Config { } };
        for(auto* model:{&a,&b}) {
            model->update_camera(K,D);model->update_transform(tf);
            require(!model->init({}),"Robot empty init returns false");
            require(!model->init(std::span<const Armor2d> { &bad,1 }),"Robot invalid-seed init returns false");
            require(model->init(std::span<const Armor2d> { &armor,1 }),"Robot valid-seed init returns true");
            for(int i=0;i<36;++i) { model->predict(.01);require(model->correct(std::span<const Armor2d> { &armor,1 },{}),"Robot valid updates accepted"); }
        }
        // Good armor updates plus a clearly rejected extra lightbar. Its residual
        // exceeds the existing 300px gate; both actual model outputs must agree.
        const auto stray=Lightbar2d { .color=ArmorColor::BLUE,.upper=Point2d { 1e6,1e6 },.lower=Point2d { 1e6,1e6+1 } };
        a.predict(.01);b.predict(.01);
        require(a.correct(std::span<const Armor2d> { &armor,1 },{}),"reference good Robot correction accepted");
        require(b.correct(std::span<const Armor2d> { &armor,1 },std::span<const Lightbar2d> { &stray,1 }),"partial Robot candidate rejection retains accepted measurements");
        require(close(a.state().get_direction(),b.state().get_direction()),"rejected extra lightbar has no effect on actual Robot state");
        require(std::abs(a.state().rotation_speed-b.state().rotation_speed)<1e-9,"partial rejection does not inject false rotation");
        require(!a.correct({},{}),"Robot all-empty correction fails without fake observation");

        auto moved=armor;
        moved.tl.x+=500; moved.tr.x+=500; moved.bl.x+=500; moved.br.x+=500; moved.center.x+=500;
        pnp.input.armor2d=moved; require(pnp.solve(),"Robot rejected-association rebuild has an actual valid current PnP seed");
        RobotModel fresh { RobotModel::Config { } };fresh.update_camera(K,D);fresh.update_transform(tf);
        require(fresh.init(std::span<const Armor2d> { &moved,1 }),"reference new Robot seed initializes");
        const auto prior_center=b.state().get_direction();
        require(b.correct(std::span<const Armor2d> { &moved,1 },{}),"all rejected Robot associations can succeed through current-seed rebuild");
        require(close(b.state().get_direction(),fresh.state().get_direction()) && !close(prior_center,b.state().get_direction()),
            "successful Robot rebuild uses the new measurement exactly rather than retaining the old model");

        Tracker robot_tracker { cfg["tracker"],mode };
        robot_tracker.update_camera(K);robot_tracker.update_camera(D);robot_tracker.update_camera(tf);
        robot_tracker.update_image_size(1440,1080);robot_tracker.update_track_color(CampColor::BLUE);
        robot_tracker.update_track_genre(DeviceIds { DeviceId::INFANTRY_3 });robot_tracker.update_aim_intent(true);
        pnp.input.armor2d=armor;require(pnp.solve(),"Robot lifecycle fixture has real current PnP");
        auto robot_pose=pnp.result.armor3d;robot_pose.id=0;
        const auto robot_feed=[&](Timestamp stamp) {
            robot_tracker.clean();robot_tracker.store(std::span<const Armor2d> { &armor,1 });
            robot_tracker.store(std::span<const Armor3d> { &robot_pose,1 });return robot_tracker.execute(stamp);
        };
        auto robot_result=robot_feed(base);
        require(robot_result && robot_tracker.observed_selected_target(),"Robot Tracker accepts initial current seed");
        robot_tracker.clean();robot_result=robot_tracker.execute(base+2s);
        require(!robot_result && !robot_tracker.observed_selected_target(),"Robot configured lifecycle expiry cannot fabricate an observation");
        robot_result=robot_feed(base+2010ms);
        require(robot_result && robot_result->get_aimpoints().size()==1 && robot_tracker.observed_selected_target(),
            "Robot current seed recovers after configured expiry with a fresh direct lifecycle");

        auto vc=VirtualRuneModel::Config { };vc.x=6.;vc.y=0.;vc.z=.5;
        VirtualRuneModel generator { vc };generator.update_camera(K);generator.update_camera(D);generator.update_transform(tf);
        ObservationOrder order;
        const auto generate=[&](Timestamp capture,Timestamp now) {
            if(!order.accept(capture,now)) return false;
            generator.update(capture);return true;
        };
        require(generate(base,base),"explicit debug generator receives valid ordered exposure");
        require(generator.icons().size()==1 && generator.bullseyes().size()==1,"small VirtualRune produces one current synthetic inactive blade");
        const auto original_blade=generator.bullseyes()[0].center;
        require(!generate(base,base+1ms) && !generate(base-1ms,base+1ms) && !generate(base+2ms,base+1ms),
            "same production order seam protects VirtualRune from duplicate/reversed/future input");
        require(generator.bullseyes()[0].center.x==original_blade.x && generator.bullseyes()[0].center.y==original_blade.y,
            "rejected timestamps leave actual synthetic state unchanged");
        require(generate(base+10ms,base+10ms),"generator resumes after rejected future without watermark poisoning");
        vc.large=true;VirtualRuneModel large { vc };large.update_camera(K);large.update_camera(D);large.update_transform(tf);large.update(base);
        require(large.bullseyes().size()==2,"large VirtualRune explicitly produces two synthetic inactive blades");
        auto hidden_cfg=vc;hidden_cfg.x=-6.;VirtualRuneModel hidden { hidden_cfg };
        hidden.update_camera(K);hidden.update_camera(D);hidden.update_transform(tf);hidden.update(base);
        require(hidden.icons().empty() && hidden.bullseyes().empty(),"debug generator behind camera yields no usable observation");

        const auto setup_rune=[&](RuneModel& model) { model.update_camera(K,D);model.update_transform(tf); };
        RuneModel rune { RuneModel::Config { } };setup_rune(rune);
        require(!rune.init({},generator.bullseyes(),base),"Rune init without icon rejected");
        require(!rune.init(generator.icons(),{},base),"Rune init without inactive blade rejected");
        auto excess=std::vector<RuneBullseye>(3,generator.bullseyes()[0]);
        require(!rune.init(generator.icons(),excess,base),"Rune init rejects unsupported three inactive seeds");
        require(rune.init(generator.icons(),generator.bullseyes(),base),"Rune init accepts current geometric seed");
        require(rune.state().start_timestamp==base,"Rune initialization records actual new lifecycle stamp");
        rune.predict(.01,base+10ms);
        require(!rune.correct({},{}),"Rune empty correction returns false");
        rune.predict(.01,base+20ms);
        require(!rune.correct(generator.icons(),{}),"Rune icon-only updates do not authorize a usable target observation");
        auto active=std::vector<RuneBullseye>(generator.bullseyes().begin(),generator.bullseyes().end());
        for(auto& item:active)item.active=true;
        rune.predict(.01,base+30ms);
        require(!rune.correct(generator.icons(),active),"Rune active-only updates cannot authorize inactive-target firing");
        require(!rune.addition().tracked.empty(),"active/icon case really updates associated features while returning no target observation");
        auto far_icons=std::vector<RuneIcon>(generator.icons().begin(),generator.icons().end());
        auto far_bulls=std::vector<RuneBullseye>(generator.bullseyes().begin(),generator.bullseyes().end());
        for(auto& item:far_icons){item.center.x+=1e6;item.center.y+=1e6;}
        for(auto& item:far_bulls){item.center.x+=1e6;item.center.y+=1e6;}
        rune.predict(.01,base+40ms);
        require(!rune.correct(far_icons,far_bulls),"Rune all Mahalanobis-gated observations rejected");
        require(rune.addition().tracked.empty(),"all-rejected Rune frame accepts no feature update");
        auto mixed=std::vector<RuneBullseye>(generator.bullseyes().begin(),generator.bullseyes().end());mixed.push_back(far_bulls[0]);
        rune.predict(.01,base+50ms);
        require(rune.correct(generator.icons(),mixed),"Rune mixed rejected/good frame returns true for a genuinely accepted inactive blade");
        require(rune.addition().tracked.size()<generator.icons().size()+mixed.size(),"Rune mixed frame actually rejects at least one candidate");
        require(!rune.diverged(),"Rune remains valid after partial rejection");
        require(rune.init(generator.icons(),generator.bullseyes(),base+60ms),"Rune successful rebuild uses current seed");
        require(rune.state().start_timestamp==base+60ms,"Rune rebuild records the current seed lifecycle stamp");
        // Tracker reconstructs a new RuneModel on expiry. Public in-place init
        // does not reset every exported fit diagnostic; do not assert that it does.

        Tracker tracker { cfg["tracker"],mode };tracker.update_camera(K);tracker.update_camera(D);tracker.update_camera(tf);
        tracker.update_track_genre(DeviceIds { DeviceId::RUNE });tracker.update_aim_intent(true);
        const auto feed_rune=[&](Timestamp stamp,std::span<const RuneIcon> icons,std::span<const RuneBullseye> bulls) {
            tracker.clean();tracker.store(icons);tracker.store(bulls);return tracker.execute(stamp);
        };
        auto result=feed_rune(base,generator.icons(),generator.bullseyes());
        require(result && tracker.observed_selected_target(),"Tracker marks explicit synthetic debug seed as observed, not necessarily physical detection");
        result=feed_rune(base+20ms,generator.icons(),active);
        require(result && !tracker.observed_selected_target() && result->get_timestamp()==base+20ms,
            "Rune active-only frame advances state time but not usable-observation status");
        result=feed_rune(base+30ms,generator.icons(),mixed);
        require(result && tracker.observed_selected_target(),"Tracker partial Rune acceptance restores current observation");
        const auto last_good=base+30ms;
        for(int ms=100;ms<=1400;ms+=100) {
            result=feed_rune(last_good+std::chrono::milliseconds { ms },generator.icons(),{});
            require(!tracker.observed_selected_target(),"Rune repeated icon-only updates cannot refresh corrected time");
        }
        result=feed_rune(last_good+1510ms,generator.icons(),{});
        require(!result && !tracker.observed_selected_target(),"Rune corrected-time expiry discards old model despite arriving icon frames");
        result=feed_rune(last_good+1520ms,generator.icons(),generator.bullseyes());
        require(result && tracker.observed_selected_target(),"Rune valid seed recovers after corrected-time expiry");
        require(!rune.init({}, {},base+2s),"Rune failed explicit rebuild reports failure (caller must not publish it)");
        std::cout<<"PASS: "<<checks<<" Robot/Rune/VirtualRune contract-matrix checks\n";
    } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
