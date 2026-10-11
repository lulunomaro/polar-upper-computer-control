#include "kernel/tracker.hpp"
#include "kernel/command_safety.hpp"
#include "module/tracker/model/outpost.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"

#include <eigen3/Eigen/Geometry>

#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <thread>

using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
static_assert(std::same_as<Clock, std::chrono::steady_clock>);
static std::string rune_dump_path;
extern "C" auto __real_fopen(const char*, const char*) -> FILE*;
extern "C" auto __wrap_fopen(const char* path, const char* mode) -> FILE* {
    if (std::string_view { path } == "/tmp/rune_sine_dump.csv") path = rune_dump_path.c_str();
    return __real_fopen(path, mode);
}
int checks = 0;
auto require(bool value, const char* message) -> void {
    ++checks;
    if (!value) throw std::runtime_error { message };
}
auto difference(const Point3d& a, const Point3d& b) -> double {
    return std::hypot(a.x-b.x, a.y-b.y, a.z-b.z);
}
int main(int argc, char** argv) {
    try {
        require(argc == 3, "usage: outpost_correction_contract_test config.yaml fixture_directory");
        const auto cfg = YAML::LoadFile(argv[1]);
        const auto K = cfg["camera_matrix"].as<std::array<double, 9>>();
        const auto D = cfg["distort_coeff"].as<std::array<double, 5>>();
        const auto tf = Transform { .translation = Translation { .24, 0., .06 }, .orientation = Orientation::kIdentity() };
        const auto mode = std::string { argv[2] } + "/outpost_mode";
        rune_dump_path = std::string { argv[2] } + "/outpost_test_rune.csv";
        { std::ofstream file { mode }; file << "multi_ekf\n"; require(bool(file), "isolated mode fixture written"); }
        const auto configure = [&](Tracker& tracker) {
            tracker.update_camera(K); tracker.update_camera(D); tracker.update_camera(tf);
            tracker.update_image_size(1440,1080); tracker.update_track_color(CampColor::BLUE);
            tracker.update_track_genre(DeviceIds { DeviceId::OUTPOST }); tracker.update_aim_intent(true);
        };
        auto armor = Armor2d { .genre=DeviceId::OUTPOST, .color=ArmorColor::BLUE,
            .shape=ArmorShape::SMALL, .confidence=.99,
            .tl={641.6871821f,858.2669566f}, .tr={760.9241061f,858.2669566f},
            .br={760.8812117f,907.5572070f}, .bl={641.7300765f,907.5572070f},
            .center={701.3056441f,882.9120818f} };
        util::RobustPnpSolution pnp;
        pnp.input.feature.from(K); pnp.input.feature.from(D);
        pnp.input.feature.orientation=tf.orientation; pnp.input.feature.translation=tf.translation;
        pnp.input.armor2d=armor; require(pnp.solve(), "actual training PnP succeeds");
        auto pose=pnp.result.armor3d; pose.id=0;
        auto shifted=armor;
        shifted.tl.x+=300; shifted.tr.x+=300; shifted.bl.x+=300; shifted.br.x+=300; shifted.center.x+=300;
        pnp.input.armor2d=shifted; require(pnp.solve(), "actual displaced plate PnP succeeds");
        auto bad_pose=pnp.result.armor3d; bad_pose.id=0;
        Tracker tracker { cfg["tracker"], mode }; configure(tracker);
        const auto feed = [&](Tracker& t, const Armor2d& a, const Armor3d& p, Timestamp stamp) {
            t.clean(); t.store(std::span<const Armor2d> { &a,1 });
            t.store(std::span<const Armor3d> { &p,1 }); return t.execute(stamp);
        };
        Trackable::Unique result;
        for(int i=0;i<150;++i) { result=feed(tracker,armor,pose,Clock::now()); std::this_thread::sleep_for(10ms); }
        require(result && result->get_aimpoints().size()==3, "actual PnP observations converge Outpost EKF");
        const auto good_stamp=result->get_timestamp();
        const auto old_center=result->get_direction();
        ObservationResultGate gate;
        Trackable::Unique cached;
        require(accept_observation_result(gate,cached,good_stamp,true,result,Clock::now()), "accept genuine initial observation");
        auto fc=FireController::Config { }; fc.bullet_speed=22.5; fc.shoot_delay=.02;
        fc.rune_idle_duration=fc.rune_shoot_duration=.2;
        FireController fire { fc };
        auto control=FireController::State { .timestamp=Clock::now() };
        auto output=safe_control_tick(fire,cached,control,gate.shoot_allowed());
        require(output.should_track, "real fire solver tracks converged outpost");
        control.yaw=output.aimed.aim_yaw; control.pitch=output.aimed.pitch;
        require(safe_control_tick(fire,cached,control,gate.shoot_allowed()).aimed.shoot,
            "old real observed target is initially aligned");
        const auto rejected_stamp=Clock::now();
        result=feed(tracker,shifted,bad_pose,rejected_stamp);
        require(result && result->get_aimpoints().size()==3, "one rejection preserves a valid converged prediction");
        require(accept_observation_result(gate,cached,rejected_stamp,tracker.observed_selected_target(),result,Clock::now()),
            "current rejection is a valid ordered result event");
        control.timestamp=Clock::now(); // Keep measured old angles fixed.
        output=safe_control_tick(fire,cached,control,gate.shoot_allowed());
        std::cout << "rejection observed=" << tracker.observed_selected_target()
                  << " state_move=" << difference(result->get_direction(),old_center)
                  << " state_stamp_advanced=" << (result->get_timestamp()==rejected_stamp)
                  << " shoot_at_old_angles=" << output.aimed.shoot << '\n';
        require(!tracker.observed_selected_target(), "position-gated Outpost correction is not a fresh observation");
        require(output.should_track && !output.aimed.shoot, "rejection inhibits firing while preserving cached gimbal coast");
        require(cached->get_timestamp()==good_stamp, "rejection never restamps the consumer's prior target");
        const auto recovery_stamp=Clock::now();
        result=feed(tracker,armor,pose,recovery_stamp);
        require(result && result->get_aimpoints().size()==3 && tracker.observed_selected_target(),
            "next valid correction restores full model immediately, without rebuilding");
        require(accept_observation_result(gate,cached,recovery_stamp,true,result,Clock::now()), "valid recovery accepted");
        control.timestamp=Clock::now();
        require(safe_control_tick(fire,cached,control,gate.shoot_allowed()).aimed.shoot,
            "valid recovered observation can restore shooting at actually aligned old direction");
        for(int i=0;i<17;++i) {
            std::this_thread::sleep_for(12ms);
            const auto stamp=Clock::now(); result=feed(tracker,shifted,bad_pose,stamp);
            require(!tracker.observed_selected_target(), "repeated rejected corrections cannot renew observation permission");
            require(accept_observation_result(gate,cached,stamp,false,result,stamp), "each rejection remains an explicit result");
            control.timestamp=stamp; output=safe_control_tick(fire,cached,control,gate.shoot_allowed());
            require(!output.aimed.shoot, "repeated rejection never shoots");
        }
        require(Clock::now()-recovery_stamp>100ms, "rejection run spans consumer expiry window");
        require(!cached && !output.should_track, "old consumer target expires after 100ms despite arriving rejected frames");
        result=feed(tracker,armor,pose,Clock::now());
        // Retained covariance may need additional good updates after a long gap;
        // fresh direct or full-model output is allowed once correction succeeds.
        require(result && tracker.observed_selected_target(), "real usable observation recovers after prolonged rejection");

#ifndef RMCS_LEGACY_OUTPOST_CORRECTION
        OutpostModel direct { pose };
        direct.predict(.01);
        require(direct.correct(pose), "Outpost bool accepts real in-gate correction");
        direct.predict(.01);
        require(!direct.correct(bad_pose), "Outpost bool rejects real out-of-gate correction");
        require(!direct.diverged(), "ordinary rejected observation leaves legal internal prediction");
        require(direct.correct(pose), "same retained model accepts a subsequent valid correction");
        auto invalid=pose; invalid.translation.x=kNaN;
        require(!direct.correct(invalid), "nonfinite observation is not accepted");

        OutpostModel wall_expiry { pose };
        require(wall_expiry.correct(pose), "wall-clock fixture starts with successful correction");
        for (int i=0;i<3;++i) {
            std::this_thread::sleep_for(180ms);
            wall_expiry.predict(.18);
            require(!wall_expiry.correct(bad_pose), "wall-clock rejected frame cannot renew internal correction lease");
        }
        require(wall_expiry.diverged(), "existing 500ms wall-clock last-correction safeguard remains effective");

        // Nonzero-rotation fixture compares two actual model implementations:
        // Tracker's retained model versus a standalone OutpostModel advanced with
        // exactly one 10ms step per rejected frame. Geometry is generated from the
        // real PnP seed; this section does not claim fresh rendered pixels.
        auto oc=OutpostModel::Config { };
        const auto out=cfg["tracker"]["outpost"];
        oc.process_noise_xy=out["process_noise_xy"].as<double>(); oc.process_noise_z=out["process_noise_z"].as<double>();
        oc.process_noise_speed=out["process_noise_speed"].as<double>(); oc.process_noise_angle=out["process_noise_angle"].as<double>();
        oc.observation_noise_xy=out["observation_noise_xy"].as<double>(); oc.observation_noise_z=out["observation_noise_z"].as<double>();
        oc.observation_noise_yaw=out["observation_noise_yaw"].as<double>(); oc.plate_switch_yaw_min=out["plate_switch_yaw_min"].as<double>();
        auto invalid_config=oc; invalid_config.observation_noise_xy=kNaN;
        OutpostModel invalid_posterior { pose }; invalid_posterior.configure(invalid_config);
        require(!invalid_posterior.correct(pose), "nonfinite posterior cannot be reported as accepted correction");
        require(invalid_posterior.diverged(), "nonfinite posterior is discarded by existing divergence contract");
        OutpostModel expected { pose }; expected.configure(oc);
        const auto center=expected.state().get_direction().make<Eigen::Vector3d>();
        const Eigen::Vector3d offset=pose.translation.make<Eigen::Vector3d>()-center;
        Tracker rotating { cfg["tracker"], mode }; configure(rotating);
        const auto base=Clock::now();
        auto rotating_pose=pose;
        for(int i=0;i<150;++i) {
            const auto q=Eigen::Quaterniond { Eigen::AngleAxisd { .01*i, Eigen::Vector3d::UnitZ() } };
            rotating_pose.translation=Translation { center+q*offset };
            rotating_pose.orientation=Orientation { q*pose.orientation.make<Eigen::Quaterniond>() };
            result=feed(rotating,armor,rotating_pose,base+i*10ms);
            if(i) { expected.predict(.01); require(expected.correct(rotating_pose), "generated rotation remains within actual position gate"); }
        }
        require(result && result->get_aimpoints().size()==3, "nonzero-rotation Outpost fixture converges");
        require(std::abs(result->get_rotation_speed())>.5, "fixture exercises nonzero rotation, not an inert dt comparison");
        auto rejected_pose=rotating_pose; rejected_pose.translation.y+=.5;
        const auto last_good=base+1490ms;
        for(int i=1;i<=8;++i) {
            expected.predict(.01); require(!expected.correct(rejected_pose), "mirror rejects displaced rotation observation");
            result=feed(rotating,armor,rejected_pose,last_good+i*10ms);
            require(result && !rotating.observed_selected_target(), "rejected rotation retains unobserved model");
            require(result->get_timestamp()==last_good+i*10ms, "state prediction stamp advances for every rejected frame");
            require(difference(result->get_aimpoints()[0],expected.state().get_aimpoints()[0])<1e-8,
                "state prediction advances each dt exactly once, not from old correction stamp");
        }
        // Exposure-time expiry is independent of the model's existing 500ms wall
        // clock safeguard. Explicit timestamps exercise the configured timeout.
        for(int ms=90;ms<=1400;ms+=10) {
            result=feed(rotating,armor,rejected_pose,last_good+std::chrono::milliseconds { ms });
            require(!rotating.observed_selected_target(), "rejected model cannot gain a direct-fallback bypass while unconverged");
        }
        result=feed(rotating,armor,rejected_pose,last_good+1510ms);
        require(result && result->get_aimpoints().size()==1 && rotating.observed_selected_target(),
            "corrected-stamp timeout ends old model; current valid pose becomes an explicit fresh initialization/fallback");
#endif
        std::cout << "PASS: " << checks << " Outpost rejection/coast/recovery/prediction-clock/expiry checks\n";
    } catch(const std::exception& e) { std::cerr << "FAIL: " << e.what() << '\n'; return 1; }
}
