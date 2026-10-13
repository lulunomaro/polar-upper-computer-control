#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"

// The oracle independently replays the documented projectile integrator from
// the configured physical muzzle. It does not call the production solver.
int main(int argc, char** argv) {
    const bool before = argc == 2 && std::string(argv[1]) == "--before";
    const auto now = Timestamp{1000s};
    double worst = 0.0;
    int case_count = 0;
    for (const auto muzzle : { Point3d{.38, 0., 0.}, Point3d{.27, .085, .04},
                               Point3d{.21, -.06, -.035} }) {
        for (const auto distance : {1.2, 2.5, 6.0}) {
            for (const auto height : {-.3, .0, .7}) {
                auto cfg = config();
                cfg.bullet_speed = 22.5;
                cfg.muzzle_offset_x = muzzle.x;
                cfg.muzzle_offset_y = muzzle.y;
                cfg.muzzle_offset_z = muzzle.z;
                Target model;
                model.center = Point3d{distance, 0., height};
                model.omega = 0.;
                auto target = make_trackable(now, model, DeviceId::HERO);
                FireController fire(cfg);
                std::cout << "case=" << muzzle.x << ',' << muzzle.y << ',' << muzzle.z
                          << ',' << distance << ',' << height << std::endl;
                const auto aim = aligned_probe(fire, *target, now);
                require(!aim.pre_aim && aim.shoot, "static front plate is selected and aligned");
                const auto path = samples(cfg.bullet_speed, aim.aim_yaw, aim.pitch, muzzle, 1.0);
                const auto hit = plane_oracle(path, aim.attack, Vector3d{-1., 0., 0.});
                const double error = std::hypot(hit.position.y - aim.attack.y,
                                                hit.position.z - aim.attack.z);
                worst = std::max(worst, error);
                ++case_count;
                if (!before) require(error < .0011, "normal tracking honors configured muzzle origin");
                if (distance == 2.5 && height == -.3)
                    std::cout << "counterexample muzzle=" << muzzle.x << ',' << muzzle.y << ',' << muzzle.z
                              << " command=" << aim.aim_yaw << ',' << aim.pitch
                              << " lateral=" << hit.position.y - aim.attack.y
                              << " vertical=" << hit.position.z - aim.attack.z
                              << " error=" << error << '\n';
            }
        }
    }
    if (before) require(worst > .08, "frozen baseline reproduces missing-extrinsic defect");
    std::cout << "muzzle_branch_cases=" << case_count << " worst_error_m=" << worst
              << " baseline=" << before << " checks=" << checks << '\n';
}
