// Regression at the production Tracker API. Geometric fixtures only; no detector or simulator truth.
#include "kernel/tracker.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <yaml-cpp/yaml.h>
using namespace rmcs;
using namespace rmcs::kernel;
#ifndef RMCS_TEST_SIMULATION_CLOCK
static_assert(std::is_same_v<Clock, std::chrono::steady_clock>);
#endif
static void check(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
int main(int argc, char** argv) {
 try {
  check(argc==2,"configuration path required");
  // Never touch the actual deployment's /tmp/autoaim/tracking_mode.
  const auto unique = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto temp = std::filesystem::temp_directory_path() / ("rmcs_tracker_test_" + std::to_string(unique));
  check(std::filesystem::create_directory(temp), "cannot create isolated test directory");
  struct Cleanup { std::filesystem::path path; ~Cleanup() { std::error_code ec; std::filesystem::remove_all(path, ec); } } cleanup{temp};
  const auto mode_file = temp / "tracking_mode";
  { std::ofstream out{mode_file}; out << "multi_ekf\n"; check(bool(out), "cannot write isolated runtime fixture"); }
  const auto config=YAML::LoadFile(argv[1]);
  const auto K=config["camera_matrix"].as<std::array<double,9>>();
  const auto D=config["distort_coeff"].as<std::array<double,5>>();
  Tracker tracker{config["tracker"], mode_file.string()};
  tracker.update_camera(K);tracker.update_camera(D);
  tracker.update_camera(Transform{.translation=Translation{.24,0.,.06},.orientation=Orientation::kIdentity()});
  tracker.update_image_size(1440,1080);tracker.update_track_color(CampColor::BLUE);
  tracker.update_track_genre(DeviceIds{DeviceId::INFANTRY_3});tracker.update_aim_intent(true);
  auto armor=Armor2d{.genre=DeviceId::INFANTRY_3,.color=ArmorColor::BLUE,.shape=ArmorShape::SMALL,.confidence=.99,
   .tl={641.6871821f,858.2669566f},.tr={760.9241061f,858.2669566f},
   .br={760.8812117f,907.5572070f},.bl={641.7300765f,907.5572070f},.center={701.3056441f,882.9120818f}};
  util::RobustPnpSolution pnp;
  pnp.input.feature.from(K);pnp.input.feature.from(D);
  pnp.input.feature.orientation=Orientation::kIdentity();pnp.input.feature.translation=Translation{.24,0.,.06};
  pnp.input.armor2d=armor;check(pnp.solve(),"fixture PnP failed");
  auto pose=pnp.result.armor3d;pose.id=0;
  [[maybe_unused]] const auto base = std::chrono::steady_clock::now();
  auto feed=[&](double t,bool observe=true){
#ifdef RMCS_TEST_SIMULATION_CLOCK
   Clock::set(t);
#else
   // Real production-clock build: use the same observation schedule in wall time.
   std::this_thread::sleep_until(base + std::chrono::duration_cast<Clock::duration>(
       std::chrono::duration<double>{t - 1000.}));
#endif
   tracker.clean();
   if(observe){tracker.store(std::span<const Armor2d>{&armor,1});tracker.store(std::span<const Armor3d>{&pose,1});}
   return tracker.execute(Clock::now());
  };
  Trackable::Unique state;
  std::size_t full=0;
  for(int i=0;i<36;++i){state=feed(1000.+i/36.);if(state && state->get_aimpoints().size()==4)++full;}
  check(full>=10,"single complete armor observations never converge into whole-robot EKF");
  check(state && state->get_aimpoints().size()==4,"last single observation must keep whole-robot state");
  check(std::abs(state->get_rotation_speed())<1.,"stationary observations falsely imply fast rotation");
  state=feed(1001.,false);check(!state,"no-observation frame must not output an unchecked EKF prediction");
  state=feed(1001.+1./36.);check(state && state->get_aimpoints().size()==4,"short miss must preserve learned model");
  state=feed(1001.5);check(state && state->get_aimpoints().size()==1,"long gap must reinitialize before outputting full model");
  for(int i=1;i<36;++i)state=feed(1001.5+i/36.);
  check(state && state->get_aimpoints().size()==4,"reinitialized single-armor track must reconverge");
  std::cout<<"PASS: production Tracker single-armor convergence, stationary stability, missing-frame gate, short-gap continuity, long-gap reset/reacquisition; full outputs="<<full<<'\n';
 } catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
