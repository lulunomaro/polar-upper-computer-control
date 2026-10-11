#include "kernel/fire_control.hpp"
#ifdef CANDIDATE
#include "module/fire_control/center_intercept.hpp"
#endif
#include <algorithm>
#include <chrono>
#include <ctime>
#include <sstream>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <numeric>
#include <random>
#include <string>
#include <vector>
using namespace rmcs;
using namespace rmcs::kernel;
using namespace std::chrono_literals;
using Timer=std::chrono::steady_clock;
static_assert(std::same_as<Clock, Timer>);
struct Target {
    double d=2.5, phase=0.0, omega=20.0;
    std::vector<double>* prediction_log=nullptr;
    auto get_direction() const->Point3d{return Point3d{d,0.15,0.0};}
    auto get_rotation_speed()const->double{return omega;}
    void transition(double t){phase+=omega*t;if(prediction_log)prediction_log->push_back(t);}
    auto get_aimpoints()const->AimPoints{
        AimPoints out;
        for(int i=0;i<4;++i){const double a=phase+i*std::numbers::pi/2.;out.emplace_back(d+.31*std::cos(a),.15+.31*std::sin(a),0.0);}
        return out;
    }
};
struct Case {Target model;Trackable::Unique tracked;double measured_yaw=0.;double measured_pitch=0.;};
unsigned long long benchmark_measured_attempts=0,benchmark_measured_successes=0;
struct Record {std::size_t id;double us;double thread_us;};
auto thread_cpu_ns()->std::int64_t {
    timespec ts{};
    if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts)!=0)throw std::runtime_error("thread CPU clock unavailable");
    return std::int64_t(ts.tv_sec)*1000000000LL+ts.tv_nsec;
}
void stats(std::string label,std::vector<double> values) {
    std::sort(values.begin(),values.end());
    const double mean=std::accumulate(values.begin(),values.end(),0.0)/values.size();
    auto percentile=[&](double p){return values[static_cast<std::size_t>(std::ceil(p*values.size()))-1];};
    std::cout<<label<<" n="<<values.size()<<" mean_us="<<mean<<" p50_us="<<percentile(.5)
      <<" p95_us="<<percentile(.95)<<" p99_us="<<percentile(.99)<<" max_us="<<values.back()<<'\n';
}
int main(int argc,char**argv){
    if(argc!=3&&argc!=4){std::cerr<<"usage: cpu_cost_benchmark muzzle_x samples.csv\n";return 2;}
    const double muzzle=std::stod(argv[1]);
    auto config=FireController::Config{};
    config.bullet_speed=18.;config.shoot_delay=.04;config.rune_idle_duration=.2;config.rune_shoot_duration=.2;
#ifdef CANDIDATE
    config.muzzle_offset_x=muzzle;
#else
    if(muzzle!=0.0)return 3;
#endif
    FireController fire(config);
    fire.update({.timestamp=Timestamp{1000s}+25ms,.yaw=0.,.pitch=0.});
    std::vector<Case> cases;
    for(double d:{1.2,2.5,5.,8.})for(double omega:{-500.,-150.,-35.,-20.,-13.,13.,20.,35.,150.,500.})for(int p=0;p<32;++p){
        auto target=Target{d,p*std::numbers::pi/16.,omega};
        cases.push_back({target,make_trackable(Timestamp{1000s},target,DeviceId::HERO)});
    }
    // Establish each algorithm's settled command outside the timed region.
    // This exercises firing-eligible measured-ray validation, not only the
    // cheap path where an obviously unaligned gimbal suppresses firing.
    for(auto& c:cases){
        fire.update({.timestamp=Timestamp{1000s}+25ms,.yaw=0.,.pitch=0.});
        const auto command=fire.aim(*c.tracked);
        if(!command){std::cerr<<"finite benchmark case failed to aim\n";return 4;}
        c.measured_yaw=command->aim_yaw;c.measured_pitch=command->pitch;
    }
    const bool write_poses=argc==4&&std::string_view(argv[3])=="--write-poses";
    const bool diagnostics_only=argc==4&&std::string_view(argv[3])=="--diagnostics-only";
    const bool shared_poses=argc==4&&!write_poses&&!diagnostics_only;
    if(write_poses){
        std::ofstream out(argv[2]);out<<"case_id,measured_yaw,measured_pitch\n"<<std::setprecision(17);
        for(std::size_t i=0;i<cases.size();++i)out<<i<<','<<cases[i].measured_yaw<<','<<cases[i].measured_pitch<<'\n';
        return 0;
    }
    if(shared_poses){
        std::ifstream in(argv[3]);std::string line;std::getline(in,line);std::size_t count=0;
        while(std::getline(in,line)){
            std::replace(line.begin(),line.end(),',',' ');std::istringstream row(line);
            std::size_t id;double yaw,pitch;
            if(!(row>>id>>yaw>>pitch)||id!=count||id>=cases.size()||!std::isfinite(yaw)||!std::isfinite(pitch))return 5;
            cases[id].measured_yaw=yaw;cases[id].measured_pitch=pitch;++count;
        }
        if(count!=cases.size())return 6;
    }
    std::vector<std::size_t> order(cases.size());std::iota(order.begin(),order.end(),0);
    std::mt19937 rng(20261011);std::shuffle(order.begin(),order.end(),rng);
    std::size_t solved=0,shots=0;double checksum=0.;
    if(!diagnostics_only) {
    // All constructors, inputs, shuffling and allocations of the result vector
    // are outside the timed region. Aim's own allocations remain included.
    std::vector<Record> records;records.reserve(cases.size()*8);
    for(int repeat=0;repeat<2;++repeat)for(auto i:order){fire.update({.timestamp=Timestamp{1000s}+25ms,.yaw=cases[i].measured_yaw,.pitch=cases[i].measured_pitch});auto result=fire.aim(*cases[i].tracked);if(result)checksum+=result->pitch;}
    benchmark_measured_attempts=benchmark_measured_successes=0;
    for(int repeat=0;repeat<8;++repeat)for(auto i:order){
        fire.update({.timestamp=Timestamp{1000s}+25ms,.yaw=cases[i].measured_yaw,.pitch=cases[i].measured_pitch});
        const auto cpu_start=thread_cpu_ns();
        const auto start=Timer::now();const auto result=fire.aim(*cases[i].tracked);const auto end=Timer::now();
        const auto cpu_end=thread_cpu_ns();
        records.push_back({i,std::chrono::duration<double,std::micro>(end-start).count(),double(cpu_end-cpu_start)/1000.});
        if(result){++solved;shots+=result->shoot;checksum+=result->pitch;}
    }
    std::ofstream csv(argv[2]);csv<<"case_id,distance_m,omega_rad_s,phase_rad,aim_us,thread_cpu_us\n"<<std::setprecision(17);
    std::vector<double> all,normal,stress,cpu;
    for(const auto& r:records){const auto& c=cases[r.id].model;csv<<r.id<<','<<c.d<<','<<c.omega<<','<<c.phase<<','<<r.us<<','<<r.thread_us<<'\n';
        cpu.push_back(r.thread_us);all.push_back(r.us);(std::abs(c.omega)<=35.0?normal:stress).push_back(r.us);}
    std::cout<<std::fixed<<std::setprecision(3);
    std::cout<<"cases="<<cases.size()<<" warmup_calls="<<2*cases.size()<<" timed_calls="<<records.size()
        <<" muzzle_x="<<muzzle<<" solved="<<solved<<" shots="<<shots<<" checksum="<<checksum<<'\n';
    std::cout<<"shared_measured_pose_table="<<shared_poses<<" measured_gate_calls="<<benchmark_measured_attempts
        <<" measured_gate_passes="<<benchmark_measured_successes<<'\n';
    stats("thread_cpu_all",cpu);
    stats("all",all);stats("normal_abs_omega_13_20_35",normal);stats("stress_abs_omega_150_500",stress);
    for(double d:{1.2,2.5,5.,8.}){std::vector<double> a;for(const auto& r:records)if(cases[r.id].model.d==d)a.push_back(r.us);stats("distance_"+std::to_string(d),a);}
    const auto worst=*std::max_element(records.begin(),records.end(),[](const auto&a,const auto&b){return a.us<b.us;});
    std::cout<<"worst_case_id="<<worst.id<<" d="<<cases[worst.id].model.d<<" omega="<<cases[worst.id].model.omega<<" phase="<<cases[worst.id].model.phase<<" worst_wall_thread_cpu_us="<<worst.thread_us<<'\n';
    }
#ifdef CANDIDATE
    std::size_t no_contact=0,bounded_failure=0;bool first=true;
    for(const auto& c:cases){std::vector<double> trace;auto model=c.model;model.prediction_log=&trace;
        auto track=make_trackable(Timestamp{1000s},model,DeviceId::HERO);
        const auto result=solve_center_intercept(*track,.065,TrajectorySolution::Input{.v0=18.,.muzzle_offset=Point3d{muzzle,0.,0.}});
        if(result)continue;
        ++no_contact;
        // Numerically equal seeds can differ by roundoff from radius recovery.
        // Verify the final step of a 16-step attempt still has a finite, front
        // plane intersection and time residual above the convergence epsilon.
        std::vector<std::vector<double>> attempts;
        for(double t:trace){
            if(attempts.empty()||std::abs(t-trace.front())<1e-12)attempts.emplace_back();
            attempts.back().push_back(t);
        }
        bool verified=false;
        auto projectile=TrajectorySolution{.input={.v0=18.,.point=model.get_direction(),.muzzle_offset=Point3d{muzzle,0.,0.}}};
        const auto launch=projectile.solve();
        if(launch&&attempts.size()==4)for(std::size_t index=0;index<4;++index){
            if(attempts[index].size()!=16)continue;
            const double last_prediction=attempts[index].back();
            auto future=model;future.prediction_log=nullptr;future.transition(last_prediction);
            const auto armor=future.get_aimpoints()[index];const auto center=future.get_direction();
            const double radius=std::hypot(armor.x-center.x,armor.y-center.y);
            const auto normal=Vector3d{(armor.x-center.x)/radius,(armor.y-center.y)/radius,0.};
            const auto origin=TrajectorySolution::muzzle_origin(projectile.input.muzzle_offset,launch->yaw,launch->pitch);
            const bool front=(origin.x-armor.x)*normal.x+(origin.y-armor.y)*normal.y>0.
                && normal.x*std::cos(launch->yaw)+normal.y*std::sin(launch->yaw)<-1e-6;
            const auto last=projectile.intersect_vertical_plane(*launch,armor,normal);
            if(front&&last&&std::abs(last->fly_time-(last_prediction-.065))>=1e-6){
                verified=true;
                if(first){std::cout<<"verified_nonconvergence_example d="<<model.d<<" omega="<<model.omega<<" phase="<<model.phase
                    <<" iterations=16 last_residual_us="<<1e6*std::abs(last->fly_time-(last_prediction-.065))<<'\n';first=false;}
            }
        }
        bounded_failure+=verified;
    }
    std::cout<<"untimed_diagnostics no_contact_cases="<<no_contact<<" verified_iteration_cap_nonconvergence_cases="<<bounded_failure<<'\n';
#endif
}
