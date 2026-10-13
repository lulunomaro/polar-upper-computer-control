#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"
#include "module/fire_control/incoming_intercept.hpp"
#include <iomanip>
#include <fstream>
#include <chrono>

auto tilted_hit_oracle(Target original, double increment, const std::vector<Sample>& path) -> std::vector<Hit> {
    std::vector<Hit> hits;
    for (int plate=0;plate<4;++plate) {
        auto signed_distance=[&](double t,Point3d bullet){
            auto target=original; target.transition(increment+t);
            const auto a=target.get_aimpoints()[plate];
            const double theta=target.phase+plate*std::numbers::pi/2.0;
            return ((bullet.x-a.x)*std::cos(theta)+(bullet.y-a.y)*std::sin(theta))*std::cos(std::numbers::pi/12.)+(bullet.z-a.z)*std::sin(std::numbers::pi/12.);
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
            if (((path[0].position.x-a.x)*nx+(path[0].position.y-a.y)*ny)*std::cos(std::numbers::pi/12.)+(path[0].position.z-a.z)*std::sin(std::numbers::pi/12.)<=0.0)continue;
            hits.push_back({-(bullet.x-a.x)*ny+(bullet.y-a.y)*nx,-( (bullet.x-a.x)*nx+(bullet.y-a.y)*ny)*std::sin(std::numbers::pi/12.)+(bullet.z-a.z)*std::cos(std::numbers::pi/12.),t,plate});
        }
    }
    return hits;
}

struct OnePoint {
 Point3d center{3.5,0,-.3};
 auto get_direction() const->Point3d{return center;}
 auto get_rotation_speed() const->double{return 0.;}
 auto get_aimpoints() const->AimPoints {AimPoints p;p.emplace_back(center);return p;}
 void transition(double){}
};
struct BrokenTarget:Target {
 int mode=0;
 auto get_aimpoints() const->AimPoints {
  auto p=Target::get_aimpoints();
  if(mode==1)for(auto& a:p)a.valid=false;
  if(mode==2)for(auto& a:p)a.x=std::numeric_limits<double>::quiet_NaN();
  return p;
 }
};
void snapshot(std::ostream& out,const std::string& key,FireController& fire,const Trackable& t,
 const FireController::State& state) {
 fire.update(state);auto a=fire.aim(t);out<<key<<' '<<bool(a);
 if(a)out<<' '<<a->pre_aim<<' '<<a->shoot<<' '<<a->aim_yaw<<' '<<a->pitch<<' '
 <<a->attack.x<<' '<<a->attack.y<<' '<<a->attack.z<<' '<<a->center.x<<' '<<a->center.y<<' '<<a->center.z<<' '
 <<a->target.x<<' '<<a->target.y<<' '<<a->target.z<<' '
 <<a->target.ff_v.x<<' '<<a->target.ff_v.y<<' '<<a->target.ff_v.z<<' '
 <<a->target.ff_a.x<<' '<<a->target.ff_a.y<<' '<<a->target.ff_a.z;
 out<<'\n';
}
int main(int argc,char** argv) {
 require(argc==2,"snapshot output argument");std::ofstream out(argv[1]);out<<std::setprecision(17);
 auto c=config();c.bullet_speed=22.5;c.shoot_delay=.04;c.attack_window=120.;c.attack_preaim=true;c.muzzle_offset_x=.38;
 const auto now=Timestamp{1000s};
 int attempts=0,success=0,rejected=0,accepted_miss=0;double maxlat=0,maxvert=0;long long micros=0;
 // Immutable phase/geometry grid, no truth-fed controller. Forward oracle only tests outputs.
 for(double d:{2.,3.5,6.})for(double radius:{.2,.4})for(double omega:{-12.1,-11.9,-2*std::numbers::pi,0.,2*std::numbers::pi,11.9,12.1})
 for(int k=0;k<24;++k)for(int geometry=0;geometry<2;++geometry)for(int velocity=0;velocity<7;++velocity) {
  Target m;m.center=Point3d{d,0.,-.3};m.radius=radius;m.phase=2*std::numbers::pi*k/24.;m.omega=omega;
  if(geometry){m.alternate_height=.12;m.alternate_radius=.1;}
  if(velocity==1)m.velocity.x=2.;
  if(velocity==2)m.velocity.x=-2.;
  if(velocity==3)m.velocity.y=2.;
  if(velocity==4)m.velocity.y=-2.;
  if(velocity==5)m.velocity.z=2.;
  if(velocity==6)m.velocity.z=-2.;
  auto target=make_trackable(now,m,DeviceId::HERO);
  const auto before=target->get_direction();const auto points=target->get_aimpoints();
  const auto begin=std::chrono::steady_clock::now();
  auto x=solve_incoming_intercept(*target,.04,input(c,m.center),omega<0?.4:-.4,d/c.bullet_speed);
  micros+=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count();
  ++attempts;require(target->get_timestamp()==now,"pure trial retains timestamp");
  const auto unchanged=target->get_direction();
  require(unchanged.x==before.x&&unchanged.y==before.y&&unchanged.z==before.z,"pure trial retains direction");
  const auto after=target->get_aimpoints();for(std::size_t j=0;j<points.size();++j)require(after[j].x==points[j].x&&after[j].y==points[j].y&&after[j].z==points[j].z&&after[j].valid==points[j].valid,"pure trial retains points");
  if(x){
   ++success;require(x->iterations<=5,"bounded solves");
   auto hits=tilted_hit_oracle(m,.04,samples(c.bullet_speed,x->launch.yaw,x->launch.pitch,Point3d{.38,0.,0.},1.));
   double l=1e9,v=1e9;
   for(const auto& h:hits)if(h.index==static_cast<int>(x->armor_index)&&std::abs(h.t-x->launch.fly_time)<.01){l=std::abs(h.lateral);v=std::abs(h.vertical);break;}
   maxlat=std::max(maxlat,l);maxvert=std::max(maxvert,v);
   if(l>c.yaw_tolerance||v>c.pitch_tolerance){++accepted_miss;
    std::cerr<<std::setprecision(17)<<"failure "<<d<<' '<<radius<<' '<<omega<<' '<<k<<' '<<geometry<<' '<<velocity<<' '
      <<x->armor_index<<' '<<x->prediction_time<<' '<<x->launch.fly_time<<' '<<x->iterations<<' '
      <<x->launch.yaw<<' '<<x->launch.pitch<<' '<<x->armor.x<<' '<<x->armor.y<<' '<<x->armor.z<<' '
      <<l<<' '<<v<<" hits";
    for(const auto& hit:hits)std::cerr<<' '<<hit.index<<':'<<hit.t<<':'<<hit.lateral<<':'<<hit.vertical;
    std::cerr<<'\n';
   }
  }else ++rejected;
  // Full controller grid uses stationary own pose; no forced alignment to a future command.
  FireController fire(c);const auto key=std::to_string(attempts)+"_grid";
  snapshot(out,key,fire,*target,{.timestamp=now,.yaw=0.,.pitch=0.,.max_yaw_vel=3.,.max_yaw_acc=100.});
 }
 // History-dependent selection and abrupt valid reversal, two rotation signs.
 for(double sign:{-1.,1.})for(double win:{0.,40.,120.})for(bool pre:{false,true}) {
  auto cfg=c;cfg.attack_window=win;cfg.attack_preaim=pre;FireController fire(cfg);
  Target m;m.center=Point3d{3.5,0.,-.3};m.omega=sign*2*std::numbers::pi;double yaw=0.,pitch=0.;
  for(int k=0;k<201;++k){if(k==100)m.omega=-m.omega;auto time=now+std::chrono::milliseconds(k*10);auto t=make_trackable(time,m,DeviceId::HERO);
   snapshot(out,"seq_"+std::to_string(sign)+"_"+std::to_string(win)+"_"+std::to_string(pre)+"_"+std::to_string(k),fire,*t,{.timestamp=time,.yaw=yaw,.pitch=pitch,.max_yaw_vel=3.,.max_yaw_acc=100.});
   // Fixed own-state path in both executables, deliberately independent of candidate outputs.
   yaw=.04*std::sin(k*.01);pitch=.07;m.transition(.01);
  }
 }
 for(bool pre:{false,true}){auto cfg=c;cfg.attack_preaim=pre;FireController fire(cfg);auto t=make_trackable(now,OnePoint{},DeviceId::HERO);snapshot(out,"single_"+std::to_string(pre),fire,*t,{.timestamp=now});}
 for(int mode:{1,2}){BrokenTarget bad;bad.mode=mode;auto t=make_trackable(now,bad,DeviceId::HERO);require(!solve_incoming_intercept(*t,.04,input(c,bad.center),-.4,.1),"invalid point rejected");}
 auto t=make_trackable(now,Target{},DeviceId::HERO);
 for(double v:{-1.,0.,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()})require(!solve_incoming_intercept(*t,.04,input(c,Point3d{3.,0.,0.}),-.4,v),"invalid seed rejected");
 auto single=make_trackable(now,OnePoint{},DeviceId::HERO);require(!solve_incoming_intercept(*single,.04,input(c,Point3d{3.,0.,0.}),-.4,.1),"nonfour rejects");
 std::cout<<std::setprecision(17)<<"{\"assertions\":"<<checks<<",\"attempts\":"<<attempts<<",\"success\":"<<success<<",\"rejected\":"<<rejected<<",\"accepted_oracle_miss\":"<<accepted_miss<<",\"max_selected_lateral_m\":"<<maxlat<<",\"max_selected_vertical_m\":"<<maxvert<<",\"total_helper_us\":"<<micros<<"}\n";
 require(accepted_miss==0,"all committed solutions meet existing predicted-board geometric bounds");
}
