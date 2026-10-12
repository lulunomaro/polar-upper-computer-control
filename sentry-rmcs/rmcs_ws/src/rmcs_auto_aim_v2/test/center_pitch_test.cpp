#define CENTER_INTERCEPT_NO_MAIN
#include "center_intercept_test.cpp"

namespace {
void test_fixed_yaw_plane_grid() {
    int cases=0;double worst=0.;
    for(double d:{1.2,2.,4.,8.})for(double radius:{.15,.31,.45})
    for(double h:{-.8,-.3,0.,.3,.8})for(double yaw:{-2.3,0.,1.1})
    for(double oblique:{-.5,0.,.5})
    for(auto muzzle:{Point3d{},Point3d{.38,0.,0.},Point3d{.38,.06,.03},Point3d{.38,-.04,-.12}}) {
        ++cases;
        const auto point=Point3d{d*std::cos(yaw),d*std::sin(yaw),h};
        const auto armor=Point3d{(d-radius)*std::cos(yaw),(d-radius)*std::sin(yaw),h};
        const auto normal=Vector3d{-std::cos(yaw+oblique),-std::sin(yaw+oblique),0.};
        auto t=TrajectorySolution{.input={.v0=18.,.point=point,.muzzle_offset=muzzle}};
        const auto center=t.solve();require(bool(center),"plane grid center seed exists");
        const auto launch=t.solve_pitch_for_vertical_plane(center->yaw,center->pitch,armor,normal);
        require(bool(launch),"plane grid fixed-yaw pitch converges");
        near(launch->yaw,center->yaw,0.,"pitch correction never changes center yaw");
        const auto truth=plane_oracle(samples(18.,launch->yaw,launch->pitch,muzzle,launch->fly_time+.02),armor,normal);
        near(truth.time,launch->fly_time,1e-10,"fixed-yaw plane time independently replayed");
        near(truth.position.z,h,1.0001e-5,"fixed-yaw plane height independently replayed");
        worst=std::max(worst,std::abs(truth.position.z-h));
        // Explicit low-arc local response, independently integrating the neighbor.
        const auto down=plane_oracle(samples(18.,launch->yaw,launch->pitch+1e-5,muzzle,launch->fly_time+.02),armor,normal);
        require(down.position.z<truth.position.z,"downward command lowers intersection on accepted low arc");
    }
    std::cout<<"Fixed-yaw plane grid: cases="<<cases<<" worst_height_residual="<<worst<<'\n';
}
void test_logged_vertical_counterexample() {
    const Point3d center{2.717537643099633,-.014215781125917072,-.33340413478910025};
    const Point3d armor{2.4243834161958837,.00021030712666312602,-.3326622218807939};
    const double r=std::hypot(armor.x-center.x,armor.y-center.y);
    const Vector3d n{(armor.x-center.x)/r,(armor.y-center.y)/r,0.};
    auto trajectory=TrajectorySolution{.input={.v0=22.5,.point=center,.muzzle_offset=Point3d{.38,0.,0.}}};
    const auto old=trajectory.solve();require(bool(old),"logged counterexample old launch");
    const auto old_hit=trajectory.intersect_vertical_plane(*old,armor,n);require(bool(old_hit),"logged old contact");
    require(old_hit->point.z-armor.z>.04,"frozen logged vertical counterexample fails original strict window");
    const auto fixed=trajectory.solve_pitch_for_vertical_plane(old->yaw,old->pitch,armor,n);require(bool(fixed),"logged counterexample corrected pitch");
    const auto hit=plane_oracle(samples(22.5,fixed->yaw,fixed->pitch,Point3d{.38,0.,0.},fixed->fly_time+.02),armor,n);
    near(hit.position.z,armor.z,1.0001e-5,"logged counterexample now reaches plane height");
    near(fixed->yaw,old->yaw,0.,"logged counterexample keeps center waiting yaw");
    std::cout<<"Logged frozen-plane counterexample: old_vertical="<<old_hit->point.z-armor.z
        <<" new_vertical="<<hit.position.z-armor.z<<" old_pitch="<<old->pitch<<" new_pitch="<<fixed->pitch<<'\n';
}
void test_planned_corrected_crossing() {
    int cases=0;
    for(double d:{1.2,2.,4.,8.})for(double r:{.15,.31,.45})
    for(double omega:{-35.,-20.,0.,20.,35.})for(double mx:{0.,.38})for(double h:{-.5,0.,.5}) {
        ++cases;
        auto c=config();c.muzzle_offset_x=mx;c.shoot_delay=.04;
        auto model=Target{.center=Point3d{d,0.,h},.radius=r,.omega=omega};
        auto trajectory=TrajectorySolution{.input=input(c,model.center)};
        const auto seed=trajectory.solve();require(bool(seed),"planned corrected center seed");
        const auto launch=trajectory.solve_pitch_for_vertical_plane(seed->yaw,seed->pitch,Point3d{d-r,0.,h},Point3d{-1.,0.,0.});
        require(bool(launch),"planned corrected plane launch");
        const auto truth=plane_oracle(samples(c.bullet_speed,launch->yaw,launch->pitch,Point3d{mx,0.,0.},launch->fly_time+.02),
            Point3d{d-r,0.,h},Point3d{-1.,0.,0.});
        const double increment=.03+.04;
        model.phase=std::numbers::pi-omega*(truth.time+increment);
        auto tracked=make_trackable(Timestamp{1000s},model,DeviceId::HERO);
        const auto found=solve_center_intercept(*tracked,increment,input(c,model.center));
        require(bool(found),"planned corrected moving-plane solve converges");
        near(found->fly_time,truth.time,2e-6,"planned corrected moving contact time");
        near(found->lateral_error,0.,4e-5,"planned corrected moving lateral");
        near(found->vertical_error,0.,1.0001e-5,"planned corrected moving height");
        if(omega!=0.) {
            FireController fire(c);const auto aim=aligned_probe(fire,*tracked,Timestamp{1000s}+30ms);
            require(aim.shoot,"strictly centered corrected ray remains shootable");
            near(aim.aim_yaw,0.,1e-12,"center waiting yaw retained");
            fire.update({.timestamp=Timestamp{1000s}+30ms,.yaw=aim.aim_yaw+.5,.pitch=aim.pitch});
            require(!fire.aim(*tracked)->shoot,"large measured yaw error rejected");
            fire.update({.timestamp=Timestamp{1000s}+30ms,.yaw=aim.aim_yaw,.pitch=aim.pitch+.5});
            require(!fire.aim(*tracked)->shoot,"large measured pitch error rejected");
        }
    }
    std::cout<<"Planned corrected front contacts: "<<cases<<'\n';
}
void test_pitch_fail_closed() {
    const auto inf=std::numeric_limits<double>::infinity(),nan=std::numeric_limits<double>::quiet_NaN();
    auto t=TrajectorySolution{.input={.v0=18.,.point=Point3d{2.,0.,0.},.muzzle_offset=Point3d{.38,0.,0.}}};
    const Point3d p{1.7,0.,0.};const Vector3d n{-1.,0.,0.};
    for(double bad:{nan,inf,-inf}) {
        require(!t.solve_pitch_for_vertical_plane(bad,0.,p,n),"nonfinite yaw rejected");
        require(!t.solve_pitch_for_vertical_plane(0.,bad,p,n),"nonfinite pitch rejected");
        require(!t.solve_pitch_for_vertical_plane(0.,0.,Point3d{1.7,0.,bad},n),"nonfinite plane height rejected");
        require(!t.solve_pitch_for_vertical_plane(0.,0.,p,Point3d{bad,0.,0.}),"nonfinite normal rejected");
        auto bad_t=t;bad_t.input.v0=bad;
        require(!bad_t.solve_pitch_for_vertical_plane(0.,0.,p,n),"nonfinite speed rejected");
        bad_t=t;bad_t.input.muzzle_offset.z=bad;
        require(!bad_t.solve_pitch_for_vertical_plane(0.,0.,p,n),"nonfinite muzzle rejected");
    }
    for(double bad:{-1.,0.,.05}) {
        auto low=t;low.input.v0=bad;
        require(!low.solve_pitch_for_vertical_plane(0.,0.,p,n),"nonpositive or stalled velocity rejected");
    }
    for(double pitch:{-2.,2.})require(!t.solve_pitch_for_vertical_plane(0.,pitch,p,n),"pitch outside physical bound rejected");
    require(!t.solve_pitch_for_vertical_plane(0.,0.,p,Point3d{0.,1.,0.}),"parallel plane rejected");
    require(!t.solve_pitch_for_vertical_plane(0.,0.,p,Point3d{1e-12,1.,0.}),"near-parallel plane rejected");
    require(!t.solve_pitch_for_vertical_plane(0.,0.,Point3d{.1,0.,0.},n),"plane behind muzzle rejected");
    require(!t.solve_pitch_for_vertical_plane(0.,0.,p,Point3d{-1.,0.,.01}),"nonvertical plane rejected");
    require(!t.solve_pitch_for_vertical_plane(0.,0.,Point3d{2.,0.,1e6},n),"impossible height fails closed");
    auto slow=t;slow.input.v0=1.;
    require(!slow.solve_pitch_for_vertical_plane(0.,0.,Point3d{20.,0.,0.},n),"unreachable range fails closed");
    auto arc=TrajectorySolution{.input={.v0=18.,.point=Point3d{20.,0.,0.}}};
    const auto height=[&](double pitch) {
        return plane_oracle(samples(18.,0.,pitch,Point3d{},4.01),Point3d{20.,0.,0.},n).position.z;
    };
    double lo=-1.25,hi=-1.2;
    require(height(lo)<0.&&height(hi)>0.,"independent integrator brackets a second, high-arc root");
    for(int k=0;k<44;++k){const auto mid=(lo+hi)/2.;if(height(mid)<0.)lo=mid;else hi=mid;}
    const auto high_root=(lo+hi)/2.;
    near(height(high_root),0.,1e-9,"independently resolved high arc really reaches the plane height");
    require(height(high_root+1e-5)>height(high_root),"high-arc derivative has the opposite sign");
    require(!arc.solve_pitch_for_vertical_plane(0.,high_root,Point3d{20.,0.,0.},n),
        "zero-residual high-arc root is rejected by the low-arc contract");
    // Independent review found that a +1e-5-only chord crossed the height
    // peak and admitted these tangent / near-high-arc zero-residual inputs.
    const double peak_pitch=-0.99137844996146951;
    for(const auto item:{Point2d{-1e-8,9.0836174279766269},Point2d{-1e-9,9.083617429433783},
        Point2d{0.,9.0836174295718255},Point2d{2e-6,9.0836174292424534},Point2d{5e-6,9.0836174284268143}}) {
        require(!arc.solve_pitch_for_vertical_plane(0.,peak_pitch+item.x,Point3d{20.,0.,item.y},n),
            "reviewer's tangent and near-high-arc examples fail closed with symmetric slope guard");
    }
    for(double sign:{-1.,1.}) {
        const auto edge=sign*(80./57.3-5e-6);
        const auto hit=t.intersect_vertical_plane(TrajectorySolution::Output{.yaw=0.,.pitch=edge},p,n);
        require(bool(hit),"boundary-margin seed reaches plane");
        require(!t.solve_pitch_for_vertical_plane(0.,edge,hit->point,n),
            "root too close to pitch limit cannot replace symmetric probes with one-sided acceptance");
    }
    const auto low=arc.solve_pitch_for_vertical_plane(0.,0.,Point3d{20.,0.,0.},n);
    require(bool(low)&&low->pitch>high_root,"same two-root plane retains its physical low arc");
    near(height(low->pitch),0.,1.0001e-5,"accepted low root independently reaches height");
    std::cout<<"Two-root contract: rejected_high_pitch="<<high_root<<" accepted_low_pitch="<<low->pitch<<'\n';
}
void test_bounded_nonconvergence() {
    struct Counted : Target {
        std::vector<double>* trace;
        void transition(double t){trace->push_back(t);Target::transition(t);}
    };
    int failures=0,capped=0;
    for(double omega:{-500.,500.})for(int phase=0;phase<32;++phase) {
        std::vector<double> trace;
        Counted model;model.center=Point3d{8.,.15,-.4};model.omega=omega;
        model.phase=phase*std::numbers::pi/16.;model.trace=&trace;
        auto tracked=make_trackable(Timestamp{1000s},model,DeviceId::HERO);
        auto c=config();c.muzzle_offset_x=.38;c.shoot_delay=.04;
        const auto r=solve_center_intercept(*tracked,.065,input(c,model.center));
        require(trace.size()<=64,"four-plate prediction count remains bounded by 4*16");
        if(r)continue;
        ++failures;
        std::vector<std::size_t> lengths;
        for(double t:trace) {
            if(lengths.empty()||std::abs(t-trace.front())<1e-12)lengths.push_back(0);
            ++lengths.back();
        }
        bool exhausted=false;
        for(auto n:lengths){require(n<=16,"each nonconvergent attempt respects iteration cap");exhausted=exhausted||n==16;}
        capped+=exhausted;
        Target plain=model;
        auto ordinary=make_trackable(Timestamp{1000s},plain,DeviceId::HERO);FireController fire(c);
        const auto aim=aligned_probe(fire,*ordinary,Timestamp{1000s}+25ms);
        require(!aim.shoot,"nonconvergence retains finite center tracking but never authorizes firing");
    }
    require(failures>0&&capped>0,"stress grid includes rejected cap-exhaustion examples");
    std::cout<<"Bounded nonconvergence: rejected="<<failures<<" with_16_step_attempt="<<capped<<'\n';
}

}
int main() {
    test_optional_config();test_nonfinite_inputs();test_trajectory();test_pitch_fail_closed();
    test_logged_vertical_counterexample();test_fixed_yaw_plane_grid();test_planned_corrected_crossing();
    test_sweep();test_future_not_arrived();test_bounded_nonconvergence();
    std::cout<<"PASS: "<<checks<<" center-pitch contract assertions\n";
}
