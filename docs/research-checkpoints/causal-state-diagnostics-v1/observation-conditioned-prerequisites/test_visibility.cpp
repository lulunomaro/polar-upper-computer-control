#include "module/tracker/observation_visibility.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>
#include <numbers>
#include <algorithm>
using namespace rmcs::util;
int checks=0;
void check(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(std::string(message)+" check="+std::to_string(checks));}
ObservationQuad project(double deg){
    const double a=deg*std::numbers::pi/180,c=std::cos(a),s=std::sin(a);ObservationQuad q{};
    const std::array<std::array<double,2>,4> corners{{{-.0675,-.028},{.0675,-.028},{.0675,.028},{-.0675,.028}}};
    for(int i=0;i<4;++i){double x=c*corners[i][0],y=corners[i][1],z=3.5-s*corners[i][0];x/=z;y/=z;const double rr=x*x+y*y;const double radial=1-.064232403853946*rr-.087667493884102*rr*rr+.792381808294582*rr*rr*rr;q[i]={static_cast<float>(1722.231837421459*x*radial+701.3056440882832),static_cast<float>(1724.876404292754*y*radial+564.5821718351237)};}
    return q;
}
int main(){
 for(double deg:{0.,30.,60.,69.,70.,75.,85.,89.,89.9,90.,90.1,95.,120.,179.})for(double sign:{1.,-1.}){
    const double a=sign*deg*std::numbers::pi/180.;auto q=project(sign*deg);
    const bool front=resolved_front_halfspace({-std::sin(a),0,-std::cos(a)},{0,0,-1});
    check(front==(deg<90),"front/back arithmetic sign");
    const bool valid=complete_observation_quad(q);check(valid==(deg<90),"projected convex named quad across fixed incidence grid");
    std::cout<<"angle="<<sign*deg<<" front="<<front<<" quad="<<valid<<'\n';
    if(deg>=90)continue;
    auto lr=q;std::swap(lr[0],lr[1]);std::swap(lr[3],lr[2]);check(!complete_observation_quad(lr),"LR mirror");
    auto tb=q;std::swap(tb[0],tb[3]);std::swap(tb[1],tb[2]);check(!complete_observation_quad(tb),"TB reverse");
    auto both=lr;std::swap(both[0],both[3]);std::swap(both[1],both[2]);check(!complete_observation_quad(both),"180 label reversal");
    auto cross=q;std::swap(cross[0],cross[2]);check(!complete_observation_quad(cross),"diagonal permutation");
    auto one=q;one[3]=one[0];check(!complete_observation_quad(one),"collapsed bar");
    auto same=q;same[1]=same[0];check(!complete_observation_quad(same),"duplicate corner");
    for(float invalid:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity()}){auto bad=q;bad[1][0]=invalid;check(!complete_observation_quad(bad),"missing nonfinite corner");}
 }
 const float threshold=.7f;
 for(double bad:{std::numeric_limits<double>::quiet_NaN(),-1.,0.,static_cast<double>(std::nextafter(threshold,-std::numeric_limits<float>::infinity())),static_cast<double>(threshold),1.1})check(!observation_score_accepted(bad,threshold),"low or invalid score");
 for(double good:{static_cast<double>(std::nextafter(threshold,std::numeric_limits<float>::infinity())),.9,1.})check(observation_score_accepted(good,threshold),"existing score acceptance boundary");
 for(double d:{-1.,0.,std::nextafter(.1,0.),std::numeric_limits<double>::infinity()})check(!observation_projection_depth(d),"original projection depth rejection");
 check(observation_projection_depth(.1),"existing .1m inclusive projection boundary");check(observation_projection_depth(3.5),"ordinary depth");
 check(!resolved_front_halfspace({0,0,0},{0,0,-1}),"zero normal");
 check(!resolved_front_halfspace({1,0,0},{0,0,-1}),"exact tangent");
 // Four float points whose horizontal separation is one representable float ULP.
 ObservationQuad unresolved{{{100,100},{std::nextafter(100.f,101.f),100},{std::nextafter(100.f,101.f),120},{100,120}}};
 check(!complete_observation_quad(unresolved),"ULP-overlapping points numerically unresolved");
 const auto support_quad=project(75);
 std::vector<AcceptedObservedBar> support{{6,support_quad[0],support_quad[3],true},{7,support_quad[1],support_quad[2],true}};
 check(complete_anchor_observation_accepted(support_quad,3,support),"two uniquely assigned accepted bars");
 auto wrong=support;wrong[1].assigned_id=5;check(!complete_anchor_observation_accepted(support_quad,3,wrong),"other board bar cannot substitute");
 auto rejected=support;rejected[1].accepted=false;check(!complete_anchor_observation_accepted(support_quad,3,rejected),"one rejected bar is incomplete");
 auto dup=support;dup.push_back(support[0]);check(!complete_anchor_observation_accepted(support_quad,3,dup),"ambiguous duplicate correspondence");
 support.pop_back();check(!complete_anchor_observation_accepted(support_quad,3,support),"single lightbar not complete");
 check(!complete_anchor_observation_accepted(support_quad,3,{}),"no observation cannot create complete armor");
 std::cout<<"PASS checks="<<checks<<"\n";
}
