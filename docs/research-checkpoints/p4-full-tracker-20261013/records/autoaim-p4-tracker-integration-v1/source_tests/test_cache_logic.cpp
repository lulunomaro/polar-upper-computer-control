#include "p4_init_cache.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <stdexcept>
#include <limits>
#include <string>
using namespace rmcs;using namespace rmcs::util;using namespace p4init;
// Synthetic source stub: tests transaction/provenance only, not PnP accuracy.
static int mode=0,calls=0,checks=0;
static void ck(bool v,const char*name){++checks;if(!v)throw std::runtime_error(name);}
bool RobustPnpSolution::solve(){++calls;if(mode==2)throw std::runtime_error("stub_std");if(mode==3)throw 7;
 auto permission=p4scope::consume(p4scope::make_key(input.armor2d));prank::Record r;r.success=mode!=1;r.rank_enabled=permission.enabled;r.reason="synthetic_stub";if(prank::records&&mode!=4)prank::records->push_back(r);
 if(mode==1)return false;result.armor3d={input.armor2d.genre,input.armor2d.color,17,Translation{3.,.2,.1},Orientation::kIdentity()};return true;}
static CameraFeature feature(){CameraFeature f{};f.camera_matrix={{{1000,0,700},{0,1000,540},{0,0,1}}};return f;}
static Armor2d armor(float x,float width=50){Armor2d a{};a.genre=static_cast<DeviceId>(4);a.color=ArmorColor::BLUE;a.shape=ArmorShape::SMALL;a.confidence=.9;a.tl={x,100};a.tr={x+width,100};a.br={x+width,120};a.bl={x,120};a.center={x+width/2,110};return a;}
static FrameId frame_id{1,2,30};
static PreparedCache prepare3(){std::vector<Armor2d>a{armor(100,60),armor(200,100),armor(400,80)};return prepare(frame_id,feature(),a,{false,true,true},Policy::Legacy);}
int main()try{
 auto f=feature();std::vector<Armor2d>a{armor(100,60),armor(200,100),armor(400,80)};
 ck(!lookup(a,f).active,"inactive");ck(*widest_index(a)==1,"widest");ck(*widest_index(std::vector<Armor2d>{armor(0),armor(100)})==0,"first equal width");ck(!widest_index({}),"empty width");ck(!widest_index(std::vector<Armor2d>{armor(0,0)}),"zero width");
 auto nan=a;nan[1].tr.x=std::numeric_limits<float>::quiet_NaN();ck(*widest_index(nan)==2,"original NaN comparison semantics");
 auto c=prepare3();ck(c.ready&&c.solve_calls==3&&c.entries.size()==3,"prepare all objects");for(auto&e:c.entries)ck(!e.enabled&&!e.fixed_outpost_pitch&&!e.fixed_normal_pitch&&e.success&&e.result.has_value(),"legacy/default flags");
 {RuntimeGuard g(c,frame_id);std::vector<Armor2d>subset{a[0],a[2]};auto l=lookup(subset,f);ck(l.active&&!l.fatal&&l.selected->source_index==2,"filtered subset widest");auto l2=lookup(subset,f);ck(l2.selected==l.selected&&g.state().hits[2]==2,"immutable repeat");ck(!lookup({},f).fatal&&g.state().no_widest==1,"ordinary empty");ck(!g.fatal(),"clean guard");}ck(!lookup(a,f).active,"guard cleared");
 {auto z=std::vector<Armor2d>{armor(0,0)};auto cache=prepare(frame_id,f,z,{false},Policy::Legacy);RuntimeGuard g(cache,frame_id);auto l=lookup(z,f);ck(l.no_widest&&!l.fatal,"ordinary no width");}
 {auto p=prepare(frame_id,f,a,{false,true,false},Policy::P4);ck(p.ready&&!p.entries[0].enabled&&p.entries[1].enabled&&!p.entries[2].enabled,"P4 mask");ck(p.entries[1].records[0].rank_enabled,"scope propagated");}
 {auto b=prepare(frame_id,f,a,{false},Policy::Legacy);ck(!b.ready&&b.fault==Fault::BadMask&&b.solve_calls==0,"bad mask preflight");}
 {auto d=a;d.push_back(a[0]);auto b=prepare(frame_id,f,d,std::vector<bool>(4),Policy::Legacy);ck(!b.ready&&b.fault==Fault::DuplicateKey&&b.solve_calls==0,"duplicate preflight");}
 {auto o=a;o[1].genre=DeviceId::OUTPOST;auto b=prepare(frame_id,f,o,std::vector<bool>(3),Policy::Legacy);ck(b.ready&&b.solve_calls==2&&b.entries[1].source_index==2,"outpost excluded only from robot cache");}
 for(int m:{1,2,3,4}){mode=m;auto b=prepare(frame_id,f,a,std::vector<bool>(3),Policy::Legacy);if(m==1){ck(b.ready&&!b.entries[0].success&&!b.entries[0].result,"ordinary source false");RuntimeGuard g(b,frame_id);auto l=lookup(a,f);ck(!l.fatal&&!l.selected->success,"false cached without pose");}else ck(!b.ready&&b.fault==(m==4?Fault::ScopeMismatch:Fault::SourceException),"exception/incomplete preflight");ck(!p4scope::active&&!prank::records,"RAII source throws");}mode=0;
 for(int k=0;k<3;++k){auto wrong=frame_id;if(k==0)wrong.episode++;if(k==1)wrong.sequence++;if(k==2)wrong.exposure_ns++;RuntimeGuard g(c,wrong);ck(g.fatal()&&lookup(a,f).fatal,"stale frame");}
 {auto bad=c;bad.ready=false;RuntimeGuard g(bad,frame_id);ck(g.fatal()&&std::string(g.reason())=="CacheUnavailable","unready guard");}
 {RuntimeGuard g(c,frame_id);{RuntimeGuard h(c,frame_id);ck(g.fatal()&&h.fatal(),"nested guard sticky");}ck(lookup(a,f).fatal,"outer retains fatal");}ck(!lookup(a,f).active,"nested cleanup");
 for(int k=0;k<21;++k){auto different=f;if(k<9)different.camera_matrix[k/3][k%3]+=1;else if(k<14)different.distort_coeff[k-9]+=1;else if(k==14)different.orientation=Orientation{Eigen::Quaterniond{.5,0,0,0}};else if(k<18){Eigen::Quaterniond q{1,0,0,0};q.coeffs()[k-15]=.1;different.orientation=Orientation{q};}else{Eigen::Vector3d p{0,0,0};p[k-18]=.1;different.translation=Translation{p};}RuntimeGuard g(c,frame_id);ck(lookup(a,different).fatal&&std::string(g.reason())=="FeatureMismatch","all feature fields exact");}
 {auto different=f;different.distort_coeff[0]=-0.0;RuntimeGuard g(c,frame_id);ck(lookup(a,different).fatal,"signed zero feature");}
 for(bool out:{false,true}){RuntimeGuard g(c,frame_id);ck(lookup(a,f,out,!out).fatal&&std::string(g.reason())=="FlagsMismatch","call-specific flags");}
 for(int k=0;k<6;++k){auto b=a;if(k==0)b[0].center.x+=1;if(k==1)b[0].tl.x+=1;if(k==2)b[0].genre=DeviceId::OUTPOST;if(k==3)b[0].color=ArmorColor::RED;if(k==4)b[0].confidence=.8;if(k==5)b[0].shape=ArmorShape::LARGE;RuntimeGuard g(c,frame_id);ck(lookup(b,f).fatal,"complete object key");}
 {auto b=a;std::swap(b[0],b[1]);RuntimeGuard g(c,frame_id);ck(lookup(b,f).fatal&&std::string(g.reason())=="SpanOrder","source order");}
 {std::vector<Armor2d>b{a[0],a[0]};RuntimeGuard g(c,frame_id);ck(lookup(b,f).fatal,"repeated input in span");}
 {auto b=a;b[1].genre=static_cast<DeviceId>(8);auto mixed=prepare(frame_id,f,b,std::vector<bool>(3),Policy::Legacy);RuntimeGuard g(mixed,frame_id);ck(lookup(b,f).fatal&&std::string(g.reason())=="MixedGenre","mixed genre");}
 {auto b=c;b.entries[1].result.reset();RuntimeGuard g(b,frame_id);ck(lookup(a,f).fatal&&std::string(g.reason())=="MissingResult","missing successful result");}
 {RuntimeGuard g(c,frame_id);auto b=a;b[0].center.x+=1;lookup(b,f);ck(lookup(a,f).fatal,"sticky late fault");}
 try{RuntimeGuard g(c,frame_id);throw 9;}catch(...){ck(!lookup(a,f).active,"runtime nonstd RAII");}
 try{RuntimeGuard g(c,frame_id);throw std::runtime_error("x");}catch(...){ck(!lookup(a,f).active,"runtime std RAII");}
 {RuntimeGuard g(c,frame_id);auto b=prepare3();ck(!b.ready&&b.fault==Fault::ScopeMismatch,"prepare during runtime forbidden");}
 {p4scope::Context context;p4scope::Guard g(context);auto b=prepare3();ck(!b.ready&&b.fault==Fault::ScopeMismatch,"prepare during PnP context forbidden");}
 std::cout<<"{\"passed_checks\":"<<checks<<",\"stub_solve_calls\":"<<calls<<",\"scope\":\"synthetic cache mechanics only\"}\n";
 return 0;
}catch(const std::exception&e){std::cerr<<"check "<<checks<<": "<<e.what()<<'\n';return 1;}
