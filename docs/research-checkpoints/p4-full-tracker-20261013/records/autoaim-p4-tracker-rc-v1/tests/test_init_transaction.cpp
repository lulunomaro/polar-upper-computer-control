#include "init_transaction.hpp"
#include <iostream>
#include <functional>
using namespace rmcs;
struct Fixture{
 Armor2ds a,b;std::vector<bool>mask{true,false};p4init::PreparedCache o,p;p4init::FrameId id{1,1,25000000};util::CameraFeature feature;Transform camera{Translation{0,0,0},Orientation::kIdentity()};
 Fixture(){feature.from(std::array<double,9>{1000,0,720,0,1000,540,0,0,1});feature.from(std::array<double,5>{});feature.orientation=camera.orientation;feature.translation=camera.translation;
  Armor2d x{.genre=DeviceId::INFANTRY_3,.color=ArmorColor::BLUE,.shape=ArmorShape::SMALL,.confidence=.99,.tl={600,500},.tr={800,500},.br={800,580},.bl={600,580},.center={700,540}};
  a={x,x};a[1].tl.x+=250;a[1].tr.x+=250;a[1].br.x+=250;a[1].bl.x+=250;a[1].center.x+=250;b=a;b[0].tl.x-=1;b[0].center=.25f*(b[0].tl+b[0].tr+b[0].br+b[0].bl);
  o.ready=p.ready=true;o.frame=p.frame=id;o.feature=p.feature=p4init::feature_key(feature);
  for(std::size_t i=0;i<2;++i){p4init::Entry e;e.source_index=i;e.key=p4scope::make_key(a[i]);e.success=true;e.result.emplace();e.result->armor3d={.genre=a[i].genre,.color=a[i].color,.id=-1,.translation=Translation{3.,static_cast<double>(i),0.},.orientation=Orientation::kIdentity()};o.entries.push_back(e);e.key=p4scope::make_key(b[i]);e.enabled=mask[i];p.entries.push_back(e);}
 }
 p4transaction::Decision eval()const{return p4transaction::decide(o,p,id,feature,a,b,mask);}
};
int checks=0;void check(bool x,const char*m){++checks;if(!x)throw std::runtime_error(m);}
int main(){try{
 Fixture f;check(f.eval().commit&&f.eval().original_usable,"valid changed+unchanged");
 auto reject=[&](const char*n,const std::function<void(Fixture&)>&mutate){Fixture t;mutate(t);check(!t.eval().commit,n);};
 reject("not ready",[](auto&t){t.p.ready=false;});reject("fault",[](auto&t){t.p.fault=p4init::Fault::SourceException;});
 reject("episode",[](auto&t){++t.p.frame.episode;});reject("sequence",[](auto&t){++t.p.frame.sequence;});reject("exposure",[](auto&t){++t.p.frame.exposure_ns;});reject("both wrong identity",[](auto&t){++t.p.frame.episode;++t.o.frame.episode;});
 reject("feature",[](auto&t){t.p.feature[0]^=1;});reject("both wrong feature",[](auto&t){t.p.feature[0]^=1;t.o.feature[0]^=1;});
 reject("flags normal",[](auto&t){t.p.entries[0].fixed_normal_pitch=true;});reject("flags outpost",[](auto&t){t.o.entries[0].fixed_outpost_pitch=true;});
 reject("missing entry",[](auto&t){t.p.entries.pop_back();});reject("extra entry",[](auto&t){t.p.entries.push_back(t.p.entries[0]);});reject("order",[](auto&t){std::swap(t.p.entries[0],t.p.entries[1]);});reject("wrong index",[](auto&t){t.p.entries[1].source_index=0;});
 reject("key",[](auto&t){t.p.entries[1].key.corners[0]^=1;});reject("mask",[](auto&t){t.mask[0]=false;});reject("enabled",[](auto&t){t.p.entries[0].enabled=false;});
 reject("metadata",[](auto&t){t.b[0].confidence=.8;t.p.entries[0].key=p4scope::make_key(t.b[0]);});
 reject("center-only unchanged",[](auto&t){t.b[1].center.x+=1;t.p.entries[1].key=p4scope::make_key(t.b[1]);});
 reject("lost success",[](auto&t){t.p.entries[0].success=false;t.p.entries[0].result.reset();});
 reject("changed false",[](auto&t){t.o.entries[0].success=t.p.entries[0].success=false;t.o.entries[0].result.reset();t.p.entries[0].result.reset();});
 reject("unchanged gained",[](auto&t){t.o.entries[1].success=false;t.o.entries[1].result.reset();});
 reject("missing result",[](auto&t){t.p.entries[0].result.reset();});reject("stale result",[](auto&t){t.p.entries[0].success=false;});
 reject("unchanged position",[](auto&t){t.p.entries[1].result->armor3d.translation.x+=.01;});
 reject("signed zero",[](auto&t){t.p.entries[1].result->armor3d.translation.z=-0.;});
 reject("unchanged raw id",[](auto&t){t.p.entries[1].result->armor3d.id=0;});
 reject("changed raw id",[](auto&t){t.p.entries[0].result->armor3d.id=0;});
 reject("wrong label",[](auto&t){t.p.entries[0].result->armor3d.color=ArmorColor::RED;});
 reject("nonunit",[](auto&t){t.p.entries[0].result->armor3d.orientation=Orientation{Eigen::Quaterniond{2.,0.,0.,0.}};});
 reject("nonfinite",[](auto&t){t.p.entries[0].result->armor3d.translation.x=std::numeric_limits<double>::quiet_NaN();});
 reject("behind",[](auto&t){t.p.entries[0].result->armor3d.translation.x=-1.;});reject("zero depth",[](auto&t){t.p.entries[0].result->armor3d.translation.x=0.;});
 {Fixture t;t.o.entries[0].success=false;t.o.entries[0].result.reset();auto d=t.eval();check(d.commit&&d.newly_accepted==1,"changed false to true allowed");}
 {Fixture t;t.o.entries[1].success=t.p.entries[1].success=false;t.o.entries[1].result.reset();t.p.entries[1].result.reset();check(t.eval().commit,"unchanged false exactly retained");}
 {Fixture t;t.o.ready=false;check(!t.eval().original_usable&&!t.eval().commit,"invalid original uses direct path");}
 {Fixture t;t.b=t.a;t.mask={false,false};for(std::size_t i=0;i<2;++i){t.p.entries[i].key=t.o.entries[i].key;t.p.entries[i].enabled=false;}check(!t.eval().commit&&t.eval().original_usable,"no change retains original");}
 {Fixture t;auto out=t.a[0];out.genre=DeviceId::OUTPOST;t.a.push_back(out);t.b.push_back(out);t.mask.push_back(false);check(t.eval().commit,"outpost not an init entry");}
 {Fixture t;t.o.entries[0].result->armor3d.genre=DeviceId::OUTPOST;check(!t.eval().original_usable,"malformed original identity cannot use cache");}
 std::cout<<"PASS init_transaction checks="<<checks<<'\n';
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
