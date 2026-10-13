#include "p4_init_cache.hpp"
#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <Eigen/Geometry>
namespace p4init {
namespace {thread_local RuntimeState* active=nullptr;using Clock=std::chrono::steady_clock;}
FeatureKey feature_key(const rmcs::util::CameraFeature&f)noexcept{FeatureKey k{};std::size_t i=0;for(const auto&r:f.camera_matrix)for(double v:r)k[i++]=std::bit_cast<std::uint64_t>(v);for(double v:f.distort_coeff)k[i++]=std::bit_cast<std::uint64_t>(v);const auto q=f.orientation.make<Eigen::Quaterniond>();const auto p=f.translation.make<Eigen::Vector3d>();for(double v:{q.w(),q.x(),q.y(),q.z(),p.x(),p.y(),p.z()})k[i++]=std::bit_cast<std::uint64_t>(v);return k;}
std::optional<std::size_t> widest_index(std::span<const rmcs::Armor2d>armors)noexcept{auto best_width=0.0;std::optional<std::size_t>best;for(std::size_t i=0;i<armors.size();++i){const auto&armor2d=armors[i];const auto w=std::abs(armor2d.tr.x-armor2d.tl.x);if(w<=best_width)continue;best_width=w;best=i;}return best;}
const char*fault_name(Fault f)noexcept{switch(f){
#define NAME(x) case Fault::x:return #x
NAME(None);NAME(BadMask);NAME(DuplicateKey);NAME(SourceException);NAME(ScopeMismatch);NAME(CacheUnavailable);NAME(FrameMismatch);NAME(NestedGuard);NAME(FeatureMismatch);NAME(FlagsMismatch);NAME(EmptySpan);NAME(UnknownKey);NAME(SpanOrder);NAME(MixedGenre);NAME(MissingResult);
#undef NAME
}return "InvalidFault";}
PreparedCache prepare(FrameId id,const rmcs::util::CameraFeature&feature,std::span<const rmcs::Armor2d>armors,const std::vector<bool>&changed,Policy policy){
 const auto begin=Clock::now();PreparedCache out;out.frame=id;out.feature=feature_key(feature);auto finish=[&]{out.elapsed_us=std::chrono::duration<double,std::micro>(Clock::now()-begin).count();return out;};
 if(armors.size()!=changed.size()){out.fault=Fault::BadMask;return finish();}
 if(p4scope::active||prank::records||active){out.fault=Fault::ScopeMismatch;return finish();}
 for(std::size_t i=0;i<armors.size();++i){if(armors[i].genre==rmcs::DeviceId::OUTPOST)continue;auto key=p4scope::make_key(armors[i]);if(std::ranges::any_of(out.entries,[&](const Entry&e){return e.key==key;})){out.fault=Fault::DuplicateKey;return finish();}Entry e;e.source_index=i;e.key=key;e.enabled=policy==Policy::P4&&changed[i];out.entries.push_back(std::move(e));}
 for(auto&e:out.entries){
  try{rmcs::util::RobustPnpSolution pnp{};pnp.input.feature=feature;pnp.input.armor2d=armors[e.source_index];e.fixed_outpost_pitch=pnp.input.fixed_outpost_pitch;e.fixed_normal_pitch=pnp.input.fixed_normal_pitch;p4scope::Context scope{{e.key},{e.enabled}};const auto t=Clock::now();{p4scope::Guard g(scope);prank::Capture log(e.records);++out.solve_calls;e.success=pnp.solve();}e.solve_us=std::chrono::duration<double,std::micro>(Clock::now()-t).count();if(!scope.complete()||e.records.size()!=1){out.fault=Fault::ScopeMismatch;return finish();}if(e.success)e.result=pnp.result;}
  catch(...){out.fault=Fault::SourceException;return finish();}
 }
 out.ready=true;return finish();
}
RuntimeGuard::RuntimeGuard(const PreparedCache&c,FrameId expected):before_(active){state_.cache=&c;state_.hits.resize(c.entries.size());if(!c.ready)state_.fault=Fault::CacheUnavailable;else if(!(c.frame==expected))state_.fault=Fault::FrameMismatch;if(before_){before_->fault=Fault::NestedGuard;state_.fault=Fault::NestedGuard;}active=&state_;}
RuntimeGuard::~RuntimeGuard(){active=before_;}
Lookup lookup(std::span<const rmcs::Armor2d>armors,const rmcs::util::CameraFeature&feature,bool fixed_outpost_pitch,bool fixed_normal_pitch)noexcept{
 if(!active) return {};
 auto&s=*active;
 ++s.lookups;
 auto fail=[&](Fault f){if(s.fault==Fault::None)s.fault=f;return Lookup{true,true,false,nullptr};};if(s.fault!=Fault::None)return fail(s.fault);const auto&c=*s.cache;if(feature_key(feature)!=c.feature)return fail(Fault::FeatureMismatch);if(armors.empty()){++s.no_widest;return {true,false,true,nullptr};}
 const auto chosen=widest_index(armors);const Entry*selected=nullptr;std::size_t selected_slot=0,previous=0;bool have_previous=false;const auto genre=armors.front().genre;
 for(std::size_t i=0;i<armors.size();++i){if(armors[i].genre!=genre)return fail(Fault::MixedGenre);const auto key=p4scope::make_key(armors[i]);const Entry*found=nullptr;std::size_t slot=0;for(std::size_t j=0;j<c.entries.size();++j)if(c.entries[j].key==key){if(found)return fail(Fault::DuplicateKey);found=&c.entries[j];slot=j;}if(!found)return fail(Fault::UnknownKey);if(have_previous&&found->source_index<=previous)return fail(Fault::SpanOrder);previous=found->source_index;have_previous=true;if(found->fixed_outpost_pitch!=fixed_outpost_pitch||found->fixed_normal_pitch!=fixed_normal_pitch)return fail(Fault::FlagsMismatch);if(chosen&&*chosen==i){selected=found;selected_slot=slot;}}
 if(!chosen){++s.no_widest;return {true,false,true,nullptr};}if(!selected||(selected->success&&!selected->result))return fail(Fault::MissingResult);++s.hits[selected_slot];return {true,false,false,selected};
}
}
