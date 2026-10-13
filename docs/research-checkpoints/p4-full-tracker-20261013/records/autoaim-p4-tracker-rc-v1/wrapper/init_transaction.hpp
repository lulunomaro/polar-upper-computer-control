#pragma once
#include "frontend.hpp"
#include "p4_init_cache.hpp"
namespace p4transaction {
struct Decision {bool original_usable=false,commit=false;std::size_t newly_accepted=0;const char*reason="unchecked";};
inline bool table(const p4init::PreparedCache&c,p4init::FrameId expected,const rmcs::util::CameraFeature&feature,const rmcs::Armor2ds&armor,const std::vector<bool>&mask,bool proposal){
 if(!c.ready||c.fault!=p4init::Fault::None||!(c.frame==expected)||c.feature!=p4init::feature_key(feature)||mask.size()!=armor.size())return false;
 std::size_t slot=0;
 for(std::size_t i=0;i<armor.size();++i){
  if(armor[i].genre==rmcs::DeviceId::OUTPOST)continue;
  if(slot>=c.entries.size())return false;
  const auto&e=c.entries[slot++];
  if(e.source_index!=i||!(e.key==p4scope::make_key(armor[i]))||e.enabled!=(proposal&&mask[i])||e.fixed_outpost_pitch||e.fixed_normal_pitch||e.success!=e.result.has_value())return false;
  if(e.success&&(e.result->armor3d.id!=-1||e.result->armor3d.genre!=armor[i].genre||e.result->armor3d.color!=armor[i].color))return false;
  for(std::size_t j=0;j+1<slot;++j)if(c.entries[j].key==e.key)return false;
 }
 return slot==c.entries.size();
}
inline Decision decide(const p4init::PreparedCache&o,const p4init::PreparedCache&p,p4init::FrameId expected,const rmcs::util::CameraFeature&feature,const rmcs::Armor2ds&original,const rmcs::Armor2ds&proposed,const std::vector<bool>&changed){
 const rmcs::Transform camera{feature.translation,feature.orientation};
 Decision d;
 if(original.size()!=proposed.size()||changed.size()!=original.size()){d.reason="bad_sizes";return d;}
 const std::vector<bool> off(original.size(),false);
 d.original_usable=table(o,expected,feature,original,off,false);
 if(!d.original_usable){d.reason="original_cache_invalid";return d;}
 if(!table(p,expected,feature,proposed,changed,true)){d.reason="proposed_cache_invalid";return d;}
 bool any=false;
 for(std::size_t i=0;i<original.size();++i){
  const auto a=p4scope::make_key(original[i]),b=p4scope::make_key(proposed[i]);
  if(!p4scope::same_metadata(a,b)||changed[i]!=(a.corners!=b.corners)||(!changed[i]&&!(a==b))){d.reason="object_identity_mismatch";return d;}
  any|=changed[i];
 }
 if(o.entries.size()!=p.entries.size()){d.reason="entry_count_mismatch";return d;}
 for(std::size_t j=0;j<o.entries.size();++j){
  const auto&a=o.entries[j];const auto&b=p.entries[j];const auto i=a.source_index;
  if(b.source_index!=i){d.reason="source_index_mismatch";return d;}
  if(a.success&&!b.success){d.reason="lost_original_acceptance";return d;}
  if(changed[i]&&!b.success){d.reason="changed_observation_rejected";return d;}
  if(!changed[i]&&a.success!=b.success){d.reason="unchanged_success_mismatch";return d;}
  if(b.success){
   const auto&v=b.result->armor3d;
   if(v.genre!=proposed[i].genre||v.color!=proposed[i].color||v.id!=-1){d.reason="proposed_result_identity";return d;}
   auto g=p4front::geometry(rmcs::Armor3ds{v},camera)[0];
   if(!p4frame::valid(g)){d.reason="proposed_geometry_invalid";return d;}
   if(!changed[i]){
    const auto&u=a.result->armor3d;
    if(u.id!=v.id||!p4frame::same_geometry(p4front::geometry(rmcs::Armor3ds{u},camera)[0],g)){d.reason="unchanged_result_mismatch";return d;}
   }
   if(!a.success)++d.newly_accepted;
  }
 }
 d.commit=any;d.reason=any?"accepted":"no_change";return d;
}
}
