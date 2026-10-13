#pragma once
#include "frontend.hpp"
#include "p4_init_cache.hpp"
namespace p4log {
inline std::string cache(const p4init::PreparedCache& c) {
 std::ostringstream o;o<<"{\"episode\":"<<c.frame.episode<<",\"sequence\":"<<c.frame.sequence<<",\"exposure_ns\":"<<c.frame.exposure_ns<<",\"feature_bits\":[";
 for(std::size_t i=0;i<c.feature.size();++i)o<<(i?",":"")<<c.feature[i];
 o<<"],\"entries\":[";bool sep=false;for(const auto&e:c.entries){if(sep)o<<',';sep=true;
 o<<"{\"source_index\":"<<e.source_index<<",\"key\":{\"genre\":"<<e.key.genre<<",\"color\":"<<e.key.color<<",\"shape\":"<<e.key.shape<<",\"confidence_bits\":"<<e.key.confidence<<",\"corners_bits\":[";
 for(std::size_t i=0;i<e.key.corners.size();++i)o<<(i?",":"")<<e.key.corners[i];
 o<<"],\"center_bits\":["<<e.key.center[0]<<','<<e.key.center[1]<<"]},\"enabled\":"<<(e.enabled?"true":"false")
  <<",\"fixed_outpost_pitch\":"<<(e.fixed_outpost_pitch?"true":"false")<<",\"fixed_normal_pitch\":"<<(e.fixed_normal_pitch?"true":"false")
  <<",\"success\":"<<(e.success?"true":"false")<<",\"result\":";
 if(e.result)o<<p4front::json3(rmcs::Armor3ds{e.result->armor3d});else o<<"null";
 o<<",\"rank\":[";bool sep2=false;for(const auto&r:e.records){if(sep2)o<<',';sep2=true;o<<"{\"raw_branches\":"<<r.raw_branches<<",\"eligible\":"<<r.eligible<<",\"legacy\":"<<r.legacy<<",\"proposed\":"<<r.proposed<<",\"chosen\":"<<r.chosen<<",\"rank_enabled\":"<<(r.rank_enabled?"true":"false")<<",\"success\":"<<(r.success?"true":"false")<<",\"extra_exception\":"<<(r.extra_exception?"true":"false")<<",\"scores\":[";bool sep3=false;for(const auto&s:r.scores){if(sep3)o<<',';sep3=true;o<<"{\"index\":"<<s.index<<",\"cost\":"<<p4front::n(s.cost)<<",\"valid\":"<<(s.valid?"true":"false")<<'}';}o<<"]}";}o<<"]}";}
 o<<"]}";return o.str();
}
}
