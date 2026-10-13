#pragma once
#include <array>
#include <bit>
#include <cstdint>
#include <cmath>
#include <cstddef>
#include <limits>
#include <set>
#include <string>
#include <vector>
namespace p4frame {
struct Geometry { int id, genre, color; std::array<double,3> p; std::array<double,4> q; double depth; };
struct Decision { bool eligible=false, commit=false; std::string reason; };
inline bool valid(const Geometry& a) {
 for(double v:a.p)if(!std::isfinite(v))return false;
 double n=0;for(double v:a.q){if(!std::isfinite(v))return false;n+=v*v;}
 if(!std::isfinite(n)||std::abs(std::sqrt(n)-1)>32*std::numeric_limits<double>::epsilon()*std::max(1.,std::sqrt(n)))return false;
 return std::isfinite(a.depth)&&a.depth>0;
}
inline Decision safety_decide(std::size_t n,const std::vector<bool>& changed,const std::vector<Geometry>& original,const std::vector<Geometry>& trial,bool exception,bool preserve,const std::vector<std::pair<int,int>>& labels) {
 if(changed.size()!=n||labels.size()!=n)return {false,false,"bad_change_mask"};
 bool any=false;for(bool c:changed)any|=c;
 if(!any)return {false,false,"no_change"};
 if(exception)return {false,false,"trial_exception"};
 std::set<int> ids;
 for(const auto&a:trial){if(a.id<0||static_cast<std::size_t>(a.id)>=n||!ids.insert(a.id).second)return {false,false,"trial_id_invalid"};if(labels[a.id]!=std::pair{a.genre,a.color})return {false,false,"trial_metadata_invalid"};if(!valid(a))return {false,false,"trial_geometry_invalid"};}
 for(const auto&a:original)if(!ids.contains(a.id))return {false,false,"lost_original_acceptance"};
 for(std::size_t i=0;i<n;++i)if(changed[i]&&!ids.contains(static_cast<int>(i)))return {false,false,"changed_observation_rejected"};
 return {true,!preserve,preserve?"preserve_original":"accepted"};
}
}

namespace p4frame {
inline bool same_geometry(const Geometry&a,const Geometry&b){if(a.id!=b.id||a.genre!=b.genre||a.color!=b.color)return false;for(std::size_t i=0;i<a.p.size();++i)if(std::bit_cast<std::uint64_t>(a.p[i])!=std::bit_cast<std::uint64_t>(b.p[i]))return false;for(std::size_t i=0;i<a.q.size();++i)if(std::bit_cast<std::uint64_t>(a.q[i])!=std::bit_cast<std::uint64_t>(b.q[i]))return false;return true;}
inline std::vector<int> unchanged_mismatches(std::size_t n,const std::vector<bool>&changed,const std::vector<Geometry>&original,const std::vector<Geometry>&trial){std::vector<int>out;if(changed.size()!=n)return {-1};for(std::size_t i=0;i<n;++i){if(changed[i])continue;const Geometry*a=nullptr,*b=nullptr;std::size_t na=0,nb=0;for(const auto&g:original)if(g.id==static_cast<int>(i)){a=&g;++na;}for(const auto&g:trial)if(g.id==static_cast<int>(i)){b=&g;++nb;}if(na!=nb||na>1||nb>1||(a&&b&&!same_geometry(*a,*b)))out.push_back(static_cast<int>(i));}return out;}
inline Decision decide(std::size_t n,const std::vector<bool>&changed,const std::vector<Geometry>&original,const std::vector<Geometry>&trial,bool exception,bool preserve,const std::vector<std::pair<int,int>>&labels,bool scope_valid=true){if(!scope_valid)return {false,false,"scope_invalid"};auto d=safety_decide(n,changed,original,trial,exception,preserve,labels);if(!d.eligible)return d;if(!unchanged_mismatches(n,changed,original,trial).empty())return {false,false,"unchanged_object_mismatch"};return d;}
}
