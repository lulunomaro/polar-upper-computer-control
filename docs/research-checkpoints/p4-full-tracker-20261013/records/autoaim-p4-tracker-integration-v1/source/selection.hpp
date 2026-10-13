#pragma once
#include <cmath>
#include <limits>
#include <string>
#include <vector>
namespace prank {
struct Score {int index;double cost;bool valid;};
template<class T> struct Trial {T value;bool exception;};
template<class T,class F> Trial<T> evaluate_extra(const T&legacy,F operation){try{return {operation(),false};}catch(...){return {legacy,true};}}
struct Choice {int chosen,proposed;std::string reason;};
inline Choice choose(int legacy,const std::vector<Score>&scores,bool preserve){
 if(scores.empty()||scores.size()>2)return {legacy,legacy,"branch_count_fallback"};
 if(scores[0].index<0||(scores.size()==2&&(scores[1].index<0||scores[0].index==scores[1].index)))return {legacy,legacy,"invalid_index_fallback"};
 bool found=false;for(const auto&s:scores){found|=s.index==legacy;if(!s.valid||!std::isfinite(s.cost)||s.cost==std::numeric_limits<double>::max()||s.cost<0)return {legacy,legacy,"invalid_trial_fallback"};}
 if(!found)return {legacy,legacy,"legacy_missing_fallback"};
 int best=scores.front().index;double cost=scores.front().cost;for(const auto&s:scores)if(s.cost<cost){best=s.index;cost=s.cost;}
 return {preserve?legacy:best,best,preserve?"forced_legacy":"ranked"};
}
}
