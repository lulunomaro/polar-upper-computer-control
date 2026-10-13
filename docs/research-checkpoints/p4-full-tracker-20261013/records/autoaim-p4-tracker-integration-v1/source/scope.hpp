#pragma once
#include <array>
#include <bit>
#include <cstdint>
#include <vector>
namespace p4scope {
struct Key {int genre,color,shape;std::uint64_t confidence;std::array<std::uint32_t,8> corners;std::array<std::uint32_t,2>center{};bool operator==(const Key&)const=default;};
template<class A> Key make_key(const A&a){Key k{static_cast<int>(a.genre),static_cast<int>(a.color),static_cast<int>(a.shape),std::bit_cast<std::uint64_t>(static_cast<double>(a.confidence)),{}};std::size_t i=0;for(const auto&p:{a.tl,a.tr,a.br,a.bl}){k.corners[i++]=std::bit_cast<std::uint32_t>(p.x);k.corners[i++]=std::bit_cast<std::uint32_t>(p.y);}k.center={std::bit_cast<std::uint32_t>(a.center.x),std::bit_cast<std::uint32_t>(a.center.y)};return k;}
inline bool same_metadata(const Key&a,const Key&b){return a.genre==b.genre&&a.color==b.color&&a.shape==b.shape&&a.confidence==b.confidence;}
struct Context {std::vector<Key> expected;std::vector<bool> changed;std::size_t consumed=0;bool failed=false;bool complete()const{return !failed&&expected.size()==changed.size()&&consumed==expected.size();}};
inline thread_local Context* active=nullptr;
struct Permission {bool enabled=false,valid=false;};
inline Permission consume(const Key&actual){if(!active)return {};auto&c=*active;const auto i=c.consumed++;if(c.expected.size()!=c.changed.size()||i>=c.expected.size()||!(c.expected[i]==actual)){c.failed=true;return {};}if(c.failed)return {};return {c.changed[i],true};}
struct Guard {Context* before;explicit Guard(Context&c):before(active){if(before){before->failed=true;c.failed=true;}active=&c;}~Guard(){active=before;}Guard(const Guard&)=delete;Guard&operator=(const Guard&)=delete;};
}
